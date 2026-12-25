# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The parts of the tablet's in-place assembly that run without root: the store's commit, the partition table's end, the
volume job's script, the local backend's device names, and the downloads a failed attempt leaves for the next."""
import errno
import hashlib
import json
import os
from pathlib import Path
import runpy
import sys
import tempfile
import time
import types
import unittest
from unittest import mock
import urllib.error

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'image'))
import apfs_vm  # noqa: E402
import system_disk  # noqa: E402

TABLET = runpy.run_path(str(REPO / 'tools/build-support/tablet.py'))
FETCH = runpy.run_path(str(REPO / 'tools/fetch-inputs.py'))
PAGE = 4096


class StoreCommit(unittest.TestCase):
    def test_bitmap_then_header(self):
        pages = 3 * 8 * PAGE + 5   # a bitmap of four blocks
        blocks = 1 + system_disk.bitmap_blocks(pages) + pages
        with tempfile.TemporaryDirectory() as folder:
            partition = Path(folder) / 'macos'
            with partition.open('wb') as handle:
                handle.write(b'\xa5' * PAGE * (1 + system_disk.bitmap_blocks(pages)))   # an old store's header and bitmap
                handle.truncate(blocks * PAGE)
            extra = {pages - 1, 40000, 70001}
            present = TABLET['store_commit'](partition, pages, (70000, extra))
            self.assertEqual(present, 70000 + 2)

            def read(numbers):
                with partition.open('rb') as handle:
                    return {n: (handle.seek(n * PAGE), handle.read(PAGE))[1] for n in numbers}
            store = system_disk.Store(read, pages)
            have = {p for p in range(pages) if store.has(p)}
            self.assertEqual(have, set(range(70000)) | {pages - 1, 70001})
            self.assertEqual(read([0])[0], system_disk.store_header(pages, present))


class PartitionTableEnd(unittest.TestCase):
    def test_whole_pages_of_the_backup(self):
        logical = 64 << 30
        _, main = system_disk.geometry(logical)
        pages = system_disk.gpt_pages(logical, main[0] + main[1])
        disk = bytearray(len(pages) * PAGE)
        first = min(pages)
        self.assertEqual(sorted(pages), list(range(first, first + len(pages))))
        for page, data in pages.items():
            disk[(page - first) * PAGE:(page - first + 1) * PAGE] = data
        for offset, data in system_disk.gpt(logical):
            if offset >= main[0] + main[1]:
                at = offset - first * PAGE
                self.assertEqual(bytes(disk[at:at + len(data)]), data)
                disk[at:at + len(data)] = bytes(len(data))
        self.assertEqual(bytes(disk), bytes(len(disk)))   # nothing else in those pages
        self.assertEqual(max(pages), logical // PAGE - 1)

    def test_assemble_writes_backup_gpt_unless_staged(self):
        logical = 64 << 30
        _, main = system_disk.geometry(logical)
        expected = {offset: data for offset, data in system_disk.gpt(logical)}

        def capture(container):
            writes = {}

            class FakeHandle:
                def __init__(self, *a, **kw):
                    self.pos = 0

                def __enter__(self):
                    return self

                def __exit__(self, *a):
                    return False

                def seek(self, offset):
                    self.pos = offset

                def write(self, data):
                    writes[self.pos] = bytes(data)

                def truncate(self, size):
                    pass

                def close(self):
                    pass

            fake_tools = types.SimpleNamespace(
                ROLES={'D': 1, 'B': 2, 'V': 3},
                Image=lambda *a, **kw: types.SimpleNamespace(
                    map=types.SimpleNamespace(flush=lambda: None),
                    handle=FakeHandle(),
                ),
                add_volumes=lambda *a, **kw: None,
            )
            with tempfile.TemporaryDirectory() as folder:
                disk = Path(folder) / 'disk.img'
                with mock.patch.object(system_disk, 'volume_tools', return_value=fake_tools), \
                        mock.patch.object(system_disk, 'isc_container'), \
                        mock.patch.object(system_disk, 'copy_into'), \
                        mock.patch.object(system_disk, 'volumes', return_value={}), \
                        mock.patch('builtins.open', side_effect=lambda *a, **kw: FakeHandle()):
                    system_disk.assemble(None, disk, logical, {'Data': 'd', 'Preboot': 'p', 'VM': 'v'},
                                         'mkapfs', container=container)
            return writes

        self.assertEqual(capture(None), expected)
        staged = capture(main[1])
        self.assertEqual(staged, {offset: data for offset, data in expected.items() if offset < main[0] + main[1]})


class VolumeJob(unittest.TestCase):
    def test_own_volume_mounts_after_the_written_one(self):
        with mock.patch.object(apfs_vm, 'job', return_value='') as job:
            apfs_vm.volume_job(None, 'Data', ('disk', 4096, 8192), 1, 'true', 'log',
                               inputs={'os': (0, 'volume'), 'overlay': ('overlay.tar', 'file')})
        _, _, script, disks, _ = job.call_args.args
        lines = script.splitlines()
        written = lines.index('mount -t apfs -o readwrite,vol=1 /dev/vda /m')
        own = lines.index('mount -t apfs -o ro,vol=0 /dev/vda /in/os')
        self.assertLess(written, own)
        self.assertIn('export overlay=/dev/vdb', lines)
        self.assertEqual(disks, [('disk', True), ('overlay.tar', False)])
        self.assertLess(lines.index('umount /in/os'), lines.index('umount /m'))
        self.assertEqual(job.call_args.kwargs['ranges'], {0: (4096, 8192)})


class LocalJob(unittest.TestCase):
    def test_guest_devices_become_loop_devices(self):
        with tempfile.TemporaryDirectory() as folder:
            tools = apfs_vm.Local(folder, '/lib/modules/apfs.ko', '/opt/erhai/bin')
            attached = iter(['/dev/loop7\n', '/dev/loop8\n'])
            calls = []

            def check_output(command, text):
                calls.append(command)
                return next(attached)

            def run(command, **options):
                calls.append(command)
                return mock.Mock(returncode=0)
            log = Path(folder) / 'job.log'
            with mock.patch.object(Path, 'is_dir', return_value=True), \
                    mock.patch.object(apfs_vm.subprocess, 'check_output', check_output), \
                    mock.patch.object(apfs_vm.subprocess, 'run', run):
                text = apfs_vm.job(tools, 'scan', 'mount /dev/vda /m\ncat /dev/vdb > /dev/vdab\n',
                                   [('disk', False), ('out', True)], log, ranges={0: (1 << 20, 1 << 30)})
            self.assertIn(apfs_vm.OK, text.splitlines())
            self.assertEqual(calls[0], ['losetup', '--find', '--show', '--read-only', '--offset', str(1 << 20),
                                        '--sizelimit', str(1 << 30), 'disk'])
            self.assertEqual(calls[1], ['losetup', '--find', '--show', 'out'])
            self.assertEqual((tools.work / 'scan.sh').read_text(),
                             'mkdir -p /m\nmount /dev/loop7 /m\ncat /dev/loop8 > /dev/vdab\n')
            self.assertEqual(calls[-2:], [['losetup', '--detach', '/dev/loop8'], ['losetup', '--detach', '/dev/loop7']])



class ScratchReuse(unittest.TestCase):
    KEY = {'offset': 1 << 30, 'bytes': 30 << 30, 'macos': '26C62'}

    def mount(self, fsck, key):
        """mount_scratch over a directory standing for the filesystem, its marker from KEY; e2fsck exits FSCK."""
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            (directory / TABLET['MARKER']).write_text(json.dumps(key))
            (directory / 'apple').mkdir()
            calls = []

            def run(command, **options):
                calls.append(command[0])
                if command[0] == 'mkfs.ext4':
                    for path in directory.iterdir():
                        (path.rmdir if path.is_dir() else path.unlink)()
                return mock.Mock(returncode=fsck if command[0] == 'e2fsck' else 0)
            with mock.patch.object(TABLET['subprocess'], 'run', run):
                result = TABLET['mount_scratch']('/dev/loop9', directory, self.KEY)
            return result, calls, json.loads((directory / TABLET['MARKER']).read_text()), (directory / 'apple').is_dir()

    def test_same_geometry_and_build_is_mounted_again(self):
        for fsck in (0, 1):
            self.assertEqual(self.mount(fsck, self.KEY), ('reused', ['e2fsck', 'mount'], self.KEY, True))

    def test_other_build_or_geometry_or_damage_is_made_anew(self):
        for fsck, key in [(0, dict(self.KEY, macos='26D50')), (0, dict(self.KEY, bytes=31 << 30)),
                          (0, dict(self.KEY, offset=2 << 30)), (4, self.KEY), (8, self.KEY)]:
            with self.subTest(fsck=fsck, key=key):
                result, calls, marker, kept = self.mount(fsck, key)
                self.assertEqual((result, calls[-2:], marker, kept), ('new', ['mkfs.ext4', 'mount'], self.KEY, False))


class Response:
    def __init__(self, data, start, end, total):
        self.data, self.status = data[start:end + 1], 206
        self.headers = {'Content-Range': f'bytes {start}-{end}/{total}'}

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def read(self, size=-1):
        piece, self.data = (self.data, b'') if size < 0 else (self.data[:size], self.data[size:])
        return piece


class MemberDownload(unittest.TestCase):
    """download_member over fetch-inputs' chunked download, against an IPSW served from memory."""
    CHUNK, CHUNKS, RETRIES = 4096, 10, 3
    clock = types.SimpleNamespace(monotonic=time.monotonic, sleep=lambda seconds: time.sleep(0.01))   # no retry back-off

    def setUp(self):
        self.content = bytes(range(256)) * (self.CHUNK * self.CHUNKS // 256 - 3)   # the last chunk short
        name = b'm.bin'
        header = b'PK\x03\x04' + bytes(4) + (0).to_bytes(2, 'little') + bytes(16) + len(name).to_bytes(2, 'little') + bytes(2)
        self.ipsw = header + name + self.content
        crc = __import__('zlib').crc32(self.content)
        self.member = dict(file='m.bin', path='m.bin', header=0, method=0, compressed=len(self.content),
                           bytes=len(self.content), crc32=f'{crc:08x}', sha256=hashlib.sha256(self.content).hexdigest())
        self.source = dict(url='test.ipsw', bytes=len(self.ipsw))
        self.data_at = len(header) + len(name)
        self.requested, self.failed, self.fail_from = [], [], None
        self.failure, self.failures = OSError('connection reset'), self.RETRIES
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.directory = Path(folder.name)

    def request(self, url, start=None, end=None, method='GET'):
        if start >= self.data_at:
            chunk = (start - self.data_at) // self.CHUNK
            if self.fail_from is not None and chunk >= self.fail_from:
                self.failed.append(chunk)
                if self.failed.count(chunk) <= self.failures:
                    raise self.failure
            self.requested.append(chunk)
        return Response(self.ipsw, start, end, len(self.ipsw))

    def download(self):
        progress = TABLET['Progress'](None, 'download', self.member['compressed'])
        # run_path returns a copy of the module's globals: patch the ones its functions see.
        with mock.patch.dict(TABLET['download_member'].__globals__, {'_fetch_inputs': lambda: FETCH}), \
                mock.patch.dict(FETCH['download'].__globals__, {'request': self.request, 'CHUNK': self.CHUNK,
                                                                 'time': self.clock}), \
                mock.patch.multiple(FETCH['apple_aea'], RETRIES=self.RETRIES, time=self.clock):
            final = TABLET['download_member'](self.source, self.member, self.directory, progress)
        self.assertEqual(progress.done, self.member['compressed'])
        return final

    def test_a_failed_download_resumes_with_the_chunks_it_lacks(self):
        self.fail_from = 6
        with self.assertRaises(FETCH['Failed']):
            self.download()
        done = set(json.loads((self.directory / 'm.bin.part.json').read_text())['done'])
        self.assertTrue(done and done <= set(range(6)))
        self.fail_from, self.requested = None, []
        self.assertEqual(self.download().read_bytes(), self.content)
        self.assertEqual(sorted(self.requested), sorted(set(range(self.CHUNKS)) - done))
        self.assertEqual(sorted(p.name for p in self.directory.iterdir()), ['m.bin'])

    def test_a_lost_chunk_is_asked_for_again_and_a_refused_one_is_not(self):
        self.fail_from, self.failures = 6, self.RETRIES - 1
        self.assertEqual(self.download().read_bytes(), self.content)
        (self.directory / 'm.bin').unlink()
        self.fail_from, self.failed = 0, []
        self.failure = urllib.error.HTTPError(self.source['url'], 403, 'Forbidden', {}, None)
        with self.assertRaisesRegex(FETCH['Failed'], 'Forbidden'):
            self.download()
        self.assertEqual(len(self.failed), len(set(self.failed)))

    def test_a_full_disk_is_reported_as_such(self):
        full = OSError(errno.ENOSPC, os.strerror(errno.ENOSPC))
        with mock.patch.object(os, 'pwrite', side_effect=full), self.assertRaisesRegex(FETCH['Failed'], 'No space left'):
            self.download()
        self.assertEqual(len(self.requested), len(set(self.requested)))

    def test_a_finished_member_is_kept_and_a_damaged_one_fetched_again(self):
        final = self.directory / 'm.bin'
        final.write_bytes(self.content)
        self.download()
        self.assertEqual(self.requested, [])
        final.write_bytes(b'\xff' + self.content[1:])
        self.assertEqual(self.download().read_bytes(), self.content)
        self.assertEqual(sorted(self.requested), list(range(self.CHUNKS)))


    def test_a_resumed_member_that_fails_its_pin_starts_afresh(self):
        self.fail_from = 6
        with self.assertRaises(FETCH['Failed']):
            self.download()
        data = next(p for p in self.directory.iterdir() if not p.name.endswith('.json'))
        raw = bytearray(data.read_bytes())
        raw[self.data_at] ^= 0xff
        data.write_bytes(bytes(raw))
        self.fail_from = None
        with self.assertRaises((FETCH['Failed'], ValueError)):   # the ZIP's CRC-32 catches it first, the pin otherwise
            self.download()
        self.requested = []
        self.assertEqual(self.download().read_bytes(), self.content)
        self.assertEqual(sorted(self.requested), list(range(self.CHUNKS)))

if __name__ == '__main__':
    unittest.main()
