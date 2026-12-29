# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The parts of the tablet's in-place assembly that run without root: the store's commit, the partition table's end, the
volume job's script, the local backend's device names, and the downloads a failed attempt leaves for the next."""
import errno
import hashlib
import json
import os
from pathlib import Path
import runpy
import signal
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock
import urllib.error
import zlib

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

    def test_short_bitmap_or_header_fails_the_commit(self):
        pages = 8 * PAGE + 1   # the last bit needs a second bitmap block
        pwrite = os.pwrite
        for at in (PAGE, 0):
            with self.subTest(offset=at), tempfile.TemporaryDirectory() as folder:
                partition = Path(folder) / 'macos'
                partition.write_bytes(bytes(3 * PAGE))

                def short(fd, data, offset):
                    return pwrite(fd, data[:len(data) // 2] if offset == at else data, offset)

                with mock.patch.object(os, 'pwrite', short), self.assertRaisesRegex(OSError, 'short write'):
                    TABLET['store_commit'](partition, pages, (1, {pages - 1}))
                if at == PAGE:
                    self.assertEqual(partition.read_bytes()[:PAGE], bytes(PAGE))

    def test_failed_header_clear_stops_before_zeroing(self):
        with tempfile.TemporaryDirectory() as folder:
            partition = Path(folder) / 'macos'
            with partition.open('wb') as handle:
                handle.truncate(64 << 30)
            assemble = TABLET['assemble']
            zero = mock.Mock(side_effect=AssertionError('zeroed the workspace'))
            with mock.patch.dict(assemble.__globals__, zero=zero), mock.patch.object(TABLET['subprocess'], 'run'), \
                    mock.patch.object(os, 'pwrite', return_value=0), self.assertRaisesRegex(OSError, 'short write'):
                assemble(partition, 'macos', None, folder, out=folder)
            zero.assert_not_called()


class Workspace(unittest.TestCase):
    def test_the_least_partition_holds_the_disk_and_the_downloads(self):
        least = runpy.run_path(str(REPO / 'tools/installer/layout.py'))['LEAST_GIB']['macos']
        for gib in (least, 221):
            size = gib << 30
            first, workspace = TABLET['workspace_of'](size, system_disk.store_pages(size))
            self.assertGreaterEqual(size - (first + workspace) * PAGE, TABLET['SCRATCH'])
            self.assertGreater(workspace * PAGE, 32 << 30)   # macOS with the default account ends at 22.2 GiB
        self.assertEqual(workspace * PAGE, TABLET['WORKSPACE'])


class DiskCopy(unittest.TestCase):
    def test_sparse_copy_without_copy_file_range(self):
        with tempfile.TemporaryDirectory() as folder:
            source, disk = Path(folder) / 'source', Path(folder) / 'disk'
            with source.open('wb') as stream:
                stream.write(b'x' * (4 * system_disk.MIB + PAGE))
                stream.seek(6 * system_disk.MIB)
                stream.write(b'end')
            data = source.read_bytes()
            expected = bytearray(b'.' * (len(data) + 2 * PAGE))
            disk.write_bytes(expected)
            with source.open('rb') as stream:
                for start, end in system_disk.data_ranges(stream, len(data)):
                    expected[PAGE + start:PAGE + end] = data[start:end]
            with mock.patch.object(system_disk, 'os', wraps=os) as host:
                del host.copy_file_range
                system_disk.copy_into(source, disk, PAGE)
            self.assertEqual(disk.read_bytes(), expected)


class PartitionTableEnd(unittest.TestCase):
    def test_short_backup_page_stops_the_remaining_writes(self):
        with tempfile.TemporaryDirectory() as folder:
            disk = Path(folder) / 'disk'
            with disk.open('wb') as handle:
                handle.truncate(64 << 30)
            with mock.patch.object(system_disk, 'volume_tools') as tools, \
                    mock.patch.object(os, 'pwrite', return_value=PAGE - 1) as write:
                tools.return_value.Image.return_value.changed = set()
                with self.assertRaisesRegex(OSError, 'short write'):
                    system_disk.finish(disk, None)
                write.assert_called_once()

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

            popen = apfs_vm.subprocess.Popen

            def launch(command, **options):
                calls.append(command)
                return popen(['sh', '-c', 'echo out; echo err >&2'], **options)

            log = Path(folder) / 'job.log'
            with mock.patch.object(Path, 'is_dir', return_value=True), \
                    mock.patch.object(apfs_vm.subprocess, 'check_output', check_output), \
                    mock.patch.object(apfs_vm.subprocess, 'Popen', launch), \
                    mock.patch.object(apfs_vm.subprocess, 'run', run):
                text = apfs_vm.job(tools, 'scan', 'mount /dev/vda /m\ncat /dev/vdb > /dev/vdab\n',
                                   [('disk', False), ('out', True)], log, ranges={0: (1 << 20, 1 << 30)})
            self.assertEqual(text.splitlines(), ['out', 'err', apfs_vm.OK])
            self.assertEqual(calls[0], ['losetup', '--find', '--show', '--read-only', '--offset', str(1 << 20),
                                        '--sizelimit', str(1 << 30), 'disk'])
            self.assertEqual(calls[1], ['losetup', '--find', '--show', 'out'])
            self.assertEqual((tools.work / 'scan.sh').read_text(),
                             'mkdir -p /m\nmount /dev/loop7 /m\ncat /dev/loop8 > /dev/vdab\n')
            self.assertEqual(calls[-2:], [['losetup', '--detach', '/dev/loop8'], ['losetup', '--detach', '/dev/loop7']])

    def test_timeout_stops_writer_before_detach(self):
        with tempfile.TemporaryDirectory() as folder:
            tools = apfs_vm.Local(folder, 'apfs.ko', folder)
            log = Path(folder) / 'job.log'
            script = 'trap "" TERM; echo ready; sleep 3; echo FAILED'
            popen, killpg = apfs_vm.subprocess.Popen, os.killpg
            read_fd, write_fd = os.pipe()
            signals = []
            leader = None

            def launch(command, **options):
                nonlocal leader
                self.assertEqual(command[0], 'unshare')
                options['stdout'] = writer
                # The writer inherits stdout but subprocess closes the leader's extra descriptors.
                spawn = 'import subprocess, sys; subprocess.run(sys.argv[1:])'
                leader = popen([sys.executable, '-c', spawn, 'sh', '-c', script], **options)
                writer.close()
                self.assertEqual(reader.readline(), b'ready\n')  # The writer now ignores TERM.
                os.set_blocking(read_fd, False)
                return leader

            def signal_group(pgid, sig):
                self.assertEqual(pgid, leader.pid)
                if sig:
                    self.assertIsNone(leader.returncode, 'signalled a reaped leader')
                    signals.append(sig)
                killpg(pgid, sig)

            def detach(command, **options):
                self.assertIsNotNone(leader.returncode)
                self.assertEqual(reader.read(), b'', 'writer still alive or completed naturally at detach')

            with os.fdopen(read_fd, 'rb', buffering=0) as reader, os.fdopen(write_fd, 'wb') as writer, \
                    mock.patch.object(Path, 'is_dir', return_value=True), \
                    mock.patch.object(apfs_vm.subprocess, 'check_output', return_value='/dev/loop7\n'), \
                    mock.patch.object(apfs_vm.subprocess, 'Popen', launch), \
                    mock.patch.object(apfs_vm.subprocess, 'run', side_effect=detach) as run, \
                    mock.patch.object(os, 'killpg', signal_group):
                with self.assertRaisesRegex(apfs_vm.Failed, 'no result in 0 s'):
                    apfs_vm.job(tools, 'write', script, [('disk', True)], log, timeout=0)
                run.assert_called_once_with(['losetup', '--detach', '/dev/loop7'], check=False)
                self.assertEqual(signals, [signal.SIGTERM, signal.SIGKILL])

    def test_timeout_leaves_loops_attached_if_leader_or_group_persists(self):
        for stuck in ('leader', 'group'):
            with self.subTest(stuck=stuck), tempfile.TemporaryDirectory() as folder, \
                    mock.patch.object(Path, 'is_dir', return_value=True), \
                    mock.patch.object(apfs_vm.subprocess, 'check_output', return_value='/dev/loop7\n'), \
                    mock.patch.object(apfs_vm.subprocess, 'Popen') as popen, \
                    mock.patch.object(apfs_vm.subprocess, 'run') as run, \
                    mock.patch.object(os, 'killpg') as killpg, mock.patch.object(apfs_vm, 'time') as clock:
                tools = apfs_vm.Local(folder, 'apfs.ko', folder)
                leader = popen.return_value
                leader.returncode = None
                expired = apfs_vm.subprocess.TimeoutExpired('unshare', 0)
                leader.wait.side_effect = [expired, expired if stuck == 'leader' else -signal.SIGKILL]
                clock.monotonic.side_effect = [0, 1]  # The group still exists at the post-KILL deadline.
                with self.assertRaisesRegex(apfs_vm.Failed, 'leaving /dev/loop7 attached'):
                    apfs_vm.job(tools, 'write', 'true', [('disk', True)], Path(folder) / 'job.log', timeout=0)
                run.assert_not_called()
                clock.sleep.assert_called_once_with(1)
                self.assertEqual(leader.wait.call_args_list, [mock.call(timeout=0), mock.call(timeout=1)])
                if stuck == 'group':
                    self.assertEqual(killpg.call_args, mock.call(leader.pid, 0))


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

    read1 = read


class MemberDownload(unittest.TestCase):
    """download_member over fetch-inputs' chunked download, against an IPSW served from memory."""
    CHUNK, CHUNKS, RETRIES = 4096, 10, 3
    clock = types.SimpleNamespace(monotonic=time.monotonic, sleep=lambda seconds: time.sleep(0.01))   # no retry back-off

    def serve(self, method, data):
        name = b'm.bin'
        header = b'PK\x03\x04' + bytes(4) + method.to_bytes(2, 'little') + bytes(16) + len(name).to_bytes(2, 'little') + bytes(2)
        self.ipsw = header + name + data
        crc = zlib.crc32(self.content)
        self.member = dict(file='m.bin', path='m.bin', header=0, method=method, compressed=len(data),
                           bytes=len(self.content), crc32=f'{crc:08x}', sha256=hashlib.sha256(self.content).hexdigest())
        self.source = dict(url='test.ipsw', bytes=len(self.ipsw))
        self.data_at = len(header) + len(name)

    def setUp(self):
        self.content = bytes(range(256)) * (self.CHUNK * self.CHUNKS // 256 - 3)   # the last chunk short
        self.serve(0, self.content)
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

    def download(self, callback=None, observe=None):
        progress = TABLET['Progress'](callback, 'download', self.member['compressed'])
        # run_path returns a copy of the module's globals: patch the ones its functions see.
        fetch = dict(FETCH, download=observe) if observe else FETCH
        with mock.patch.dict(TABLET['download_member'].__globals__, {'_fetch_inputs': lambda: fetch}), \
                mock.patch.dict(FETCH['download'].__globals__, {'request': self.request, 'CHUNK': self.CHUNK,
                                                                 'time': self.clock}), \
                mock.patch.multiple(FETCH['apple_aea'], RETRIES=self.RETRIES, time=self.clock):
            final = TABLET['download_member'](self.source, self.member, self.directory, progress)
        self.assertEqual(progress.done, self.member['compressed'])
        return final

    def test_partial_range_and_stall_are_visible_before_the_first_chunk_finishes(self):
        # Resume with just the first chunk missing. The last saved chunk is short.
        (self.directory / 'm.bin.part').write_bytes(self.content)
        (self.directory / 'm.bin.part.json').write_text(json.dumps(dict(
            path='m.bin', chunk=self.CHUNK, bytes=len(self.content), start=self.data_at, done=list(range(1, self.CHUNKS)))))
        saved = len(self.content) - self.CHUNK
        request, release, samples = self.request, threading.Event(), []

        def slow(*args):
            response = request(*args)

            def read(size=-1):
                if len(response.data) == self.CHUNK:
                    return response.read(512)
                if len(self.requested) == 1:
                    raise ConnectionError('retry after 512 bytes')
                release.wait(5)
                return response.read(size)
            response.read1 = read
            return response

        def show(step, done, total):
            samples.append(done)
            if samples.count(saved + 512) >= 2:
                release.set()

        self.request = slow
        self.assertEqual(self.download(show).read_bytes(), self.content)
        self.assertTrue(release.is_set(), samples)
        self.assertEqual(self.requested, [0, 0])
        self.assertEqual(samples, sorted(samples))
        self.assertLessEqual(set(samples), {0, saved, saved + 512, len(self.content)})

    def test_interrupted_report_drains_writers_before_returning(self):
        # Leave one complete chunk, and hold four workers inside their next HTTP read.
        request, readers, closed = self.request, threading.Barrier(4), []
        download = FETCH['download']
        stopping = None

        def watch(source, member, directory, jobs, arrived, stop):
            nonlocal stopping
            stopping = stop
            return download(source, member, directory, jobs, arrived, stop)

        def delayed(*args):
            response = request(*args)
            if args[1] <= self.data_at:
                return response

            def read(size=-1):
                if len(response.data) == self.CHUNK:
                    readers.wait(5)
                    return response.read(512)
                stopping.wait(5)
                closed.append(args[1])
                return response.read(size)
            response.read1 = read
            return response

        def interrupt(step, done, total):
            if done == self.CHUNK + 4 * 512:
                return False

        self.request = delayed
        with self.assertRaises(InterruptedError):
            self.download(interrupt, watch)
        self.assertEqual(len(closed), 4)
        self.assertEqual(json.loads((self.directory / 'm.bin.part.json').read_text())['done'], [0])
        self.request, self.requested = request, []
        self.assertEqual(self.download().read_bytes(), self.content)
        self.assertEqual(sorted(self.requested), list(range(1, self.CHUNKS)))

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

    def test_a_short_write_leaves_only_that_chunk_to_download(self):
        write = os.pwrite
        last = self.CHUNKS - 1

        def short_write(fd, data, offset):
            if offset == last * self.CHUNK:
                data = data[:len(data) // 2]
            return write(fd, data, offset)

        with mock.patch.object(os, 'pwrite', short_write), self.assertRaisesRegex(FETCH['Failed'], 'short write'):
            self.download()
        self.assertFalse((self.directory / 'm.bin').exists())
        self.assertEqual(json.loads((self.directory / 'm.bin.part.json').read_text())['done'], list(range(last)))
        self.requested.clear()
        self.assertEqual(self.download().read_bytes(), self.content)
        self.assertEqual(self.requested, [last])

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

    def test_a_member_that_cannot_inflate_is_fetched_again(self):
        compressed = zlib.compress(self.content, wbits=-15)
        self.serve(8, compressed)
        other = self.directory / 'other.part'
        other.write_bytes(self.content)
        (self.directory / 'm.bin.part').write_bytes(bytes(len(compressed)))
        (self.directory / 'm.bin.part.json').write_text(json.dumps(dict(
            path='m.bin', chunk=self.CHUNK, bytes=len(compressed), start=self.data_at, done=[0])))
        with self.assertRaisesRegex(FETCH['Failed'], r'm\.bin'):
            self.download()
        self.assertEqual(self.requested, [])
        self.assertEqual(list(self.directory.iterdir()), [other])
        self.assertEqual(other.read_bytes(), self.content)
        self.assertEqual(self.download().read_bytes(), self.content)
        self.assertEqual(self.requested, [0])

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


class GuestJobCleanup(unittest.TestCase):
    def run_job(self, folder, disk, run_side_effect=None, returncode=0, log_text=apfs_vm.OK + '\n'):
        work = Path(folder) / 'sub'
        work.mkdir(exist_ok=True)
        tools = types.SimpleNamespace(work=work, kernel=lambda: 'vmlinuz')
        log = Path(folder) / 'guest.log'
        created = []

        def fake_initramfs(_tools, _script, path, _binaries):
            Path(path).write_bytes(b'initramfs')
            created.append(Path(path))
            return Path(path)

        def fake_run(_cmd, stdout=None, **_kwargs):
            if run_side_effect is not None:
                raise run_side_effect
            if stdout is not None:
                stdout.write(log_text)
            return types.SimpleNamespace(returncode=returncode)

        with mock.patch.object(apfs_vm, 'initramfs', side_effect=fake_initramfs), \
             mock.patch.object(apfs_vm.subprocess, 'run', side_effect=fake_run):
            try:
                return apfs_vm.job(tools, 'test', 'true', [(disk, False)], log, timeout=5), created[0]
            except Exception:
                raise

    def test_timeout_removes_initramfs(self):
        with tempfile.TemporaryDirectory() as folder:
            disk = Path(folder) / 'disk.img'
            disk.write_bytes(b'x')
            initramfs_path = Path(folder) / 'test.initramfs'
            with self.assertRaisesRegex(apfs_vm.Failed, 'no result in 5 s'):
                self.run_job(folder, disk, run_side_effect=apfs_vm.subprocess.TimeoutExpired(['qemu'], 5))
            self.assertFalse(initramfs_path.exists())

    def test_non_regular_disk_removes_initramfs(self):
        with tempfile.TemporaryDirectory() as folder:
            not_a_file = Path(folder) / 'missing.img'
            initramfs_path = Path(folder) / 'test.initramfs'
            with self.assertRaisesRegex(apfs_vm.Failed, 'regular image files'):
                self.run_job(folder, not_a_file)
            self.assertFalse(initramfs_path.exists())

    def test_success_removes_initramfs(self):
        with tempfile.TemporaryDirectory() as folder:
            disk = Path(folder) / 'disk.img'
            disk.write_bytes(b'x')
            text, initramfs_path = self.run_job(folder, disk)
            self.assertIn(apfs_vm.OK, text)
            self.assertFalse(initramfs_path.exists())


class UpdateStagingCleanup(unittest.TestCase):
    def run_update(self, root, fail_download=False):
        esp = root / 'esp'
        (esp / 'EFI/DARWIN/scan').mkdir(parents=True)
        (esp / 'EFI/DARWIN/VERSION').write_text(json.dumps(dict(disk_bytes=64 << 30)))
        (esp / 'EFI/DARWIN/scan/disk.json').write_text(json.dumps(dict(disk='ok')))
        (esp / 'EFI/DARWIN/scan/root-inventory.json').write_text(json.dumps(dict(records=[])))
        (esp / 'EFI/DARWIN/scan/apple.trustcache').write_bytes(b'tc')
        downloads, out = root / 'downloads', root / 'out'
        downloads.mkdir()

        def fake_prebuilt(_source, _sums, cache, output, _progress):
            cache.mkdir(parents=True, exist_ok=True)
            (cache / 'prebuilt.tar.zst').write_bytes(b'archive')
            (output / 'UniXNU.efi').write_bytes(b'unixnu')

        def fake_download_member(_ipsw, _member, directory, _progress, _mirror):
            if fail_download:
                (directory / 'kc.part').write_bytes(b'partial')
                raise OSError('connection dropped')
            archive = directory / 'kc.img'
            archive.write_bytes(b'kc')
            return archive

        def fake_project_image(_tools, _profile, work):
            p = work / 'project.img'
            p.write_bytes(b'project')
            return p

        def fake_boot_files(_build, _output, _anchor, _inv, _seed, _trust, _project, _layout, work, _product):
            payload = work / 'BOOT.BIN'
            payload.write_bytes(b'bootbin')
            return payload, work / 'boot.img'

        def fake_boot_a(_output, _boot, dest):
            stage0, uefi = dest / 'stage0.bin', dest / 'uefi-esp.img'
            stage0.write_bytes(b's0')
            uefi.write_bytes(b'uefi')
            return dict(stage0=stage0, uefi_esp=uefi)

        def fake_run_path(path):
            if path.endswith('wifi.py'):
                return dict(place_firmware=lambda *_args: None)
            if path.endswith('desktop.py'):
                return dict(desktop_recipe=lambda *_args: {})
            return dict(DEFAULT_RELEASE_BASE='https://example.invalid')

        patches = {
            '_build': lambda: dict(PIN=dict(desktop_collection=dict(build='26C91'))),
            'apple_members': lambda _b: ('ipsw', dict(KernelCache=dict(compressed=1))),
            'update_bytes': lambda: 1,
            'prebuilt': fake_prebuilt,
            'download_member': fake_download_member,
            'bind': lambda *_args: None,
            'project_image': fake_project_image,
            'base_collection': lambda *_args: None,
            'collection': lambda *_args: None,
            'boot_files': fake_boot_files,
            'boot_a': fake_boot_a,
            '_layouts': lambda: {'macos': ['macos']},
        }
        with mock.patch.dict(TABLET['update'].__globals__, patches), \
                mock.patch.object(TABLET['runpy'], 'run_path', side_effect=fake_run_path), \
                mock.patch.object(TABLET['system_disk'], 'empty_seed', lambda p, _b: p.write_bytes(b'seed')), \
                mock.patch.object(TABLET['trust_gate'], 'scan', lambda *_a, **_kw: dict(records=[])), \
                mock.patch.object(TABLET['trust_gate'], 'make_trust', lambda *_a: b'trust'), \
                mock.patch.object(TABLET['macos_release'], 'version_record', lambda *_a: dict(version='1.0.0')):
            return TABLET['update'](esp, 'macos', downloads, product='a tablet', out=out), downloads, out

    def test_update_removes_work_and_build_on_failure_and_keeps_downloads(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            with self.assertRaises(OSError):
                self.run_update(root, fail_download=True)
            downloads = root / 'downloads'
            self.assertFalse((downloads / 'work').exists())
            self.assertFalse((downloads / 'build').exists())
            self.assertTrue((downloads / 'prebuilt/prebuilt.tar.zst').is_file())
            self.assertTrue((downloads / 'kc.part').is_file())

    def test_update_removes_work_and_build_on_success_and_keeps_out(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            result, downloads, out = self.run_update(root, fail_download=False)
            self.assertFalse((downloads / 'work').exists())
            self.assertFalse((downloads / 'build').exists())
            self.assertEqual(result['files']['payload'], out / 'BOOT.BIN')
            self.assertTrue((out / 'BOOT.BIN').is_file())
            self.assertTrue((out / 'VERSION').is_file())


if __name__ == '__main__':
    unittest.main()
