#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Install and update on the tablet: the steps tools/build takes for a bundle from the release's prebuilt archives, run in the
installation environment as root, with the system disk assembled on the macos partition: in place, or beside the installed one.

The partition holds the disk as its store (image/system_disk.py): block 0 the header, then the bitmap, then page i of the disk
at block 1 + bitmap blocks + i. Its page area is a loop device here, and the build writes the disk there the way it writes
disk.img on a host (apfs_vm.Local runs the jobs on this kernel), with two differences that keep the store's pages the host's:

- pages [0, WORKSPACE) of the disk are zeroed first and the main container grows only to them while it is filled; the downloads
  live in a scratch ext4 on the rest of the partition, which the container does not reach. A later attempt on the same
  geometry for the same macOS build mounts it again (MARKER), so a failed installation does not download again;
- when the scratch filesystem is gone, system_disk.finish grows the container to the whole partition and writes the end of the
  partition table, and the bitmap marks [0, WORKSPACE) and the pages finish wrote. A clear bit reads as zero, as a hole of
  disk.img does. The bitmap is written before the header, which comes last, as store_image and store_header_image write them.

Beside an installed system (assemble_beside), the new disk is a small one of its own, whole, in blocks that are free in the
installed container, and the scratch filesystem is in others: the installed store, whose bitmap does not change, reads as it
did. tools/installer copies the new System and Preboot volumes from it and commits them.
"""
from contextlib import contextmanager
import ctypes
import errno
import fcntl
import functools
import hashlib
import http.client
import json
import os
from pathlib import Path
import re
import runpy
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tomllib
import urllib.error
import urllib.request

REPO = Path(__file__).resolve().parents[2]
SUPPORT = REPO / 'tools/build-support'
NET_GUARD = runpy.run_path(str(SUPPORT / 'net_guard.py'))
sys.path.insert(0, str(REPO / 'image'))
import apfs_vm  # noqa: E402
import build_volumes  # noqa: E402
import macos_release  # noqa: E402
import system_disk  # noqa: E402
import trust_gate  # noqa: E402

PAGE, MIB, GIB = 4096, 1 << 20, 1 << 30
# The pages the system disk fills before finish(): macOS 27.3.1's (26C91) with the default account ends 22.2 GiB into the disk.
WORKSPACE = 40 * GIB
# The scratch filesystem: Apple's encrypted OS image (10.5 GiB), the OS cryptex encrypted and plain (5.0 GiB), the rest of the
# Apple files and the prebuilt archives unpacked (under 1 GiB), the scan's outputs and the filesystem's own.
SCRATCH = 24 * GIB
BESIDE = 24 * GIB   # the new system disk beside an installed one: what macOS 27.3's fills, and room for APFS
STAGES, BESIDE_STAGES = 8, 5   # of an assembly's progress: beside an installed system, the rest is the copy's
CHUNK = 128 * MIB   # an APFS chunk of 4 KiB blocks: the container grows by whole chunks
MODULE = Path('/lib/modules/apfs.ko')
PROGRAMS = Path('/opt/erhai/bin')         # mkapfs, apfsck and macho-inventory built for the tablet
SUMS = Path('/opt/erhai/prebuilt.sha256')  # the release's prebuilt archives: SHA-256, two spaces, file name
APPLE = ('OS', 'Cryptex1,SystemOS', 'Cryptex1,AppOS', 'StaticTrustCache', 'Cryptex1,SystemTrustCache', 'Cryptex1,AppTrustCache')
SCAN = 'EFI/DARWIN/scan'   # on the ESP: what an update needs of the installed system's trust (root-inventory.json, ...)
MARKER = 'scratch.json'   # in the scratch filesystem: the geometry and macOS build it was made for
READ = 256 << 10
CONNECTIONS, PIECE = 8, 4 * MIB   # of a release's file: in some networks each connection to GitHub is slow, and only that (#681)
GITHUB = 'https://github.com/'
# Relays of GitHub's files that others run: a relay's address, then the file's. They are asked only when the user allows it, and what
# they bring is held to the digests that GitHub or this environment gives.
RELAYS = ('https://gh-proxy.com/', 'https://ghproxy.net/', 'https://gh-proxy.org/')
SAMPLE, SAMPLE_SECONDS = 1 * MIB, 6
STALL, PATIENCE = 30, 120   # seconds without a byte: with another source to turn to, and without
PREBUILT_BYTES = 18 * MIB   # v1.1.0's four archives and krunkit: 18.6 MB. The environment has their digests, not their sizes
BLKZEROOUT = 0x127f
PUNCH_HOLE = 0x01 | 0x02   # FALLOC_FL_KEEP_SIZE | FALLOC_FL_PUNCH_HOLE


def _build():
    return runpy.run_path(str(REPO / 'tools/build'))


def _fetch_inputs():
    return runpy.run_path(str(REPO / 'tools/fetch-inputs.py'))


def preflight():
    """Load every module the assembly runs, its cryptography among them: a broken environment stops at the check, before
    the first write."""
    _build()
    _fetch_inputs()


class Progress:
    """Bytes done of a step's total, reported through CALLBACK(step, done, total). Where that returns False, a download ends."""

    def __init__(self, callback, step, total):
        self.callback, self.step, self.total, self.done = callback or (lambda *a: None), step, total, 0
        self.callback(step, 0, total)

    def add(self, count):
        self.done += count
        return self.callback(self.step, min(self.done, self.total), self.total)


def zero(path, start, length):
    """Make [START, START + LENGTH) of the block device read as zeros: unmapped where the kernel can guarantee the zeros
    (write-zeroes with unmap), written with zeros otherwise (UFS: no WRITE SAME, so the kernel writes zero pages)."""
    fd = os.open(path, os.O_RDWR | os.O_CLOEXEC)
    try:
        libc = ctypes.CDLL(None, use_errno=True)
        libc.fallocate.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_longlong, ctypes.c_longlong]
        if libc.fallocate(fd, PUNCH_HOLE, start, length) == 0:
            return 'unmap'
        if ctypes.get_errno() not in (errno.EOPNOTSUPP, errno.EINVAL):
            raise OSError(ctypes.get_errno(), f'{path}: fallocate')
        fcntl.ioctl(fd, BLKZEROOUT, struct.pack('<QQ', start, length))
        return 'write'
    finally:
        os.close(fd)


def loop(path, offset, size, read_only=False):
    return subprocess.check_output(['losetup', '--find', '--show', *(['--read-only'] if read_only else []), '--offset',
                                    str(offset), '--sizelimit', str(size), str(path)], text=True).strip()


def detach(device):
    subprocess.run(['losetup', '--detach', device], check=False)


def _have(path, size, sha256):
    """PATH holds SIZE bytes (None: any) of SHA256; a file that does not is removed."""
    path = Path(path)
    if not path.is_file():
        return False
    if (size is None or path.stat().st_size == size) and _sha256(path) == sha256:
        return True
    path.unlink()
    return False


def _sha256(path):
    with open(path, 'rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def _fresh(*directories):
    for directory in directories:
        shutil.rmtree(directory, ignore_errors=True)
        directory.mkdir(parents=True)


def mount_scratch(device, directory, key):
    """Mount the scratch filesystem DEVICE on DIRECTORY: the one a previous attempt made for KEY when it checks clean,
    a new one otherwise. Returns 'reused' or 'new'."""
    marker = Path(directory) / MARKER
    if subprocess.run(['e2fsck', '-p', device], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode in (0, 1) \
            and subprocess.run(['mount', '-t', 'ext4', device, directory], stderr=subprocess.DEVNULL).returncode == 0:
        try:
            if json.loads(marker.read_text()) == key:
                return 'reused'
        except (OSError, ValueError):
            pass
        subprocess.run(['umount', directory], check=True)
    subprocess.run(['mkfs.ext4', '-q', '-F', '-O', '^has_journal', '-E', 'nodiscard,lazy_itable_init=1', '-m', '0', device],
                   check=True)
    subprocess.run(['mount', '-t', 'ext4', device, directory], check=True)
    marker.write_text(json.dumps(key) + '\n')
    return 'new'


def routes(url, relays, first=None):
    """URL as GitHub has it and through each of RELAYS, the fastest now in front and those that bring nothing left out; FIRST, one
    of RELAYS, leads while it answers."""
    if not relays or not url.startswith(GITHUB):
        return ['']
    brought = {}

    def sample(prefix):
        began = time.monotonic()
        request = urllib.request.Request(prefix + url, headers={'Range': f'bytes=0-{SAMPLE - 1}'})
        try:
            with NET_GUARD['open_url'](request, timeout=SAMPLE_SECONDS) as stream:
                size = 0
                while stream.status == 206 and time.monotonic() - began < SAMPLE_SECONDS and (block := stream.read1(READ)):
                    size += len(block)
                    brought[prefix] = size / (time.monotonic() - began)
        except (OSError, http.client.HTTPException, NET_GUARD['LoopbackAddressError']) as error:
            print(f'{prefix or GITHUB}: {error}', flush=True)
    samples = [threading.Thread(target=sample, args=(prefix,), daemon=True) for prefix in ('', *relays)]
    for thread in samples:
        thread.start()
    until = time.monotonic() + 2 * SAMPLE_SECONDS
    for thread in samples:
        thread.join(max(0, until - time.monotonic()))
    rates = dict(brought)
    print('Download sources: ' + (', '.join(f'{p or GITHUB} {r / 1e3:.0f} KB/s' for p, r in rates.items()) or 'none answers'),
          flush=True)
    return sorted(rates, key=lambda prefix: (prefix != first, -rates[prefix])) or ['']


def _get(urls, destination, progress, sha256=None):
    """The file at URLS, sources of the same one, or at a local path, into DESTINATION, checked against SHA256."""
    url = urls[0] if isinstance(urls, list) else urls
    if re.match(r'https?://', str(url)):
        return download(urls, destination, progress, lambda part: _check(url, part, sha256))
    with open(url, 'rb') as stream, open(destination, 'wb') as out:
        while block := stream.read(READ):
            out.write(block)
            progress.add(len(block))
    _check(url, destination, sha256)
    return destination


def _check(url, path, sha256):
    if sha256 and (digest := _sha256(path)) != sha256:
        Path(path).unlink()
        raise ValueError(f'{url}: SHA-256 {digest}, expected {sha256}')


class Piece(threading.Thread):
    """URL's bytes from START, over a connection of its own. What a lost connection brought is kept. PERSISTENT calls again what
    the network failed, and TIMEOUT is how long it may bring nothing."""

    def __init__(self, url, start, persistent, timeout):
        super().__init__(daemon=True)
        self.url, self.first, self.persistent, self.timeout = str(url), start, persistent, timeout
        self.stopped = False
        self.data, self.error = bytearray(), None
        self.end = self.size = None   # of this piece and of the file, once the server has answered
        self.start()

    def take(self):
        if self.stopped:
            return
        at = self.first + len(self.data)
        request = urllib.request.Request(self.url, headers={'Range': f'bytes={at}-{self.first + PIECE - 1}'})
        try:
            stream = NET_GUARD['open_url'](request, timeout=self.timeout)
        except urllib.error.HTTPError as error:
            if error.code != 416 or not at:
                raise
            self.end = self.size = at   # nothing after what is here
            return
        with stream:
            if stream.status == 206:
                self.size = int(stream.headers['Content-Range'].rpartition('/')[2])
                self.end = min(self.size, self.first + PIECE)
                skip = 0
            else:   # a server without ranges sends the whole file
                self.end = self.size = stream.length
                skip = at
            empty = not self.size
            while block := stream.read1(min(skip, READ) or READ):
                empty = False
                if self.stopped:
                    return
                if skip:
                    skip -= len(block)
                else:
                    self.data += block
        if empty:   # what a gateway may answer in the server's place (#1270)
            raise ConnectionError(f'an empty answer (HTTP {stream.status})')
        if self.end is not None and self.first + len(self.data) < self.end:
            raise ConnectionError(f'the connection closed after {self.first + len(self.data)} of {self.size} bytes')

    def run(self):
        while True:
            before = len(self.data)
            try:
                return self.persistent(self.take)
            except NET_GUARD['LoopbackAddressError'] as error:
                self.error = error
                return
            except OSError as error:
                if isinstance(error, urllib.error.HTTPError) or len(self.data) <= before:
                    self.error = error
                    return


def download(urls, destination, progress, check):
    """The file at URLS (one, or a list of its sources) into DESTINATION, from the first source that brings what CHECK accepts."""
    *others, last = urls if isinstance(urls, list) else [urls]
    for url in others:
        try:
            return _download(url, destination, progress, check, 1, STALL)
        except InterruptedError:   # the user's doing, not the source's
            raise
        except (OSError, ValueError, RuntimeError) as error:
            print(f'{url}: {error}; on to the next source', flush=True)
    return _download(last, destination, progress, check, None, PATIENCE)


def _download(url, destination, progress, check, tries, timeout):
    """URL into DESTINATION once CHECK(file) raises nothing. It arrives in DESTINATION.part, in order, which a failed attempt or a
    reset leaves for the next request to take up. A part that was taken up and fails CHECK is another file's: it is fetched
    once more, whole."""
    destination = Path(destination)
    part = destination.with_name(destination.name + '.part')
    persistent = functools.partial(_fetch_inputs()['apple_aea'].persistent, tries=tries)
    start = done = part.stat().st_size if part.is_file() else 0   # DONE: what the part holds
    told, pieces = 0, [Piece(url, start, persistent, timeout)]
    with open(part, 'ab', buffering=0) as out:
        while pieces:
            first = pieces[0]
            first.join(1)
            waiting = first.is_alive()
            data = bytes(first.data[done - first.first:])
            try:
                if out.write(data) != len(data):
                    raise OSError(errno.ENOSPC, os.strerror(errno.ENOSPC))
            except OSError as error:
                raise RuntimeError(f'{destination.name}: {error}') from error   # asking again would not help
            done += len(data)
            arrived = done + sum(len(piece.data) for piece in pieces[1:])
            try:
                if progress.add(arrived - told) is False:   # called also without news: the session ends after a while without a sign
                    raise InterruptedError('download interrupted')
            except BaseException:
                for piece in pieces:
                    piece.stopped = True   # memory only; the caller owns the file
                raise
            told = arrived
            while (last := pieces[-1]).end is not None and last.end < last.size and len(pieces) < CONNECTIONS:
                pieces.append(Piece(url, last.end, persistent, timeout))
            if waiting:
                continue
            if error := first.error:
                progress.add(-told)   # the next source counts what the part holds itself
                if isinstance(error, NET_GUARD['LoopbackAddressError']):
                    raise error
                raise OSError(f'{destination.name}: the download keeps failing ({error}); check the network and try again, it '
                              f'goes on after {done / MIB:.0f} MiB') from error
            pieces.pop(0)
    try:
        check(part)
    except (ValueError, RuntimeError):
        part.unlink(missing_ok=True)
        progress.add(-done)
        if not start:
            raise
        return _download(url, destination, progress, check, tries, timeout)
    os.replace(part, destination)
    return destination


def parse_sha256sums(text):
    """Parse a SHA256SUMS file (64 hex digits, two spaces or space+*, filename) into {name: sha256}."""
    want = {}
    for line in text.splitlines():
        match = re.fullmatch(r'([0-9a-f]{64}) [ *](\S+)', line.strip())
        if match:
            want[match[2]] = match[1]
    return want


def prebuilt(source, sums, cache, output, progress=None):
    """The release's prebuilt archives from SOURCE (a release download URL, a list of its routes or a directory), checked against
    SUMS (the installation environment's list), unpacked into OUTPUT as tools/build's hydrate leaves them."""
    bases = source if isinstance(source, list) else [source]
    module = runpy.run_path(str(SUPPORT / 'prebuilt.py'))
    want = parse_sha256sums(Path(sums).read_text())
    names = list(module['ARCHIVE_NAMES'].values())
    if missing := [n for n in names if n not in want]:
        raise ValueError(f'{sums} lists no {", ".join(missing)}')
    sizes = {}
    for name in names:
        local = Path(bases[0]) / name
        sizes[name] = local.stat().st_size if local.is_file() else None
    progress = progress or Progress(None, 'download', sum(s or 0 for s in sizes.values()))
    cache.mkdir(parents=True, exist_ok=True)
    for name in names:
        if _have(cache / name, None, want[name]):
            progress.add((cache / name).stat().st_size)
            continue
        urls = [f'{base.rstrip("/")}/{name}' for base in bases] if re.match(r'https?://', str(bases[0])) else Path(source) / name
        _get(urls, cache / name, progress, want[name])
    module['unpack'](cache, output)
    return output


def apple_members(build):
    lock = tomllib.loads((REPO / 'pins/apple.lock.toml').read_text())
    pin = tomllib.loads((REPO / 'pins/kernel-build.lock.toml').read_text())['desktop_collection']
    members = {m['component']: m for m in lock['member'] if m['source'] == build and m['component'] in APPLE}
    members['KernelCache'] = next(m for m in lock['member'] if m['source'] == build and m['file'] == pin['member'])
    return lock['source'][build], members


def download_member(source, member, directory, progress, mirror=None):
    """One IPSW member into DIRECTORY (its stored bytes, then the inflated or checked content), from Apple's server or, for a
    test, from MIRROR (a directory holding the members by their file names). A member already there is kept when it
    hashes to its pin; a partial download resumes."""
    final = directory / member['file']
    if _have(final, member['bytes'], member['sha256']):
        progress.add(member['compressed'])
        return final
    if mirror:
        _get(Path(mirror) / member['file'], final, progress, member['sha256'])
        return final
    fetch = _fetch_inputs()
    part = directory / (member['file'] + '.part.json')
    done, stop = threading.Event(), threading.Event()
    result = {}
    received = 0

    def arrived(count):
        nonlocal received
        received = count

    def run():
        try:
            result['part'] = fetch['download'](source, member, directory, 4, arrived, stop)
        except BaseException as error:   # noqa: BLE001 - carried to the caller
            result['error'] = error
        done.set()
    threading.Thread(target=run, daemon=True).start()
    reported = 0
    while not done.wait(1):
        got = received   # reported also when it stands still: the rate falls to zero
        try:
            if progress.add(got - reported) is False:
                raise InterruptedError('download interrupted')
        except BaseException:
            # The scratch filesystem is unmounted next: no thread may still hold the part.
            stop.set()
            done.wait()
            raise
        reported = got
    if 'error' in result:
        raise result['error']
    progress.add(member['compressed'] - reported)
    content, digest = fetch['finish'](member, result['part'], final)
    if digest != member['sha256']:
        # A chunk that resumed wrong would fail every later attempt the same way: the next one starts the member afresh.
        for path in (content, result['part'], part):
            path.unlink(missing_ok=True)
        raise ValueError(f'{member["file"]}: SHA-256 {digest}, pinned {member["sha256"]}')
    os.replace(content, final)
    result['part'].unlink(missing_ok=True)
    part.unlink(missing_ok=True)
    return final


def decryption_key(member, archive, mirror=None):
    """The key of an Apple Encrypted Archive member, through the FCS key Apple's server (or MIRROR) holds for it."""
    aea = runpy.run_path(str(REPO / 'tools/apple_aea.py'))
    _, _, values = aea['metadata'](archive)
    key_file = Path(mirror or '/nonexistent') / 'keys' / (member['file'] + '.fcs.pem')
    pem = key_file.read_bytes() if key_file.is_file() else aea['fcs_key_pem'](values)
    if hashlib.sha256(pem).hexdigest() != member['fcs_key_sha256']:
        raise ValueError(f'{member["file"]}: the FCS key is not the pinned one')
    return aea['archive_key'](values, pem)


def decrypt(member, archive, key, target, offset, progress):
    """An Apple Encrypted Archive member into TARGET at OFFSET (a file, or the system disk itself), checked against its pin."""
    aea = runpy.run_path(str(REPO / 'tools/apple_aea.py'))
    reported = 0

    def report(done, total):
        nonlocal reported
        progress.add(done - reported)
        reported = done

    size, digest = aea['decrypt'](archive, target, key, offset=offset, progress=report, workers=min(4, os.cpu_count() or 1))
    if (size, digest) != (member['plain_bytes'], member['plain_sha256']):
        raise ValueError(f'{member["plain"]}: {size} bytes, SHA-256 {digest}; pinned {member["plain_bytes"]}, '
                         f'{member["plain_sha256"]}')


def project_image(tools, recipe, work):
    """The packed project image (build_volumes.py Project), in WORK."""
    from packed_ramdisk import pack
    profile = tomllib.loads(recipe.read_text())
    profile['base'] = recipe.parent
    with tempfile.TemporaryDirectory(dir=work) as folder:
        tmp = Path(folder)
        disk = tmp / 'project.img'
        build_volumes.empty(disk, build_volumes.project_size_mib(profile) << 20)
        apfs_vm.run([tools.mkapfs(), '-L', 'Project', '-u', build_volumes.UUID['Project'], disk])
        build_volumes.project(tools, disk, tmp, profile)
        packed = work / 'scratch-project.img'
        packed.unlink(missing_ok=True)
        pack(disk, packed)
    return packed


def collection(output):
    """The kernel collection of the prebuilt kernel and drivers with Apple's (KernelCache, decompressed into driver-inputs)."""
    subprocess.run([sys.executable, REPO / 'tools/build-support/collection.py', output, '--persistent-data'], check=True,
                   env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'), stdout=subprocess.DEVNULL)
    return output / 'kernelcollection-persistent.bin'


def base_collection(kernelcache, output):
    pin = tomllib.loads((REPO / 'pins/kernel-build.lock.toml').read_text())['desktop_collection']
    target = output / 'driver-inputs/desktop_collection.bin'
    target.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, SUPPORT / 'decompress-kernelcache.py', kernelcache, target, '--sha256', pin['sha256']],
                   check=True, stdout=subprocess.DEVNULL)


def boot_files(build, output, anchor, inventory, seed, trust, project, layout, destination, product):
    """BOOT.BIN and the boot_a image of the ESP route (tools/build pack_boot --esp, the parts from the prebuilt archives)."""
    names = runpy.run_path(str(REPO / 'tools/boot-build-kc.py'))
    abl = output / 'boot-inputs/erhai-abl.dtb'
    if build['digest'](abl) != build['PIN']['linux_boot']['dtb_sha256']:
        raise ValueError(f'{abl}: not the pinned bootloader DTB')
    system = next(v for v in layout['main']['volumes'] if v['role'] == 1)
    destination.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, REPO / 'tools/boot-build-kc.py', '--kc', output / 'kernelcollection-persistent.bin',
                    '--fd', output / 'erhai-esp.fd', '--dtb', abl, '--abl-splash-region',
                    '--shim', output / 'boot-inputs' / names['ESP_SHIM'], '--board-dtb', output / 'boot-inputs' / names['BOARD_DTB'],
                    '--root-image', anchor, '--trust-inventory', inventory, '--root-volume-uuid', system['uuid'],
                    '--data-seed', seed, '--trust-cache', trust, '--project-image', project,
                    '--boot-args', build['boot_arguments'](output, True, reset_after=0),
                    '--product', product,
                    '--output', destination / 'boot.img', '--esp-bundle', destination / 'BOOT.BIN'],
                   check=True, env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'), stdout=subprocess.DEVNULL)
    return destination / 'BOOT.BIN', destination / 'boot.img'


def bind(path, anchor):
    """Bind an inventory to ANCHOR, the file that stands for the system disk once it is a partition (trust_gate binds by stat)."""
    record = json.loads(Path(path).read_text())
    record.update(trust_gate.root_binding(anchor))
    trust_gate.write_inventory(Path(path), record)
    return record


def _layouts():
    return runpy.run_path(str(REPO / 'boot/menu/config.py'))['LAYOUTS']


def desktop_dir(output):
    """Where tools/build desktop keeps the desktop's recipe, which the boot arguments read (the Wi-Fi country)."""
    (output / 'desktop').mkdir(exist_ok=True)
    return output / 'desktop'


def boot_a(output, boot, out):
    """The parts of boot_a, named as an install bundle names them."""
    shutil.copyfile(boot, out / 'uefi-esp.img')
    shutil.copyfile(output / 'stage0.bin', out / 'stage0.bin')
    return {'uefi_esp': out / 'uefi-esp.img', 'stage0': out / 'stage0.bin'}


def esp_tree(esp, layout_name, output, payload, version, scan, product):
    """The files the ESP holds (tools/installer-pack esp.fat), and SCAN {name: path} under EFI/DARWIN/scan."""
    menu = runpy.run_path(str(REPO / 'boot/menu/config.py'))
    systems = menu['LAYOUTS'][layout_name]
    for directory in ('EFI/DARWIN', 'EFI/UniXNU', SCAN):
        (esp / directory).mkdir(parents=True, exist_ok=True)
    shutil.copyfile(payload, esp / 'EFI/DARWIN/BOOT.BIN')
    (esp / 'EFI/DARWIN/VERSION').write_text(json.dumps(version, sort_keys=True) + '\n')
    (esp / 'EFI/UniXNU/unixnu.toml').write_text(menu['generate_unixnu_toml'](systems, title=product), encoding='utf-8')
    for name in ('UniXNU.efi', *(('Ext4Dxe.efi',) if 'linux' in systems else ())):
        shutil.copyfile(output / name, esp / 'EFI/UniXNU' / name)
    for name, path in scan.items():
        shutil.copyfile(path, esp / SCAN / name)


def store_commit(partition, pages, present_pages):
    """The bitmap marking PRESENT_PAGES (a set and a [0, n) prefix), then the header: the store opens only once both are in."""
    prefix, extra = present_pages
    bitmap = bytearray(system_disk.bitmap_blocks(pages) * PAGE)
    bitmap[:prefix // 8] = b'\xff' * (prefix // 8)
    for page in [*range(prefix // 8 * 8, prefix), *extra]:
        bitmap[page >> 3] |= 1 << (page & 7)
    present = sum(bin(b).count('1') for b in bitmap)   # int.bit_count needs 3.10; this is fine for a ~3 MiB bitmap
    fd = os.open(partition, os.O_RDWR | os.O_CLOEXEC)
    try:
        system_disk.write_metadata(fd, {1: bitmap})
        system_disk.write_metadata(fd, {0: system_disk.store_header(pages, present)})
    finally:
        os.close(fd)
    return present


@contextmanager
def scratch_filesystem(partition, offset, size, directory, key):
    """The scratch filesystem on SIZE bytes of the partition from OFFSET, mounted on DIRECTORY: 'reused' or 'new' (mount_scratch,
    KEY and the place). What follows may write over it, so its marker goes with it; a failure keeps both."""
    directory.mkdir(parents=True, exist_ok=True)
    device = loop(partition, offset, size)
    try:
        state = mount_scratch(device, directory, dict(key, offset=offset, bytes=size))
        try:
            yield state
            (directory / MARKER).unlink()
            subprocess.run(['umount', directory], check=True)
        except BaseException:
            subprocess.run(['umount', '-l', directory], check=False)
            raise
    finally:
        detach(device)


def make_system(disk, size, grown, logical, layout, recipe, downloads, progress, out, stats, *, product, model=None,
                prebuilt_source=None, sums=SUMS, apple_mirror=None, module=MODULE, programs=PROGRAMS):
    """Download into DOWNLOADS (the scratch filesystem) and make the system disk of SIZE bytes on the block device DISK (GROWN:
    build_volumes.system's), then the files that go with it on the ESP and in boot_a for a tablet whose system disk has LOGICAL
    bytes. Returns (the disk's layout, the ESP files' directory, the boot_a parts, VERSION's record, the Progress)."""
    build = _build()
    _, main = system_disk.geometry(size)
    began = time.monotonic()
    work, output, cache = downloads / 'work', downloads / 'build', downloads / 'apple'
    _fresh(work, output)
    cache.mkdir(exist_ok=True)
    tools = apfs_vm.Local(work, module, programs)
    # Downloads: the prebuilt archives, Apple's OS image (decrypted straight into the main container's place), the rest.
    # What a previous attempt finished is kept: the OS image (decrypted again, the zeroing cleared its place) and the
    # other members as their plain images.
    version = (REPO / 'VERSION').read_text().strip()
    source = prebuilt_source or f'{runpy.run_path(str(SUPPORT / "prebuilt.py"))["DEFAULT_RELEASE_BASE"]}/v{version}'
    ipsw, members = apple_members(build['PIN']['desktop_collection']['build'])
    prebuilt_bytes = sum((Path(source) / n).stat().st_size for n in runpy.run_path(str(SUPPORT / 'prebuilt.py'))
                         ['ARCHIVE_NAMES'].values()) if not isinstance(source, list) and Path(str(source)).is_dir() else PREBUILT_BYTES
    fetched = Progress(progress, 'download', prebuilt_bytes + sum(m['compressed'] for m in members.values()))
    prebuilt(source, sums, downloads / 'prebuilt', output, fetched)
    runpy.run_path(str(SUPPORT / 'wifi.py'))['place_firmware'](output / 'wifi/install', model)
    images, encrypted = {}, []
    for component in ('OS', 'Cryptex1,SystemOS', 'Cryptex1,AppOS', 'StaticTrustCache', 'Cryptex1,SystemTrustCache',
                      'Cryptex1,AppTrustCache', 'KernelCache'):
        member = members[component]
        plain = cache / member['plain'] if member.get('plain') and component != 'OS' else None
        if plain and _have(plain, member['plain_bytes'], member['plain_sha256']):
            fetched.add(member['compressed'])
            images[component] = plain
            continue
        archive = download_member(ipsw, member, cache, fetched, apple_mirror)
        if component == 'OS' or plain:
            encrypted.append((member, archive, decryption_key(member, archive, apple_mirror), plain))
            images[component] = plain
        else:
            images[component] = archive
    stats['downloaded'] = fetched.done
    stats['download_s'] = round(time.monotonic() - began)
    # The first stage is the decryption, counted in its bytes, which weigh the others.
    assembling = time.monotonic()
    stage = sum(member['plain_bytes'] for member, *_ in encrypted)
    steps = Progress(progress, 'assemble', STAGES * stage)
    for member, archive, key, plain in encrypted:
        if plain:
            decrypt(member, archive, key, plain, 0, steps)
            archive.unlink()
        else:
            decrypt(member, archive, key, disk, main[0], steps)
    # The system disk: the desktop's recipe, the volumes (tools/build desktop), Apple's trust cache.
    desktop = runpy.run_path(str(SUPPORT / 'desktop.py'))
    profile = desktop['desktop_recipe'](output, recipe, desktop_dir(output))
    recipe_data = tomllib.loads(profile.read_text())
    recipe_data['base'] = profile.parent
    layout_record = build_volumes.system(tools, Path(disk), size, images.get, recipe_data, False, tmp=work, grown=grown)
    steps.add(stage)
    anchor = work / 'disk.json'
    anchor.write_text(json.dumps(layout_record, indent=2) + '\n')
    seed = work / 'scratch-disk.img'
    system_disk.empty_seed(seed, logical)
    apple = runpy.run_path(str(REPO / 'image/apple_trust.py'))['apple_bundle'](
        cache, [m for m in members.values() if m['component'] in APPLE])
    (work / 'apple.trustcache').write_bytes(apple)
    project = project_image(tools, profile, work)
    steps.add(stage)
    # The trust scan of the final volumes, bound to disk.json (it stands for the disk), the trust cache.
    scanner = Path(programs) / 'macho-inventory'
    inventory = trust_gate.scan(disk, seed, work, scanner, project_image=project, tools=tools, layout=layout_record)
    bind(work / 'root-inventory.json', anchor)
    inventory = bind(work / 'inventory.json', anchor)
    trust = work / 'graphics.trustcache'
    trust.write_bytes(trust_gate.make_trust(inventory['records'], apple))
    stats['scan_s'] = round(time.monotonic() - assembling)
    steps.add(stage)
    # The kernel collection and BOOT.BIN.
    base_collection(images['KernelCache'], output)
    collection(output)
    payload, boot = boot_files(build, output, anchor, work / 'inventory.json', seed, trust, project, layout_record, work, product)
    steps.add(stage)
    roots = json.loads((work / 'root-inventory.json').read_text())['records']
    record = macos_release.version_record(version, roots, logical, project.read_bytes(), product)
    scan = {'root-inventory.json': work / 'root-inventory.json', 'apple.trustcache': work / 'apple.trustcache',
            'disk.json': anchor, 'recipe.toml': desktop['region_recipe'](profile, work / 'region.toml')}
    esp_tree(out / 'esp', layout, output, payload, record, scan, product)
    files = boot_a(output, boot, out)
    stats['assemble_s'] = round(time.monotonic() - assembling)
    return layout_record, out / 'esp', files, record, steps


def _out(out):
    out = Path(out or tempfile.mkdtemp(prefix='erhai-assembly-'))
    out.mkdir(parents=True, exist_ok=True)
    return out


def macos_build():
    return _build()['PIN']['desktop_collection']['build']


def workspace_of(partition_bytes, pages):
    """The store's first page on the partition and the pages from it to assemble in, which leave SCRATCH after them."""
    first = 1 + system_disk.bitmap_blocks(pages)
    return first, min(WORKSPACE, partition_bytes - first * PAGE - SCRATCH) // PAGE


def assemble(device, layout, recipe, downloads, progress=None, *, out=None, module=MODULE, programs=PROGRAMS, **sources):
    """Download the Apple files and the prebuilt archives and assemble the system disk on the macos partition DEVICE (a
    block device) for install layout LAYOUT; RECIPE: a recipe file as tools/build --recipe takes, None for the default
    account. DOWNLOADS: an empty directory where the scratch filesystem is mounted. PROGRESS(step, done, total): 'download' in
    bytes, then 'assemble' in its steps. MODULE: apfs.ko for this kernel; PROGRAMS: the directory of mkapfs, apfsck and
    macho-inventory. OUT (a new directory in memory by default) receives esp/, every file the ESP holds, and the boot_a parts.
    SOURCES: PRODUCT, the tablet's name in the boot menu and macOS; MODEL, the tablet's (its Wi-Fi firmware; None: the board's);
    PREBUILT_SOURCE, the release's download URL by default, and SUMS its digests; APPLE_MIRROR, a directory of the IPSW members,
    for a test. Returns {'esp': that tree, 'files': {'stage0', 'uefi_esp'}, 'version': EFI/DARWIN/VERSION's record, 'stats':
    what it measured}."""
    began = time.monotonic()
    partition, out, downloads = device, _out(out), Path(downloads)
    partition_bytes = system_disk.size_of(partition)
    pages = system_disk.store_pages(partition_bytes)
    logical = pages * PAGE
    first, workspace = workspace_of(partition_bytes, pages)
    _, main = system_disk.geometry(logical)
    grown = (workspace * PAGE - main[0]) // CHUNK * CHUNK
    tail = partition_bytes - (first + workspace) * PAGE
    stats = dict(partition_bytes=partition_bytes, logical=logical, workspace=workspace * PAGE, grown=grown)
    # No header (a store stopped from here on does not open), [0, WORKSPACE) zeros, the scratch filesystem on the rest.
    subprocess.run(['blockdev', '--setrw', partition], check=True)   # the installation environment starts disks read-only
    fd = os.open(partition, os.O_RDWR | os.O_CLOEXEC)
    try:
        system_disk.write_metadata(fd, {0: bytes(PAGE)})
    finally:
        os.close(fd)
    stats['zeroed'] = zero(partition, first * PAGE, workspace * PAGE)
    disk = loop(partition, first * PAGE, logical)
    try:
        with scratch_filesystem(partition, (first + workspace) * PAGE, tail, downloads, dict(macos=macos_build())) as state:
            stats['scratch'] = state
            _, esp, files, record, steps = make_system(disk, logical, grown, logical, layout, recipe, downloads, progress, out,
                                                       stats, module=module, programs=programs, **sources)
        stage = steps.total // STAGES
        steps.add(stage)
        # The container grows to its partition; apfsck over the final disk; the bitmap, then the header.
        mkapfs = Path(programs) / 'mkapfs'
        written = system_disk.finish(disk, mkapfs)
        final = system_disk.volumes(disk, mkapfs)
        (esp / SCAN / 'disk.json').write_text(json.dumps(final, indent=2) + '\n')
        stats['finish_pages'] = len(written)
        with tempfile.TemporaryDirectory() as folder:   # the jobs' directory went with the scratch filesystem
            build_volumes.check(apfs_vm.Local(folder, module, programs), disk, final, Path(folder))
        steps.add(stage)
    finally:
        detach(disk)
    stats['present'] = store_commit(partition, pages, (workspace, {p for p in written if p >= workspace}))
    steps.add(stage)
    stats['total_s'] = round(time.monotonic() - began)
    return dict(esp=esp, files=files, version=record, stats=stats)


def assemble_beside(device, place, layout, recipe, downloads, progress=None, *, out=None, module=MODULE, programs=PROGRAMS,
                    **sources):
    """assemble() beside the system installed on the partition: PLACE names where in blocks free in its container, 'disk' and
    'scratch' each (offset, bytes) on the partition, and 'checkpoint', the container's when they were free, so that a scratch
    filesystem from before macOS ran again is not taken up. Writes nothing else. Returns the same, and 'layout', the new
    disk's."""
    began = time.monotonic()
    out, downloads = _out(out), Path(downloads)
    offset, size = place['disk']
    logical = system_disk.store_pages(system_disk.size_of(device)) * PAGE
    stats = dict(place)
    subprocess.run(['blockdev', '--setrw', device], check=True)
    key = dict(macos=macos_build(), checkpoint=place['checkpoint'])
    with scratch_filesystem(device, *place['scratch'], downloads, key) as state:
        stats['scratch'] = state
        stats['zeroed'] = zero(device, offset, size)
        disk = loop(device, offset, size)
        try:
            made, esp, files, record, _ = make_system(disk, size, None, logical, layout, recipe, downloads, progress, out, stats,
                                                      module=module, programs=programs, **sources)
        finally:
            detach(disk)
    # What the ESP keeps describes the installed disk: the volumes are the new ones, the main container's size is its own.
    _, main = system_disk.geometry(logical)
    made['main'].update(size=main[1])
    (esp / SCAN / 'disk.json').write_text(json.dumps(made, indent=2) + '\n')
    stats['total_s'] = round(time.monotonic() - began)
    return dict(esp=esp, files=files, version=record, stats=stats, layout=made)


def update_files():
    """What update() downloads: the kernel collection's member, and the archives' names."""
    return apple_members(_build()['PIN']['desktop_collection']['build'])[1]['KernelCache'], \
        list(runpy.run_path(str(SUPPORT / 'prebuilt.py'))['ARCHIVE_NAMES'].values())


def update_bytes():
    return PREBUILT_BYTES + update_files()[0]['compressed']


def update_held(downloads, sums=SUMS):
    """Whether DOWNLOADS holds all that update() downloads."""
    member, archives = update_files()
    if not _have(Path(downloads) / member['file'], member['bytes'], member['sha256']):
        return False
    want = parse_sha256sums(Path(sums).read_text())
    return all(_have(Path(downloads) / 'prebuilt' / name, None, want.get(name)) for name in archives)


def update(esp, layout, downloads, progress=None, *, product, out=None, model=None, prebuilt_source=None, sums=SUMS,
           apple_mirror=None, module=MODULE, programs=PROGRAMS):
    """An update that keeps macOS: only the kernel collection member and the prebuilt archives are downloaded, into DOWNLOADS
    (memory); the trust cache is the installed system's scan (ESP's EFI/DARWIN/scan, with the installation's recipe) with the
    new project image's. The system disk is neither mounted nor read. ESP: the mounted ESP, read only. Returns {'files':
    {'payload', 'version', 'uni_xnu_efi', 'stage0', 'uefi_esp', and 'ext4_dxe' for a LAYOUT with Linux}, 'version': the
    record}, the files in OUT (a new directory in memory by default). Arguments otherwise as assemble()."""
    build = _build()
    esp, out, downloads = Path(esp), _out(out), Path(downloads)
    work, output = downloads / 'work', downloads / 'build'
    _fresh(work, output)
    try:
        tools = apfs_vm.Local(work, module, programs)
        installed = json.loads((esp / 'EFI/DARWIN/VERSION').read_text())
        version = (REPO / 'VERSION').read_text().strip()
        source = prebuilt_source or f'{runpy.run_path(str(SUPPORT / "prebuilt.py"))["DEFAULT_RELEASE_BASE"]}/v{version}'
        ipsw, members = apple_members(build['PIN']['desktop_collection']['build'])
        kernelcache = members['KernelCache']
        fetched = Progress(progress, 'download', update_bytes())
        prebuilt(source, sums, downloads / 'prebuilt', output, fetched)
        runpy.run_path(str(SUPPORT / 'wifi.py'))['place_firmware'](output / 'wifi/install', model)
        archive = download_member(ipsw, kernelcache, downloads, fetched, apple_mirror)
        anchor = work / 'disk.json'
        shutil.copyfile(esp / SCAN / 'disk.json', anchor)
        layout_record = json.loads(anchor.read_text())
        for name in ('root-inventory.json', 'apple.trustcache'):
            shutil.copyfile(esp / SCAN / name, work / name)
        bind(work / 'root-inventory.json', anchor)
        seed = work / 'scratch-disk.img'
        system_disk.empty_seed(seed, installed['disk_bytes'])
        recipe = esp / SCAN / 'recipe.toml'
        profile = runpy.run_path(str(SUPPORT / 'desktop.py'))['desktop_recipe'](output, recipe if recipe.is_file() else None,
                                                                                desktop_dir(output))
        project = project_image(tools, profile, work)
        scanner = Path(programs) / 'macho-inventory'
        inventory = trust_gate.scan(anchor, seed, work, scanner, root_inventory=work / 'root-inventory.json', project_image=project,
                                    tools=tools)
        trust = work / 'graphics.trustcache'
        trust.write_bytes(trust_gate.make_trust(inventory['records'], (work / 'apple.trustcache').read_bytes()))
        base_collection(archive, output)
        archive.unlink()
        collection(output)
        payload, boot = boot_files(build, output, anchor, work / 'inventory.json', seed, trust, project, layout_record, work, product)
        roots = json.loads((work / 'root-inventory.json').read_text())['records']
        record = macos_release.version_record(version, roots, installed['disk_bytes'], project.read_bytes(), product)
        files = boot_a(output, boot, out)
        shutil.copyfile(payload, out / 'BOOT.BIN')
        (out / 'VERSION').write_text(json.dumps(record, sort_keys=True) + '\n')
        files.update(payload=out / 'BOOT.BIN', version=out / 'VERSION')
        names = dict(uni_xnu_efi='UniXNU.efi', **({'ext4_dxe': 'Ext4Dxe.efi'} if 'linux' in _layouts()[layout] else {}))
        for role, name in names.items():
            shutil.copyfile(output / name, out / name)
            files[role] = out / name
        return dict(files=files, version=record)
    finally:
        shutil.rmtree(work, ignore_errors=True)
        shutil.rmtree(output, ignore_errors=True)
