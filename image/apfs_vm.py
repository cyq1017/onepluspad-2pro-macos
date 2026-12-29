# SPDX-License-Identifier: GPL-2.0-only
# Copyright (C) 2026 yzddMr6
# The one-volume-at-a-time helper pattern follows GunyahVM's macOS assembly helper
# (src/gunyahvm/macos_create.py) and macOS-DroidVM's scripts/make-macos-disk.py.
"""APFS on a Linux host: the pinned apfsprogs and linux-apfs-rw, and a throwaway KVM guest that runs them.

Linux writes APFS only through the out-of-tree linux-apfs-rw module, which has crashed hosts in large copies
(macOS-DroidVM, make-macos-disk.py). So the module never loads into the build host's kernel: each job boots
a selected Linux kernel image under KVM with a small initramfs (busybox, GNU tar, apfs.ko built for that
kernel) and the job's disk images as virtio disks (/dev/vda, /dev/vdb, ... in the order given), runs one
shell script and powers off. A module crash ends the guest, not the host. mkapfs runs on the host: it only
writes a file.

Host needs: qemu-system-x86_64 with /dev/kvm, busybox-static, git, make and the compiler used by the guest
headers. The build entry point extracts the pinned kernel and headers into its output directory.
"""
import hashlib
import json
import os
import re
import shlex
import shutil
import signal
import subprocess
import time
import tomllib
from contextlib import suppress
from pathlib import Path

HERE = Path(__file__).resolve().parent
LOCK = HERE.parent / 'pins/image-tools.lock.toml'
OK = 'APFS-JOB-OK'
# TERM grace from CPython 3.14 multiprocessing/managers.py:503,684-689. As in systemd v257
# src/shutdown/shutdown.c:450-454, reuse the same interval after KILL. Expiry never authorises detach.
LOCAL_SHUTDOWN_TIMEOUT = 1


class Failed(Exception):
    pass


def run(command, **options):
    return subprocess.run([str(c) for c in command], check=True, **options)


def sha256_file(path):
    with open(path, 'rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


class Tools:
    """The pinned APFS tools, built under WORK/tools (kept between runs)."""

    def __init__(self, work, release=None, kernel=None):
        self.work = Path(work) / 'tools'
        self.work.mkdir(parents=True, exist_ok=True)
        self.lock = tomllib.loads(LOCK.read_text())
        self.release = release or self.lock['guest']['release']
        self.kernel_image = Path(kernel) if kernel else Path(f'/boot/vmlinuz-{self.release}')
        self.headers = Path(f'/lib/modules/{self.release}/build')
        self.prebuilt = Path(os.environ['APFS_PREBUILT_DIR']) if os.environ.get('APFS_PREBUILT_DIR') else None
        self._prebuilt_meta = None
        if not release and not kernel and os.environ.get('APFS_GUEST_ROOT'):
            root = Path(os.environ['APFS_GUEST_ROOT'])
            self.kernel_image = root / 'boot' / ('vmlinuz-' + self.release)
            self.headers = root / 'usr/src' / ('linux-headers-' + self.release)

    def _pin_identity(self, name):
        pin = self.lock[name]
        patch_ids = [sha256_file(HERE / p) for p in pin.get('patches', [])]
        return '\n'.join([pin['commit'], *patch_ids])

    def _prebuilt_tool(self, filename, component, *, check_release=False):
        if self.prebuilt is None:
            return None
        if self._prebuilt_meta is None:
            meta_path = self.prebuilt / 'host-tools.json'
            if not meta_path.is_file():
                raise Failed(f'Prebuilt APFS tools directory missing host-tools.json: {self.prebuilt}')
            self._prebuilt_meta = json.loads(meta_path.read_text())
        meta = self._prebuilt_meta
        if check_release and meta.get('guest_release') != self.release:
            raise Failed(f'Prebuilt APFS module release {meta.get("guest_release")!r} does not match {self.release!r}')
        key = component.replace('-', '_') + '_identity'
        if meta.get(key) != self._pin_identity(component):
            raise Failed(f'Prebuilt {filename} does not match pinned {component} commit/patches')
        expected = meta.get('files', {}).get(filename)
        path = self.prebuilt / filename
        if not expected or not path.is_file() or sha256_file(path) != expected:
            raise Failed(f'Prebuilt {filename} missing or digest mismatch in {self.prebuilt}')
        return path

    def source(self, name):
        """A clean checkout of the pinned commit with the pinned patches applied."""
        pin = self.lock[name]
        tree = self.work / f'{name}-{pin["commit"][:8]}'
        stamp = tree / '.pinned'
        identity = self._pin_identity(name)
        if stamp.is_file() and stamp.read_text() == identity:
            return tree
        if tree.exists():
            shutil.rmtree(tree)
        archive = os.environ.get(pin.get('archive_env', ''), '')
        if archive:
            # An offline copy: `git archive --prefix=NAME-SHORT/` of the commit, checked by its digest.
            if sha256_file(archive) != pin['archive_sha256']:
                raise Failed(f'{archive}: not the pinned {name} archive')
            run(['tar', '-xzf', archive, '-C', self.work])
            unpacked = self.work / f'{name}-{pin["commit"][:8]}'
            if not unpacked.is_dir():
                raise Failed(f'{archive}: no {unpacked.name}/ inside')
        else:
            run(['git', 'clone', '--quiet', '--filter=blob:none', '--no-checkout', pin['git'], tree])
            run(['git', '-C', tree, 'checkout', '--quiet', pin['commit']])
            head = subprocess.check_output(['git', '-C', tree, 'rev-parse', 'HEAD'], text=True).strip()
            if head != pin['commit']:
                raise Failed(f'{name}: checked out {head}, pinned {pin["commit"]}')
        for patch in pin.get('patches', []):
            run(['patch', '-s', '-p1', '-d', tree, '-i', HERE / patch])
        stamp.write_text(identity)
        return tree

    def mkapfs(self):
        prebuilt = self._prebuilt_tool('mkapfs', 'apfsprogs')
        if prebuilt is not None:
            return prebuilt
        tree = self.source('apfsprogs')
        binary = tree / 'mkapfs/mkapfs'
        if not binary.is_file():
            run(['make', '-s', '-C', tree / 'mkapfs'], stdout=subprocess.DEVNULL)
        return binary

    def apfsck(self):
        prebuilt = self._prebuilt_tool('apfsck', 'apfsprogs')
        if prebuilt is not None:
            return prebuilt
        tree = self.source('apfsprogs')
        binary = tree / 'apfsck/apfsck'
        if not binary.is_file():
            run(['make', '-s', '-C', tree / 'apfsck'], stdout=subprocess.DEVNULL)
        return binary

    def module(self):
        prebuilt = self._prebuilt_tool(f'apfs-{self.release}.ko', 'linux-apfs-rw', check_release=True)
        if prebuilt is not None:
            return prebuilt
        tree = self.source('linux-apfs-rw')
        built = tree / f'apfs-{self.release}.ko'
        if built.is_file():
            return built
        if not (self.headers / 'Makefile').is_file():
            raise Failed(f'no kernel headers for {self.release} ({self.headers})')
        (tree / 'version.h').write_text(f'#define GIT_COMMIT "{self.lock["linux-apfs-rw"]["commit"][:8]}"\n')
        run(['make', '-s', '-C', self.headers, f'M={tree}', f'-j{min(8, os.cpu_count() or 1)}', 'modules'],
            stdout=subprocess.DEVNULL)
        shutil.copy2(tree / 'apfs.ko', built)
        return built

    def kernel(self):
        if not os.access(self.kernel_image, os.R_OK):
            raise Failed(f'supply a readable guest kernel for {self.release}')
        return self.kernel_image


class Local(Tools):
    """The same jobs on the Linux this runs on, as root: apfs.ko (built for this kernel) loaded here and the disks attached as
    loop devices. For an installation environment whose kernel the module was built for and in which nothing else uses the
    disks; PROGRAMS holds mkapfs and apfsck built for this machine."""

    def __init__(self, work, module, programs):
        self.work = Path(work) / 'tools'
        self.work.mkdir(parents=True, exist_ok=True)
        self.lock = tomllib.loads(LOCK.read_text())
        self._module, self.programs = Path(module), Path(programs)

    def module(self):
        return self._module

    def mkapfs(self):
        return self.programs / 'mkapfs'

    def apfsck(self):
        return self.programs / 'apfsck'


def _binaries():
    """GNU tar and its libraries (busybox's tar keeps neither every owner nor every hard link)."""
    files = {shutil.which('tar')}
    for line in subprocess.check_output(['ldd', shutil.which('tar')], text=True).splitlines():
        parts = line.split()
        for part in parts:
            if part.startswith('/'):
                files.add(part)
    return sorted(Path(f) for f in files)


INIT = """#!/bin/busybox sh
/bin/busybox --install -s /bin
export PATH=/usr/bin:/bin
mount -t proc proc /proc
mount -t sysfs sys /sys
mount -t devtmpfs dev /dev
mkdir -p /tmp /m
mount -t tmpfs tmp /tmp
insmod /apfs.ko || { echo APFS-JOB-FAILED insmod; poweroff -f; }
echo 3 > /proc/sys/kernel/printk
sh -e /job.sh
status=$?
sync
echo
if [ $status = 0 ]; then echo APFS-JOB-OK; else echo "APFS-JOB-FAILED $status"; fi
poweroff -f
"""


def initramfs(tools, script, path, binaries=None):
    """BINARIES: {guest path: host program} to add; they may use only the C library tar's own libraries bring."""
    root = path.with_suffix('.d')
    if root.exists():
        shutil.rmtree(root)
    for directory in ('bin', 'dev', 'proc', 'sys', 'tmp', 'm', 'usr/bin'):
        (root / directory).mkdir(parents=True, exist_ok=True)
    busybox = shutil.which('busybox')
    if not busybox or 'statically linked' not in subprocess.check_output(['file', '-L', busybox], text=True):
        raise Failed('a static busybox is needed (Debian/Ubuntu: busybox-static)')
    shutil.copy2(busybox, root / 'bin/busybox')
    for binary in _binaries():
        target = root / str(binary).lstrip('/')
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(binary, target)
    for guest, program in (binaries or {}).items():
        (root / guest.lstrip('/')).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(program, root / guest.lstrip('/'))
    shutil.copy2(tools.module(), root / 'apfs.ko')
    (root / 'init').write_text(INIT)
    (root / 'job.sh').write_text(script)
    os.chmod(root / 'init', 0o755)
    listing = subprocess.check_output(['find', '.', '-print0'], cwd=root)
    with open(path, 'wb') as out:
        subprocess.run(['cpio', '--quiet', '-o', '-H', 'newc', '-R', '0:0', '-0'], cwd=root, input=listing,
                       stdout=out, check=True)
    shutil.rmtree(root)
    return path


def job(tools, name, script, disks, log, memory_mib=4096, cpus=4, timeout=7200, ranges=None, binaries=None):
    """Run SCRIPT with DISKS [(path, writable)] as /dev/vda...; console goes to LOG.

    RANGES optionally maps a disk index to an (offset, size) byte window. BINARIES as for initramfs: a script runs them by the
    path they have on the host. TOOLS decides where: a Tools runs a guest, a Local this Linux.
    """
    if isinstance(tools, Local):
        return local_job(tools, name, script, disks, log, timeout, ranges)
    work = tools.work.parent
    image = initramfs(tools, script, work / f'{name}.initramfs', binaries)
    try:
        command = ['qemu-system-x86_64', '-enable-kvm', '-cpu', 'host', '-m', str(memory_mib), '-smp', str(cpus),
                   '-kernel', tools.kernel(), '-initrd', image, '-append', 'console=ttyS0 panic=-1 loglevel=3',
                   '-nographic', '-no-reboot', '-nodefaults', '-serial', 'stdio']
        for index, (path, writable) in enumerate(disks):
            if not Path(path).is_file():
                raise Failed(f'guest disks must be regular image files: {path}')
            filename = str(Path(path).resolve()).replace(',', ',,')
            window = (f",offset={ranges[index][0]},size={ranges[index][1]}" if ranges and index in ranges else "")
            command += ['-drive', f'file={filename},format=raw{window},if=virtio,cache=writeback,aio=threads,'
                                  f'readonly={"off" if writable else "on"},discard=unmap']
        print(f'helper {name}: ' + ' '.join(f'{Path(p).name}{"" if w else "(ro)"}' for p, w in disks), flush=True)
        with open(log, 'w') as out:
            try:
                result = subprocess.run([str(c) for c in command], stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT,
                               timeout=timeout, check=False)
            except subprocess.TimeoutExpired:
                raise Failed(f'helper {name}: no result in {timeout} s (log {log})')
    finally:
        image.unlink(missing_ok=True)
    text = Path(log).read_text(errors='replace')
    if result.returncode or OK not in text.splitlines():
        tail = '\n'.join(text.splitlines()[-25:])
        raise Failed(f'helper {name} failed (log {log}):\n{tail}')
    return text


def _kill_local_group(process):
    """The unreaped leader reserves the group ID until the last terminating signal."""
    pgid = process.pid
    with suppress(ProcessLookupError):
        os.killpg(pgid, signal.SIGKILL)
    deadline = time.monotonic() + LOCAL_SHUTDOWN_TIMEOUT
    process.wait(timeout=LOCAL_SHUTDOWN_TIMEOUT)
    while True:
        try:
            os.killpg(pgid, 0)
        except ProcessLookupError:
            return
        except PermissionError:
            pass  # An exiting group can briefly report EPERM on macOS.
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise subprocess.TimeoutExpired(process.args, LOCAL_SHUTDOWN_TIMEOUT)
        time.sleep(min(remaining, 0.05))  # CPython 3.14 subprocess.py:2077 caps wait polling at 50 ms.


def local_job(tools, name, script, disks, log, timeout, ranges):
    """job on this Linux: each /dev/vdX of SCRIPT becomes a loop device of the disk, and the script runs in a mount namespace
    of its own, so a mount it leaves behind goes with it."""
    if not Path('/sys/module/apfs').is_dir():
        run(['insmod', tools.module()])
    loops = []
    result = None
    print(f'local {name}: ' + ' '.join(f'{Path(p).name}{"" if w else "(ro)"}' for p, w in disks), flush=True)
    try:
        for index, (path, writable) in enumerate(disks):
            window = ['--offset', str(ranges[index][0]), '--sizelimit', str(ranges[index][1])] \
                if ranges and index in ranges else []
            loops.append(subprocess.check_output(['losetup', '--find', '--show', *([] if writable else ['--read-only']),
                                                  *window, str(path)], text=True).strip())
        body = re.sub(r'/dev/vd([a-z])\b', lambda m: loops[ord(m[1]) - ord('a')], script)
        path = tools.work / f'{name}.sh'
        path.write_text('mkdir -p /m\n' + body)
        shell = [shutil.which('busybox'), 'sh'] if shutil.which('busybox') else ['sh']   # the guest's shell
        command = ['unshare', '--mount', '--propagation', 'private', *shell, '-e', str(path)]
        with open(log, 'w') as out:
            result = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT,
                                      cwd='/', start_new_session=True)
            try:
                result.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(result.pid, signal.SIGTERM)
                    # The shell may exit before its pipeline. Keep it unreaped throughout the grace period.
                    time.sleep(LOCAL_SHUTDOWN_TIMEOUT)
                raise Failed(f'local {name}: no result in {timeout} s (log {log})')
    finally:
        if result is not None and result.returncode is None:
            try:
                _kill_local_group(result)
            except (OSError, subprocess.TimeoutExpired) as error:
                raise Failed(f'local {name}: cannot confirm exit of process group {result.pid}, '
                             f'leaving {", ".join(loops)} attached (log {log})') from error
        for loop in reversed(loops):
            subprocess.run(['losetup', '--detach', loop], check=False)
    text = Path(log).read_text(errors='replace')
    if result.returncode:
        tail = '\n'.join(text.splitlines()[-25:])
        raise Failed(f'local {name} failed with {result.returncode} (log {log}):\n{tail}')
    return text + OK + '\n'


def volume_job(tools, name, container, volume, script, log, inputs=None, env=None, writable=True, **options):
    """The one way the build puts files into a volume, or reads them out: mount volume VOLUME (its index in the container) of
    CONTAINER (an image path, or (path, offset, size): a container inside a disk image) at /m, read-write when WRITABLE, and run
    SCRIPT there (the working directory) with ENV {name: value} exported.

    INPUTS {name: (path, kind)}: kind 'apfs' mounts the first volume of that image read-only at /in/NAME; 'file' exports $NAME,
    a path the file's bytes are read from; 'output' as 'file' but written; 'volume' mounts the volume of CONTAINER whose index
    is given as the path read-only at /in/NAME (after VOLUME, whose mount decides that the container is writable). Laying out a
    container (its size, its volumes, their roles and groups) is not done here but on the image file itself (system_disk.py)."""
    path, window = (container, None) if isinstance(container, (str, Path)) else (container[0], container[1:])
    disks, lines = [(path, writable)], ['set -eu', 'set -o pipefail']
    for key, value in (env or {}).items():
        lines.append(f'export {key}={q(value)}')
    mounts, own = [], []
    for key, (file, kind) in (inputs or {}).items():
        if not key.isidentifier() or kind not in ('apfs', 'file', 'output', 'volume'):
            raise ValueError(f'invalid input {key}: {kind}')
        if kind == 'volume':
            own += [f'mkdir -p /in/{key}', f'mount -t apfs -o ro,vol={int(file)} /dev/vda /in/{key}']
            mounts.append(f'/in/{key}')
            continue
        device = f'/dev/vd{chr(ord("a") + len(disks))}'
        disks.append((file, kind == 'output'))
        if kind == 'apfs':
            lines += [f'mkdir -p /in/{key}', f'mount -t apfs -o ro {device} /in/{key}']
            mounts.append(f'/in/{key}')
        else:
            lines.append(f'export {key}={device}')
    lines += [f'mount -t apfs -o {"readwrite" if writable else "ro"},vol={int(volume)} /dev/vda /m', *own, 'cd /m', '(', script,
              ')', 'cd /', *(f'umount {m}' for m in reversed(mounts)), 'umount /m']
    return job(tools, name, '\n'.join(lines) + '\n', disks, log, ranges={0: window} if window else None, **options)


def q(value):
    return shlex.quote(str(value))
