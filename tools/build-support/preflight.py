#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Check, before `tools/build bundle` starts, everything the build would otherwise discover one step at a
time: host programs and libraries, Docker for a source build, KVM, disk space and the Apple inputs that only
the user can download. Every problem is listed at once."""
import ctypes
import ctypes.util
import hashlib
import os
from pathlib import Path
import platform
import runpy
import shutil
import subprocess
import sys
import tomllib

REPO = Path(__file__).resolve().parents[2]
GIB = 1 << 30
# A complete layout output measured 71 GiB; a prebuilt output needs ~35 GiB; a rebuilt bundle about 23 GiB.
FRESH_OUTPUT_GIB = 75
PREBUILT_OUTPUT_GIB = 35
BUNDLE_OUTPUT_GIB = 25
# The pinned build container image takes about 3 GB, plus its build layers.
DOCKER_GIB = 8

# (program, Debian/Ubuntu package, what calls it on the host, required_in_prebuilt)
PROGRAMS = [
    ('git', 'git', 'pinned source checkouts', False),
    ('patch', 'patch', 'source patch series', False),
    ('dpkg-deb', 'dpkg', 'pinned Ubuntu packages', True),
    ('zstd', 'zstd', 'prebuilt release archives', True),
    ('tar', 'tar', 'source archives and the APFS helper VM', True),
    ('xz', 'xz-utils', 'source archives', False),
    ('cpio', 'cpio', 'the APFS helper VM', True),
    ('make', 'make', 'APFS tools and module', False),
    ('cc', 'gcc', 'APFS tools (mkapfs, apfsck)', False),
    # The pinned guest kernel headers (pins/image-tools.lock.toml) set CC = gcc-13 for the APFS module.
    ('gcc-13', 'gcc-13', 'APFS module for the pinned helper kernel', False),
    ('file', 'file', 'APFS helper VM', True),
    ('qemu-system-x86_64', 'qemu-system-x86', 'APFS helper VM', True),
    ('mformat', 'mtools', 'install bundle ESP image', True),
    ('mmd', 'mtools', 'install bundle ESP image', True),
    ('mcopy', 'mtools', 'install bundle ESP image', True),
    ('unshare', 'util-linux', 'APFS image assembly', True),
]


def library(name):
    try:
        ctypes.CDLL(ctypes.util.find_library(name) or f'lib{name}.so.1')
        return True
    except OSError:
        return False


def free_gib(path):
    path = Path(path)
    while not path.exists():
        path = path.parent
    stat = os.statvfs(path)
    return stat.f_bavail * stat.f_frsize / GIB, path


def static_busybox():
    busybox = shutil.which('busybox')
    if busybox and shutil.which('file') and 'statically linked' in subprocess.run(['file', '-L', busybox], capture_output=True,
                                                          text=True).stdout:
        return busybox
    return None


def docker_problems(pin):
    if not shutil.which('docker'):
        return ['host: docker not found (every compiler of a source build runs in a pinned local container)']
    info = subprocess.run(['docker', 'info', '--format', '{{.DockerRootDir}}'], capture_output=True, text=True)
    if info.returncode:
        reason = (info.stderr.strip().splitlines() or ['no answer'])[-1]
        return [f'host: the Docker daemon is not usable by this user: {reason} '
                '(start it, or add the user to the docker group and log in again)']
    root = Path(info.stdout.strip().splitlines()[0]) if info.stdout.strip() else Path('/')
    image = subprocess.run(['docker', 'image', 'inspect', pin['container']['image']], capture_output=True).returncode == 0
    if not image and root.is_dir():
        space, where = free_gib(root)
        if space < DOCKER_GIB:
            return [f'disk: {where} (Docker) has {space:.0f} GiB free; the build image needs about {DOCKER_GIB} GiB']
    return []


def unshare_problems(userns_sysctl=Path('/proc/sys/kernel/apparmor_restrict_unprivileged_userns')):
    """Check whether unprivileged `unshare -r` works (blocked by default on Ubuntu 24.04 AppArmor)."""
    result = subprocess.run(['unshare', '-r', 'true'], capture_output=True, text=True)
    if result.returncode == 0:
        return []
    reason = ((result.stderr.strip() or result.stdout.strip()).splitlines() or ['exit ' + str(result.returncode)])[-1]
    hint = ''
    try:
        if userns_sysctl.read_text().strip() == '1':
            hint = ' (Ubuntu AppArmor restricts unprivileged user namespaces; set kernel.apparmor_restrict_unprivileged_userns=0)'
    except OSError:
        pass
    return [f'host: unshare -r failed ({reason}){hint} (APFS image assembly needs unprivileged user namespaces)']


def apple_members(output, inputs, pin):
    """The pinned Apple members this build still has to download."""
    lock = tomllib.loads((REPO / 'pins/apple.lock.toml').read_text())
    components = runpy.run_path(str(REPO / 'tools/build-support/volumes.py'))['COMPONENTS']
    version = pin['desktop_collection']['build']
    wanted = [(version, pin['desktop_collection']['member'], output / 'driver-inputs/apple')]
    for member in lock['member']:
        if member['source'] == version and member['component'] in components:
            wanted.append((version, member.get('plain', member['file']), output / 'desktop/volumes/apple'))
    return [name for build, name, cache in wanted
            if not (inputs / 'apple' / build / name).is_file() and not (cache / build / name).is_file()]


def check(output, inputs, pin, digest, *, prebuilt=False):
    problems = []
    if sys.platform != 'linux' or platform.machine() != 'x86_64':
        problems.append(f'host: x86_64 Linux is required; this is {sys.platform} {platform.machine()}')
    if sys.version_info < (3, 12):
        problems.append(f'host: Python 3.12 or newer is required; this is {platform.python_version()}')
    absent = {}
    for name, package, use, in_prebuilt in PROGRAMS:
        if prebuilt and not in_prebuilt:
            continue
        if not shutil.which(name):
            absent.setdefault((package, use), []).append(name)
    for (package, use), names in absent.items():
        problems.append(f'host: {", ".join(names)} not found ({use}; Debian/Ubuntu package {package})')
    if shutil.which('tar') and 'GNU tar' not in subprocess.run(['tar', '--version'], capture_output=True,
                                                               text=True).stdout:
        problems.append('host: tar is not GNU tar (the APFS helper VM copies it to keep owners and hard links)')
    busybox = static_busybox()
    if not busybox:
        problems.append('host: a statically linked busybox is needed (APFS helper VM; Debian/Ubuntu package '
                        'busybox-static)')
    if not prebuilt and shutil.which('cc') and subprocess.run(['cc', '-E', '-x', 'c', '-o', os.devnull, '-'],
                                                              input='#include <stdlib.h>\n',
                                                              capture_output=True, text=True).returncode:
        problems.append('host: the C compiler finds no C library headers (APFS tools; Debian/Ubuntu package '
                        'libc6-dev)')
    if not prebuilt and not library('elf'):
        problems.append('host: libelf.so.1 not found (objtool of the pinned helper kernel headers; '
                        'Debian/Ubuntu package libelf1t64 or libelf1)')
    if not library('lzfse'):
        problems.append('host: liblzfse not found (decompresses Apple\'s kernel collection for linking and decrypts '
                        'AEA members; Debian/Ubuntu package liblzfse1)')
    if not os.access('/dev/kvm', os.R_OK | os.W_OK):
        problems.append('host: /dev/kvm is missing or not readable and writable by this user (APFS helper VM; '
                        'enable virtualization and add the user to the kvm group)')
    if sys.platform == 'linux' and shutil.which('unshare'):
        problems += unshare_problems()

    downloads = apple_members(output, inputs, pin)
    if downloads:
        try:
            import cryptography  # noqa: F401  tools/fetch-inputs.py imports it before any Apple download
        except ImportError:
            problems.append(f'host: Python package cryptography not found (downloads {len(downloads)} Apple '
                            f'members such as {downloads[0]}; Debian/Ubuntu package python3-cryptography)')

    if not prebuilt:
        sdk_tool = f'tools/apple-sdk --inputs {inputs} XCODE.xip'
        kernel_built = (output / 'builder/out/k27/kernel.macho').is_file()
        for key, xcode in (('mac_sdk', '26.1'), *([] if kernel_built else [('sdk', '26.5')])):
            entry = pin[key]
            settings = inputs / entry['directory'] / 'SDKSettings.json'
            if not settings.is_file():
                problems.append(f'input: {entry["directory"]} missing from {inputs}: download Xcode {xcode} '
                                f'({entry["url"]}, Apple Developer sign-in) and run {sdk_tool}')
            elif digest(settings) != entry['settings_sha256']:
                problems.append(f'input: {settings} is not the one of Xcode {xcode} (SHA-256 differs from '
                                'pins/kernel-build.lock.toml); move it away and run ' + sdk_tool)
        if not kernel_built:
            kdk = pin['kdk']
            path = inputs / kdk['filename']
            if not path.is_file():
                problems.append(f'input: {kdk["filename"]} missing from {inputs}: download {kdk["url"]} '
                                '(Apple Developer sign-in) and put the .dmg there unchanged')
            elif digest(path) != kdk['sha256']:
                problems.append(f'input: {path} differs from the pinned SHA-256 {kdk["sha256"]}; download it again')

    recipe = hashlib.sha256((REPO / 'tools/build-support/Dockerfile').read_bytes()).hexdigest()[:16]
    if not pin['container']['image'].endswith(':' + recipe):
        problems.append(f'project: pins/kernel-build.lock.toml [container] image must end in :{recipe}, '
                        'the start of the SHA-256 of tools/build-support/Dockerfile')
    if not prebuilt:
        problems += docker_problems(pin)

    fresh_gib = PREBUILT_OUTPUT_GIB if prebuilt else FRESH_OUTPUT_GIB
    needed = BUNDLE_OUTPUT_GIB if (output / 'desktop/volumes/disk.img').is_file() else fresh_gib
    space, where = free_gib(output)
    if space < needed:
        problems.append(f'disk: {where} has {space:.0f} GiB free; this build needs about {needed} GiB')
    return problems
