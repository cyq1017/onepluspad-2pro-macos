#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline acceptance of the installer on the tablet: the local backend over partition files and a scratch sysfs, the
four transactions against the host route's writes, a stop after every write, and the interface protocol."""
import base64
import contextlib
import copy
from dataclasses import replace
import io
import json
import os
from pathlib import Path
import re
import runpy
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import tomllib
import types
import unittest
from unittest import mock

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools/installer'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import main  # noqa: E402
import setup_server as setup  # noqa: E402
import tablet  # noqa: E402
import test_install as host  # noqa: E402
from layout import CFG, LAYOUT_SYSTEMS, MACOS_NAME, parse, shares  # noqa: E402
from sparse import BLOCK, MAGIC, write as sparse_write  # noqa: E402
from transport import LocalFastboot, LocalSerial  # noqa: E402
sys.path.insert(0, str(REPO / 'image'))
import seed_settings  # noqa: E402

HOOK = host.HOOK
# The installed macOS of these tests: its System volume, its program records, and the release's pin for it.
SYSTEM = 'A1F403C5-3F35-493E-9265-223E2549ECF9'
RECORDS = [dict(path='/image/OS/sbin/launchd', cpu=1, subtype=2, filetype=2, hash_type=2, cdhash='11')]
MACOS = dict(macos='27.3 (26C62)', root_code_sha256=tablet.macos_release.system_code(RECORDS))
PREBOOT = 'E1E30F61-F6D6-4E1E-9F2D-1D3E5A0B9C11'
# The macOS after it.
NEXT_SYSTEM = 'B' * 8 + SYSTEM[8:]
NEXT_RECORDS = [dict(RECORDS[0], cdhash='22')]
NEXT = dict(macos='27.3.1 (26C91)', root_code_sha256=tablet.macos_release.system_code(NEXT_RECORDS))
ASSEMBLY = runpy.run_path(str(tablet.ASSEMBLY))
OWN = 'rdinit=/init erhai.installer=1 erhai.initrd_sha256=' + 'a1' * 32
ABL = OWN + (' oplusboot.prjname=24926 oplusboot.serialno=FIXTURE androidboot.serialno=FIXTURE '
             'androidboot.slot_suffix=_a androidboot.vbmeta.device_state=unlocked')
UEFI = OWN + ' console=tty0'
# The menu's copy of ABL's arguments (12-20, the tablet): oplusboot ones only, no androidboot.
MENU_ABL = ('oplusboot.mode=normal oplusboot.prjname=24926 oplusboot.rpmb_enabled=1 oplusboot.secure_type=0 '
            'oplusboot.serialno=FIXTURE oplusboot.verifiedbootstate=orange')
# boot_a and boot_b on the tablet: sde12 and sde48, GPT attributes as read there (boot_a active, boot_b unbootable).
BOOT_PARTN = {'boot_a': 12, 'boot_b': 48}
BOOT_FLAGS = {12: '003F000000000000', 48: '0082000000000000'}
VERSION_PROPS = {'com.android.build.boot.os_version': '15.0.0', 'com.android.build.boot.security_patch': '2026-11-01'}
# The header of the menu the assembly makes.
MENU_TITLE = 'Assembled Pad'
RECORDING = os.environ.get('ERHAI_PROTOCOL_RECORDING')
# The installer environment these tests run in, and where the ESP keeps it.
OWN_ENV = {name: b'installer ' + name.encode() for name in tablet.ENV[:3]} | dict(cmdline=OWN.encode())
OWN_DIR = tablet.DIR + '/0.16.0-a1a1a1a1'


def released_env(image):
    """The environment in a release's IMAGE (b'installer-vX.Y.Z', or an update package's with a header)."""
    return {name: image + b' ' + name.encode() for name in tablet.ENV[:3]} | dict(
        cmdline=image[64:576].split(b'\0')[0] or b'erhai.installer=1 erhai.initrd_sha256=' + host.sha(image).encode())


class Stop(Exception):
    """A reset of the tablet."""


class Tablet:
    """A tablet's storage and kernel interfaces as files under ROOT: partitions in dev/, linked as init does, their names in
    sys/class/block, each ESP's files in espfs/<device>, mounted by a symlink at tablet.ESP_MOUNT."""

    def __init__(self, root, table, boot, aux):
        self.root = Path(root)
        self.table = table
        self.events = []
        self.mark_report = 'boot_a marked'
        self.failed_starts = 0   # what the boot guard counts
        self.slots = host.slots_line(aux[1])
        self.archive = None    # Android's boot images as Ubuntu's switcher keeps them in linux_rootfs
        self.free = [48]       # the free runs of the macOS container, GiB
        self.at_commit = None  # the ESP as another macOS is committed
        self.checked = []      # the partitions fsck.fat ran on
        self.kernel_log = ''
        self.cut = None        # what the power goes at: a step of the system's, or how many ESP files have their names
        for path in ('run', 'proc', 'sys/firmware', 'dev/disk/by-partlabel', 'espfs'):
            (self.root / path).mkdir(parents=True, exist_ok=True)
        (self.root / 'etc').mkdir()
        (self.root / 'etc/erhai-installer.json').write_text(
            '{"version": "0.16.0", "url": "https://release.example/installer.img"}')
        (self.root / 'proc/cmdline').write_text(ABL + '\n')
        (self.root / 'run/erhai').mkdir()
        tool = self.root / main.isc_volumes.TOOL.lstrip('/')
        tool.parent.mkdir(parents=True)
        tool.touch()
        (self.root / 'run/erhai/abl-cmdline').write_text(ABL + '\n')
        (self.root / 'proc/meminfo').write_text('MemTotal:       11706016 kB\n')
        (self.root / 'sys/firmware/fdt').write_bytes(host.FDT_12)
        self.power(80, False)
        for name, data in [('boot_a', boot), ('init_boot_a', aux[0]), ('vendor_boot_a', aux[1])]:
            (self.root / 'dev/disk/by-partlabel' / name).write_bytes(data)
        for number in range(1, 129):
            (self.root / f'{CFG["disk"]}{number}'.lstrip('/')).symlink_to(f'../sda{number}')
        self.sysfs()

    def macos(self):
        return self.root / f'dev/sda{self.table.part(MACOS_NAME).number}'

    def esp(self):
        store = self.root / 'espfs' / f'sda{self.table.part("macos_esp").number}'
        return {p.relative_to(store).as_posix(): p.read_bytes() for p in sorted(store.rglob('*')) if p.is_file()}

    def power(self, capacity, online):
        battery = self.root / 'sys/class/power_supply/battery'
        usb = self.root / 'sys/class/power_supply/usb'
        for path in (battery, usb):
            path.mkdir(parents=True, exist_ok=True)
        (battery / 'type').write_text('Battery\n')
        (battery / 'capacity').write_text(f'{capacity}\n')
        (battery / 'status').write_text('Discharging\n')
        (usb / 'type').write_text('USB\n')
        (usb / 'online').write_text('1\n' if online else '0\n')

    def sysfs(self):
        """What the kernel shows after reading the table: one block device per partition."""
        block = self.root / 'sys/class/block'
        shutil.rmtree(block, ignore_errors=True)
        for p in self.table.parts:
            node = block / f'sda{p.number}'
            node.mkdir(parents=True)
            (node / 'uevent').write_text(f'MAJOR=8\nMINOR={p.number}\nDEVNAME=sda{p.number}\nDEVTYPE=partition\n'
                                         f'PARTN={p.number}\nPARTNAME={p.name}\n')
            (node / 'size').write_text(f'{p.size // 512}\n')
            device = self.root / f'dev/sda{p.number}'
            if p.name in ('macos_esp', 'macos_nvram', MACOS_NAME, 'linux_rootfs', 'linux_data'):
                with device.open('ab') as stream:
                    stream.truncate(min(p.size, 64 << 20))
        for name in main.TRIPLET:
            node = block / name
            node.mkdir()
            number = BOOT_PARTN.get(name)
            dev = f'sde{number}' if number else f'disk/by-partlabel/{name}'
            (node / 'uevent').write_text(f'DEVNAME={dev}\n' + (f'PARTN={number}\n' if number else '') + f'PARTNAME={name}\n')
            (node / 'size').write_text(f'{(self.root / "dev/disk/by-partlabel" / name).stat().st_size // 512}\n')
            if number and not (self.root / 'dev' / dev).exists():
                (self.root / 'dev' / dev).symlink_to(f'disk/by-partlabel/{name}')
        node = block / 'boot_b'
        node.mkdir()
        (node / 'uevent').write_text(f'DEVNAME=sde{BOOT_PARTN["boot_b"]}\nPARTN={BOOT_PARTN["boot_b"]}\nPARTNAME=boot_b\n')

    def name(self, device):
        number = int(re.fullmatch(rf'(?:/dev/sda|{CFG["disk"]})(\d+)', device)[1])
        return next(p.name for p in self.table.parts if p.number == number)


class FakeShell(LocalSerial):
    """The installer's shell commands, done on the files of a Tablet."""

    def __init__(self, tablet):
        super().__init__(tablet.root)
        self.tablet = tablet
        self.commands = []

    def run(self, command, timeout=600, label=None, data=None, quiet=False):
        self.commands.append(command)
        env = re.fullmatch(r'if erhai-self-image (\S+); then echo present; fi', command)
        if env:
            held = all((Path(env[1]) / name).is_file() and (Path(env[1]) / name).read_bytes() == data
                       for name, data in OWN_ENV.items())
            return 'present' if held else ''
        test = re.fullmatch(r'if \[ -f (\S+) \]; then echo present; fi', command)
        if test:
            return 'present' if self.path(test[1]).is_file() else ''
        out = []
        for part in re.split(r'\s*(?:;|&&)\s*', command):
            if part:
                out.append(self.simple(part, data))
        return '\n'.join(o for o in out if o).strip()

    def esp_store(self, device):
        return self.root / 'espfs' / self.path(device).resolve().name

    def simple(self, command, data):
        t = self.tablet
        words = shlex.split(command)
        if words[0] == 'then':
            words = words[1:]
            command = shlex.join(words)
        if command == 'installer-device inspect':
            words_ = t.root.joinpath('proc/cmdline').read_text().strip()
            mounted = f'{CFG["disk"]}1 {tablet.ESP_MOUNT} vfat rw 0 0\n' if self.path(tablet.ESP_MOUNT).is_symlink() else ''
            return (f'MODEL=OnePlus Pad 2 Pro\nCMDLINE={words_}\nSECTOR=4096\n{t.slots}\nTABLE\n' + host.captured(t.table) +
                    '\nMOUNTS\nproc /proc proc rw 0 0\n' + mounted)
        if command == 'installer-device boot-info':
            return '\n'.join(f'{n} {len(self.read(n))}\n{host.sha(self.read(n))}  /dev/disk/by-partlabel/{n}'
                             for n in main.TRIPLET + main.BOOTLOADER if (t.root / 'dev/disk/by-partlabel' / n).is_file())
        if command == 'installer-device android-archive':
            if not t.archive:
                raise RuntimeError(f'mount: mounting {CFG["disk"]}16 on /run/linux failed: Invalid argument')
            for name, data in t.archive.items():
                path = self.path(f'/run/linux/var/lib/erhai/switch/android/{name.removesuffix("_a")}.img')
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
            return ''
        if command == 'installer-device sensors':
            (self.root / 'run/sensors').mkdir(parents=True, exist_ok=True)
            (self.root / 'run/sensors/persist.tar').write_bytes(host.registry_tar())
            return host.SOCINFO
        if command == 'installer-device version':
            esp = self.esp_store(f'{CFG["disk"]}{t.table.part("macos_esp").number}') / 'EFI/DARWIN/VERSION'
            return esp.read_text() if esp.is_file() else 'unknown'
        if words[0] == 'installer-device' and words[1] == 'set-next-boot':
            t.events.append(('next-boot', words[2]))
            return ''
        if command == 'installer-device clear-guard':
            t.failed_starts = 0
            return ''
        if command == 'installer-device check-default-boot':
            guard = host.guard_record(1, boot_bin=t.failed_starts) + bytes(64)
            return f'GUARD_B64={base64.b64encode(guard).decode()}\nCONSOLE\n'
        if words[:2] == ['installer-device', 'write-table']:
            fake = host.FakeSerial(t.table, b'')
            fake.run(command)
            before, t.table = t.table, fake.table
            for p in before.parts:
                if any((p.first, p.last) == (q.first, q.last) for q in t.table.parts):
                    continue
                if p.name == 'macos_esp':
                    shutil.rmtree(self.root / f'espfs/sda{p.number}')
                if p.name == 'linux_rootfs':
                    t.archive = None
            t.sysfs()
            t.events.append(('table', 'gpt'))
            return ''
        if words[:2] == ['python3', main.boot_slot.TOOL]:
            t.events.append(('mark-boot', t.name(words[2])))
            return t.mark_report
        if words[:2] == ['python3', main.isc_volumes.TOOL]:
            t.events.append(('isc',))
            return ''
        if words[0] in ('sync', 'mkdir') and words[-1] == tablet.ESP_MOUNT:
            if not self.path(tablet.ESP_MOUNT).is_symlink():
                self.path(tablet.ESP_MOUNT).mkdir(parents=True, exist_ok=True)
            return ''
        if words[0] == 'sync':
            return ''
        if words[0] == 'blockdev':
            if len(words) != 3:   # BusyBox's takes one device
                raise RuntimeError('Usage: blockdev OPTION BLOCKDEV')
            return ''
        if words[0] == 'blkdiscard':
            t.events.append(('erase', t.name(words[1])))
            if t.name(words[1]) == 'linux_rootfs':
                t.archive = None
            return ''
        if words[:2] == ['resize2fs', '-P']:
            return f'Estimated minimum size of the filesystem: {t.ext4_least}'
        if words[:2] == ['installer-device', 'shrink-ext4']:
            t.events.append(('shrink', t.name(words[2]), words[3]))
            return ''
        if words[0] == 'fsck.fat':
            if self.path(tablet.ESP_MOUNT).is_symlink():
                raise AssertionError('fsck.fat on a mounted file system')
            t.checked.append(t.name(words[2]))
            return ''
        if words[0] == 'dmesg':
            return t.kernel_log
        if words[0] == '[':   # || insmod
            return ''
        if words[0] == 'mount':
            data = '/dev/loop-of-data' in words
            assert not data or words[1:5] == ['-t', 'apfs', '-o', 'ro,vol=1'], words
            store = self.root / 'data' if data else self.esp_store(words[-2])
            if not store.is_dir():
                raise RuntimeError(f'mount: {words[-2]}: wrong fs type')
            point = self.root / words[-1].lstrip('/')
            if point.is_dir() and not point.is_symlink():
                point.rmdir()
            point.symlink_to(store)
            return ''
        if words[0] == 'umount':
            point = self.root / words[-1].lstrip('/')
            if point.is_symlink():
                point.unlink()
            return ''
        if words[0] == 'mkfs.fat':
            store = self.esp_store(words[-1])
            shutil.rmtree(store, ignore_errors=True)
            store.mkdir()
            t.format_command = words
            t.events.append(('format', t.name(words[-1]), words[words.index('-h') + 1]))
            return ''
        if words[0] == 'sgdisk' and words[1] == '-i' and words[3] == '/dev/sde':
            return f"Partition GUID code: X\nAttribute flags: {BOOT_FLAGS[int(words[2])]}\n"
        if words[0] == 'sgdisk':
            if words[1].startswith('--backup='):
                self.path(words[1].split('=', 1)[1]).write_bytes(host.captured(t.table).encode())
            elif words[1] == '--verify':
                return 'No problems found. 1230 free sectors available.'
            return ''
        if words[0] == 'cat':
            return self.read(words[1]).decode()
        if words[0] == 'sha256sum':
            return host.sha(self.read(words[1])) + '  ' + words[1]
        if words[0] == 'if' and '-f' in words:
            return 'present' if self.path(words[words.index('-f') + 1].rstrip(']').strip()).is_file() else ''
        if words[0] in ('then', 'fi') or command.startswith('if grep'):
            return ''
        if words[0] == 'cp':
            shutil.copyfile(self.path(words[1]), self.path(words[2]))
            return ''
        if words[0] == 'mv':
            if isinstance(t.cut, int):
                if not t.cut:
                    raise Stop
                t.cut -= 1
            self.path(words[1]).replace(self.path(words[2]))
            return ''
        if words[0] == 'rm':
            for name in words[2:]:
                self.path(name).unlink(missing_ok=True)
            return ''
        if words[0] == 'mkdir':
            for name in words[2:]:
                self.path(name).mkdir(parents=True, exist_ok=True)
            return ''
        if words[0] == 'erhai-self-image' and words[2] == '--from':
            raw = Path(words[3]).read_bytes()
            if raw != b'installer.img' and '--any' not in words:
                raise RuntimeError('downloaded installer.img: Image differs from the running environment')
            Path(words[1]).mkdir(parents=True, exist_ok=True)
            for name, data in (released_env(raw) if '--any' in words else OWN_ENV).items():
                (Path(words[1]) / name).write_bytes(data)
            return ''
        raise AssertionError('Unexpected command: ' + command)

    def read(self, name):
        name = name.removeprefix('/dev/disk/by-partlabel/')
        if name in main.TRIPLET + main.BOOTLOADER:
            return (self.root / 'dev/disk/by-partlabel' / name).read_bytes()
        return self.path(name).read_bytes()


@contextlib.contextmanager
def power_cut(at):
    """The power goes at the AT-th thing done to the ESP: a file half written, or a rename, a removal or a sync not done."""
    left = [at]

    def cutting(real, half=None):
        def call(*args, **kwargs):
            left[0] -= 1
            if left[0] <= 0:
                if half and not left[0]:
                    half(*args)
                raise Stop
            return real(*args, **kwargs)
        return call

    def half(src, dst, length=0):
        data = src.read()
        dst.write(data[:len(data) // 2])
    run = FakeShell.run

    def shell(channel, command, *args, **kwargs):
        return (cutting(run) if command == 'sync' else run)(channel, command, *args, **kwargs)
    with mock.patch.object(shutil, 'copyfileobj', cutting(shutil.copyfileobj, half)), \
            mock.patch.object(shutil, 'rmtree', cutting(shutil.rmtree)), \
            mock.patch.object(Path, 'replace', cutting(Path.replace)), \
            mock.patch.object(Path, 'unlink', cutting(Path.unlink)), mock.patch.object(FakeShell, 'run', shell):
        yield left


class FakeSystem:
    """system_disk.SystemUpdate over a Tablet's macos partition, whose block COMMIT names a System volume put there since the
    installation."""
    COMMIT, DATA = 900, 500
    xid = 7

    def __init__(self, read, pages, record=None, disk=None, held=()):
        self.tablet, self.disk = read.__self__.channel.tablet, disk
        if not any(read([0])[0]):   # as Store: assemble() clears the header first and writes it last
            raise ValueError('the macos partition holds no installed system disk')
        self.installed = {0: read([self.COMMIT])[self.COMMIT].rstrip(b'\0').decode() or SYSTEM, 2: PREBOOT}
        self.new = record and tablet.system_disk.system_volumes(record)

    def system(self, volumes):
        return volumes

    def differs(self):
        return self.new is not None and self.new != self.installed

    def isc_missing(self):
        return ()

    def free_runs(self):
        return [(1000 * i, size * main.GIB // BLOCK) for i, size in enumerate(self.tablet.free, 1)]

    def set_aside(self, sizes):
        room = sum(size // 24 for size in self.tablet.free) >= len(sizes)
        return [(1000 * i, size // BLOCK) for i, size in enumerate(sizes, 1)] if room else None

    def replace(self):
        page = lambda text: text.ljust(BLOCK, b'\0')   # noqa: E731
        steps = dict(pages=[(self.DATA, page(b'new'))], bitmap=[(1, page(b'bits'))],
                     commit=[(self.COMMIT, page(self.new[0].encode()))], copy=[(2, page(b'copy'))])

        def blocks(step):
            if step == 'commit':
                self.tablet.at_commit = self.tablet.esp()
            self.tablet.events.append(('system', step))
            if self.tablet.cut == step:
                raise Stop
            yield from steps[step]
        return dict(installed=self.installed, new=self.new, xid=(7, 8), metadata_blocks=1, data_blocks=0, freed_blocks=1,
                    preboot_writers=['apfs']), types.SimpleNamespace(
                        STEPS=('pages', 'bitmap', 'commit', 'copy'), pages=1, bitmap=[1], blocks=blocks,
                        check=([1, self.DATA], host.sha(page(b'bits') + page(b'new'))))


class RecordingFastboot(LocalFastboot):
    def flash(self, name, path):
        self.shell.tablet.events.append(('flash', name))
        super().flash(name, path)

    def run(self, *args):
        if args[0] == 'reboot':
            self.shell.tablet.events.append(('reboot',))
        return super().run(*args)


class FakeAssembly:
    """The assembly's entry points, writing a recognisable system disk and the ESP files a bundle carries."""

    def __init__(self, root, fixtures, tablet_):
        self.root = Path(root)
        self.fixtures = fixtures
        self.tablet = tablet_
        self.recipes = []
        self.network = True

    def outputs(self, layout, version='0.16.0', macos=MACOS, system=SYSTEM, records=RECORDS):
        out = self.root / 'outputs'
        shutil.rmtree(out, ignore_errors=True)
        esp = out / 'esp'
        for rel, data in [('EFI/DARWIN/BOOT.BIN', b'payload ' + version.encode()),
                          ('EFI/DARWIN/VERSION', json.dumps(dict(macos, version=version, disk_bytes=1)).encode()),
                          (main.SCAN + '/disk.json', json.dumps(dict(main=dict(volumes=[
                              dict(index=0, role=1, uuid=system), dict(index=2, role=16, uuid=PREBOOT)]))).encode()),
                          (main.SCAN + '/root-inventory.json', json.dumps(dict(records=records)).encode()),
                          (main.SCAN + '/recipe.toml', b'locale = "zh_CN"'),
                          ('EFI/UniXNU/UniXNU.efi', b'unixnu ' + version.encode()),
                          (main.MENU, main.menu_config.generate_unixnu_toml(LAYOUT_SYSTEMS[layout], title=MENU_TITLE).encode()),
                          ('EFI/BOOT/BOOTAA64.EFI', b'loader')] + (
                [('EFI/UniXNU/Ext4Dxe.efi', b'ext4 ' + version.encode())] if 'linux' in LAYOUT_SYSTEMS[layout] else []):
            (esp / rel).parent.mkdir(parents=True, exist_ok=True)
            (esp / rel).write_bytes(data)
        (out / 'stage0.bin').write_bytes(self.fixtures.stage0_bytes)
        (out / 'uefi-esp.img').write_bytes(self.fixtures.uefi_esp_bytes)
        return out, esp

    def download(self, url, destination, progress, check):
        assert url == 'https://release.example/installer.img', url
        if not self.network:
            raise OSError('installer.img: the download keeps failing')
        Path(destination).write_bytes(b'installer.img')
        progress.add(len(b'installer.img'))
        check(destination)
        self.tablet.events.append(('download', 'installer.img'))
        return destination

    def assemble(self, device, layout, recipe, downloads, progress, model, product, prebuilt_source=None, out=None):
        assert (model, product) == ('opd2413', 'OnePlus Pad 2 Pro'), (model, product)
        assert recipe.stat().st_mode & 0o777 == 0o600
        self.recipes.append(Path(recipe).read_text())
        progress('download', 1 << 20, 2 << 20)
        progress('download', 2 << 20, 2 << 20)
        progress('assemble', 0, 9)
        progress('assemble', 9, 9)
        with (self.tablet.root / device.lstrip('/')).open('r+b') as disk:
            disk.seek(BLOCK)
            disk.write(b'system disk pages')
            disk.seek(0)
            disk.write(b'store header')
        self.tablet.events.append(('assemble', self.tablet.name(device)))
        out, esp = self.outputs(layout)
        return dict(esp=esp, files=dict(stage0=out / 'stage0.bin', uefi_esp=out / 'uefi-esp.img'))

    def assemble_beside(self, device, place, layout, recipe, downloads, progress, model, product, prebuilt_source=None, out=None):
        assert model == 'opd2413' and self.tablet.name(device) == MACOS_NAME
        assert place['checkpoint'] == FakeSystem.xid and place['disk'][1] == place['scratch'][1] == 24 << 30, place
        self.recipes.append(recipe and Path(recipe).read_text())
        self.tablet.events.append(('assemble', 'beside'))
        progress('download', 1 << 20, 1 << 20)
        progress('assemble', 5, 8)
        out, esp = self.outputs(layout, '0.17.0', NEXT, NEXT_SYSTEM, NEXT_RECORDS)
        return dict(esp=esp, files=dict(stage0=out / 'stage0.bin', uefi_esp=out / 'uefi-esp.img'), stats={},
                    layout=json.loads((esp / main.SCAN / 'disk.json').read_text()))

    def update(self, esp, layout, downloads, progress, model, product, prebuilt_source=None, out=None):
        assert (model, product) == ('opd2413', 'OnePlus Pad 2 Pro'), (model, product)
        progress('download', 1 << 20, 1 << 20)
        inventory = json.loads((esp / main.SCAN / 'root-inventory.json').read_text())['records']
        out, tree = self.outputs(layout, '0.17.0', MACOS if inventory == RECORDS else NEXT)
        files = dict(payload=tree / 'EFI/DARWIN/BOOT.BIN', version=tree / 'EFI/DARWIN/VERSION',
                     uni_xnu_efi=tree / 'EFI/UniXNU/UniXNU.efi', stage0=out / 'stage0.bin', uefi_esp=out / 'uefi-esp.img')
        if 'linux' in LAYOUT_SYSTEMS[layout]:
            files['ext4_dxe'] = tree / 'EFI/UniXNU/Ext4Dxe.efi'
        return dict(files=files)

    def loop(self, *args, **kwargs):
        raise OSError('no update package')

    def preflight(self):
        pass

    def __getitem__(self, name):
        return getattr(self, name, None) or ASSEMBLY[name]


class ShownSteps(setup.Server):
    """The setup server's side of one transaction: the progress it computes and the messages it sends."""

    def __init__(self, app, change=None):
        self.sent = []
        super().__init__(lambda line: self.sent.append(json.loads(line)), mark=lambda: None)
        self.probe, self.esp, self.mode, self.change = app, {}, app.mode, change
        self.progress = self.new_progress()

    def check(self, case):
        """Every step the transaction names is one the interface shows, and none goes back."""
        named = [line.split('STEP ')[1] for line in self.log.text().splitlines() if 'STEP ' in line]
        case.assertLessEqual(set(named), set(self.progress.steps))
        order = ['pending', 'active', 'done']
        for shown in zip(*([order.index(s['state']) for s in m['steps']] for m in self.sent)):
            case.assertEqual(list(shown), sorted(shown), self.mode)


class TabletFlows(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        host.Acceptance.setUpClass()
        cls.fx = host.Acceptance
        cls.aux = (host.sealed_boot(b'init_boot_a', host.AUX_BYTES), host.sealed_boot(b'vendor_boot_a', host.AUX_BYTES))
        # The stock boot_a carries the boot version ABL checks, which the written boot_a keeps.
        cls.android_boot = host.sealed_android(cls.fx.android_kernel, VERSION_PROPS)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name)
        self.log = io.StringIO()
        self.release(MACOS)
        patched = mock.patch.object(tablet.system_disk, 'SystemUpdate', FakeSystem)
        patched.start()
        self.addCleanup(patched.stop)

    def release(self, macos):
        """The macOS of the version that runs."""
        patched = mock.patch.object(tablet.macos_release, 'release', lambda: macos)
        patched.start()
        self.addCleanup(patched.stop)

    def tablet(self, table=None, boot=None, name='tablet'):
        t = Tablet(self.dir / name, table or host.stock_table(), boot or self.android_boot, self.aux)
        t.assembly = FakeAssembly(self.dir / (name + '-assembly'), self.fx, t)
        return t

    def installer(self, t, mode, layout=None, region='zh_CN', events=None, run=0, account=None, sizes=None):
        shell = FakeShell(t)
        app = tablet.TabletInstaller(mode, layout=layout, region=region, shell=shell,
                                     fastboot=RecordingFastboot(shell, CFG['disk']),
                                     work=self.dir / f'work-{t.root.name}-{mode}-{run}', events=events,
                                     assembly=t.assembly, board_toml=self.fx.board_toml,
                                     gop_toml=self.fx.gop_toml, account=account, sizes=sizes)
        return app

    def run_installer(self, app, change=None):
        shown = app.events = ShownSteps(app, change)
        with contextlib.redirect_stdout(self.log):
            app.run()
        shown.check(self)

    def esp_files(self, t):
        return t.esp()

    def boot_a(self, t):
        return (t.root / 'dev/disk/by-partlabel/boot_a').read_bytes()

    def check_installed(self, t, layout, **sizes):
        files = self.esp_files(t)
        for rel in ('EFI/DARWIN/BOOT.BIN', 'EFI/DARWIN/VERSION', 'EFI/UniXNU/UniXNU.efi', main.identity.FILE,
                    'EFI/DARWIN/erhai-sensors.pack', main.MENU, tablet.BACKUP + '/backup.json',
                    tablet.BACKUP + '/android/boot_a.img', *(f'{OWN_DIR}/{name}' for name in tablet.ENV)):
            self.assertIn(rel, files)
        self.assertNotIn(tablet.STATE, files)
        self.assertEqual(t.failed_starts, 0)
        main.identity.unpack(files[main.identity.FILE])
        menu = files[main.MENU].decode()
        self.assertEqual(main.menu_config.parse_unixnu_toml(menu)['title'], MENU_TITLE)
        self.assertIn('id = "installer"', menu)
        self.assertIn(f'args_file = "/{OWN_DIR}/cmdline"', menu)
        self.assertEqual(len(tomllib.loads(menu)['entry']), len(LAYOUT_SYSTEMS[layout]) + 4)
        self.assertIn(json.loads(files[tablet.BACKUP + '/backup.json'])['android_source'],
                      ('current-stock-layout', 'earlier-backup', 'erhai-switch-android-archive'))
        self.assertEqual(files[tablet.BACKUP + '/android/boot_a.img'], self.android_boot)
        boot = self.boot_a(t)
        hooked = HOOK['inspect_hooked_boot'](boot)
        self.assertIsNotNone(hooked)
        self.assertEqual(hooked['have_android'], 'android' in LAYOUT_SYSTEMS[layout])
        props = HOOK['parse_avb_footer'](boot)['props']
        for key, value in VERSION_PROPS.items():
            self.assertEqual(props[key], value)
        self.assertEqual(t.table, parse(host.captured(t.table)))
        self.assertEqual(main.validate(t.table), 'linux-macos' if 'linux' in layout else 'macos')
        self.assertLessEqual(sizes.items(), shares(t.table, layout).items())

    def host_writes(self, layout):
        """The partitions the host route writes for a fresh installation, in order (test_install's fakes)."""
        case = host.Acceptance('test_execute_switch')
        case.setUp()
        try:
            app = case.app('install', apply=True, layout=layout)
            timeline = []
            channel_run, fb_run = app.channel.run, app.fb.run

            def on_channel(command, **kwargs):
                if command.startswith('installer-device write-table '):
                    timeline.append('gpt')
                elif 'mount -t vfat -w' in command:
                    timeline.append('macos_esp')
                return channel_run(command, **kwargs)

            def on_fastboot(*args):
                args = tuple(map(str, args))
                if 'flash' in args:
                    timeline.append(args[-2])
                elif args[0] == 'erase':
                    timeline.append(args[1])
                elif args[0] == 'boot' and main.STAGE0_META_MAGIC in Path(args[1]).read_bytes():
                    timeline.append('trial')
                return fb_run(*args)
            app.channel.run, app.fb.run = on_channel, on_fastboot
            with contextlib.redirect_stdout(io.StringIO()):
                app.connect()
                app.install()
        finally:
            case.doCleanups()
        return collapse(timeline)

    def tablet_writes(self, t):
        names = {('table', 'gpt'): 'gpt', ('format', 'macos_esp'): 'macos_esp'}
        timeline = []
        for event in t.events:
            if event[0] in ('erase', 'flash', 'assemble'):
                timeline.append(event[1])
            elif event[:2] in names:
                timeline.append(names[event[:2]])
            elif event[0] == 'esp-files':
                timeline.append('macos_esp')
        return collapse(timeline)

    def install(self, layout, t=None, events=None):
        t = t or self.tablet()
        app = self.installer(t, 'install', layout, events=events)
        put = app.put

        def recording_put(root, rel, source):
            if not rel.startswith(tablet.DIR):
                t.events.append(('esp-files',))
            put(root, rel, source)
        app.put = recording_put
        self.run_installer(app)
        return t, app

    def test_install_writes_as_the_host_route_with_the_documented_differences(self):
        for layout in LAYOUT_SYSTEMS:
            with self.subTest(layout=layout):
                t, app = self.install(layout, self.tablet(name='t-' + layout))
                self.check_installed(t, layout)
                hosted = self.host_writes(layout)
                # INST1: no parked installer before the GPT changes and no trial boot (its menu writes go with it);
                # the ESP is formatted right after the GPT, for the backup and the resume state; its files follow the
                # in-place assembly that makes them. The Linux partitions are erased and left empty for Ubuntu.
                expected = [w for w in hosted[1:] if w != 'trial']
                expected = collapse([w for w in expected if w != 'macos_esp'][:1] + ['macos_esp'] +
                                    [w for w in expected[1:] if w != 'macos_esp'])
                at = expected.index(MACOS_NAME) + 1
                expected[at:at] = ['macos_esp']
                if 'linux' in LAYOUT_SYSTEMS[layout]:
                    at = expected.index('macos_nvram')
                    expected[at:at] = ['linux_rootfs', 'linux_data']
                self.assertEqual(hosted[0], 'boot_a')
                self.assertEqual(self.tablet_writes(t), expected)
                self.assertEqual(t.events[-3:], [('flash', 'boot_a'), ('mark-boot', 'macos_esp'), ('reboot',)])
                esp = t.table.part('macos_esp')
                self.assertEqual(t.format_command, [
                    'mkfs.fat', '-F', '32', '-S', '4096', '-s', '1', '-g', '1/1',
                    '-h', str(esp.first), '-n', 'MACOS_ESP', f'{CFG["disk"]}{esp.number}',
                ])

    def test_region_sets_language_and_time_zone(self):
        t, _ = self.install('android-macos', self.tablet(), events=None)
        self.assertIn('language = "zh-Hans"', t.assembly.recipes[0])
        self.assertIn('time_zone = "Asia/Shanghai"', t.assembly.recipes[0])
        self.assertIn('user = "erhai"', t.assembly.recipes[0])
        for region, (language, locale, zone) in tablet.REGIONS.items():
            text = tablet.recipe(region)
            self.assertIn(f'locale = "{locale}"', text)
            self.assertEqual(seed_settings.localization(tomllib.loads(text)['settings'])[1], locale)

    def stop_after(self, app, key):
        """Run APP and reset the tablet once it has done the action KEY."""
        run_actions = app.run_actions

        def stopping(actions, handlers):
            operation, target = key.split(':')

            def call(name):
                handlers[operation](name)
                if name == target:
                    raise Stop()
            run_actions(actions, {**handlers, operation: call})
        app.run_actions = stopping
        with self.assertRaises(Stop), contextlib.redirect_stdout(self.log):
            app.run()
        app.channel.tablet.failed_starts = 2   # of the macOS it left

    def test_a_stop_after_every_write_resumes(self):
        layout = 'android-linux-macos'
        reference, _ = self.install(layout, self.tablet(name='reference'))
        app = self.installer(self.tablet(name='probe'), 'install', layout)
        order = []
        def record(actions, handlers):
            order.extend(op + ':' + name for _, op, name in actions)
            raise Stop()
        app.run_actions = record
        with self.assertRaises(Stop), contextlib.redirect_stdout(self.log):
            app.run()
        keys = order
        self.assertEqual(keys, ['table:gpt', 'format:macos_esp', 'erase:userdata', 'erase:metadata'] +
                         (['erase:linux_rootfs', 'erase:linux_data'] if 'linux' in LAYOUT_SYSTEMS[layout] else []) +
                         ['flash:macos_nvram', 'environment:macos_esp', 'assemble:macos', 'files:macos_esp', 'boot:boot_a'])
        for index, key in enumerate(keys):
            with self.subTest(stop_after=key):
                t = self.tablet(name=f'stop-{index}')
                self.stop_after(self.installer(t, 'install', layout), key)
                # Nothing but the last step's own partition was written to boot_a before the end.
                if key != 'boot:boot_a':
                    self.assertEqual(self.boot_a(t), self.android_boot)
                again = self.installer(t, 'install', layout, run=1)
                with contextlib.redirect_stdout(self.log):
                    again.connect()
                    esp = again.read_esp()
                    self.assertEqual(again.modes(esp)[0], 'install')
                self.run_installer(again)
                self.check_installed(t, layout)
                self.assertEqual(self.boot_a(t), self.boot_a(reference))
                mine, theirs = self.esp_files(t), self.esp_files(reference)
                for files in (mine, theirs):
                    files.pop(main.identity.FILE)
                    files.pop(tablet.LOG, None)
                    files.pop(tablet.SAVED + '/identity/IDENTITY.BIN', None)
                self.assertEqual(sorted(mine), sorted(theirs))
                self.assertEqual({k: v for k, v in mine.items() if 'backup/' not in k},
                                 {k: v for k, v in theirs.items() if 'backup/' not in k})
                self.assertEqual(t.table.parts[14:], [replace(p, guid=q.guid) for p, q in
                                                      zip(reference.table.parts[14:], t.table.parts[14:])])

    def test_a_stopped_reinstall_of_macos_carries_on(self):
        t, _ = self.install('android-linux-macos')
        identity, table = self.esp_files(t)[main.identity.FILE], t.table
        menu = t.root / 'espfs' / f'sda{table.part("macos_esp").number}' / main.MENU
        t.events.clear()

        def stop_amid_the_esp_files(app):
            put = app.put

            def stopping(root, rel, source):
                put(root, rel, source)
                if rel == 'EFI/DARWIN/BOOT.BIN':
                    raise Stop()
            app.put = stopping

        for index, (key, amid) in enumerate([('format:macos_esp', False), ('flash:macos_nvram', False), ('assemble:macos', False),
                                             ('files:macos_esp', True), ('files:macos_esp', False), ('boot:boot_a', False)]):
            with self.subTest(stop=key, amid=amid):
                # The previous reinstall left its own saved menu. Keep this run's choice, including no menu.
                target = ('android', 'linux', None)[index % 3]
                if target:
                    menu.write_text(main.menu_config.set_default_system(menu.read_text(), target))
                else:
                    menu.unlink()
                first = self.installer(t, 'reinstall-macos', run=2 * index)
                if amid:
                    stop_amid_the_esp_files(first)
                self.stop_after(first, key)
                again = self.installer(t, 'reinstall-macos', run=2 * index + 1)
                with contextlib.redirect_stdout(self.log):
                    again.connect()
                    self.assertEqual(again.modes()[0], 'reinstall-macos')
                self.run_installer(again)
                self.check_installed(t, 'android-linux-macos')
                self.assertEqual(self.esp_files(t)[main.identity.FILE], identity)
                self.assertEqual(main.menu_config.parse_unixnu_toml(menu.read_text())['default'], target or 'macos')
                self.assertEqual(t.table, table)
                self.assertFalse([e for e in t.events if e[0] in ('table', 'format', 'erase')])

    def test_the_network_is_done_with_before_the_first_thing_a_lost_one_would_waste(self):
        t = self.tablet()
        t.assembly.network = False
        with self.assertRaisesRegex(OSError, 'installer.img: the download keeps failing'), \
                contextlib.redirect_stdout(self.log):
            self.installer(t, 'install', 'android-macos').run()
        self.assertNotIn(('assemble', MACOS_NAME), t.events)

        t.assembly.network = True
        self.run_installer(self.installer(t, 'install', 'android-macos', run=1))
        self.check_installed(t, 'android-macos')
        self.assertLess(t.events.index(('download', 'installer.img')), t.events.index(('assemble', MACOS_NAME)))
        self.assertFalse([name for name in self.esp_files(t) if 'installer.img' in name])

        # The ESP holds this version's environment now: neither route fetches it again.
        t.assembly.network = False
        for mode in ('update', 'reinstall-macos'):
            self.run_installer(self.installer(t, mode, run=2))
            self.check_installed(t, 'android-macos')

        # Not whole: an update stops before it has written anything of its own.
        image = t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}' / OWN_DIR / 'Image'
        image.write_bytes(b'an older kernel')
        before = self.esp_files(t)
        with self.assertRaises(OSError), contextlib.redirect_stdout(self.log):
            self.installer(t, 'update', run=3).run()
        self.assertEqual(self.esp_files(t), before)
        t.assembly.network = True
        self.run_installer(self.installer(t, 'update', run=4))
        self.assertEqual(image.read_bytes(), b'installer Image')

    def newer_uefi(self, t):
        """The next version's UEFI differs, so an update writes boot_a again."""
        shim = host.make_arm64_image(b'newshim', size=4096, image_size=4096, efi_stub=False)
        dtb = HOOK['ensure_splash_dtb'](host.FDT_12, 0xFC800000, 0x2B00000)
        uefi = HOOK['write_v2_boot'](shim, b'', dtb, b'', 0, (0xA8000000, 0, 0, 0))
        self.assertNotEqual(uefi, self.fx.uefi_esp_bytes)
        t.assembly.fixtures = types.SimpleNamespace(stage0_bytes=self.fx.stage0_bytes, uefi_esp_bytes=uefi)

    def cut_boot_write(self, app):
        """Run APP and cut the power when the last page of the new boot_a's payload and its AVB data are not yet written."""
        def cut(name, path):
            if name != 'boot_a':
                return RecordingFastboot.flash(app.fb, name, path)
            image = Path(path).read_bytes()
            with (app.fb.shell.tablet.root / 'dev/disk/by-partlabel/boot_a').open('r+b') as boot:
                boot.write(image[:HOOK['parse_avb_footer'](image)['original_size'] - 4096])
            raise Stop()
        app.fb.flash = cut
        with self.assertRaises(Stop), contextlib.redirect_stdout(self.log):
            app.run()

    def test_a_power_cut_while_boot_a_is_written_carries_on(self):
        for index, (mode, layout) in enumerate([('install', 'macos'), ('install', 'android-linux-macos'),
                                                ('reinstall-macos', 'android-macos'), ('update', 'android-macos'),
                                                ('update', 'macos'), ('restore-android', 'android-macos')]):
            with self.subTest(mode=mode, layout=layout):
                t = self.tablet(name=f'cut-{index}')
                if mode != 'install':
                    self.install(layout, t)
                    if mode != 'restore-android':
                        self.newer_uefi(t)
                self.cut_boot_write(self.installer(t, mode, layout if mode == 'install' else None, run=1))
                with self.assertRaises(ValueError):
                    HOOK['inspect_hooked_boot'](self.boot_a(t))
                sent = []
                server = setup.Server(lambda line: sent.append(json.loads(line)), mark=lambda: None,
                                      installer=lambda m, **k: self.installer(t, m, run=2, **k))
                server.start()
                self.assertEqual(sent[-1]['screen'], 'welcome')
                # An update and a restore leave no state of their own.
                self.assertEqual({k: sent[-1]['installed'][k] for k in ('layout', 'finished')},
                                 dict(layout=layout, finished=mode in ('update', 'restore-android')))
                self.assertEqual(sent[-1]['device']['systems'], list(LAYOUT_SYSTEMS[layout]))
                self.assertIn(mode, sent[-1]['modes'])
                self.run_installer(self.installer(t, mode, layout if mode == 'install' else None, run=3))
                if mode == 'restore-android':
                    self.assertEqual(self.boot_a(t), self.android_boot)
                    self.assertEqual(t.table, host.stock_table())
                else:
                    self.check_installed(t, layout)

    def test_a_stopped_installation_goes_on_with_what_is_chosen_now(self):
        for index, (key, layout, region, table_writes) in enumerate([
                ('flash:macos_nvram', 'macos', 'en_GB', 2), ('files:macos_esp', 'macos', 'zh_CN', 2),
                ('flash:macos_nvram', 'android-macos', 'en_GB', 1), ('files:macos_esp', 'android-macos', 'en_GB', 1)]):
            with self.subTest(stop_after=key, layout=layout, region=region):
                t = self.tablet(name=f'chosen-{index}')
                self.stop_after(self.installer(t, 'install', 'android-macos', region='zh_CN'), key)
                self.run_installer(self.installer(t, 'install', layout, region=region, run=1))
                self.check_installed(t, layout)
                self.assertIn(f'locale = "{region}"', t.assembly.recipes[-1])
                self.assertEqual(t.events.count(('table', 'gpt')), table_writes)

    def test_a_stopped_installation_goes_on_with_its_sizes_or_starts_over_with_others(self):
        for index, (again, table_writes) in enumerate([(dict(android=64), 1), (dict(android=96), 2), (None, 1)]):
            with self.subTest(sizes=again):
                t = self.tablet(name=f'sizes-{index}')
                self.stop_after(self.installer(t, 'install', 'android-macos', sizes=dict(android=64)), 'flash:macos_nvram')
                self.run_installer(self.installer(t, 'install', 'android-macos', run=1, sizes=again))
                self.check_installed(t, 'android-macos', **(again or dict(android=64)))
                self.assertEqual(t.events.count(('table', 'gpt')), table_writes)

    def test_another_layout_stopped_before_its_esp_can_still_go_back(self):
        # android-macos and macos have the ESP at the same place: the first installation's state is still read there.
        t = self.tablet()
        self.stop_after(self.installer(t, 'install', 'android-macos'), 'flash:macos_nvram')
        self.stop_after(self.installer(t, 'install', 'macos', run=1), 'table:gpt')
        self.run_installer(self.installer(t, 'install', 'android-macos', run=2))
        self.check_installed(t, 'android-macos')

    def test_another_region_stopped_in_the_assembly_assembles_again(self):
        t = self.tablet()
        self.stop_after(self.installer(t, 'install', 'macos', region='zh_CN'), 'files:macos_esp')
        self.stop_after(self.installer(t, 'install', 'macos', region='en_GB', run=1), 'assemble:macos')
        self.run_installer(self.installer(t, 'install', 'macos', region='zh_CN', run=2))
        self.assertIn('locale = "zh_CN"', t.assembly.recipes[-1])

    def test_a_stopped_installation_gets_the_account_set_when_it_goes_on(self):
        one, two = dict(user='local', password='first-word'), dict(user='local', password='second-word')
        for index, (before, after) in enumerate([(None, one), (one, two), (one, None), (None, None)]):
            with self.subTest(before=before, after=after):
                t = self.tablet(name=f'account-{index}')
                self.stop_after(self.installer(t, 'install', 'macos', account=before), 'boot:boot_a')
                self.assertNotIn(b'-word', self.esp_files(t)[tablet.STATE])
                self.run_installer(self.installer(t, 'install', 'macos', run=1, account=after))
                settings = tomllib.loads(t.assembly.recipes[-1])['settings']
                self.assertEqual(settings['password'], (after or dict(password='yzddmr6'))['password'])
                self.assertEqual(len(t.assembly.recipes), 2 if before or after else 1)

    def backup(self, t):
        return {name: host.sha(data) for name, data in self.esp_files(t).items() if name.startswith(tablet.BACKUP)}

    def test_the_bootloader_partitions_are_kept_with_the_backup(self):
        """abl and engineering_cdt, which the installer never writes, as they are; a backup made without them gets those the
        tablet has, and stays as it was otherwise."""
        bootloader = {name: f'bootloader {name}'.encode() for name in main.BOOTLOADER if name != 'engineering_cdt_b'}
        added = {f'{tablet.BACKUP}/bootloader/{name}.img': host.sha(data) for name, data in bootloader.items()}
        for mode in ('install', 'update', 'reinstall-macos'):
            with self.subTest(mode=mode):
                t = self.tablet(name=mode)
                before = {}
                if mode != 'install':
                    self.install('android-macos', t)
                    before = self.backup(t)
                for name, data in bootloader.items():
                    (t.root / 'dev/disk/by-partlabel' / name).write_bytes(data)
                self.run_installer(self.installer(t, mode, 'android-macos', run=1))
                after = self.backup(t)
                self.assertEqual({name: after[name] for name in after if '/bootloader/' in name}, added)
                self.assertLessEqual({**before, **added}.items(), after.items())

    def test_a_backup_cut_short_is_made_again(self):
        first, _ = self.install('android-macos', self.tablet(name='whole'))
        whole = self.backup(first)
        for stop in range(len(whole)):
            with self.subTest(files=stop):
                t = self.tablet(name=f'cut-{stop}')
                app = self.installer(t, 'install', 'android-macos')
                put, left = app.put, [stop]

                def cut(root, rel, source, put=put, left=left):
                    if not left[0]:
                        raise Stop
                    left[0] -= 1
                    put(root, rel, source)
                app.put = cut
                with self.assertRaises(Stop), contextlib.redirect_stdout(self.log):
                    app.run()
                app = self.installer(t, 'install', 'android-macos', run=1)
                with contextlib.redirect_stdout(self.log):
                    app.connect()
                self.assertFalse(app.read_esp().get('backup'))
                app.events = tablet.Events()
                self.stop_after(app, 'format:macos_esp')
                again = self.backup(t)
                self.assertEqual(again.keys(), whole.keys())   # the table is the one the run before wrote
                self.assertLessEqual({name: data for name, data in whole.items() if '/android/' in name}.items(), again.items())

    def test_android_installed_again_gets_a_new_backup(self):
        """Its full package also writes the boot partitions of the slot it goes to, over the hooked boot_a (#970)."""
        again = dict(boot_a=host.sealed_android(self.fx.android_kernel, VERSION_PROPS | {
            'com.android.build.boot.security_patch': '2026-11-05'}),
                     init_boot_a=host.sealed_boot(b'newer init_boot_a'), vendor_boot_a=host.sealed_boot(b'newer vendor_boot_a'))
        for mode, layout in (('install', 'android-macos'), ('install', 'macos'), ('reinstall-macos', None)):
            with self.subTest(mode=mode, layout=layout):
                t, _ = self.install('android-macos' if layout else 'macos', self.tablet(name=f'{mode}-{layout}'))
                for name, data in again.items():
                    (t.root / 'dev/disk/by-partlabel' / name).write_bytes(data)
                t.slots = host.slots_line(again['vendor_boot_a'])
                self.run_installer(self.installer(t, mode, layout, run=1))
                files = self.esp_files(t)
                record = json.loads(files[tablet.BACKUP + '/backup.json'])
                for name, data in again.items():
                    self.assertEqual(files[f'{tablet.BACKUP}/android/{name}.img'], data)
                    self.assertEqual(record['android'][name], dict(bytes=len(data), sha256=host.sha(data)))
                self.assertEqual(HOOK['parse_avb_footer'](self.boot_a(t))['props']['com.android.build.boot.security_patch'],
                                 '2026-11-05')

    def test_a_later_installation_keeps_the_first_backup(self):
        first, _ = self.install('android-macos', self.tablet(name='first'))
        for stop in (None, 'flash:macos_nvram'):
            with self.subTest(first_installation_stopped_after=stop):
                t = self.tablet(name=f'later-{stop}')
                app = self.installer(t, 'install', 'android-macos')
                self.stop_after(app, stop) if stop else self.run_installer(app)
                self.run_installer(self.installer(t, 'install', 'macos', run=1))
                self.assertEqual(self.backup(t), self.backup(first))

    def boot_images(self, t):
        return {name: (t.root / 'dev/disk/by-partlabel' / name).read_bytes() for name in main.TRIPLET}

    def ubuntus_boot(self, t):
        """Ubuntu's own boot images on T, as its switcher writes them."""
        for name in ('init_boot_a', 'vendor_boot_a'):
            (t.root / 'dev/disk/by-partlabel' / name).write_bytes(host.sealed_boot(b'ubuntu ' + name.encode()))
        return t

    def storage(self, t):
        """What the backup of Android's boot images can come from after a power cut now: the table, the boot partitions, Ubuntu's
        archive, and the installer's backup on the ESP (None without a file system there)."""
        esp = next((t.root / f'espfs/sda{p.number}' for p in t.table.parts if p.name == 'macos_esp'), None)
        return dict(table=t.table, boot=self.boot_images(t), archive=t.archive, esp={
            name: data for name, data in t.esp().items() if name.startswith(tablet.BACKUP)} if esp and esp.is_dir() else None)

    def kept_after_a_cut(self, state, name):
        """Android's boot images as the installer, started again on a tablet with the storage STATE, finds and keeps them."""
        t = self.tablet(state['table'], name=name)
        for partition, data in state['boot'].items():
            (t.root / 'dev/disk/by-partlabel' / partition).write_bytes(data)
        t.archive = state['archive']
        if state['esp'] is not None:
            store = t.root / f'espfs/sda{t.table.part("macos_esp").number}'
            store.mkdir()
            for rel, data in state['esp'].items():
                (store / rel).parent.mkdir(parents=True, exist_ok=True)
                (store / rel).write_bytes(data)
        app = self.installer(t, 'install', 'macos')
        with contextlib.redirect_stdout(self.log):
            app.connect()
            app.prepare_backup(app.read_esp())
        kept = {path.stem: path.read_bytes() for path in (app.backup_source / 'android').iterdir()}
        shutil.rmtree(t.root)
        shutil.rmtree(app.work)
        return kept

    def test_a_cut_leaves_androids_boot_and_a_way_back_in(self):
        """At each write of an installation, and half way through each boot image: the installer, started again, finds all of
        Android's original boot images, and where the ESP stays the boot menu starts it."""
        original = dict(zip(main.TRIPLET, (self.android_boot, *self.aux)))
        installed = lambda name, layout='android-macos': self.install(layout, self.tablet(name=name))[0]
        ubuntu = self.ubuntus_boot(self.tablet(
            replace(host.original_table(), parts=host.original_table().parts[:17]),
            host.sealed_android(host.make_arm64_image(b'ubuntu'), VERSION_PROPS, cmdline=b'erhai.boot=mainline'), 'ubuntu'))
        switched = self.ubuntus_boot(self.tablet(ubuntu.table, name='switched'))   # Android's boot_a beside Ubuntu's other two
        ubuntu.archive = switched.archive = original
        for case, t, mode, layout, sizes, stays in (
                ('stock', self.tablet(name='stock'), 'install', 'android-macos', None, False),
                ('in place', installed('in-place'), 'install', 'macos', None, True),
                ('another layout', installed('another'), 'install', 'android-linux-macos', None, False),
                ('other sizes', installed('sizes'), 'install', 'android-macos', dict(android=96), False),
                ('macOS again', installed('again'), 'reinstall-macos', None, None, True),
                ('over Ubuntu', ubuntu, 'install', 'macos', None, False),
                ('over Ubuntu, switched half way', switched, 'install', 'macos', None, False),
                ('over Ubuntu and macOS', self.ubuntus_boot(installed('both', 'macos')), 'install', 'linux-macos', None, False)):
            with self.subTest(case):
                place = lambda t=t: [(p.first, p.last) for p in t.table.parts if p.name == 'macos_esp']
                before = place()
                app = self.installer(t, mode, layout, run=1, sizes=sizes)
                states = []

                def watched(write, t=t, stays=stays, states=states):
                    def call(*args, **kwargs):
                        states.append(self.storage(t))
                        if args[0] in main.TRIPLET:
                            half = len(states[-1]['boot'][args[0]]) // 2
                            torn = Path(args[1]).read_bytes()[:half] + states[-1]['boot'][args[0]][half:]
                            states.append(dict(states[-1], boot=states[-1]['boot'] | {args[0]: torn}))
                        if stays:
                            files = t.esp()
                            directory = main.menu_config.installer_directory(files[main.MENU].decode())
                            self.assertEqual({name: files.get(f'{directory}/{name}') for name in tablet.ENV}, OWN_ENV)
                            self.assertIn('EFI/UniXNU/UniXNU.efi', files)
                        return write(*args, **kwargs)
                    return call
                app._stage_put, app.drop_others = watched(app._stage_put), watched(app.drop_others)
                app.fb.flash, app.channel.simple = watched(app.fb.flash), watched(app.channel.simple)
                self.run_installer(app)
                self.assertGreater(len(states), 20)
                distinct = []
                for state in states:
                    if state not in distinct:
                        distinct.append(state)
                for index, state in enumerate(distinct):
                    self.assertEqual(self.kept_after_a_cut(state, f'{t.root.name}-cut-{index}') == original, True, index)
                self.check_installed(t, layout or 'android-macos', **(sizes or {}))
                self.assertEqual({name: self.boot_images(t)[name] for name in main.TRIPLET[1:]},
                                 dict(zip(main.TRIPLET[1:], self.aux)))
                self.assertEqual(before == place(), stays)

    def test_an_installation_stopped_between_the_gpt_and_the_backup_still_has_androids_boot(self):
        for index, (layout, sizes) in enumerate([('android-linux-macos', None), ('android-macos', dict(android=96)), ('macos', None)]):
            with self.subTest(layout=layout, sizes=sizes):
                t, _ = self.install('android-macos', self.tablet(name=f'between-{index}'))
                self.stop_after(self.installer(t, 'install', layout, run=1, sizes=sizes), 'table:gpt')
                self.run_installer(self.installer(t, 'install', layout, run=2, sizes=sizes))
                self.check_installed(t, layout, **(sizes or {}))
                self.run_installer(self.installer(t, 'restore-android'))
                self.assertEqual((self.boot_a(t), t.table), (self.android_boot, host.stock_table()))

    def test_a_full_install_keeps_the_tablets_debug_channel(self):
        t, _ = self.install('android-linux-macos')
        self.assertFalse(main.menu_config.debug_channel(self.esp_files(t)[main.MENU].decode()))
        store = t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}'
        (store / main.MENU).write_text(main.menu_config.set_debug_channel((store / main.MENU).read_text(), True))
        self.run_installer(self.installer(t, 'install', 'android-linux-macos', run=1))
        self.assertTrue(main.menu_config.debug_channel(self.esp_files(t)[main.MENU].decode()))

    def test_reinstall_macos_keeps_android_linux_identity_and_backup(self):
        t, _ = self.install('android-linux-macos')
        identity_before = self.esp_files(t)[main.identity.FILE]
        backup_before = self.backup(t)
        store = t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}'
        (store / 'EFI/DARWIN/stale').write_bytes(b'old')
        (store / main.MENU).write_text((store / main.MENU).read_text() + '# the user\'s\n')
        table_before = t.table
        t.events.clear()
        app = self.installer(t, 'reinstall-macos', None, region='en_GB')
        app.put = lambda root, rel, source, put=app.put: (
            t.events.append(('esp-files',)) if not rel.startswith(tablet.DIR) else None, put(root, rel, source))[1]
        self.run_installer(app)
        self.assertEqual(t.table, table_before)
        files = self.esp_files(t)
        self.assertEqual(files[main.identity.FILE], identity_before)
        self.assertIn('# the user\'s', files[main.MENU].decode())
        self.assertNotIn('EFI/DARWIN/stale', files)
        self.assertEqual(self.backup(t), backup_before)
        # Android data and Linux are not written, the ESP is not formatted (only the installer's directory is written
        # before the assembly); this release does not change boot_a.
        self.assertEqual(self.tablet_writes(t), ['macos_nvram', MACOS_NAME, 'macos_esp'])
        self.assertEqual(t.events[-2:], [('mark-boot', 'macos_esp'), ('reboot',)])
        self.assertNotIn('format', [e[0] for e in t.events])
        self.assertIn('locale = "en_GB"', t.assembly.recipes[-1])

    def test_reinstall_macos_without_a_new_sensor_pack_keeps_the_one_there(self):
        t, _ = self.install('macos')
        pack = self.esp_files(t)['EFI/DARWIN/erhai-sensors.pack']
        app = self.installer(t, 'reinstall-macos', None)
        app.sensor_pack = lambda: None
        self.run_installer(app)
        self.assertEqual(self.esp_files(t)['EFI/DARWIN/erhai-sensors.pack'], pack)

    def test_reinstall_macos_from_computer_linux_layout_without_esp_backup(self):
        t, _ = self.install('android-linux-macos')
        identity_before = self.esp_files(t)[main.identity.FILE]
        store = t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}'
        shutil.rmtree(store / tablet.DIR)
        table_before = t.table
        t.events.clear()
        app = self.installer(t, 'reinstall-macos', None, region='zh_CN')
        app.put = lambda root, rel, source, put=app.put: (
            t.events.append(('esp-files',)) if not rel.startswith(tablet.DIR) else None, put(root, rel, source))[1]
        self.run_installer(app)
        self.assertEqual(t.table, table_before)
        files = self.esp_files(t)
        self.assertEqual(files[main.identity.FILE], identity_before)
        self.assertIsNone(json.loads(files[tablet.BACKUP + '/backup.json'])['android_source'])
        self.assertNotIn('restore-android', app.modes())
        self.assertTrue(HOOK['inspect_hooked_boot'](self.boot_a(t))['have_android'])
        self.assertEqual(self.tablet_writes(t), ['macos_nvram', MACOS_NAME, 'macos_esp'])

    def test_custom_linux_root_size_preserves_the_installed_layout(self):
        t, _ = self.install('android-linux-macos')
        # OPD2413 custom allocation read from GPT, with synthetic GUIDs from the fixture.
        bounds = [(3617586, 37172017), (37173248, 45561855), (45561856, 66002943),
                  (66002944, 66265087), (66265088, 66267135), (66267136, 124196858)]
        table = replace(t.table, parts=t.table.parts[:14] + [
            replace(part, first=first, last=last)
            for part, (first, last) in zip(t.table.parts[14:], bounds, strict=True)])
        t.table = table
        for mode in ('update', 'reinstall-macos'):
            with self.subTest(mode=mode):
                t.events.clear()
                app = self.installer(t, mode)
                self.run_installer(app)
                self.assertEqual(t.table, table)
                writes = [event for event in t.events if event[0] in ('flash', 'erase', 'assemble', 'format', 'table')]
                expected = [] if mode == 'update' else [('flash', 'macos_nvram'), ('assemble', MACOS_NAME)]
                self.assertEqual(writes, expected)

    def test_a_userdata_of_no_whole_gib_is_kept(self):
        # An OPD2413 whose owner resized userdata to 259.97 GiB (#556), with synthetic GUIDs from the fixture.
        t, _ = self.install('android-macos')
        bounds = [(3617586, 71768063), (71768064, 72030207), (72030208, 72032255), (72032256, 124196858)]
        t.table = table = replace(t.table, parts=t.table.parts[:14] + [
            replace(part, first=first, last=last) for part, (first, last) in zip(t.table.parts[14:], bounds, strict=True)])
        for mode in ('update', 'reinstall-macos'):
            with self.subTest(mode=mode):
                t.events.clear()
                self.run_installer(self.installer(t, mode))
                self.assertEqual(t.table, table)
                self.assertFalse([event for event in t.events if event[0] in ('erase', 'format', 'table')])

    def beside_games(self, table):
        """TABLE with a partition of the user's own after macOS."""
        macos = table.part(MACOS_NAME)
        first = macos.last - host.GIB // host.SECTOR + 1
        return replace(table, parts=[replace(p, last=first - 1) if p is macos else p for p in table.parts] + [
            replace(macos, number=macos.number + 1, name='games', first=first, guid=host.GUID)])

    def test_a_partition_of_the_users_stays_and_stops_what_changes_the_table(self):
        t, _ = self.install('android-macos')
        t.table = table = self.beside_games(t.table)
        games = t.root / 'dev/disk/by-partlabel/games'
        games.write_bytes(b'saves' * 1000)
        t.sysfs()
        for mode in ('update', 'reinstall-macos'):
            with self.subTest(mode=mode):
                self.run_installer(self.installer(t, mode))
                self.assertEqual((t.table, games.read_bytes()), (table, b'saves' * 1000))
        for mode, options in (('install', dict(layout='macos')), ('resize', dict(sizes=dict(android=16))), ('restore-android', {})):
            with self.subTest(mode=mode):
                t.events.clear()
                with self.assertRaisesRegex(ValueError, r'does not know: games \(number 19\)'):
                    self.run_installer(self.installer(t, mode, **options))
                self.assertFalse([e for e in t.events if e[0] in ('flash', 'erase', 'assemble', 'format', 'table')])
                self.assertEqual((t.table, games.read_bytes()), (table, b'saves' * 1000))

    def test_update_writes_the_esp_files_and_keeps_boot_a_and_the_system(self):
        t, _ = self.install('android-macos')
        boot = self.boot_a(t)
        t.events.clear()
        app = self.installer(t, 'update')
        self.run_installer(app)
        self.assertEqual([e for e in t.events if e[0] == 'isc'], [])   # no volume is missing
        self.assertEqual(t.events[-1], ('next-boot', 'macos'))
        files = self.esp_files(t)
        self.assertEqual(files['EFI/DARWIN/BOOT.BIN'], b'payload 0.17.0')
        self.assertEqual(files['EFI/DARWIN/BOOT.PREV.BIN'], b'payload 0.16.0')
        self.assertEqual(files['EFI/UniXNU/UniXNU.prev.efi'], b'unixnu 0.16.0')
        self.assertEqual(self.boot_a(t), boot)
        self.assertEqual([e for e in t.events if e[0] in ('flash', 'erase', 'assemble', 'format', 'table')], [])
        self.assertIn(('mark-boot', 'macos_esp'), t.events)

    def test_an_update_ends_a_reinstallation_that_stopped_before_it_changed_macos(self):
        for whole in (True, False):
            with self.subTest(whole=whole):
                t, _ = self.install('android-macos', self.tablet(name=f'stopped-{whole}'))
                app = self.installer(t, 'reinstall-macos', run=1)
                if whole:
                    self.stop_after(app, 'flash:macos_nvram')
                else:
                    def cut(**kwargs):
                        with t.macos().open('r+b') as disk:
                            disk.write(bytes(BLOCK))
                        raise Stop
                    with mock.patch.object(t.assembly, 'assemble', cut):
                        self.stop_after(app, 'files:macos_esp')

                def installed():
                    sent = []
                    setup.Server(lambda line: sent.append(json.loads(line)), mark=lambda: None,
                                 installer=lambda m, **k: self.installer(t, m, run=2, **k)).start()
                    return sent[-1]['installed']['finished'], sent[-1]['modes'][0]
                stopped = (False, 'reinstall-macos')
                self.assertEqual(installed(), stopped)
                with contextlib.nullcontext() if whole else self.assertRaisesRegex(ValueError, 'no installed system disk'):
                    self.run_installer(self.installer(t, 'update', run=3))
                self.assertEqual(installed(), (True, 'update') if whole else stopped)
                self.assertEqual(t.failed_starts, 0 if whole else 2)

    def test_the_fat_is_repaired_once_before_the_first_write(self):
        t, _ = self.install('android-macos')
        lost = t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}' / 'FSCK0000.REC'
        lost.write_bytes(b'')
        t.checked.clear()
        app = self.installer(t, 'update')
        self.run_installer(app)
        self.assertEqual(t.checked, ['macos_esp'])
        commands = app.channel.commands
        check = next(i for i, c in enumerate(commands) if c.startswith('fsck.fat -a '))
        self.assertFalse([c for c in commands[:check] if 'mount -t vfat -w' in c])
        self.assertTrue([c for c in commands[check:] if 'mount -t vfat -w' in c])
        self.assertFalse(lost.exists())

    def test_an_esp_that_turns_read_only_says_why(self):
        t, _ = self.install('android-macos')
        t.kernel_log = 'FAT-fs (sda18): error, invalid access to FAT (entry 0x00000000)'
        app = self.installer(t, 'update')
        with contextlib.redirect_stdout(self.log):
            app.connect()
            flags = iter((0, os.ST_RDONLY, os.ST_RDONLY))   # turned so by the time of a write, and so from the mount on
            with mock.patch.object(tablet.os, 'statvfs', lambda path: types.SimpleNamespace(f_flag=next(flags))):
                for _ in range(2):
                    with self.assertRaisesRegex(RuntimeError, 'invalid access to FAT'), app.esp(write=True):
                        raise OSError('Read-only file system')
        self.assertFalse((t.root / tablet.ESP_MOUNT.lstrip('/')).is_symlink())

    def test_update_from_computer_without_esp_installer_dir_creates_it(self):
        t, _ = self.install('android-macos')
        store = t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}'
        shutil.rmtree(store / tablet.DIR)
        t.events.clear()
        self.run_installer(self.installer(t, 'update'))
        files = self.esp_files(t)
        self.assertEqual(files['EFI/DARWIN/BOOT.BIN'], b'payload 0.17.0')
        for name in tablet.ENV:
            self.assertIn(f'{OWN_DIR}/{name}', files)

    def test_an_update_without_room_for_another_macos_writes_nothing(self):
        esp = lambda t, rel: t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}' / rel   # noqa: E731
        # What the tablet has of another macOS: all of it; the disk alone; the disk and VERSION (a replacement by a version that
        # left the scan as it was).
        computer = 'run tools/install update'
        for index, (version, scan, free, says) in enumerate([
                ('d' * 64, True, [30, 12], '42.0 GiB free, the largest pieces 30.0 GiB and 12.0 GiB: free some space in macOS, or ' + computer),
                (None, False, [23, 20, 22], '65.0 GiB free, the largest pieces 23.0 GiB and 22.0 GiB: ' + computer),
                ('d' * 64, False, [], '0.0 GiB free, the largest pieces 0.0 GiB and 0.0 GiB: free some space in macOS, or ' + computer)]):
            with self.subTest(version=version, scan=scan):
                t, _ = self.install('android-macos', self.tablet(name=f'other-{index}'))
                with t.macos().open('r+b') as disk:
                    disk.seek(FakeSystem.COMMIT * BLOCK)
                    disk.write(NEXT_SYSTEM.encode())
                if version:
                    esp(t, 'EFI/DARWIN/VERSION').write_text(json.dumps(dict(macos='27.4 (26D1)', root_code_sha256=version)))
                if scan:
                    esp(t, main.SCAN + '/disk.json').write_text(
                        json.dumps(dict(main=dict(volumes=[dict(index=0, role=1, uuid=NEXT_SYSTEM)]))))
                    esp(t, main.SCAN + '/root-inventory.json').write_text(json.dumps(dict(records=[])))
                t.free = free
                before, boot, macos = self.esp_files(t), self.boot_a(t), t.macos().read_bytes()
                t.events.clear()
                sent = []
                server = setup.Server(lambda line: sent.append(json.loads(line)), mark=lambda: None, net='/nonexistent',
                                      release=dict(macos=MACOS['macos']),
                                      installer=lambda m, **k: self.installer(t, m, run=1, **k))
                server.start()
                self.assertEqual(sent[-1]['change'], dict({'from': '27.4 (26D1)'}, to='27.3 (26C62)', gib=24) if version else None)
                server.handle(dict(action='mode', value='update'))
                self.assertEqual(sent[-1]['screen'], 'error')
                self.assertIn('to 27.3 (26C62), which takes two unbroken pieces of 24 GiB of free space. This disk has ' + says,
                              sent[-1]['detail'])
                with self.assertRaisesRegex(ValueError, 'Nothing was written'):
                    self.run_installer(self.installer(t, 'update', run=2))
                self.assertEqual((self.esp_files(t), self.boot_a(t), t.macos().read_bytes(), t.events), (before, boot, macos, []))

    def change_macos(self, name, cut=None):
        """An installed tablet and the update of it to the next macOS, CUT off."""
        self.release(MACOS)
        t, _ = self.install('android-macos', self.tablet(name=name))
        self.newer_uefi(t)
        self.release(NEXT)
        t.events.clear()
        t.cut = cut
        with self.assertRaises(Stop) if cut is not None else contextlib.nullcontext():
            self.run_installer(self.installer(t, 'update', run=1), NEXT)
        t.cut = None
        return t

    def test_an_update_to_another_macos_commits_it_with_its_files_staged(self):
        t = self.change_macos('changed')
        files = self.esp_files(t)
        self.assertEqual([e for e in t.events if e[0] in ('assemble', 'flash', 'system')],
                         [('assemble', 'beside'), ('flash', 'boot_a'),
                          *(('system', step) for step in ('pages', 'bitmap', 'commit', 'copy'))])
        self.assertIn('locale = "zh_CN"', t.assembly.recipes[-1])
        self.assertNotIn('password', t.assembly.recipes[-1])
        self.assertTrue(t.macos().read_bytes()[FakeSystem.COMMIT * BLOCK:].startswith(NEXT_SYSTEM.encode()))
        self.assertEqual(json.loads(files['EFI/DARWIN/VERSION'])['macos'], NEXT['macos'])
        self.assertNotIn('EFI/DARWIN/BOOT.PREV.BIN', files)
        self.assertFalse([name for name in files if name.endswith('.NEW')])
        # As the system is committed every file that goes with it is staged, and what the old one starts with is in place.
        changed = [rel for _, rel, _ in main.ESP_FILES if rel in files and rel + '.NEW' in t.at_commit]
        self.assertEqual(changed, ['EFI/UniXNU/UniXNU.efi', 'EFI/DARWIN/BOOT.BIN', 'EFI/DARWIN/VERSION',
                                   main.SCAN + '/root-inventory.json', main.SCAN + '/disk.json'])
        self.assertEqual({rel: t.at_commit[rel + '.NEW'] for rel in changed}, {rel: files[rel] for rel in changed})
        self.assertEqual(t.at_commit['EFI/DARWIN/BOOT.BIN'], b'payload 0.16.0')
        # The next update of the same macOS keeps it.
        t.events.clear()
        self.run_installer(self.installer(t, 'update', run=2))
        self.assertFalse([e for e in t.events if e[0] in ('assemble', 'system')])

    def test_an_update_to_another_macos_goes_on_after_a_cut(self):
        whole = self.esp_files(self.change_macos('whole'))
        esp = lambda t: {rel: data for rel, data in self.esp_files(t).items()   # noqa: E731
                         if not rel.startswith(tablet.DIR) and rel not in (main.identity.FILE, 'EFI/UniXNU/UniXNU.prev.efi')}
        for cut in ('pages', 'bitmap', 'commit', 'copy', *range(len(main.ESP_FILES) - 2)):
            with self.subTest(cut=cut):
                t = self.change_macos(f'cut-{cut}', cut)
                committed = cut not in ('pages', 'bitmap', 'commit')
                if not committed:
                    self.assertEqual(self.esp_files(t)['EFI/DARWIN/BOOT.BIN'], b'payload 0.16.0')
                self.assertEqual(t.macos().read_bytes()[FakeSystem.COMMIT * BLOCK] != 0, committed)
                # No room for another assembly, nor need of one, once the system is on the disk.
                t.free, t.events = [] if committed else [48], []
                self.run_installer(self.installer(t, 'update', run=2), None if committed else NEXT)
                self.assertEqual(('assemble', 'beside') in t.events, not committed)
                self.assertEqual(esp(t), {rel: whole[rel] for rel in esp(t)})
                self.assertLessEqual({rel for _, rel, _ in main.ESP_FILES if rel in whole}, set(esp(t)))

    def copied(self, t, name):
        """Another tablet with what T has on its storage."""
        other = copy.copy(t)
        other.root, other.events = self.dir / name, []
        subprocess.run(['cp', '-a', t.root, other.root], check=True)
        other.assembly = FakeAssembly(self.dir / (name + '-assembly'), t.assembly.fixtures, other)
        return other

    def confirmed_start(self, t, macos):
        """The next start, with the update confirmed before it. Returns whether it updated."""
        server = setup.Server(lambda line: None, mark=lambda: None, net='true', release=dict(version='0.17.0', macos=macos),
                              confirmed=True, installer=lambda m, **k: self.installer(t, m, run=2, **k))
        server.online = lambda: True
        server.start()
        if server.worker:
            server.worker.join()
            self.assertEqual(server.current()['screen'], 'done', server.log.text())
        return server.worker is not None

    def test_a_confirmed_start_finishes_an_update_wherever_the_power_goes(self):
        for layout, macos in (('android-linux-macos', MACOS), ('android-macos', NEXT)):
            self.release(MACOS)
            before, _ = self.install(layout, self.tablet(name=f'before-{layout}'))
            self.newer_uefi(before)
            self.release(macos)
            whole = self.copied(before, f'whole-{layout}')
            self.run_installer(self.installer(whole, 'update', run=1), macos)
            starts = [rel for _, rel, _ in main.ESP_FILES if rel in self.esp_files(whole) and not rel.startswith(main.SCAN)]
            # Not the scan, whose files the next update names, nor the menu before, which an update that goes on does not keep.
            kept = lambda t: {rel: data for rel, data in self.esp_files(t).items()   # noqa: E731
                              if not rel.startswith((tablet.DIR, main.SCAN)) and rel != 'EFI/UniXNU/UniXNU.prev.efi'}
            old, new = kept(before), kept(whole)
            for at in range(1, 200):
                with self.subTest(layout=layout, at=at):
                    t = self.copied(before, f'cut-{layout}-{at}')
                    with contextlib.suppress(Stop), power_cut(at) as left:
                        self.run_installer(self.installer(t, 'update', run=1), macos)
                    for mount in filter(Path.is_symlink, (t.root / 'run').iterdir()):
                        mount.unlink()
                    files = self.esp_files(t)
                    if kept(t) == old:   # not yet at the files that start
                        shutil.rmtree(t.root)
                        continue
                    # What starts is new from boot_a up to some file and old after it, and VERSION is the last.
                    changed = [self.boot_a(t) != self.boot_a(before), *(files.get(rel) == new[rel] for rel in starts)]
                    self.assertEqual(changed, sorted(changed, reverse=True))
                    self.assertEqual(self.confirmed_start(t, macos['macos']), not changed[-1])
                    self.assertEqual((kept(t), self.boot_a(t)), (new, self.boot_a(whole)))
                    shutil.rmtree(t.root)
                    if left[0] > 0:
                        break
            self.assertGreater(at, 20)

    def test_a_retry_shows_what_is_left_to_do(self):
        for cut, left in (('commit', dict({'from': MACOS['macos']}, to=NEXT['macos'], gib=24)), ('copy', None)):
            with self.subTest(cut=cut):
                self.release(MACOS)
                t, _ = self.install('android-macos', self.tablet(name=f'retry-{cut}'))
                self.release(NEXT)
                t.cut, sent, runs = cut, [], iter(range(1, 9))
                server = setup.Server(lambda line: sent.append(json.loads(line)), mark=lambda: None, net='true', release={},
                                      installer=lambda m, **k: self.installer(t, m, run=next(runs), **k))
                server.online = lambda: True
                server.start()
                for action in (dict(action='mode', value='update'), dict(action='confirm')):
                    server.handle(action)
                server.worker.join()
                self.assertEqual(sent[-1]['screen'], 'error')
                server.handle(dict(action='retry'))
                self.assertEqual((sent[-1]['screen'], sent[-1]['change']), ('confirm', left))
                self.assertEqual(server.download_bytes(), setup.NOMINAL_BYTES['download'] if left else ASSEMBLY['update_bytes']())

    def test_a_stop_before_the_mark_resumes_with_it(self):
        t = self.tablet()
        app = self.installer(t, 'install', 'macos')
        app.complete = mock.Mock(side_effect=Stop)
        with self.assertRaises(Stop), contextlib.redirect_stdout(self.log):
            app.run()
        t.events.clear()
        self.run_installer(self.installer(t, 'install', 'macos', run=1))
        self.assertEqual(t.events, [('mark-boot', 'macos_esp'), ('reboot',)])
        self.check_installed(t, 'macos')

    def test_update_rehooks_boot_a_with_the_installer_boot_version(self):
        t, _ = self.install('android-macos')
        self.newer_uefi(t)
        t.events.clear()
        self.run_installer(self.installer(t, 'update'))
        self.assertEqual([e for e in t.events if e[0] in ('flash', 'mark-boot')],
                         [('flash', 'boot_a'), ('mark-boot', 'macos_esp')])
        props = HOOK['parse_avb_footer'](self.boot_a(t))['props']
        self.assertEqual(props['com.android.build.boot.os_version'], VERSION_PROPS['com.android.build.boot.os_version'])

    def test_restore_android_writes_the_triplet_before_the_table(self):
        t, _ = self.install('android-macos')
        t.events.clear()
        app = self.installer(t, 'restore-android')
        with contextlib.redirect_stdout(self.log):
            app.connect()
            self.assertIn('restore-android', app.modes())
        self.run_installer(app)
        self.assertEqual(t.events, [('flash', 'init_boot_a'), ('flash', 'vendor_boot_a'), ('flash', 'boot_a'),
                                    ('table', 'gpt'), ('erase', 'userdata'), ('erase', 'metadata'), ('reboot',)])
        self.assertEqual(self.boot_a(t), self.android_boot)
        self.assertEqual(t.table, host.stock_table())

    def test_restore_android_goes_back_to_the_table_before_the_first_installation(self):
        linux = host.original_table()
        linux = replace(linux, parts=[*linux.parts[:16], replace(linux.parts[16], flags='0000000000000004')])
        self.assertEqual(main.validate(linux), 'linux')
        for name, before, stop, layout in [
                ('installed over a Linux system, twice', linux, None, 'macos'),
                ('another layout after a stop', host.stock_table(), 'flash:macos_nvram', 'macos'),
                ('stopped before the ESP was there to hold the backup', host.stock_table(), 'table:gpt', 'android-macos')]:
            with self.subTest(name):
                t = self.tablet(before, name=name.replace(' ', '-'))
                first = self.installer(t, 'install', 'android-macos')
                self.stop_after(first, stop) if stop else self.run_installer(first)
                self.run_installer(self.installer(t, 'install', layout, run=1))
                self.run_installer(self.installer(t, 'restore-android'))
                self.assertEqual(t.table, before)

    def test_restore_android_does_not_ask_for_a_partition_of_the_users_that_is_gone(self):
        t, _ = self.install('android-macos')
        t.table = self.beside_games(t.table)
        t.sysfs()
        # Android installed again, so the reinstallation makes a new backup, of the table with the partition.
        (t.root / 'dev/disk/by-partlabel/boot_a').write_bytes(
            host.sealed_android(self.fx.android_kernel, VERSION_PROPS | {'com.android.build.boot.security_patch': '2026-11-05'}))
        self.run_installer(self.installer(t, 'reinstall-macos', run=1))
        self.assertIn(b'games', self.esp_files(t)[tablet.BACKUP + '/table.txt'])
        with self.assertRaisesRegex(ValueError, r'does not know: games \(number 19\)'):
            self.run_installer(self.installer(t, 'restore-android', run=2))
        t.table = replace(t.table, parts=[p for p in t.table.parts if p.name != 'games'])
        t.sysfs()
        self.run_installer(self.installer(t, 'restore-android', run=3))
        self.assertEqual(t.table, host.stock_table())

    def test_restore_android_asks_what_the_android_there_now_needs(self):
        """Boot images from before an update do not start the updated system, and macOS would be gone (#970)."""
        def moved(t):   # the active slot has changed twice: slot A's Android is the one the images are of
            t.table.parts[5:7] = replace(t.table.parts[5], flags='0000000000000004'), replace(t.table.parts[6], flags='0' * 16)

        def updated(t):
            newer = host.sealed_boot(b'newer vendor_boot_a')
            (t.root / 'dev/disk/by-partlabel/vendor_boot_a').write_bytes(newer)
            t.slots = host.slots_line(newer)

        def merging(t):
            t.slots = host.slots_line(self.aux[1], android='updating')

        def stopped(t):   # a restore that wrote the boot partitions and no table
            merging(t)
            boot = t.root / 'dev/disk/by-partlabel/boot_a'
            boot.write_bytes(self.aux[0].ljust(boot.stat().st_size, b'\0'))

        def other(t):
            t.table.parts[13] = replace(t.table.parts[13], guid='00000000-0000-4000-8000-000000000000')
        for change, layout, reason in ((moved, 'android-macos', None), (merging, 'macos', None),
                                       (stopped, 'android-macos', None),
                                       (updated, 'android-macos', 'Android was updated after this backup'),
                                       (merging, 'android-macos', 'has not finished a system update'),
                                       (other, 'android-macos', 'Protected partitions differ')):
            with self.subTest(change.__name__, layout=layout):
                t, _ = self.install(layout, self.tablet(name=f'{change.__name__}-{layout}'))
                change(t)
                protected = t.table.parts[:14]
                t.events.clear()
                with self.assertRaisesRegex(ValueError, reason) if reason else contextlib.nullcontext():
                    self.run_installer(self.installer(t, 'restore-android'))
                if reason:
                    self.assertEqual(t.events, [])
                self.assertEqual(t.table.parts[:14], protected)

    def test_restore_android_of_slot_b_leaves_its_boot_partitions(self):
        t, _ = self.install('android-macos')
        t.slots = host.slots_line(self.aux[1], android='b')
        boot = self.boot_a(t)
        t.events.clear()
        app = self.installer(t, 'restore-android')
        self.run_installer(app)
        self.assertEqual(t.events, [('table', 'gpt'), ('erase', 'userdata'), ('erase', 'metadata')])
        self.assertEqual((t.table, self.boot_a(t)), (host.stock_table(), boot))

    def test_an_android_that_would_not_start_afterwards_stops_an_install_before_any_write(self):
        for slot, reason in (('b', 'Android is in slot B'), ('updating', 'has not finished a system update'), ('unknown', None)):
            for mode, layout in (('install', 'android-macos'), ('install', 'android-linux-macos'), ('install', 'macos'),
                                 ('reinstall-macos', None), ('update', None)):
                with self.subTest(slot=slot, mode=mode, layout=layout):
                    t = self.tablet(name=f'{slot}-{mode}-{layout}')
                    if mode != 'install':
                        self.install('android-macos', t)
                        t.events.clear()
                    t.slots = host.slots_line(self.aux[1], android=slot)
                    refused = reason if mode == 'install' and layout != 'macos' else None
                    app = self.installer(t, mode, layout, run=1)
                    with self.assertRaisesRegex(ValueError, reason) if refused else contextlib.nullcontext():
                        self.run_installer(app)
                    self.assertEqual(not t.events, bool(refused))
        self.assertLessEqual(max(len(main.ON_B), len(main.UPDATING)), 300)   # what the error screen shows

    def test_restore_android_stopped_after_the_triplet_runs_again(self):
        t, _ = self.install('macos')
        app = self.installer(t, 'restore-android')
        flash = app.fb.flash

        def stop_at_gpt(name, path):
            flash(name, path)
            if name == 'boot_a':
                raise Stop()
        app.fb.flash = stop_at_gpt
        with self.assertRaises(Stop), contextlib.redirect_stdout(self.log):
            app.run()
        self.run_installer(self.installer(t, 'restore-android', run=1))
        self.assertEqual(t.table, host.stock_table())

    def test_bad_stock_boot_footer_stops_before_partitioning(self):
        boot = bytearray(self.android_boot)
        boot[HOOK['PAGE']] ^= 1   # the backup will match the source, but the payload no longer matches its footer
        for layout in LAYOUT_SYSTEMS:
            with self.subTest(layout=layout):
                t = self.tablet(boot=bytes(boot), name=layout)
                app = self.installer(t, 'install', layout)
                with self.assertRaisesRegex(ValueError, 'AVB payload digest mismatch'), contextlib.redirect_stdout(self.log):
                    app.run()
                self.assertEqual(t.events, [])

    def test_more_space_for_macos_leaves_the_installed_system_until_the_table_changes(self):
        layout = 'android-linux-macos'
        t = self.tablet()
        self.install(layout, t)
        app = self.installer(t, 'resize', sizes=dict(linux=65))
        (t.root / CFG['disk'].lstrip('/')).touch()
        linux_data = t.root / f'dev/sda{t.table.part("linux_data").number}'
        old, t.events, before = t.table, [], t.esp()

        def file_system(gib):
            block = bytearray(1024)
            block[0x38:0x3a], block[4:8], block[0x18:0x1c] = b'\x53\xef', (gib << 18).to_bytes(4, 'little'), (2).to_bytes(4, 'little')
            with linux_data.open('r+b') as device:
                device.seek(1024)
                device.write(block)
        happened = lambda name: lambda *args, **kwargs: t.events.append((name,))
        move = mock.Mock(used=10, pages=30, store=mock.Mock(pages=20), copy=happened('copy'), finish=happened('finish'))
        with mock.patch.object(tablet.store_move, 'StoreMove', return_value=move) as made, \
                mock.patch.object(tablet.store_move, 'copy_blocks', happened('esp')), \
                mock.patch.object(app, 'resize_esp', happened('esp files')):
            file_system(8)
            t.ext4_least = (5 << 18) + 1
            with self.assertRaisesRegex(ValueError, 'home of Ubuntu needs 5.0 GiB and would have 5.0: .* Nothing was written'):
                self.run_installer(app)
            with linux_data.open('r+b') as device:   # btrfs: its superblock is at 64 KiB
                device.write(bytes(4096))
                device.seek(0x10040)
                device.write(b'_BHRfS_M')
            with self.assertRaisesRegex(ValueError, 'other than an ext4 file system'):
                self.run_installer(app)
            self.assertEqual((t.events, t.esp()), ([], before))
            file_system(8)
            t.ext4_least = 5 << 18
            self.run_installer(app)
        self.assertEqual(t.events, [('shrink', 'linux_data', '5242880K'), ('esp',), ('esp',), ('esp files',), ('copy',), ('finish',), ('table', 'gpt'), ('reboot',)])
        new = t.table
        self.assertEqual([(p.name, p.guid) for p in new.parts], [(p.name, p.guid) for p in old.parts])
        self.assertEqual((new.parts[:16], new.last), (old.parts[:16], old.last))
        self.assertEqual(new.part('linux_data').size, 5 << 30)
        self.assertEqual(new.part(MACOS_NAME).last, old.last)
        # Every other mode plans the layout from its sizes, and has to find the partitions where they are.
        places = lambda table: [(p.name, p.first, p.last) for p in table.parts]
        self.assertEqual(places(new), places(tablet.plan(new, layout, 0, android_gib=16, linux_gib=65)))
        _, was, now, kept, beside = made.call_args[0]
        run = lambda table, name: (table.part(name).first, table.part(name).last - table.part(name).first + 1)
        self.assertEqual((was, now), (run(old, MACOS_NAME), run(new, MACOS_NAME)))
        self.assertEqual((kept, beside), tuple([run(table, name) for name in ('macos_esp', 'macos_nvram')] for table in (old, new)))

    def test_low_battery_without_charger_stops_before_any_write(self):
        t = self.tablet()
        t.power(29, False)
        app = self.installer(t, 'install', 'macos')
        with self.assertRaisesRegex(ValueError, 'Battery at 29%'), contextlib.redirect_stdout(self.log):
            app.run()
        self.assertEqual(t.events, [])
        t.power(29, True)
        self.run_installer(self.installer(t, 'install', 'macos', run=1))

    def test_started_from_the_boot_menu_reads_abl_identity_from_init(self):
        # The menu's copy of ABL's arguments has no androidboot ones: the slot comes from the GPT.
        t, _ = self.install('macos')
        (t.root / 'proc/cmdline').write_text(UEFI + '\n')
        (t.root / 'run/erhai/abl-cmdline').write_text(MENU_ABL + '\n')
        shell = FakeShell(t)
        fb = LocalFastboot(shell, CFG['disk'])
        self.assertEqual([fb.variable(n) for n in ('current-slot', 'serialno')], ['a', 'FIXTURE'])
        self.assertEqual(int(fb.variable('partition-size:macos_esp'), 16), t.table.part('macos_esp').size)
        app = self.installer(t, 'update')
        self.run_installer(app)
        self.assertEqual(app.model['name'], 'opd2413')

    def test_started_from_menu_without_prjname_falls_back_to_gpt(self):
        t, _ = self.install('macos')
        (t.root / 'proc/cmdline').write_text(UEFI + '\n')
        (t.root / 'run/erhai/abl-cmdline').write_text('androidboot.serialno=FIXTURE\n')
        app = self.installer(t, 'update')
        self.run_installer(app)
        self.assertEqual(app.model['name'], 'opd2413')

        # A mismatched oplusboot.prjname on a menu boot is still rejected.
        (t.root / 'run/erhai/abl-cmdline').write_text('androidboot.serialno=FIXTURE oplusboot.prjname=99999\n')
        with self.assertRaisesRegex(ValueError, 'Wrong board project ID'):
            self.installer(t, 'update').connect()

        # fastboot boot (androidboot.* on /proc/cmdline) still requires oplusboot.prjname.
        (t.root / 'proc/cmdline').write_text(OWN + ' androidboot.serialno=FIXTURE\n')
        (t.root / 'run/erhai/abl-cmdline').write_text(OWN + ' androidboot.serialno=FIXTURE\n')
        with self.assertRaisesRegex(ValueError, 'Wrong board project ID'):
            self.installer(t, 'update').connect()

    def test_abl_s_word_on_the_unlock_is_not_asked(self):
        # This environment is not the OEM's, so ABL starts it only on an unlocked bootloader (12-20: the update stopped).
        t, _ = self.install('macos')
        (t.root / 'run/erhai/abl-cmdline').write_text(ABL.replace('unlocked', 'locked') + '\n')
        self.run_installer(self.installer(t, 'update'))
        self.check_installed(t, 'macos')

    def test_progress_refreshes_the_battery_and_external_power(self):
        t = self.tablet()
        shown = ShownSteps(self.installer(t, 'reinstall-macos', 'macos'))
        for capacity, online in [(74, False), (75, True), (None, True), (0, False)]:
            t.power(capacity or 0, online)
            if capacity is None:
                (t.root / 'sys/class/power_supply/battery/capacity').unlink()
            shown.show_progress()
            frame = shown.sent[-1]
            self.assertEqual((frame['battery'], frame['charging']), (capacity, online))

    def test_a_pen_s_battery_is_not_the_tablet_s(self):
        # As the kernel's HID battery publishes itself (hid-input.c, hidinput_setup_battery); it comes after "battery".
        t = self.tablet()
        t.power(74, False)
        pen = t.root / 'sys/class/power_supply/hid-0018:22D9:0001.0001-battery'
        pen.mkdir()
        for name, value in (('type', 'Battery'), ('scope', 'Device'), ('capacity', 5), ('status', 'Charging'), ('online', 1)):
            (pen / name).write_text(f'{value}\n')
        self.assertEqual(self.installer(t, 'install', 'macos').power(), (74, False))

    def test_unreadable_battery_attributes_leave_the_charge_unknown(self):
        t = self.tablet()
        battery = t.root / 'sys/class/power_supply/battery'
        for name in ('capacity', 'status'):
            # A read that fails, as battmgr's do while the ADSP is down: the file is there.
            (battery / name).unlink()
            (battery / name).mkdir()
        app = self.installer(t, 'install', 'macos')
        self.assertEqual(app.power(), (None, False))
        app.check_power()
        (t.root / 'sys/class/power_supply/usb/online').write_text('1\n')
        self.assertEqual(app.power(), (None, True))


def collapse(items):
    out = []
    for item in items:
        if not out or out[-1] != item:
            out.append(item)
    return out


class SparseWriter(unittest.TestCase):
    def test_raw_fill_and_dont_care_are_written_and_read_back(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            device = root / 'device'
            device.write_bytes(b'\xee' * (6 * BLOCK))
            image = root / 'image.sparse'
            raw = bytes(range(256)) * 16
            image.write_bytes(host.struct.pack('<IHHHHIIII', MAGIC, 1, 0, 28, 12, BLOCK, 5, 3, 0) +
                              host.struct.pack('<HHII', 0xCAC1, 0, 1, 12 + BLOCK) + raw +
                              host.struct.pack('<HHIII', 0xCAC2, 0, 2, 16, 0) +
                              host.struct.pack('<HHII', 0xCAC3, 0, 2, 12))
            self.assertEqual(sparse_write(image, device), 3 * BLOCK)
            data = device.read_bytes()
            self.assertEqual(data[:BLOCK], raw)
            self.assertEqual(data[BLOCK:3 * BLOCK], bytes(2 * BLOCK))
            self.assertEqual(data[3 * BLOCK:], b'\xee' * (3 * BLOCK))
            plain = root / 'plain'
            plain.write_bytes(b'abc' * 100)
            sparse_write(plain, device)
            self.assertEqual(device.read_bytes()[:300], b'abc' * 100)
            plain.write_bytes(bytes(7 * BLOCK))
            with self.assertRaisesRegex(ValueError, 'does not fit'):
                sparse_write(plain, device)


class Protocol(unittest.TestCase):
    """One fresh installation through the server, every message checked against the format the interface reads."""

    SCREENS = {
        'welcome': {'device': dict, 'version': (str, type(None)), 'macos': (str, type(None)),
                    'installed': (dict, type(None)), 'modes': list, 'change': (dict, type(None)),
                    'update_check': (dict, type(None))},
        'layouts': {'disk_gb': int, 'options': list, 'selected': str, 'region': str, 'regions': list},
        'account': {'error': (str, type(None))},
        'wifi': {'networks': list, 'connecting': (str, type(None)), 'error': (str, type(None)),
                 'download_mib': int, 'can_back': bool},
        'confirm': {'mode': str, 'erase': list, 'keep': list, 'sizes': list, 'minutes': int, 'reserved': list,
                    'change': (dict, type(None)), 'relays': list, 'target_version': (str, type(None))},
        'progress': {'mode': str, 'percent': int, 'eta_s': (int, type(None)), 'steps': list,
                     'battery': (int, type(None)), 'charging': bool},
        'done': {'mode': str, 'reboot_in': int, 'reserved': list, 'note': (str, type(None))},
        'error': {'step': str, 'detail': str, 'log': (str, type(None))},
        'host_busy': {},
        'charging': {'battery': int, 'charging': bool, 'filling': bool},   # from the interface itself (main.c)
    }
    DEVICE = {'model': str, 'ram_gb': int, 'disk_gb': int, 'battery': (int, type(None)), 'charging': bool,
              'systems': list}
    IDS = dict(erase={'android_data', 'android_system', 'macos_data', 'linux_data', 'all'},
               step={'check', 'partition', 'download', 'assemble', 'boot'}, reserved={'linux'},
               state={'pending', 'active', 'done'}, error={'auth', 'dhcp', 'dns', 'proxy', 'timeout', None},
               check={'checking', 'up_to_date', 'error'},
               mode={'update', 'reinstall-macos', 'install', 'restore-android', 'update-installer', 'resize'})

    def check(self, line):
        self.assertNotIn('\n', line)
        message = json.loads(line)
        screen = message['screen']
        self.assertIn(screen, self.SCREENS)
        self.assertEqual(set(message), {'screen', *self.SCREENS[screen]}, line)
        for key, kind in self.SCREENS[screen].items():
            self.assertIsInstance(message[key], kind, f'{screen}.{key}')
        self.assertIn(message.get('mode', 'install'), self.IDS['mode'])
        if message.get('change'):
            self.assertEqual({key: type(value) for key, value in message['change'].items()},
                             {'from': type(message['change']['from']), 'to': str, 'gib': int})
        if screen == 'welcome':
            self.assertEqual(set(message['device']), set(self.DEVICE))
            for key, kind in self.DEVICE.items():
                self.assertIsInstance(message['device'][key], kind, key)
            self.assertLessEqual(set(message['modes']), self.IDS['mode'])
            if message['update_check']:
                self.assertEqual(set(message['update_check']), {'state', 'version', 'detail'})
                self.assertIn(message['update_check']['state'], self.IDS['check'])
        elif screen == 'layouts' and not message['regions']:   # only sizes: the system that can give space, and macOS
            (option,) = message['options']
            (system, gib, least), (name, _, _) = option['parts']
            self.assertEqual(name, 'macos')
            self.assertIn(system, LAYOUT_SYSTEMS[option['id']])
            self.assertLessEqual(least, gib)
        elif screen == 'layouts':
            self.assertEqual([o['id'] for o in message['options']], list(LAYOUT_SYSTEMS))
            for option in message['options']:
                self.assertEqual({name for name, _, _ in option['parts']}, set(LAYOUT_SYSTEMS[option['id']]))
                self.assertTrue(all(isinstance(gib, int) and least <= gib for _, gib, least in option['parts']))
            self.assertEqual(message['regions'], ['zh_CN', 'zh_TW', 'en_US', 'en_GB', 'ja_JP', 'ko_KR'])
        elif screen == 'wifi':
            self.assertIn(message['error'], self.IDS['error'])
            for network in message['networks']:
                self.assertEqual(set(network), {'ssid', 'signal', 'secure'})
        elif screen == 'confirm':
            self.assertLessEqual(set(message['erase']) | set(message['keep']), self.IDS['erase'])
            self.assertLessEqual(set(message['reserved']), self.IDS['reserved'])
        elif screen == 'done':
            self.assertLessEqual(set(message['reserved']), self.IDS['reserved'])
        elif screen == 'progress':
            self.assertTrue(0 <= message['percent'] <= 100)
            for step in message['steps']:
                self.assertIn(step['id'], self.IDS['step'])
                self.assertIn(step['state'], self.IDS['state'])
                extra = set(step) - {'id', 'state'}
                self.assertIn(extra, (set(), {'done_bytes', 'total_bytes', 'rate_bps'}))
                if extra:
                    self.assertIsInstance(step['rate_bps'], (int, type(None)))
        elif screen == 'error':
            self.assertIn(message['step'], self.IDS['step'])
        return message

    def test_the_interface_samples_have_this_format(self):
        samples = REPO / 'boot/installer/ui/samples.jsonl'
        if not samples.is_file():
            self.skipTest('the interface is not in this tree')
        for line in samples.read_text().splitlines():
            self.check(line)

    def test_a_fresh_installation_message_by_message(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        flows.setUp()
        self.addCleanup(flows.doCleanups)
        t = flows.tablet()
        shell = FakeShell(t)
        net = flows.dir / 'erhai-net'
        net.write_text('#!/bin/sh\ncase "$1" in\n'
                       'scan) echo \'{"ssid":"home","signal":3,"secure":true}\';;\n'
                       'status) echo \'{"state":"DISCONNECTED","ssid":"","ip":""}\';;\n'
                       'connect) [ "$4" = right ] || { echo auth; exit 1; };;\nesac\n')
        net.chmod(0o755)
        sent = []
        runs = iter(range(100))
        options = dict(shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']), assembly=t.assembly,
                       board_toml=flows.fx.board_toml, gop_toml=flows.fx.gop_toml)

        def make(mode, **kwargs):
            kwargs['work'] = flows.dir / f'server-work-{next(runs)}'
            return tablet.TabletInstaller(mode, **kwargs)
        reboots = []
        marks = []
        server = setup.Server(sent.append, installer=make, net=str(net),
                              release=dict(version='0.14.0', macos='27.3 (26C62)'),
                              reboot=reboots.append, installer_options=options, mark=lambda: marks.append(1))
        server.start()
        secret = 'quoted"\\value'
        actions = [dict(action='lang', value='en'), dict(action='mode', value='install'),
                   dict(action='layout', id='android-linux-macos', region='ja_JP', sizes=dict(android=100, linux=128)),
                   dict(action='account', user='Bad', password=secret, confirm=secret),
                   dict(action='account', user='local_1', password=secret, confirm='wrong'),
                   dict(action='account', user='local_1', password=secret, confirm=secret), dict(action='wifi_scan'),
                   dict(action='wifi_connect', ssid='home', psk='wrong'),
                   dict(action='wifi_connect', ssid='home', psk='right'), dict(action='back'),
                   dict(action='wifi_connect', ssid='home', psk='right'), dict(action='confirm')]
        for action in actions:
            server.handle(action)
            if server.worker:
                server.worker.join()
        server.handle(dict(action='reboot'))
        server.handle(dict(action='reboot'))
        messages = [self.check(line) for line in sent]
        screens = collapse([m['screen'] for m in messages])
        self.assertEqual(screens, ['welcome', 'layouts', 'account', 'wifi', 'confirm', 'wifi', 'confirm', 'progress', 'done'])
        self.assertEqual(messages[0]['modes'], ['install'])
        self.assertIn('auth', [m['error'] for m in messages if m['screen'] == 'wifi'])
        back = messages[[m['screen'] for m in messages].index('confirm') + 1]
        self.assertEqual((back['screen'], back['connecting'], back['error']), ('wifi', None, None))
        progress = [m for m in messages if m['screen'] == 'progress']
        self.assertEqual([s['id'] for s in progress[0]['steps']],
                         ['check', 'partition', 'download', 'assemble', 'boot'])
        # The layout has Linux: its partitions are made and left for the Linux project's installer.
        self.assertEqual([m['reserved'] for m in messages if m['screen'] in ('confirm', 'done')], [['linux']] * 3)
        self.assertEqual(progress[-1]['percent'], 100)
        self.assertEqual({m['mode'] for m in messages if 'mode' in m}, {'install'})
        self.assertEqual([m['sizes'][1:] for m in messages if m['screen'] == 'confirm'], [[['linux', 128], ['android', 100]]] * 2)
        self.assertEqual({key: gib for key, gib in shares(t.table, 'android-linux-macos').items() if key != 'macos'},
                         dict(android=100, linux=128))
        # Installed again, the same layout starts from the sizes the tablet has.
        again = setup.Server(lambda line: None, installer=make, installer_options=options, mark=lambda: None)
        again.start()
        again.handle(dict(action='mode', value='install'))
        self.assertEqual({o['id']: o['parts'][0][:2] for o in again.current()['options'] if 'android' in o['id']},
                         {'android-macos': ['android', 16], 'android-linux-macos': ['android', 100]})
        # The assembly downloads first: the download step shows active, and the share done is the bytes'.
        downloading = [m for m in progress if dict((s['id'], s['state']) for s in m['steps'])['download'] == 'active']
        self.assertTrue(downloading)
        self.assertLess(downloading[0]['percent'], 50)
        self.assertTrue(all(a['percent'] <= b['percent'] for a, b in zip(progress, progress[1:])))
        self.assertEqual(reboots, ['reboot'])
        self.assertGreater(len(marks), len(actions))
        self.assertIn('locale = "ja_JP"', t.assembly.recipes[-1])
        log = flows.esp_files(t)[tablet.LOG].decode()
        self.assertEqual([m['error'] for m in messages if m['screen'] == 'account'], [None, 'user', 'password'])
        settings = tomllib.loads(t.assembly.recipes[-1])['settings']
        self.assertEqual((settings['user'], settings['password']), ('local_1', secret))
        self.assertFalse((server.installer.work / 'recipe.toml').exists())
        self.assertNotIn('quoted', log + ''.join(sent))
        self.assertIn('STEP boot', log)
        if RECORDING:
            Path(RECORDING).write_text('\n'.join(sent) + '\n')

    def test_more_space_for_macos_asks_for_sizes_only(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        flows.setUp()
        self.addCleanup(flows.doCleanups)
        for layout, system, least, erased in (('android-linux-macos', 'linux', 61, []), ('android-macos', 'android', 16, ['android_data'])):
            t = flows.tablet(name=layout)
            app = flows.installer(t, 'install', layout, sizes={system: least + 50})
            flows.run_installer(app)
            shell, sent, made = FakeShell(t), [], []

            def make(mode, **kwargs):
                made.append((mode, kwargs.get('sizes')))
                return mock.Mock(boot_unmarked=False, args=mock.Mock(layout=layout), state=None, has_esp=lambda: False) if mode == 'resize' else \
                    tablet.TabletInstaller(mode, **dict(kwargs, work=flows.dir / f'{layout}-server-work'))
            server = setup.Server(sent.append, installer=make, mark=lambda: None, installer_options=dict(
                shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']), assembly=t.assembly,
                board_toml=flows.fx.board_toml, gop_toml=flows.fx.gop_toml))
            server.start()
            self.assertEqual(server.current()['modes'], ['update', 'reinstall-macos', 'resize', 'install', 'restore-android'])
            server.handle(dict(action='mode', value='resize'))
            macos = shares(t.table, layout)['macos']
            self.assertEqual(server.current()['options'], [dict(id=layout, parts=[[system, least + 50, least], ['macos', macos, macos]])])
            choose = lambda gib: server.handle(dict(action='layout', id=layout, region='', sizes={system: gib}))
            for gib in (least + 50, least - 1, 0):
                choose(gib)
                self.assertEqual(server.current()['screen'], 'layouts')
            choose(least)
            confirm = server.current()
            self.assertEqual((confirm['screen'], confirm['erase'], dict(confirm['sizes'])[system]), ('confirm', erased, least))
            self.assertEqual(dict(confirm['sizes'])['macos'], macos + 50)
            self.assertIn('macos_data', confirm['keep'])
            server.handle(dict(action='back'))
            self.assertEqual(server.current()['options'][0]['parts'], [[system, least, least], ['macos', macos + 50, macos]])
            choose(least)
            server.handle(dict(action='confirm'))
            server.worker.join()
            self.assertEqual(made[-1], ('resize', {system: least}))
            self.assertEqual(server.current()['screen'], 'done')
            for line in sent:
                self.check(line)

    def test_account_only_when_seeding_data(self):
        server = setup.Server(lambda line: None, mark=lambda: None)
        server.probe = mock.Mock()
        server.layouts = lambda: dict(screen='layouts')
        server.confirm = lambda: dict(screen='confirm')
        server.online = lambda: True
        server.send(dict(screen='welcome'))
        server.handle(dict(action='mode', value='reinstall-macos'))
        server.handle(dict(action='layout', id='macos'))
        self.assertEqual(server.current()['screen'], 'account')
        for name in ('root', 'www', 'calendar'):
            server.handle(dict(action='account', user=name, password='a', confirm='a'))
            self.assertEqual(server.current()['error'], 'reserved')
        server.handle(dict(action='account', user='local', password='', confirm=''))
        self.assertEqual(server.current()['error'], 'password')
        server.handle(dict(action='account', user='local', password='first', confirm='first'))
        self.assertEqual(server.current()['screen'], 'confirm')
        server.handle(dict(action='back'))
        self.assertEqual(server.current(), dict(screen='account', error=None))
        server.handle(dict(action='default_account'))
        self.assertFalse(server.account)
        for mode in ('update', 'restore-android'):
            server.send(dict(screen='welcome'))
            server.handle(dict(action='mode', value=mode))
            self.assertEqual(server.current()['screen'], 'confirm')

    def test_a_fault_outside_the_transaction_shows_the_error_screen(self):
        # The first image on a tablet: erhai-net could not start, and the screen froze on the layouts.
        sent = []
        server = setup.Server(sent.append, net='/nonexistent/erhai-net', release={}, reboot=lambda a: None,
                              installer_options={}, mark=lambda: None)
        server.probe = type('Probe', (), {'installed_layout': lambda self: 'macos', 'new_macos': lambda self: None})()
        server.send(dict(screen='welcome'))
        server.handle(dict(action='mode', value='update'))
        error = self.check(sent[-1])
        self.assertEqual((error['screen'], error['step']), ('error', 'check'))
        self.assertIn('erhai-net', error['detail'])

    def test_a_computer_that_drives_the_session_takes_the_screen(self):
        sent, reboots, found = [], [], threading.Event()

        def latest():
            found.wait(10)
            return dict(version='9.0.0')
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        host = Path(folder.name) / 'installer-host'
        with mock.patch.object(setup, 'HOST', host):
            server = setup.Server(sent.append, reboot=reboots.append, mark=lambda: None, latest_release=latest)
            server.welcome = lambda: dict(screen='welcome')
            server.online = lambda: True
            watch = threading.Thread(target=server.watch_host, daemon=True)
            watch.start()
            server.send(server.welcome())
            server.handle(dict(action='check_update'))
            check = server.checking
            host.touch()
            watch.join(10)   # nobody touches the tablet
            self.assertEqual(self.check(sent[-1]), dict(screen='host_busy'))
            shown = len(sent)
            found.set()
            check.join(10)
            for action in ('reboot', 'poweroff', 'confirm', 'back', 'wifi_scan', 'check_update'):
                server.handle(dict(action=action))
            self.assertEqual({json.loads(line)['screen'] for line in sent[shown:]}, {'host_busy'})
            self.assertEqual(reboots, [])

    def test_a_computer_does_not_take_over_what_this_side_does(self):
        sent, reboots, working = [], [], threading.Event()
        with tempfile.NamedTemporaryFile() as host, mock.patch.object(setup, 'HOST', host.name):
            server = setup.Server(sent.append, reboot=reboots.append, mark=lambda: None)
            server.worker = threading.Thread(target=working.wait, daemon=True)
            server.worker.start()
            server.watch_host()
            server.handle(dict(action='reboot'))
            self.assertEqual((sent, reboots), ([], []))
            working.set()
            server.worker.join()
            server.send(dict(screen='done'))
            server.watch_host()
            server.handle(dict(action='reboot'))
            self.assertEqual((len(sent), reboots), (1, ['reboot']))

    def confirm_install(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        flows.setUp()
        self.addCleanup(flows.doCleanups)
        t = flows.tablet()
        shell = FakeShell(t)
        sent = []
        runs = iter(range(100))

        def make(mode, **kwargs):
            kwargs['work'] = flows.dir / f'server-work-{next(runs)}'
            return tablet.TabletInstaller(mode, **kwargs)
        options = dict(shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']), assembly=t.assembly,
                       board_toml=flows.fx.board_toml, gop_toml=flows.fx.gop_toml)
        server = setup.Server(sent.append, installer=make, net='true', release={}, reboot=lambda a: None,
                              installer_options=options, mark=lambda: None)
        server.online = lambda: True
        server.start()
        for action in [dict(action='mode', value='install'), dict(action='layout', id='macos', region='en_GB'),
                       dict(action='default_account')]:
            server.handle(action)
        return server, sent, t

    def test_back_from_wifi_before_and_after_partitioning(self):
        server, sent, t = self.confirm_install()
        before = list(t.events)
        server.handle(dict(action='back'))
        with mock.patch.object(server, 'online', return_value=False):
            server.handle(dict(action='default_account'))
            server.handle(dict(action='wifi_scan'))
            self.assertTrue(json.loads(sent[-1])['can_back'])
            server.handle(dict(action='back'))
            self.assertEqual(json.loads(sent[-1])['screen'], 'account')
            server.handle(dict(action='back'))
            layout = json.loads(sent[-1])
            self.assertEqual((layout['selected'], layout['region'], t.events), ('macos', 'en_GB', before))
            server.handle(dict(action='layout', id='macos'))
            server.handle(dict(action='default_account'))
        with mock.patch.dict(os.environ):
            server.handle(dict(action='wifi_connect', ssid='home'))
        t.assembly.assemble = mock.Mock(side_effect=RuntimeError('download stopped'))
        server.handle(dict(action='confirm'))
        server.worker.join()
        self.assertEqual(json.loads(sent[-1])['step'], 'download')
        server.handle(dict(action='back'))   # Retry while online
        self.assertEqual(json.loads(sent[-1])['screen'], 'confirm')
        server.handle(dict(action='back'))   # the Wi-Fi screen from before the write
        self.assertFalse(json.loads(sent[-1])['can_back'])

    def test_back_after_a_retry_without_a_network(self):
        server, sent, t = self.confirm_install()
        t.assembly.preflight = mock.Mock(side_effect=RuntimeError('no kernel'))
        server.handle(dict(action='confirm'))
        server.worker.join()
        self.assertEqual(json.loads(sent[-1])['step'], 'check')
        with mock.patch.object(server, 'online', return_value=False):
            server.handle(dict(action='back'))   # Retry
        self.assertEqual(json.loads(sent[-1])['screen'], 'wifi')
        with mock.patch.dict(os.environ):
            server.handle(dict(action='wifi_connect', ssid='home'))
        shown = []
        while len(server.history) > 1:
            shown.append(json.loads(sent[-1])['screen'])
            server.handle(dict(action='back'))
        self.assertEqual(shown, ['confirm', 'wifi', 'account', 'layouts'])

    def test_change_network_waits_for_cleanup_and_confirmation(self):
        server, sent, t = self.confirm_install()
        shell = server.options['shell']
        assemble = t.assembly.assemble

        def slow(**kwargs):
            server.handle(dict(action='change_network'))
            server.handle(dict(action='change_network'))
            if kwargs['progress']('download', 1, 2) is False:
                raise InterruptedError('download interrupted')
            return assemble(**kwargs)

        def resume(**kwargs):
            self.assertIsNone(kwargs['progress']('download', 1, 2))
            server.step('assemble')
            server.handle(dict(action='change_network'))
            self.assertFalse(server.network_change.is_set())
            return assemble(**kwargs)

        t.assembly.assemble = slow
        server.handle(dict(action='confirm'))
        server.worker.join()
        self.assertEqual(json.loads(sent[-1])['screen'], 'wifi')
        self.assertFalse(json.loads(sent[-1])['can_back'])
        self.assertEqual(shell.commands[-1], 'blockdev --setro ' + CFG['disk'])
        self.assertFalse((server.installer.work / 'recipe.toml').exists())
        before = list(t.events)
        with mock.patch.dict(os.environ), mock.patch.object(socket, 'create_connection'):
            server.handle(dict(action='wifi_connect', ssid='other', proxy='10.0.0.1:8080'))
            self.assertEqual(os.environ['https_proxy'], 'http://10.0.0.1:8080')
            self.assertEqual((json.loads(sent[-1])['screen'], t.events), ('confirm', before))
            t.assembly.assemble = resume
            server.handle(dict(action='confirm'))
            server.worker.join()
        self.assertEqual(json.loads(sent[-1])['screen'], 'done')
        self.assertTrue(server.installer.resumed)
        self.assertFalse(any(e[0] in ('table', 'format') for e in t.events[len(before):]))

    def test_change_network_does_not_hide_cleanup_failure(self):
        server, sent, t = self.confirm_install()
        shell = server.options['shell']
        run = shell.run

        def fail_restore(command, *args, **kwargs):
            if command == 'blockdev --setro ' + CFG['disk']:
                raise RuntimeError('could not restore read-only')
            return run(command, *args, **kwargs)

        def slow(**kwargs):
            server.handle(dict(action='change_network'))
            shell.run = fail_restore
            if kwargs['progress']('download', 1, 2) is False:
                raise InterruptedError('download interrupted')

        t.assembly.assemble = slow
        server.handle(dict(action='confirm'))
        server.worker.join()
        error = json.loads(sent[-1])
        self.assertEqual((error['screen'], error['detail']), ('error', 'could not restore read-only'))

    def test_an_error_shows_the_step_and_retry_carries_on(self):
        server, sent, t = self.confirm_install()
        shell, make, options = server.options['shell'], server.make, server.options
        assemble = t.assembly.assemble
        failures = [RuntimeError('HTTP 404 for https://example.invalid/part')]

        def flaky(**kwargs):
            if failures:
                raise failures.pop()
            return assemble(**kwargs)
        t.assembly.assemble = flaky
        server.handle(dict(action='confirm'))
        server.worker.join()
        error = json.loads(sent[-1])
        self.assertEqual((error['screen'], error['step'], error['log']), ('error', 'download', tablet.LOG))
        self.assertIn('HTTP 404', error['detail'])
        self.assertFalse((server.installer.work / 'recipe.toml').exists())
        # Started again, the installer offers what the stopped installation was given.
        shown = []
        again = setup.Server(shown.append, installer=make, reboot=lambda a: None, installer_options=options, mark=lambda: None)
        again.start()
        again.handle(dict(action='mode', value='install'))
        self.assertEqual([json.loads(shown[-1])[key] for key in ('screen', 'selected', 'region')], ['layouts', 'macos', 'en_GB'])
        server.handle(dict(action='back'))
        self.assertEqual(json.loads(sent[-1])['screen'], 'confirm')
        # A computer that drives the tablet over USB keeps this side from writing.
        driven, before = shell.path(setup.HOST), list(t.events)
        driven.touch()
        with mock.patch.object(setup, 'HOST', driven):
            server.handle(dict(action='confirm'))
        self.assertEqual((json.loads(sent[-1]), t.events), (dict(screen='host_busy'), before))
        server.handle(dict(action='confirm'))
        server.worker.join()
        self.assertEqual(json.loads(sent[-1]), dict(screen='done', mode='install', reboot_in=setup.REBOOT_SECONDS, reserved=[], note=None))
        # The retry carried on from the ESP: the GPT and the ESP format were not done twice.
        self.assertEqual([e for e in t.events if e[0] in ('table', 'format')], [('table', 'gpt'), ('format', 'macos_esp',
                                                                                    str(t.table.part('macos_esp').first))])
        # A slot that could not be marked is a note on the last screen, which then waits for the user.
        t.mark_report = 'WARNING boot_a is not marked'
        server.mode = 'update'
        server.run()
        self.assertEqual(json.loads(sent[-1]), dict(screen='done', mode='update', reboot_in=0, reserved=[], note='unmarked'))
        # Android in slot B needs the bootloader, by way of the user's computer.
        t.slots = host.slots_line(TabletFlows.aux[1], android='b')
        server.reboot_command = mock.Mock()
        server.mode = 'restore-android'
        server.run()
        self.assertEqual(json.loads(sent[-1]), dict(screen='done', mode='restore-android', reboot_in=0, reserved=[], note='slot-b'))
        server.handle(dict(action='reboot'))
        server.reboot_command.assert_called_once_with('reboot-bootloader')
        for line in sent:
            self.check(line)

    def test_work_cleanup_and_update_download_cache_reuse(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        flows.setUp()
        self.addCleanup(flows.doCleanups)
        t, _ = flows.install('macos')
        shell = FakeShell(t)
        fb = RecordingFastboot(shell, CFG['disk'])
        common = dict(shell=shell, fastboot=fb, assembly=t.assembly,
                      board_toml=flows.fx.board_toml, gop_toml=flows.fx.gop_toml)

        # 1) connect() failure must still remove the owned /run/erhai-installer-* work directory.
        bad_fb = RecordingFastboot(shell, CFG['disk'])
        bad_fb.variable = lambda name: 'b' if name == 'current-slot' else fb.variable(name)
        failed_connect = tablet.TabletInstaller('update', **{**common, 'fastboot': bad_fb})
        with self.assertRaises(ValueError):
            failed_connect.run()
        self.assertFalse(failed_connect.work.exists())

        # 2) Failed same-macOS update cleans self.work, passes out under self.work, and keeps download cache.
        seen = []
        real_update = t.assembly.update

        def fail_update(esp, layout, downloads, progress, model, product, prebuilt_source=None, out=None):
            seen.append((Path(downloads), out and Path(out)))
            (Path(downloads) / 'prebuilt').mkdir(parents=True, exist_ok=True)
            (Path(downloads) / 'prebuilt/archive.tar.gz').write_bytes(b'cached')
            (Path(downloads) / 'kc.part').write_bytes(b'partial')
            raise OSError('network dropped')

        t.assembly.update = fail_update
        first = tablet.TabletInstaller('update', **common)
        with self.assertRaises(OSError):
            first.run()
        self.assertFalse(first.work.exists())
        self.assertIsNotNone(seen[0][1])
        self.assertEqual(seen[0][1].parent, first.work)
        cache = seen[0][0]
        self.assertTrue((cache / 'prebuilt/archive.tar.gz').is_file())
        self.assertTrue((cache / 'kc.part').is_file())

        # 3) Retry reuses the exact same download cache and clears both self.work and the cache on success.
        def succeed_update(esp, layout, downloads, progress, model, product, prebuilt_source=None, out=None):
            seen.append((Path(downloads), out and Path(out)))
            self.assertEqual(Path(downloads), cache)
            self.assertEqual((Path(downloads) / 'prebuilt/archive.tar.gz').read_bytes(), b'cached')
            return real_update(esp, layout, downloads, progress, model, product, prebuilt_source=prebuilt_source, out=out)

        t.assembly.update = succeed_update
        second = tablet.TabletInstaller('update', **common)
        second.run()
        self.assertFalse(second.work.exists())
        self.assertEqual(seen[1][1].parent, second.work)
        self.assertFalse(cache.exists())

    def test_server_with_owned_work_flushes_log_and_cleans_probe(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        flows.setUp()
        self.addCleanup(flows.doCleanups)
        t = flows.tablet()
        shell = FakeShell(t)
        sent = []
        options = dict(shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']), assembly=t.assembly,
                       board_toml=flows.fx.board_toml, gop_toml=flows.fx.gop_toml)
        server = setup.Server(sent.append, installer=tablet.TabletInstaller, net='true', release={},
                              reboot=lambda a: None, installer_options=options, mark=lambda: None)
        server.online = lambda: True
        server.start()
        first_probe_work = server.probe.work
        self.assertTrue(first_probe_work.is_dir())
        # Re-entering start() cleans up the replaced probe's owned work directory.
        server.start()
        self.assertFalse(first_probe_work.exists())
        self.assertTrue(server.probe.work.is_dir())

        for action in [dict(action='mode', value='install'), dict(action='layout', id='macos', region='en_GB'),
                       dict(action='default_account')]:
            server.handle(action)
        assemble = t.assembly.assemble
        t.assembly.assemble = mock.Mock(side_effect=RuntimeError('HTTP 404'))
        server.handle(dict(action='confirm'))
        server.worker.join()
        error = json.loads(sent[-1])
        self.assertEqual((error['screen'], error['log']), ('error', tablet.LOG))
        self.assertFalse(server.installer.work.exists())
        self.assertIn(tablet.LOG, flows.esp_files(t))

        # Retry succeeds, removes owned work, and still flushes the final log to the ESP.
        t.assembly.assemble = assemble
        server.handle(dict(action='back'))
        server.handle(dict(action='confirm'))
        server.worker.join()
        self.assertEqual(json.loads(sent[-1])['screen'], 'done')
        self.assertFalse(server.installer.work.exists())
        self.assertIn(tablet.LOG, flows.esp_files(t))

    def test_resume_after_assemble_completed_when_esp_files_fail(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        flows.setUp()
        self.addCleanup(flows.doCleanups)
        t, _ = flows.install('macos')
        shell = FakeShell(t)
        sent = []
        runs = iter(range(200))
        fail_files = [True]

        def make(mode, **kwargs):
            kwargs['work'] = flows.dir / f'resume-work-{next(runs)}'
            inst = tablet.TabletInstaller(mode, **kwargs)
            orig_files = inst.write_esp_files

            def flaky_files(table):
                if fail_files:
                    fail_files.pop()
                    raise RuntimeError('simulated ESP write failure')
                return orig_files(table)
            inst.write_esp_files = flaky_files
            return inst

        options = dict(shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']), assembly=t.assembly,
                       board_toml=flows.fx.board_toml, gop_toml=flows.fx.gop_toml)
        server = setup.Server(sent.append, installer=make, net='true', release={}, reboot=lambda a: None,
                              installer_options=options, mark=lambda: None)
        server.online = lambda: True
        server.start()
        for action in [dict(action='mode', value='reinstall-macos'), dict(action='layout', id='macos', region='zh_CN'),
                       dict(action='default_account'), dict(action='confirm')]:
            server.handle(action)
            if server.worker:
                server.worker.join()
        error = json.loads(sent[-1])
        self.assertEqual((error['screen'], error['step']), ('error', 'boot'))
        self.assertIn('simulated ESP write failure', error['detail'])

        events_before_resume = len(t.events)
        resume_start = len(sent)
        server.handle(dict(action='retry'))
        server.handle(dict(action='confirm'))
        server.worker.join()
        last = json.loads(sent[-1])
        self.assertEqual(last['screen'], 'done', last)
        resumed_events = t.events[events_before_resume:]
        self.assertEqual([e[0] for e in resumed_events if e[0] in ('format', 'flash')], [])
        self.assertEqual([e for e in resumed_events if e[0] == 'assemble'], [('assemble', MACOS_NAME)])
        saw_download_or_assemble = False
        for line in sent[resume_start:]:
            msg = self.check(line)
            if msg.get('screen') != 'progress':
                continue
            states = {s['id']: s['state'] for s in msg['steps']}
            if states['download'] == 'active' or states['assemble'] == 'active':
                saw_download_or_assemble = True
            if not saw_download_or_assemble:
                self.assertNotEqual(states['boot'], 'active', msg)
        self.assertTrue(saw_download_or_assemble)


class ProgressRate(unittest.TestCase):
    """The download rate and remaining time the progress screen shows."""

    TOTAL = 13 << 30

    def setUp(self):
        self.now, self.done = 1000.0, 0
        patch = mock.patch.object(setup, 'time', types.SimpleNamespace(monotonic=lambda: self.now))
        patch.start()
        self.addCleanup(patch.stop)
        self.progress = setup.Progress(setup.STEPS['install'], {})
        self.progress.activate('download')

    def receive(self, seconds, rate):
        for _ in range(seconds):
            self.now += 1
            self.done += int(rate)
            self.progress.update('download', self.done, self.TOTAL)

    def shown(self):
        message = self.progress.message()
        return next(s for s in message['steps'] if s['id'] == 'download')['rate_bps'], message['eta_s']

    def test_a_fast_window_after_a_slow_start_shows_the_fast_rate(self):
        self.receive(600, 25e3)
        self.receive(setup.RATE_WINDOW, 40e6)
        rate, eta = self.shown()
        self.assertEqual(rate, 40_000_000)
        later = sum(setup.NOMINAL_BYTES[n] / setup.nominal_rate(n) for n in ('assemble', 'boot'))
        self.assertAlmostEqual(eta, (self.TOTAL - self.done) / 40e6 + later, delta=1)

    def test_a_stall_longer_than_the_window_shows_zero_and_no_remaining_time(self):
        self.receive(30, 40e6)
        self.now += setup.RATE_WINDOW + 1
        self.assertEqual(self.shown(), (0, None))

    def test_no_byte_yet_shows_no_rate(self):
        self.now += 1
        self.assertEqual(self.shown(), (None, None))

    def test_a_local_step_between_its_coarse_stages_keeps_its_remaining_time(self):
        self.receive(30, 40e6)
        self.progress.activate('assemble')
        total = setup.NOMINAL_BYTES['assemble']
        self.now += 60
        self.progress.update('assemble', total // 8, total)
        self.now += 30
        eta = self.progress.message()['eta_s']
        later = setup.NOMINAL_BYTES['boot'] / setup.WRITE_RATE
        self.assertAlmostEqual(eta, (total - total // 8) / (total // 8 / 90) + later, delta=2)

    def test_local_step_first_update_at_same_timestamp_uses_nominal_rate(self):
        total = setup.NOMINAL_BYTES['assemble']
        # First update activates assemble at the same monotonic timestamp (elapsed == 0): must not divide by zero.
        self.progress.update('assemble', total // 8, total)
        eta = self.progress.message()['eta_s']
        want = (total - total // 8) / setup.ASSEMBLE_RATE + setup.NOMINAL_BYTES['boot'] / setup.WRITE_RATE
        self.assertEqual(eta, int(want))


class Release:
    """What a release on the server holds, as the assembly's download() gets it."""

    def __init__(self, version, sha256=None):
        self.image = b'installer-v' + version.encode()
        self.files = {'https://release.example/image': self.image}
        self.target = dict(version=version, tag='v' + version, image_url='https://release.example/image',
                           sha256=sha256 or host.sha(self.image))

    def download(self, url, destination, progress, check):
        Path(destination).write_bytes(self.files[url])
        check(destination)
        return destination

    def __getitem__(self, name):
        return self.download if name == 'download' else ASSEMBLY[name]


class InstalledTablet(unittest.TestCase):
    """A tablet with macOS installed, its power cuts and the interface's server."""

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name)
        self.runs = 0
        self.log = io.StringIO()

    def tablet(self, directory=OWN_DIR, layout='android-macos'):
        """An installed tablet whose menu starts the environment in DIRECTORY on the ESP."""
        table = tablet.plan(host.stock_table(), layout, 0)
        table.parts = [replace(p, guid=str(tablet.uuid.uuid4()).upper()) if not p.guid else p for p in table.parts]
        self.runs += 1
        t = Tablet(self.dir / f'tablet-{self.runs}', table, b'boot', (b'init', b'vendor'))
        esp = t.root / 'espfs' / f'sda{table.part("macos_esp").number}'
        menu = main.menu_config.set_installer(main.menu_config.generate_unixnu_toml(LAYOUT_SYSTEMS[layout], title='Pad'), directory)
        for rel, data in {f'{directory}/{name}': data for name, data in OWN_ENV.items()}.items() | {
                tablet.BACKUP + '/android/boot_a.img': b'stock boot', tablet.LOG: b'log', main.MENU: menu.encode(),
                'EFI/DARWIN/VERSION': b'{"version":"0.16.0","macos":"27.3"}', main.identity.FILE: bytes(64)}.items():
            (esp / rel).parent.mkdir(parents=True, exist_ok=True)
            (esp / rel).write_bytes(data)
        return t

    def update(self, t, release):
        self.runs += 1
        shell = FakeShell(t)
        with contextlib.redirect_stdout(self.log):
            tablet.TabletInstaller('update-installer', shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']),
                                   work=self.dir / f'work-{self.runs}', assembly=release, target_release=release.target).run()

    def started(self, t):
        """The environment the boot menu starts: its directory and files."""
        files = t.esp()
        entry = next(e for e in tomllib.loads(files[main.MENU].decode())['entry'] if e['id'] == 'installer')
        names = [entry[key].lstrip('/') for key in ('path', 'initrd', 'dtb', 'args_file')]
        return str(Path(names[0]).parent), {name: files.get(rel) for name, rel in zip(tablet.ENV, names)}

    def installer_files(self, t):
        return {rel.removeprefix(tablet.DIR + '/') for rel in t.esp() if rel.startswith(tablet.DIR + '/')}

    def server(self, latest, online=True, directory=OWN_DIR, t=None, version='0.16.0', confirmed=False, make=None, assembly=None):
        t = t or self.tablet(directory)
        self.sent = []
        self.state = self.dir / 'net-state'
        self.state.write_text('{"state":"COMPLETED","ip":"10.0.0.2"}' if online else '{"state":"DISCONNECTED"}')
        net = self.dir / 'erhai-net'
        net.write_text(f'#!/bin/sh\n[ "$1" != status ] || cat {shlex.quote(str(self.state))}\n')
        net.chmod(0o755)
        shell, protocol = FakeShell(t), Protocol()
        server = setup.Server(
            lambda line: self.sent.append(protocol.check(line)), net=str(net), release=dict(version=version, macos='27.3'),
            installer_options=dict(shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']), work=self.dir / 'server',
                                   assembly=assembly),
            reboot=lambda action: None, mark=lambda: None, latest_release=latest, confirmed=confirmed)
        server.make = make or server.make
        with contextlib.redirect_stdout(self.log):
            server.start()
        return server

    def press(self, server, **action):
        """ACTION, and the end of the release check it starts."""
        with contextlib.redirect_stdout(self.log):
            server.handle(action)
            if server.checking:
                server.checking.join(10)
        return self.sent[-1]


class SelfUpdate(InstalledTablet):
    """A tablet that gets another release's installer environment by itself: the ESP, wherever it stops, and the interface."""

    def test_the_menu_starts_a_whole_environment_wherever_the_power_goes(self):
        release = Release('0.17.0')
        new = f'{tablet.DIR}/0.17.0-{host.sha(release.image)[:8]}'
        for directory in (OWN_DIR, tablet.DIR):   # 0.16.0 has its files beside backup/
            before = after = 0
            for at in range(1, 100):
                t = self.tablet(directory)
                with self.subTest(directory=directory, at=at), power_cut(at) as left:
                    try:
                        self.update(t, release)
                    except Stop:
                        pass
                (t.root / tablet.ESP_MOUNT.lstrip('/')).unlink(missing_ok=True)
                where, files = self.started(t)
                self.assertIn((where, files), [(directory, OWN_ENV), (new, released_env(release.image))])
                before, after = before + (where == directory), after + (where == new)
                self.assertEqual(t.esp()[tablet.BACKUP + '/android/boot_a.img'], b'stock boot')
                if left[0] > 0:
                    break
                self.update(t, release)
                self.assertEqual(self.started(t), (new, released_env(release.image)))
                if directory == OWN_DIR:   # 0.16.0's files stay when the power goes before they are removed
                    self.assertEqual(self.installer_files(t), {
                        'backup/android/boot_a.img', 'install.log', *(f'{Path(new).name}/{name}' for name in tablet.ENV)})
            self.assertTrue(before > 8 and after > 2, (before, after))
            self.assertEqual(self.installer_files(t), {
                'backup/android/boot_a.img', 'install.log', *(f'{Path(new).name}/{name}' for name in tablet.ENV)})
            self.assertEqual(t.events, [('next-boot', 'update')])

    def test_the_environment_is_on_the_disk_before_the_menu_names_it_and_the_old_one_goes_after(self):
        t, release, order = self.tablet(), Release('0.17.0'), []
        run, rename, remove = FakeShell.run, Path.replace, shutil.rmtree

        def shell(channel, command, *args, **kwargs):
            if command == 'sync':
                order.append('sync')
            return run(channel, command, *args, **kwargs)

        def replaced(path, target):
            order.append(Path(target).name)
            return rename(path, target)

        def removed(path, **kwargs):
            order.append('remove')
            return remove(path, **kwargs)
        with mock.patch.object(FakeShell, 'run', shell), mock.patch.object(Path, 'replace', replaced), \
                mock.patch.object(shutil, 'rmtree', removed):
            self.update(t, release)
        self.assertEqual(order[:order.index('remove') + 1], [*tablet.ENV, 'sync', Path(main.MENU).name, 'sync', 'remove'])

    def test_an_image_that_is_not_the_released_one_changes_nothing(self):
        t = self.tablet()
        before = t.esp()
        with self.assertRaisesRegex(ValueError, 'SHA-256 .*, expected 0000'):
            self.update(t, Release('0.17.0', '0' * 64))
        self.assertEqual({rel: data for rel, data in t.esp().items() if not rel.endswith('installer.img')}, before)
        self.assertEqual(t.events, [])

    def test_without_room_the_one_there_stays(self):
        release = Release('0.17.0')
        for enough in (0, 1):   # for nothing, and for the download but not for what is in it
            t = self.tablet()
            before = t.esp()
            free = iter([1 << 20] * enough + [1])
            with self.subTest(enough=enough), self.assertRaisesRegex(ValueError, 'which has 0 MiB free; the one there stays'), \
                    mock.patch.object(tablet.TabletInstaller, 'need_writable'), \
                    mock.patch.object(tablet.os, 'statvfs', lambda path: types.SimpleNamespace(f_frsize=4096, f_bavail=next(free))):
                self.update(t, release)
            self.assertEqual(t.esp(), before)
            self.assertEqual(t.events, [])

    def test_another_build_of_the_same_version_has_a_directory_of_its_own(self):
        self.assertNotEqual(*(tablet.env_directory('0.17.0', f'a erhai.initrd_sha256={digit * 64} b') for digit in '12'))

    def test_the_newest_published_release_with_the_image_and_its_digest_is_the_latest(self):
        def release(tag, name='installer.img', digest='sha256:' + 'a' * 64, draft=False):
            return dict(tag_name=tag, draft=draft, prerelease=True,
                        assets=[dict(name=name, browser_download_url=f'https://x/{tag}/{name}', digest=digest)])
        releases = [release('v0.18.0', draft=True), release('v0.17.12', digest=None), release('v0.17.11', 'other.img'),
                    release('v0.17.9'), release('v0.17.10'), release('nightly')]
        for entries, want in ((releases, '0.17.10'), ([], None)):
            with mock.patch.dict(tablet.NET_GUARD, open_url=lambda request, timeout, **kwargs: io.BytesIO(json.dumps(entries).encode())):
                got = tablet.latest_release()
            self.assertEqual(got and got['version'], want)
            self.assertEqual(got and got['sha256'], want and 'a' * 64)
        self.assertIsNone(tablet.parse_version('nightly'))

    # The interface.

    def boot_tablet(self, mask, layout='android-macos'):
        t = self.tablet(layout=layout)
        self.enterContext(mock.patch.object(tablet.TabletInstaller, 'inspect_boot', return_value=(True, dict(have_android=True))))
        chosen = t.root / 'proc/device-tree/chosen'
        chosen.mkdir(parents=True)
        (chosen / 'erhai,installed-os').write_bytes(mask.to_bytes(4, 'big'))
        return t

    def test_welcome_changes_only_the_boot_default(self):
        for layout, mask, target in [('android-macos', 6, 'android'), ('android-linux-macos', 14, 'linux')]:
            with self.subTest(layout=layout):
                t = self.boot_tablet(mask, layout)
                before = t.esp()
                server = self.server(None, t=t)
                boot = self.sent[-1]['installed']['boot']
                self.assertEqual(boot, dict(systems=list(LAYOUT_SYSTEMS[layout]), default='macos'))
                restarts = []
                server.reboot_command = restarts.append
                self.press(server, action='default_system', value='macos')
                self.assertFalse(t.checked)
                shown = self.press(server, action='default_system', value=target)
                self.assertEqual(shown['installed']['boot']['default'], target)
                self.assertTrue(shown['installed']['boot']['saved'])
                self.assertFalse(restarts)
                self.press(server, action='reboot')
                self.assertEqual(restarts, ['reboot'])
                before[main.MENU] = before[main.MENU].replace(b'default = "macos"', f'default = "{target}"'.encode())
                self.assertEqual(t.esp(), before)
                self.assertEqual(len(t.checked), 1)
                self.assertIn('blockdev --setro ' + CFG['disk'], server.probe.channel.commands)

    def test_only_bootable_systems_are_choices(self):
        for mask in (4, 6):
            t = self.boot_tablet(mask, 'android-linux-macos')
            menu = t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}' / main.MENU
            menu.write_text(main.menu_config.set_default_system(menu.read_text(), 'linux'))
            server = self.server(None, t=t)
            boot = self.sent[-1]['installed'].get('boot')
            self.assertEqual(boot, None if mask == 4 else dict(systems=['macos', 'android'], default='macos'))
            for value in ('linux', 'installer', 'reset'):
                self.press(server, action='default_system', value=value)
            self.assertFalse(t.checked)

    def test_default_write_error_preserves_the_menu(self):
        for failure in ('power', 'fsync', 'readback'):
            with self.subTest(failure=failure):
                t = self.boot_tablet(6)
                if failure == 'power':
                    t.power(1, False)
                before = t.esp()[main.MENU]
                server = self.server(None, t=t)
                with contextlib.ExitStack() as stack:
                    if failure == 'fsync':
                        stack.enter_context(mock.patch.object(tablet.os, 'fsync', side_effect=OSError('disk full')))
                    if failure == 'readback':
                        stack.enter_context(mock.patch.object(main, 'digest', side_effect=['wrong', 'expected']))
                    error = self.press(server, action='default_system', value='android')
                self.assertEqual(error['screen'], 'error')
                self.assertIn({'power': 'Battery', 'fsync': 'disk full', 'readback': 'reads back differently'}[failure],
                              error['detail'])
                self.assertEqual(t.esp()[main.MENU], before)
                if failure == 'power':
                    self.assertFalse(t.checked)
                else:
                    self.assertEqual(server.probe.channel.commands[-1], 'blockdev --setro ' + CFG['disk'])
                self.assertEqual(self.press(server, action='retry')['installed']['boot']['default'], 'macos')

    def test_default_readback_error_reprobes_the_active_menu(self):
        server = self.server(None, t=self.boot_tablet(6))
        with mock.patch.object(server.probe, 'read_esp', return_value={}):
            self.assertEqual(self.press(server, action='default_system', value='android')['screen'], 'error')
        boot = self.press(server, action='retry')['installed']['boot']
        self.assertEqual(boot['default'], 'android')
        self.assertNotIn('saved', boot)

    def test_what_a_release_check_finds_is_shown(self):
        found = Release('0.16.0').target
        server = self.server(lambda: found)
        self.assertEqual(self.press(server, action='check_update')['update_check'],
                         dict(state='up_to_date', version='0.16.0', detail=None))
        self.assertEqual([m['update_check'] and m['update_check']['state'] for m in self.sent], [None, 'checking', 'up_to_date'])
        self.press(server, action='mode', value='install')
        self.assertIsNone(self.press(server, action='back')['update_check'])

        found = Release('0.17.0').target
        shown = self.press(server, action='check_update')
        self.assertEqual((shown['screen'], shown['mode'], shown['target_version'], shown['erase']),
                         ('confirm', 'update-installer', '0.17.0', []))
        self.assertEqual(self.press(server, action='back')['screen'], 'welcome')
        self.press(server, action='mode', value='restore-android')
        self.assertIsNone(self.sent[-1]['target_version'])

    def test_third_party_sources_are_asked_only_with_leave(self):
        relays = list(ASSEMBLY['RELAYS'])
        for source, allowed, want in (('auto', False, {}), ('github', True, {}), ('auto', True, dict(first_relay=None)),
                                      ('gh-proxy.org', True, dict(first_relay='https://gh-proxy.org/'))):
            server, made = self.server(lambda: Release('0.17.0').target), []
            shown = self.press(server, action='check_update')

            def make(mode, **options):
                made.append(options)
                raise OSError('far enough')
            server.make = make
            self.assertEqual(shown['relays'], ['gh-proxy.com', 'ghproxy.net', 'gh-proxy.org'])
            server.handle(dict(action='confirm', source=source, relays=allowed))
            server.worker.join(20)
            with self.subTest(source=source, allowed=allowed):
                self.assertEqual({k: made[-1].get(k) for k in ('relays', 'first_relay') if k in made[-1]},
                                 want and dict(want, relays=tuple(relays)))

    def test_files_from_github_go_through_the_measured_sources(self):
        t, asked = self.tablet(), []
        shell, url = FakeShell(t), 'https://github.com/o/r/releases/download/v1/x'
        installer = tablet.TabletInstaller('update', shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']),
                                           work=self.dir / 'routes', relays=('https://a/',),
                                           assembly=dict(ASSEMBLY, routes=lambda *a: asked.append(a) or ['https://a/', '']))
        self.assertEqual([installer.routed(url) for _ in range(2)], [['https://a/' + url, url]] * 2)
        self.assertEqual(installer.routed('http://192.168.1.2/x'), 'http://192.168.1.2/x')
        self.assertEqual(len(asked), 1)

    def test_an_update_shows_what_it_downloads(self):
        # The kernel collection's member and the prebuilt archives; the environment where the ESP has another.
        for directory, mib in ((OWN_DIR, 49), (tablet.DIR + '/0.15.0-b2b2b2b2', 145)):
            server = self.server(lambda: None, online=False, directory=directory)
            server.probe.new_macos = lambda: None
            shown = self.press(server, action='mode', value='update')
            self.assertEqual((shown['screen'], shown['download_mib']), ('wifi', mib))

    def test_an_old_log_does_not_describe_a_new_failure(self):
        server = self.server(lambda: None)
        server.installer = server.probe
        for failure, log in ((None, tablet.LOG), (OSError('No space left on device'), None)):
            with mock.patch.object(server.installer, 'put_bytes', side_effect=failure):
                server.fail('download', RuntimeError('HTTP 404'))
            self.assertEqual(self.sent[-1], dict(screen='error', step='download', detail='HTTP 404', log=log))

    def test_a_check_that_the_user_left_does_not_change_the_screen(self):
        answer = threading.Event()

        def latest():
            answer.wait(10)
            return Release('0.17.0').target
        server = self.server(latest)
        with contextlib.redirect_stdout(self.log):
            server.handle(dict(action='check_update'))
            check = server.checking
            self.assertEqual(self.sent[-1]['update_check']['state'], 'checking')
            server.handle(dict(action='mode', value='install'))
            self.assertEqual(self.sent[-1]['screen'], 'layouts')
            answer.set()
            check.join(10)
        self.assertEqual(self.sent[-1]['screen'], 'layouts')
        self.assertEqual((server.mode, server.target_release), ('install', None))

    def test_a_server_that_does_not_answer_ends_the_check(self):
        with socket.create_server(('127.0.0.1', 0)) as silent, mock.patch.object(tablet, 'RELEASE_TIMEOUT', 0.2):
            server = self.server(lambda: tablet.latest_release('http://127.0.0.1:%d/' % silent.getsockname()[1]))
            shown = self.press(server, action='check_update')
        self.assertEqual((shown['screen'], shown['update_check']['state']), ('welcome', 'error'))
        self.assertIn('timed out', shown['update_check']['detail'])
        self.assertIn('update', shown['modes'])

    def test_a_check_without_a_network_joins_one_first(self):
        server = self.server(lambda: None, online=False)
        shown = self.press(server, action='check_update')
        self.assertEqual(shown['screen'], 'wifi')
        self.assertEqual(shown['download_mib'], 96)
        self.assertTrue(shown['can_back'])
        self.assertEqual(self.press(server, action='back')['screen'], 'welcome')
        self.press(server, action='check_update')
        self.state.write_text('{"state":"COMPLETED","ip":"10.0.0.2"}')
        shown = self.press(server, action='wifi_connect', ssid='home', psk='right', proxy='')
        self.assertEqual((shown['screen'], shown['update_check']['state']), ('welcome', 'up_to_date'))
        self.assertEqual(self.press(server, action='back')['screen'], 'welcome')

    def test_the_network_can_be_changed_before_a_check(self):
        """From the welcome screen, another network or proxy is chosen even when the tablet is online, and the check
        follows the network it gets."""
        for online in (False, True):
            with self.subTest(online=online):
                server = self.server(lambda: None, online=online)
                server.release_check = 0

                def check():
                    server.release_check += 1
                    return None
                server.latest_release = check
                self.press(server, action='check_update')   # online: checks at once; offline: asks for a network
                before = server.release_check if online else 0
                self.assertEqual(self.press(server, action='change_network')['screen'], 'wifi')
                self.assertEqual(server.release_check, before)   # choosing the network itself checks nothing
                with mock.patch.dict(os.environ), mock.patch.object(socket, 'create_connection'):
                    shown = self.press(server, action='wifi_connect', ssid='home', psk='right', proxy='10.0.0.1:8080')
                    self.assertTrue(os.environ['https_proxy'].endswith('10.0.0.1:8080'))
                # The connection's answer waits for the check it starts, so the check has run by now.
                self.assertEqual((shown['screen'], shown['update_check']['state']), ('welcome', 'up_to_date'))
                self.assertEqual(server.release_check, before + 1)
                self.assertEqual(self.press(server, action='back')['screen'], 'welcome')


class Confirmed(InstalledTablet):
    """The one-time start after the user confirmed an update: what is installed, this environment and the update package on
    macOS's Data volume say what comes next."""

    def setUp(self):
        super().setUp()
        self.others = set()   # the names of what another user than root owns
        lstat = Path.lstat

        def owned(path):
            info = lstat(path)
            return os.stat_result((*info[:4], 501 if path.name in self.others else 0, *info[5:]))
        self.enterContext(mock.patch.object(Path, 'lstat', owned))
        self.enterContext(mock.patch.object(tablet.TabletInstaller, 'new_macos', lambda app: self.change))
        self.change = None
        self.archives = {name: b'archive ' + name.encode() for name in ASSEMBLY['update_files']()[1]}
        kernel = b'kernel collection'
        self.kernel = {'kernelcache': kernel}
        files = lambda: (dict(file='kernelcache', bytes=len(kernel), compressed=len(kernel), sha256=host.sha(kernel)), list(self.archives))
        self.enterContext(mock.patch.dict(ASSEMBLY['update_held'].__globals__, update_files=files))
        self.sums = self.dir / 'prebuilt.sha256'   # what the environment that runs has of its own release
        self.sums.write_text(self.listed(self.archives))
        self.loops = []

        def loop(path, offset, size, read_only=False):
            assert read_only
            self.loops.append((path.name, offset, size))
            return '/dev/loop-of-data'
        self.assembly = dict(ASSEMBLY, update_files=files, loop=loop, detach=lambda device: self.loops.remove(self.loops[-1]),
                             update_held=lambda downloads: ASSEMBLY['update_held'](downloads, self.sums))

    @staticmethod
    def listed(files):
        return ''.join(f'{host.sha(data)}  {name}\n' for name, data in files.items())

    def package(self, version='0.17.0', **changed):
        """What erhai-update leaves for VERSION, with the files CHANGED (None: not there)."""
        image = b'ANDROID!'.ljust(64, b'\0') + f'erhai.installer=1 erhai.initrd_sha256={host.sha(version.encode())}'.encode()
        image = image.ljust(576, b'\0') + b'installer-v' + version.encode()
        files = {**self.archives, 'prebuilt-manifest.json': json.dumps(dict(version=version)).encode(), 'installer.img': image}
        files = {**files, 'PREBUILT-SHA256SUMS': self.listed(files).encode(), **self.kernel, **changed}
        return {name: data for name, data in files.items() if data is not None}

    def with_package(self, files, installed='0.16.0'):
        t = self.tablet()
        directory = t.root / 'data' / tablet.PACKAGE
        directory.mkdir(parents=True)
        for parent in (directory, *list(directory.parents)[:3]):
            parent.chmod(0o755)
        for name, data in {**files, 'installer.img.part': b'left', 'progress': b'left'}.items():
            (directory / name).write_bytes(data)
            (directory / name).chmod(0o644)
        version = t.root / f'espfs/sda{t.table.part("macos_esp").number}/EFI/DARWIN/VERSION'
        version.write_text(json.dumps(dict(version=installed, macos='27.3')))
        return t

    def start(self, t, online=False):
        """The environment the boot menu starts for the one-time request. Returns the transactions it begins."""
        directory, files = self.started(t)
        (t.root / 'proc/cmdline').write_text(files['cmdline'].decode() + ABL.removeprefix(OWN) + '\n')
        version = Path(directory).name.split('-')[0]
        (t.root / 'etc/erhai-installer.json').write_text(json.dumps(dict(version=version, url='https://release.example/installer.img')))
        shutil.rmtree(t.root / 'run/erhai/update-downloads', ignore_errors=True)
        self.runs += 1
        began, real = [], tablet.TabletInstaller

        def make(mode, **options):
            app = real(mode, **dict(options, work=self.dir / f'run-{self.runs}-{mode}'))
            if 'events' in options:
                began.append(mode)
                if mode == 'update':
                    app.run = app.connect
            return app
        self.current = self.server(lambda: None, online, t=t, version=version, confirmed=True, make=make, assembly=self.assembly)
        if self.current.worker:
            self.current.worker.join(20)
        return began

    def boot(self, t, online=False):
        """start(), and what it showed last."""
        began = self.start(t, online)
        self.assertEqual(self.loops, [])   # the Data volume is let go
        self.assertFalse((t.root / tablet.DATA_MOUNT.lstrip('/')).is_symlink())
        return self.sent[-1]['screen'], began

    def test_a_package_brings_its_environment_and_then_updates_without_a_network(self):
        t = self.with_package(self.package())
        self.assertEqual(self.boot(t), ('done', ['update-installer']))
        self.assertEqual(t.events, [('next-boot', 'update')])
        self.assertTrue(self.started(t)[0].startswith(tablet.DIR + '/0.17.0-'))
        self.assertEqual(self.sent[-1]['reboot_in'], setup.REBOOT_SECONDS)
        self.assertEqual(self.boot(t), ('done', ['update']))
        self.assertNotIn('confirm', [m['screen'] for m in self.sent])

    def test_the_versions_alone_say_what_is_left_wherever_the_power_goes(self):
        for at in range(1, 100):
            t = self.with_package(self.package())
            with self.subTest(at=at):
                with contextlib.suppress(Stop), power_cut(at) as left:
                    self.start(t)
                self.loops.clear()
                for mount in (tablet.ESP_MOUNT, tablet.DATA_MOUNT):
                    (t.root / mount.lstrip('/')).unlink(missing_ok=True)
                began = [mode for _ in range(2) for mode in self.boot(t)[1]]
                self.assertIn(began[:2], (['update-installer', 'update'], ['update', 'update']))
                if left[0] > 0:
                    break
        self.assertGreater(at, 10)

    def test_what_is_missing_needs_a_network_and_no_second_confirmation(self):
        name = next(iter(self.archives))
        for changed in ({name: None}, {name: b'damaged'}, {'kernelcache': None}):
            with self.subTest(changed=changed):
                t = self.with_package(self.package(**changed))
                self.assertEqual(self.boot(t), ('done', ['update-installer']))
                self.assertEqual(self.boot(t), ('wifi', []))
                self.state.write_text('{"state":"COMPLETED","ip":"10.0.0.2"}')
                self.press(self.current, action='wifi_connect', ssid='home', psk='right', proxy='')
                self.current.worker.join(20)
                self.assertEqual((self.sent[-1]['screen'], self.sent[-1]['mode']), ('done', 'update'))
                self.assertNotIn('confirm', [m['screen'] for m in self.sent])
                self.assertEqual(self.boot(t, online=True), ('done', ['update']))

    def test_another_macos_needs_a_network(self):
        t = self.with_package(self.package())
        self.boot(t)
        self.change = {'from': '27.3', 'to': '27.4', 'gib': 24}
        self.assertEqual(self.boot(t), ('wifi', []))
        # Going back is a choice: what follows is confirmed as usual.
        self.assertEqual(self.press(self.current, action='back')['screen'], 'welcome')
        self.state.write_text('{"state":"COMPLETED","ip":"10.0.0.2"}')
        self.assertEqual(self.press(self.current, action='mode', value='update')['screen'], 'confirm')

    def test_a_bad_package_is_as_none(self):
        no_version = {'prebuilt-manifest.json': b'{"version": "next"}'}
        unread = self.package(**no_version)
        unread['PREBUILT-SHA256SUMS'] = self.listed(unread).encode()
        for name, files in dict(
                none=None, image_missing=self.package(**{'installer.img': None}), image=self.package(**{'installer.img': b'x'}),
                manifest=self.package(**no_version), sums=self.package(**{'PREBUILT-SHA256SUMS': None}), version=unread,
                same=self.package('0.16.0'), older=self.package('0.15.9')).items():
            with self.subTest(name):
                t = self.with_package(files) if files else self.tablet()
                self.assertEqual(self.boot(t), ('welcome', []))
                self.assertEqual(t.events, [])

    def test_the_version_that_does_not_start_is_installed_again(self):
        # The ESP names 0.17.0, which the package has too; the environment there is its own, or the one before.
        for starts in range(4):
            with self.subTest(starts=starts):
                t = self.with_package(self.package())
                self.boot(t)
                (t.root / f'espfs/sda{t.table.part("macos_esp").number}/EFI/DARWIN/VERSION').write_text('{"version": "0.17.0"}')
                before = self.with_package(self.package(), installed='0.17.0')
                t.failed_starts = before.failed_starts = starts
                self.assertEqual(self.boot(t), ('done', ['update']) if starts >= 2 else ('welcome', []))
                self.assertEqual(self.boot(before), ('done', ['update-installer']) if starts >= 2 else ('welcome', []))

    def test_the_version_that_does_not_start_is_not_installed_again_unasked(self):
        damaged = self.package(**{'installer.img': b'x'})
        for name, files in dict(none=None, older=self.package('0.15.9'), damaged=damaged).items():
            for starts in (2, 3, 6):
                with self.subTest(name, starts=starts):
                    t = self.with_package(files) if files else self.tablet()
                    t.failed_starts = starts
                    self.assertEqual(self.boot(t), ('welcome', []))
                    self.assertEqual(t.events, [])

    def test_a_package_older_than_the_environment_is_left(self):
        t = self.with_package(self.package('0.17.0'))
        self.update(t, Release('0.18.0'))
        self.assertEqual(self.boot(t), ('done', ['update']))
        self.assertIn('No update package: version 0.17.0 is older than this environment', self.current.log.text())

    def test_relays_allowed_on_the_desktop_bring_what_is_missing(self):
        name = next(iter(self.archives))
        for allowed in ({}, dict(relays=b'')):
            t, seen = self.with_package(self.package(**{name: None}, **allowed)), []
            self.boot(t)
            with self.subTest(allowed=allowed), mock.patch.object(
                    tablet.TabletInstaller, 'connect', lambda app, real=tablet.TabletInstaller.connect: (seen.append(app.relays), real(app))):
                self.assertEqual(self.boot(t, online=True), ('done', ['update']))
            self.assertEqual(seen[-1], ASSEMBLY['RELAYS'] if allowed else ())

    def test_a_package_another_user_could_have_changed_is_as_none(self):
        def link(directory, name):
            (directory / name).rename(directory.parent / name)
            (directory / name).symlink_to(directory.parent / name)

        def linked_directory(directory, name):
            directory.rename(directory.with_name('elsewhere'))
            directory.symlink_to('elsewhere')
        for name, spoil in (('installer.img', lambda d, n: self.others.add(n)), ('db', lambda d, n: self.others.add(n)),
                            ('installer.img', lambda d, n: (d / n).chmod(0o664)), ('erhai-update', lambda d, n: d.chmod(0o777)),
                            ('installer.img', link), ('erhai-update', linked_directory)):
            with self.subTest(name=name):
                t = self.with_package(self.package())
                spoil(t.root / 'data' / tablet.PACKAGE, name)
                self.assertEqual(self.boot(t), ('welcome', []))
                self.assertRegex(self.current.log.text(), "No update package: .* is not root's alone")
                self.others.clear()

    def test_an_installation_that_stopped_part_way_is_not_an_update(self):
        t = self.with_package(self.package())
        state = t.root / f'espfs/sda{t.table.part("macos_esp").number}' / tablet.STATE
        state.write_text(json.dumps(dict(mode='install')))
        self.assertEqual(self.boot(t), ('welcome', []))

    def test_a_failure_leads_to_the_confirmation(self):
        t = self.with_package(self.package())
        t.power(20, False)
        self.assertEqual(self.boot(t), ('error', ['update-installer']))
        self.assertEqual(self.press(self.current, action='retry')['screen'], 'confirm')
        self.assertEqual(self.press(self.current, action='back')['screen'], 'welcome')

    def test_the_data_volume_is_the_main_container_of_the_store(self):
        t, seen = self.with_package(self.package()), []
        self.assembly['loop'] = lambda path, offset, size, read_only: seen.append((path.resolve().name, offset, size)) or '/dev/loop-of-data'
        self.assembly['detach'] = lambda device: None
        self.boot(t)
        disk, page = tablet.system_disk, tablet.system_disk.PAGE
        pages = disk.store_pages(t.table.part(MACOS_NAME).size)
        store = object.__new__(disk.Store)
        store.pages = pages
        self.assertEqual(seen, [(t.macos().name, store.block(disk.main_window()) * page, disk.geometry(pages * page)[1][1])])


if __name__ == '__main__':
    unittest.main()
