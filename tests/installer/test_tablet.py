#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline acceptance of the installer on the tablet: the local backend over partition files and a scratch sysfs, the
four transactions against the host route's writes, a stop after every write, and the interface protocol."""
import contextlib
from dataclasses import replace
import io
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import sys
import tempfile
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
from layout import CFG, LAYOUT_SYSTEMS, MACOS_NAME, parse  # noqa: E402
from sparse import BLOCK, MAGIC, write as sparse_write  # noqa: E402
from transport import LocalFastboot, LocalSerial  # noqa: E402
sys.path.insert(0, str(REPO / 'image'))
import seed_settings  # noqa: E402

HOOK = host.HOOK
ABL = ('rdinit=/init erhai.installer=1 oplusboot.prjname=24926 oplusboot.serialno=FIXTURE androidboot.serialno=FIXTURE '
       'androidboot.slot_suffix=_a androidboot.vbmeta.device_state=unlocked')
UEFI = 'rdinit=/init erhai.installer=1 console=tty0'
# The menu's copy of ABL's arguments (12-20, the tablet): oplusboot ones only, no androidboot.
MENU_ABL = ('oplusboot.mode=normal oplusboot.prjname=24926 oplusboot.rpmb_enabled=1 oplusboot.secure_type=0 '
            'oplusboot.serialno=FIXTURE oplusboot.verifiedbootstate=orange')
# boot_a and boot_b on the tablet: sde12 and sde48, GPT attributes as read there (boot_a active, boot_b unbootable).
BOOT_PARTN = {'boot_a': 12, 'boot_b': 48}
BOOT_FLAGS = {12: '003F000000000000', 48: '0082000000000000'}
VERSION_PROPS = {'com.android.build.boot.os_version': '15.0.0', 'com.android.build.boot.security_patch': '2026-11-01'}
RECORDING = os.environ.get('ERHAI_PROTOCOL_RECORDING')


class Stop(Exception):
    """A reset of the tablet."""


class Tablet:
    """A tablet's storage and kernel interfaces as files under ROOT: partitions in dev/, their names in
    sys/class/block, each ESP's files in espfs/<device>, mounted by a symlink at tablet.ESP_MOUNT."""

    def __init__(self, root, table, boot, aux):
        self.root = Path(root)
        self.table = table
        self.before = table
        self.events = []
        for path in ('run', 'proc', 'sys/firmware', 'dev/disk/by-partlabel', 'espfs'):
            (self.root / path).mkdir(parents=True, exist_ok=True)
        (self.root / 'proc/cmdline').write_text(ABL + '\n')
        (self.root / 'run/erhai').mkdir()
        (self.root / 'run/erhai/abl-cmdline').write_text(ABL + '\n')
        (self.root / 'proc/meminfo').write_text('MemTotal:       11706016 kB\n')
        (self.root / 'sys/firmware/fdt').write_bytes(host.FDT_12)
        self.power(80, False)
        for name, data in [('boot_a', boot), ('init_boot_a', aux[0]), ('vendor_boot_a', aux[1])]:
            (self.root / 'dev/disk/by-partlabel' / name).write_bytes(data)
        self.sysfs()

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
            if p.name in ('macos_nvram', MACOS_NAME, 'linux_rootfs', 'linux_data'):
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
        number = int(re.fullmatch(r'/dev/sda(\d+)', device)[1])
        return next(p.name for p in self.table.parts if p.number == number)


class FakeShell(LocalSerial):
    """The installer's shell commands, done on the files of a Tablet."""

    def __init__(self, tablet):
        super().__init__(tablet.root)
        self.tablet = tablet
        self.commands = []

    def run(self, command, timeout=600, label=None, data=None, quiet=False):
        self.commands.append(command)
        test = re.fullmatch(r'if \[ -f (\S+) \]; then echo present; fi', command)
        if test:
            return 'present' if self.path(test[1]).is_file() else ''
        out = []
        for part in re.split(r'\s*(?:;|&&)\s*', command):
            if part:
                out.append(self.simple(part, data))
        return '\n'.join(o for o in out if o).strip()

    def esp_store(self, device):
        return self.root / 'espfs' / Path(device).name

    def simple(self, command, data):
        t = self.tablet
        words = shlex.split(command)
        if words[0] == 'then':
            words = words[1:]
            command = shlex.join(words)
        if command == 'installer-device inspect':
            words_ = t.root.joinpath('proc/cmdline').read_text().strip()
            mounted = f'/dev/sda1 {tablet.ESP_MOUNT} vfat rw 0 0\n' if self.path(tablet.ESP_MOUNT).is_symlink() else ''
            return (f'MODEL=OnePlus Pad 2 Pro\nCMDLINE={words_}\nSECTOR=4096\nTABLE\n' + host.captured(t.table) +
                    '\nMOUNTS\nproc /proc proc rw 0 0\n' + mounted)
        if command == 'installer-device boot-info':
            return '\n'.join(f'{n} {len(self.read(n))}\n{host.sha(self.read(n))}  /dev/disk/by-partlabel/{n}'
                             for n in main.TRIPLET)
        if command == 'installer-device android-archive':
            raise RuntimeError('mount: mounting /dev/sda16 on /run/linux failed: Invalid argument')
        if command == 'installer-device sensors':
            (self.root / 'run/sensors').mkdir(parents=True, exist_ok=True)
            (self.root / 'run/sensors/persist.tar').write_bytes(host.registry_tar())
            return host.SOCINFO
        if command == 'installer-device version':
            esp = self.esp_store(f'/dev/sda{t.table.part("macos_esp").number}') / 'EFI/DARWIN/VERSION'
            return esp.read_text() if esp.is_file() else 'unknown'
        if words[0] == 'installer-device' and words[1] == 'set-next-boot':
            t.events.append(('next-boot', words[2]))
            return ''
        if words[0] in ('sync', 'mkdir') and words[-1] == tablet.ESP_MOUNT:
            if not self.path(tablet.ESP_MOUNT).is_symlink():
                self.path(tablet.ESP_MOUNT).mkdir(parents=True, exist_ok=True)
            return ''
        if words[0] == 'sync':
            return ''
        if words[0] == 'blockdev':
            return ''
        if words[0] == 'blkdiscard':
            t.events.append(('erase', t.name(words[1])))
            return ''
        if words[0] == 'mount':
            store = self.esp_store(words[-2])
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
            elif words[1].startswith('--load-backup='):
                t.table = t.before
                t.sysfs()
                t.events.append(('table', 'gpt'))
            elif words[1] == '--verify':
                return 'No problems found. 1230 free sectors available.'
            elif words[1].startswith('--set-alignment'):
                fake = host.FakeSerial(t.table, b'')
                fake.run(command)
                t.table = fake.table
                t.sysfs()
                t.events.append(('table', 'gpt'))
            return ''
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
        if words[0] == 'erhai-self-image' and words[1] == '--esp':
            env = Path(words[2])
            env.mkdir(parents=True, exist_ok=True)
            for name in tablet.ENV:
                (env / name).write_bytes(b'installer ' + name.encode())
            return ''
        raise AssertionError('Unexpected command: ' + command)

    def read(self, name):
        name = name.removeprefix('/dev/disk/by-partlabel/')
        if name in main.TRIPLET:
            return (self.root / 'dev/disk/by-partlabel' / name).read_bytes()
        return self.path(name).read_bytes()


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

    def outputs(self, layout, version='test-new'):
        out = self.root / 'outputs'
        shutil.rmtree(out, ignore_errors=True)
        esp = out / 'esp'
        for rel, data in [('EFI/DARWIN/BOOT.BIN', b'payload ' + version.encode()),
                          ('EFI/DARWIN/VERSION', json.dumps(dict(version=version, disk_bytes=1,
                                                                 root_code_sha256='c' * 64)).encode()),
                          ('EFI/UniXNU/UniXNU.efi', b'unixnu ' + version.encode()),
                          ('EFI/BOOT/BOOTAA64.EFI', b'loader')] + (
                [('EFI/UniXNU/Ext4Dxe.efi', b'ext4 ' + version.encode())] if 'linux' in LAYOUT_SYSTEMS[layout] else []):
            (esp / rel).parent.mkdir(parents=True, exist_ok=True)
            (esp / rel).write_bytes(data)
        (out / 'stage0.bin').write_bytes(self.fixtures.stage0_bytes)
        (out / 'uefi-esp.img').write_bytes(self.fixtures.uefi_esp_bytes)
        return out, esp

    def assemble(self, device, layout, recipe, downloads, progress, model, prebuilt_source=None):
        assert model == 'opd2413', model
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

    def update(self, esp, layout, downloads, progress, model, prebuilt_source=None):
        assert model == 'opd2413', model
        progress('download', 1 << 20, 1 << 20)
        out, tree = self.outputs(layout, 'test-update')
        files = dict(payload=tree / 'EFI/DARWIN/BOOT.BIN', version=tree / 'EFI/DARWIN/VERSION',
                     uni_xnu_efi=tree / 'EFI/UniXNU/UniXNU.efi', stage0=out / 'stage0.bin', uefi_esp=out / 'uefi-esp.img')
        if 'linux' in LAYOUT_SYSTEMS[layout]:
            files['ext4_dxe'] = tree / 'EFI/UniXNU/Ext4Dxe.efi'
        return dict(files=files)

    def preflight(self):
        pass

    def __getitem__(self, name):
        return getattr(self, name)


class TabletFlows(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        host.Acceptance.setUpClass()
        cls.fx = host.Acceptance
        cls.aux = (host.sealed_boot(b'init_boot_a', host.AUX_BYTES), host.sealed_boot(b'vendor_boot_a', host.AUX_BYTES))
        # The stock boot_a carries the boot version ABL checks, which the written boot_a keeps.
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'android.img'
            HOOK['seal_boot_image'](host.make_v4_android_raw(cls.fx.android_kernel), host.BOOT_BYTES,
                                    dict(rollback_index=3, rollback_index_location=0, flags=0, props=VERSION_PROPS),
                                    host.AVBTOOL, path)
            cls.android_boot = path.read_bytes()

    @classmethod
    def tearDownClass(cls):
        host.Acceptance.tearDownClass()

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name)
        self.log = io.StringIO()

    def tablet(self, table=None, boot=None, name='tablet'):
        t = Tablet(self.dir / name, table or host.stock_table(), boot or self.android_boot, self.aux)
        t.assembly = FakeAssembly(self.dir / (name + '-assembly'), self.fx, t)
        return t

    def installer(self, t, mode, layout=None, region='zh_CN', events=None, run=0):
        shell = FakeShell(t)
        app = tablet.TabletInstaller(mode, layout=layout, region=region, shell=shell,
                                     fastboot=RecordingFastboot(shell, CFG['disk']),
                                     work=self.dir / f'work-{t.root.name}-{mode}-{run}', events=events,
                                     assembly=t.assembly, board_toml=self.fx.board_toml,
                                     gop_toml=self.fx.gop_toml)
        return app

    def run_installer(self, app):
        with contextlib.redirect_stdout(self.log):
            app.run()

    def esp_files(self, t):
        store = t.root / 'espfs' / f'sda{t.table.part("macos_esp").number}'
        return {p.relative_to(store).as_posix(): p.read_bytes() for p in sorted(store.rglob('*')) if p.is_file()}

    def boot_a(self, t):
        return (t.root / 'dev/disk/by-partlabel/boot_a').read_bytes()

    def check_installed(self, t, layout):
        files = self.esp_files(t)
        for rel in ('EFI/DARWIN/BOOT.BIN', 'EFI/DARWIN/VERSION', 'EFI/UniXNU/UniXNU.efi', main.identity.FILE,
                    'EFI/DARWIN/erhai-sensors.pack', main.MENU, tablet.BACKUP + '/backup.json',
                    tablet.BACKUP + '/android/boot_a.img', *(tablet.DIR + '/' + name for name in tablet.ENV)):
            self.assertIn(rel, files)
        self.assertNotIn(tablet.STATE, files)
        main.identity.unpack(files[main.identity.FILE])
        menu = files[main.MENU].decode()
        self.assertIn('id = "installer"', menu)
        self.assertIn('args_file = "/EFI/erhai-installer/cmdline"', menu)
        self.assertEqual(len(tomllib.loads(menu)['entry']), len(LAYOUT_SYSTEMS[layout]) + 4)
        self.assertIn(json.loads(files[tablet.BACKUP + '/backup.json'])['android_source'],
                      ('current-stock-layout', 'host-archive'))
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

    def host_writes(self, layout):
        """The partitions the host route writes for a fresh installation, in order (test_install's fakes)."""
        case = host.Acceptance('test_execute_switch')
        case.setUp()
        try:
            app = case.app('install', apply=True, layout=layout)
            timeline = []
            channel_run, fb_run = app.channel.run, app.fb.run

            def on_channel(command, **kwargs):
                if command.startswith('sgdisk --set-alignment'):
                    timeline.append('gpt')
                elif 'mount -t vfat -o rw' in command:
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
                self.assertEqual(t.events[-1], ('reboot',))
                esp = t.table.part('macos_esp')
                self.assertEqual(t.format_command, [
                    'mkfs.fat', '-F', '32', '-S', '4096', '-s', '1', '-g', '1/1',
                    '-h', str(esp.first), '-n', 'MACOS_ESP', f'/dev/sda{esp.number}',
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
                         ['flash:macos_nvram', 'assemble:macos', 'files:macos_esp', 'boot:boot_a'])
        for index, key in enumerate(keys):
            with self.subTest(stop_after=key):
                t = self.tablet(name=f'stop-{index}')
                first = self.installer(t, 'install', layout)
                handlers_seen = []
                original = first.run_actions

                def stopping(actions, handlers, original=original, key=key):
                    def wrap(op, fn):
                        def call(name):
                            fn(name)
                            handlers_seen.append(op + ':' + name)
                            if op + ':' + name == key:
                                raise Stop()
                        return call
                    original(actions, {op: wrap(op, fn) for op, fn in handlers.items()})
                first.run_actions = stopping
                with self.assertRaises(Stop), contextlib.redirect_stdout(self.log):
                    first.run()
                self.assertEqual(handlers_seen[-1], key)
                # Nothing but the last step's own partition was written to boot_a before the end.
                if key != 'boot:boot_a':
                    self.assertEqual(self.boot_a(t), self.android_boot)
                again = self.installer(t, 'install', layout, run=1)
                with contextlib.redirect_stdout(self.log):
                    again.connect()
                    esp = again.read_esp()
                    self.assertIn('install', again.modes(esp))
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
        backup_before = {k: v for k, v in self.esp_files(t).items() if k.startswith(tablet.BACKUP)}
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
        self.assertEqual({k: v for k, v in files.items() if k.startswith(tablet.BACKUP)}, backup_before)
        # Android data and Linux are not written, the ESP is not formatted (only the installer's directory is written
        # before the assembly); boot_a already carries this release's Stage 0 and UEFI.
        self.assertEqual(self.tablet_writes(t), ['macos_nvram', MACOS_NAME, 'macos_esp'])
        self.assertNotIn('format', [e[0] for e in t.events])
        self.assertIn('locale = "en_GB"', t.assembly.recipes[-1])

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

    def test_update_is_offered_only_with_the_install_time_scan(self):
        app = tablet.TabletInstaller.__new__(tablet.TabletInstaller)
        app.installed_layout = lambda: 'android-macos'
        from_computer = dict(version={'version': '0.13.1'}, identity=True, scan=False)
        self.assertNotIn('update', app.modes(esp=from_computer))
        self.assertIn('reinstall-macos', app.modes(esp=from_computer))
        self.assertIn('update', app.modes(esp=dict(from_computer, scan=True)))

    def test_update_writes_the_esp_files_and_keeps_boot_a_and_the_system(self):
        t, _ = self.install('android-macos')
        boot = self.boot_a(t)
        t.events.clear()
        app = self.installer(t, 'update')
        self.run_installer(app)
        files = self.esp_files(t)
        self.assertEqual(files['EFI/DARWIN/BOOT.BIN'], b'payload test-update')
        self.assertEqual(files['EFI/DARWIN/BOOT.PREV.BIN'], b'payload test-new')
        self.assertEqual(files['EFI/UniXNU/UniXNU.prev.efi'], b'unixnu test-new')
        self.assertEqual(self.boot_a(t), boot)
        self.assertEqual([e for e in t.events if e[0] in ('flash', 'erase', 'assemble', 'format', 'table')], [])

    def test_update_rehooks_boot_a_with_the_installer_boot_version(self):
        t, _ = self.install('android-macos')
        shim = host.make_arm64_image(b'newshim', size=4096, image_size=4096, efi_stub=False)
        dtb = HOOK['ensure_splash_dtb'](host.FDT_12, 0xFC800000, 0x2B00000)
        uefi = HOOK['write_v2_boot'](shim, b'', dtb, b'', 0, (0xA8000000, 0, 0, 0))
        self.assertNotEqual(uefi, self.fx.uefi_esp_bytes)
        t.assembly.fixtures = type('F', (), dict(stage0_bytes=self.fx.stage0_bytes, uefi_esp_bytes=uefi))
        t.events.clear()
        self.run_installer(self.installer(t, 'update'))
        self.assertEqual([e for e in t.events if e[0] == 'flash'], [('flash', 'boot_a')])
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
        self.assertEqual(main.validate(t.table), 'stock')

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
        self.assertEqual(main.validate(t.table), 'stock')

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
        # The menu's copy of ABL's arguments has no androidboot ones: the slot comes from the GPT, and a running
        # environment that is not the OEM's means the bootloader is unlocked (12-20: the update stopped at the check).
        t, _ = self.install('macos')
        (t.root / 'proc/cmdline').write_text(UEFI + '\n')
        (t.root / 'run/erhai/abl-cmdline').write_text(MENU_ABL + '\n')
        shell = FakeShell(t)
        fb = LocalFastboot(shell, CFG['disk'])
        self.assertEqual([fb.variable(n) for n in ('current-slot', 'unlocked', 'serialno')], ['a', 'yes', 'FIXTURE'])
        self.assertEqual(int(fb.variable('partition-size:macos_esp'), 16), t.table.part('macos_esp').size)
        app = self.installer(t, 'update')
        self.run_installer(app)
        self.assertEqual(app.model['name'], 'opd2413')
        # ABL's word on the unlock is not asked: this environment starts only on an unlocked bootloader.
        (t.root / 'run/erhai/abl-cmdline').write_text(ABL.replace('unlocked', 'locked') + '\n')
        self.assertEqual(fb.variable('unlocked'), 'yes')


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
                    'installed': (dict, type(None)), 'modes': list},
        'layouts': {'disk_gb': int, 'options': list, 'selected': str, 'region': str, 'regions': list},
        'wifi': {'networks': list, 'connecting': (str, type(None)), 'error': (str, type(None)),
                 'download_gib': (int, float)},
        'confirm': {'erase': list, 'keep': list, 'sizes': list, 'minutes': int, 'reserved': list},
        'progress': {'percent': int, 'eta_s': (int, type(None)), 'steps': list},
        'done': {'reboot_in': int, 'reserved': list},
        'error': {'step': str, 'detail': str, 'log': (str, type(None))},
    }
    DEVICE = {'model': str, 'ram_gb': int, 'disk_gb': int, 'battery': (int, type(None)), 'charging': bool,
              'unlocked': bool, 'systems': list}
    IDS = dict(erase={'android_data', 'android_system', 'macos_data', 'linux_data', 'all'},
               step={'check', 'partition', 'download', 'assemble', 'boot'}, reserved={'linux'},
               state={'pending', 'active', 'done'}, error={'auth', 'dhcp', 'dns', 'proxy', 'timeout', None},
               mode={'update', 'reinstall-macos', 'install', 'restore-android'})

    def check(self, line):
        self.assertNotIn('\n', line)
        message = json.loads(line)
        screen = message['screen']
        self.assertIn(screen, self.SCREENS)
        self.assertEqual(set(message), {'screen', *self.SCREENS[screen]}, line)
        for key, kind in self.SCREENS[screen].items():
            self.assertIsInstance(message[key], kind, f'{screen}.{key}')
        if screen == 'welcome':
            self.assertEqual(set(message['device']), set(self.DEVICE))
            for key, kind in self.DEVICE.items():
                self.assertIsInstance(message['device'][key], kind, key)
            self.assertLessEqual(set(message['modes']), self.IDS['mode'])
        elif screen == 'layouts':
            self.assertEqual([o['id'] for o in message['options']], list(LAYOUT_SYSTEMS))
            for option in message['options']:
                self.assertTrue(all(isinstance(n, str) and isinstance(g, int) for n, g in option['parts']))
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
            if json.loads(line)['screen'] != 'layouts':
                self.check(line)

    def test_a_fresh_installation_message_by_message(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        self.addCleanup(TabletFlows.tearDownClass)
        flows.setUp()
        self.addCleanup(flows.doCleanups)
        t = flows.tablet()
        shell = FakeShell(t)
        net = flows.dir / 'erhai-net'
        net.write_text('#!/bin/sh\ncase "$1" in\n'
                       'scan) echo \'{"ssid":"home","signal":3,"secure":true}\';;\n'
                       'status) echo \'{"state":"DISCONNECTED","ssid":"","ip":""}\';;\n'
                       'connect) [ "$3" = right ] || { echo auth; exit 1; };;\nesac\n')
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
        actions = [dict(action='lang', value='en'), dict(action='mode', value='install'),
                   dict(action='layout', id='android-linux-macos', region='ja_JP'), dict(action='wifi_scan'),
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
        self.assertEqual(screens, ['welcome', 'layouts', 'wifi', 'confirm', 'wifi', 'confirm', 'progress', 'done'])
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
        # The assembly downloads first: the download step shows active, and the share done is the bytes'.
        downloading = [m for m in progress if dict((s['id'], s['state']) for s in m['steps'])['download'] == 'active']
        self.assertTrue(downloading)
        self.assertLess(downloading[0]['percent'], 50)
        self.assertTrue(all(a['percent'] <= b['percent'] for a, b in zip(progress, progress[1:])))
        self.assertEqual(reboots, ['reboot'])
        self.assertGreater(len(marks), len(actions))
        self.assertIn('locale = "ja_JP"', t.assembly.recipes[-1])
        log = flows.esp_files(t)[tablet.LOG].decode()
        self.assertIn('STEP boot', log)
        if RECORDING:
            Path(RECORDING).write_text('\n'.join(sent) + '\n')

    def test_a_fault_outside_the_transaction_shows_the_error_screen(self):
        # The first image on a tablet: erhai-net could not start, and the screen froze on the layouts.
        sent = []
        server = setup.Server(sent.append, net='/nonexistent/erhai-net', release={}, reboot=lambda a: None,
                              installer_options={}, mark=lambda: None)
        server.probe = type('Probe', (), {'installed_layout': lambda self: 'macos'})()
        server.handle(dict(action='mode', value='update'))
        error = self.check(sent[-1])
        self.assertEqual((error['screen'], error['step']), ('error', 'check'))
        self.assertIn('erhai-net', error['detail'])

    def test_an_error_shows_the_step_and_retry_carries_on(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        self.addCleanup(TabletFlows.tearDownClass)
        flows.setUp()
        self.addCleanup(flows.doCleanups)
        t = flows.tablet()
        shell = FakeShell(t)
        assemble = t.assembly.assemble
        failures = [RuntimeError('HTTP 404 for https://example.invalid/part')]

        def flaky(**kwargs):
            if failures:
                raise failures.pop()
            return assemble(**kwargs)
        t.assembly.assemble = flaky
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
        for action in [dict(action='mode', value='install'), dict(action='layout', id='macos', region='zh_CN'),
                       dict(action='confirm')]:
            server.handle(action)
            if server.worker:
                server.worker.join()
        error = json.loads(sent[-1])
        self.assertEqual((error['screen'], error['step'], error['log']), ('error', 'download', tablet.LOG))
        self.assertIn('HTTP 404', error['detail'])
        server.handle(dict(action='back'))
        self.assertEqual(json.loads(sent[-1])['screen'], 'confirm')
        # A computer that drives the tablet over USB keeps this side from writing.
        driven = shell.path(setup.HOST)
        driven.touch()
        before = list(t.events)
        server.handle(dict(action='confirm'))
        server.worker.join()
        self.assertEqual((json.loads(sent[-1])['screen'], t.events), ('error', before))
        self.assertIn('over USB', json.loads(sent[-1])['detail'])
        server.handle(dict(action='back'))
        driven.unlink()
        server.handle(dict(action='confirm'))
        server.worker.join()
        self.assertEqual((json.loads(sent[-1])['screen'], json.loads(sent[-1])['reserved']), ('done', []))
        # The retry carried on from the ESP: the GPT and the ESP format were not done twice.
        self.assertEqual([e for e in t.events if e[0] in ('table', 'format')], [('table', 'gpt'), ('format', 'macos_esp',
                                                                                    str(t.table.part('macos_esp').first))])
        for line in sent:
            self.check(line)

    def test_resume_after_assemble_completed_when_esp_files_fail(self):
        flows = TabletFlows('test_low_battery_without_charger_stops_before_any_write')
        TabletFlows.setUpClass()
        self.addCleanup(TabletFlows.tearDownClass)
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

            def flaky_files(table, keep):
                if fail_files:
                    fail_files.pop()
                    raise RuntimeError('simulated ESP write failure')
                return orig_files(table, keep)
            inst.write_esp_files = flaky_files
            return inst

        options = dict(shell=shell, fastboot=RecordingFastboot(shell, CFG['disk']), assembly=t.assembly,
                       board_toml=flows.fx.board_toml, gop_toml=flows.fx.gop_toml)
        server = setup.Server(sent.append, installer=make, net='true', release={}, reboot=lambda a: None,
                              installer_options=options, mark=lambda: None)
        server.online = lambda: True
        server.start()
        for action in [dict(action='mode', value='reinstall-macos'), dict(action='layout', id='macos', region='zh_CN'),
                       dict(action='confirm')]:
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
        later = sum(setup.NOMINAL_BYTES[n] for n in ('assemble', 'boot')) / setup.WRITE_RATE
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
        want = (total - total // 8 + setup.NOMINAL_BYTES['boot']) / setup.WRITE_RATE
        self.assertEqual(eta, int(want))


if __name__ == '__main__':
    unittest.main()
