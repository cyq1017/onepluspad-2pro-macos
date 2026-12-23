# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The four transactions of the installer that runs on the tablet: install, reinstall macOS (Android and Linux kept),
update to this version (macOS and its data kept) and restore Android. They are the host installer's checks, plan and
steps (main.Installer) over the local backend (transport.LocalSerial, LocalFastboot), with what the tablet does
differently:

- the backup (GPT, A-slot boot, init_boot and vendor_boot) and the resume state live in EFI/erhai-installer/ on the ESP;
  nothing is written before the GPT changes, so the state starts there;
- boot_a is not parked and nothing is trial-booted: boot_a is written once, last, sealed with the AVB boot version of
  the boot_a ABL accepts now; a reset before then starts what boot_a held, and the installer, started again, carries
  on from the state on the ESP;
- the system disk is assembled in place in the macos partition, the ESP files come from that assembly, and the ESP
  carries the installer and its boot menu entry.
"""
import argparse
from contextlib import contextmanager
from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import re
import runpy
import shlex
import shutil
import tempfile
import uuid

import main
from layout import (CFG, LAYOUT_SYSTEMS, MACOS_NAME, TYPES, Partition, Table, commands, mkfs_esp, need, parse, plan,
                    validate)
from sparse import zero_image
from transport import ABL_CMDLINE, LocalFastboot, LocalSerial, quote

REPO = main.REPO
DIR = 'EFI/erhai-installer'
STATE = DIR + '/state.json'
BACKUP = DIR + '/backup'
SAVED = DIR + '/work'
LOG = DIR + '/install.log'
# Not the /run/esp a host's tools/install mounts through installer-server in the same session.
ESP_MOUNT = '/run/setup-esp'
# The installer environment the boot menu entry starts (erhai-self-image --esp).
ENV = ('Image', 'initramfs.img', 'erhai.dtb', 'cmdline')
# Whatever an earlier installation left in RAM-only work that a resumed one still needs, kept beside the state.
SAVED_FILES = ('identity/IDENTITY.BIN', 'sensors/erhai-sensors.pack', 'kept/unixnu.toml')
MIN_BATTERY = 30
MODES = ('update', 'reinstall-macos', 'install', 'restore-android')
# Language, locale and time zone of each region the installer offers; the Wi-Fi country code is the locale's region.
REGIONS = {
    'zh_CN': ('zh-Hans', 'zh_CN', 'Asia/Shanghai'),
    'zh_TW': ('zh-Hant', 'zh_TW', 'Asia/Taipei'),
    'en_US': ('en', 'en_US', 'America/New_York'),
    'en_GB': ('en', 'en_GB', 'Europe/London'),
    'ja_JP': ('ja', 'ja_JP', 'Asia/Tokyo'),
    'ko_KR': ('ko', 'ko_KR', 'Asia/Seoul'),
}
ASSEMBLY = REPO / 'tools/build-support/tablet.py'
RELEASE = Path('/opt/erhai/release.json')


def recipe(region):
    """The recipe (docs/BUILD.md, custom account and files) for REGION: the default account in its language."""
    language, locale, zone = REGIONS[region]
    desktop = runpy.run_path(str(REPO / 'tools/build-support/desktop.py'))
    return (f'[settings]\nuser = "{desktop["DEFAULT_USER"]}"\npassword = "{desktop["DEFAULT_PASSWORD"]}"\n'
            'auto_login = true\naccessibility_keyboard = true\nskip_setup = true\n'
            f'language = "{language}"\nlocale = "{locale}"\ntime_zone = "{zone}"\n')


def menu_entry():
    """The boot menu entry that starts the installer from the ESP."""
    return (f'\n[[entry]]\nid = "installer"\ntitle = "Install and update"\ntype = "linux"\npath = "/{DIR}/Image"\n'
            f'initrd = "/{DIR}/initramfs.img"\ndtb = "/{DIR}/erhai.dtb"\nargs_file = "/{DIR}/cmdline"\n')



def assets():
    """Where this version's release assets are, as the environment records it; None leaves the published release."""
    return json.loads(RELEASE.read_text()).get('assets') if RELEASE.is_file() else None

def attribute(path):
    """A sysfs attribute's text, '' where it cannot be read: qcom_battmgr's reads fail with EAGAIN while the ADSP is
    down, which Python's buffered reader turns into a TypeError."""
    try:
        fd = os.open(path, os.O_RDONLY)
        try:
            return os.read(fd, 4096).decode().strip()
        finally:
            os.close(fd)
    except OSError:
        return ''


class Events:
    """What the setup server shows; the transactions call it as they go."""

    def step(self, name):
        pass

    def transferred(self, name, done, total):
        pass


class TabletInstaller(main.Installer):
    def __init__(self, mode, layout=None, region=None, shell=None, fastboot=None, work=None, events=None,
                 assembly=None, board_toml=main.BOARD_TOML, gop_toml=main.GOP_TOML):
        need(mode in MODES, f'Unknown mode {mode}')
        shell = shell or LocalSerial()
        fastboot = fastboot or LocalFastboot(shell, CFG['disk'])
        self.mode = mode
        self.region = region
        self.events = events or Events()
        self.assembly_module = assembly
        self.outputs = {}
        self.assembled = None
        self.resumed = False
        work = Path(work or tempfile.mkdtemp(prefix='erhai-installer-', dir='/run'))
        args = argparse.Namespace(
            serial=fastboot.variable('serialno'), fastboot='local', bundle=None, installer_image=None, port=None,
            layout=layout, action=mode, work=work, erase_android=True, execute=True, android_backup=None, backup=None,
            next_boot=None, reinstall_system=False, keep_android_linux=mode == 'reinstall-macos',
            android_gib=None, linux_gib=None)
        super().__init__(args, fastboot, shell, board_toml=board_toml, gop_toml=gop_toml)
        self.work.mkdir(parents=True, exist_ok=True)

    # The local backend in place of the host's link and bundle.

    def connect(self, timeout=None):
        need(self.fb.variable('current-slot') == 'a', 'Only active slot A is supported')
        need(self.fb.variable('unlocked') == 'yes', 'Unlock the tablet before installation')
        # This kernel's own arguments and ABL's identity arguments, which a boot menu start has only in a copy.
        words = self.path('/proc/cmdline').read_text().strip() + ' ' + self.path(ABL_CMDLINE).read_text().strip()
        raw = self.channel.run('installer-device inspect')
        self.read_tablet(re.sub(r'^CMDLINE=.*$', lambda _: 'CMDLINE=' + words, raw, count=1, flags=re.M))
        self.manifest = dict(layout=self.args.layout, model=self.model['name'], files={})

    def reconnect(self, timeout=None):
        pass

    def file(self, role):
        need(role in self.outputs, f'Missing {role}')
        return self.outputs[role]

    def verify_files(self, roles):
        # Downloads are checked where they are made, against the release's digests.
        pass

    def path(self, name):
        return self.channel.path(name)

    def assembly(self):
        return self.assembly_module or runpy.run_path(str(ASSEMBLY))

    # What the tablet holds now.

    def power(self):
        """(battery percent or None, charging)."""
        battery, charging = None, False
        root = self.path('/sys/class/power_supply')
        for supply in sorted(root.iterdir()) if root.is_dir() else ():
            if attribute(supply / 'type') == 'Battery':
                capacity = attribute(supply / 'capacity')
                battery = int(capacity) if capacity else battery
                charging = charging or attribute(supply / 'status') in ('Charging', 'Full')
            elif attribute(supply / 'online') == '1':
                charging = True
        return battery, charging

    def check_power(self):
        battery, charging = self.power()
        need(battery is None or battery >= MIN_BATTERY or charging,
             f'Battery at {battery}% and not charging: connect a charger (at least {MIN_BATTERY}% without one)')

    def esp_device(self, table=None):
        return CFG['disk'] + str((table or self.table).part('macos_esp').number)

    def has_esp(self, table=None):
        table = table or self.table
        return any(p.name == 'macos_esp' and p.kind == TYPES['macos_esp'] for p in table.parts)

    @contextmanager
    def esp(self, write=False, table=None):
        """The ESP mounted at ESP_MOUNT for the duration."""
        if write:
            self.channel.run('blockdev --setrw ' + CFG['disk'])
        self.channel.run(f'mkdir -p {ESP_MOUNT}; mount -t vfat -o {"rw" if write else "ro"} '
                         f'{self.esp_device(table)} {ESP_MOUNT}')
        try:
            yield self.path(ESP_MOUNT)
        finally:
            self.channel.run(f'sync; umount {ESP_MOUNT}')

    def read_esp(self):
        """The installer's state and backup record, the installed VERSION and identity, and whether the boot menu turns
        the USB debug channel on, from the ESP: {} without an ESP or one that does not mount."""
        if not self.has_esp():
            return {}
        try:
            with self.esp() as root:
                found = {}
                for key, rel in (('state', STATE), ('backup', BACKUP + '/backup.json'), ('version', 'EFI/DARWIN/VERSION')):
                    if (root / rel).is_file():
                        try:
                            found[key] = json.loads((root / rel).read_text())
                        except json.JSONDecodeError:
                            found[key] = None
                found['identity'] = (root / main.identity.FILE).is_file()
                menu = root / main.MENU
                found['debug'] = menu.is_file() and main.menu_config.debug_channel(menu.read_text())
                # What an update rebuilds BOOT.BIN from without reading the system disk; an installation from a
                # computer before 0.14.0 did not record it.
                found['scan'] = (root / 'EFI/DARWIN/scan/disk.json').is_file()
                if 'backup' in found:
                    android = root / BACKUP / 'android'
                    found['android'] = all((android / (name + '.img')).is_file() for name in main.TRIPLET)
                return found
        except RuntimeError:
            return {}

    def installed_layout(self):
        """The layout installed now, from the GPT and boot_a, or None when macOS is not installed."""
        if self.existing not in ('macos', 'linux-macos'):
            return None
        boot = self.work / 'live-boot_a.img'
        if not boot.is_file():
            self.channel.download('/dev/disk/by-partlabel/boot_a', boot)
        hooked = runpy.run_path(str(main.HOOK_TOOL))['inspect_hooked_boot'](boot.read_bytes())
        android = bool(hooked and hooked['have_android'])
        return ('android-' if android else '') + ('linux-' if self.existing == 'linux-macos' else '') + 'macos'

    def modes(self, esp=None):
        esp = self.read_esp() if esp is None else esp
        installed = self.installed_layout()
        found = []
        if installed and esp.get('version') and esp.get('identity') and esp.get('scan'):
            found.append('update')
        if installed and esp.get('identity'):
            found.append('reinstall-macos')
        found.append('install')
        if esp.get('android'):
            found.append('restore-android')
        state = esp.get('state')
        if state and state.get('mode') in MODES and state['mode'] not in found:
            # An installation that stopped part way: its own mode carries on from the ESP.
            found.insert(0, state['mode'])
        return found

    # Files on the ESP.

    def put(self, root, rel, source):
        """Copy SOURCE to REL on the mounted ESP beside the target, then rename it over the target, and read it back."""
        target = root / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        staged = target.with_name(target.name + '.NEW')
        with Path(source).open('rb') as src, staged.open('wb') as dst:
            shutil.copyfileobj(src, dst, 4 << 20)
            dst.flush()
            os.fsync(dst.fileno())
        staged.replace(target)
        need(main.digest(target) == main.digest(source), f'{rel} reads back differently')

    def put_bytes(self, root, rel, data):
        source = self.work / 'staged'
        source.write_bytes(data)
        self.put(root, rel, source)
        source.unlink()

    def save_state(self):
        if self.state.get('esp'):
            with self.esp(write=True) as root:
                self.put_bytes(root, STATE, json.dumps(self.state, indent=2).encode() + b'\n')

    def saved_work(self, root):
        """Put what this installation keeps in RAM-only work beside its state, or back into work when resuming."""
        for rel in SAVED_FILES:
            here, there = self.work / rel, root / SAVED / rel
            if here.is_file() and not there.is_file():
                self.put(root, f'{SAVED}/{rel}', here)
            elif there.is_file() and not here.is_file():
                here.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(there, here)

    def esp_backup(self, root):
        """Keep the first backup an installation made on this tablet: the one restore-android goes back to."""
        if (root / BACKUP / 'backup.json').is_file():
            return
        source = self.work / 'backup'
        for path in sorted(p for p in source.rglob('*') if p.is_file()):
            rel = path.relative_to(source).as_posix()
            if rel.startswith('current/') and (source / 'android' / path.name).is_file() and \
                    main.digest(path) == main.digest(source / 'android' / path.name):
                continue
            self.put(root, f'{BACKUP}/{rel}', path)

    def load_backup(self):
        """The ESP's backup, copied into work/esp-backup: (directory, record)."""
        target = self.work / 'esp-backup'
        shutil.rmtree(target, ignore_errors=True)
        with self.esp() as root:
            need((root / BACKUP / 'backup.json').is_file(), 'The ESP holds no backup of the original Android')
            shutil.copytree(root / BACKUP, target)
        record = json.loads((target / 'backup.json').read_text())
        for name in main.TRIPLET:
            # A stock tablet's current triplet is its original one, kept once.
            current = target / 'current' / (name + '.img')
            if not current.is_file() and record['current'].get(name) == record['android'].get(name):
                current.parent.mkdir(exist_ok=True)
                shutil.copyfile(target / 'android' / (name + '.img'), current)
        return target, record

    def installer_env(self, root):
        """This release's installer environment, as erhai-self-image gets and checks it, in EFI/erhai-installer/."""
        env = self.work / 'installer-env'
        if not all((env / name).is_file() for name in ENV):
            self.channel.run('erhai-self-image --esp ' + quote(env), timeout=1800)
        for name in ENV:
            self.put(root, f'{DIR}/{name}', env / name)

    def write_menu(self, root, kept=None):
        """unixnu.toml: the user's kept one or the layout's, with the USB debug channel as the tablet had it and the
        installer's entry."""
        text = main.menu_config.set_debug_channel(kept.read_text() if kept else main.menu_config.generate_unixnu_toml(
            LAYOUT_SYSTEMS[self.args.layout], board_config=self.board_toml), self.state.get('debug_channel', False))
        if 'id = "installer"' not in text:
            text += menu_entry()
        self.put_bytes(root, main.MENU, text.encode())

    # The backup, as the host makes it, from the ESP when an earlier installation left one there.

    def no_android_backup(self, current, android):
        print('WARNING No original Android boot is on this tablet; restore-android stays unavailable', flush=True)
        return None

    def prepare_backup(self, esp):
        """The host's backup, from the ESP's when an earlier installation left one, or from boot_a while it is not
        hooked: nothing writes boot_a before the end, so an unhooked one is still the one the tablet came with."""
        if esp.get('android'):
            target, _ = self.load_backup()
            self.args.android_backup = target / 'android'
        elif self.existing != 'stock':
            raw = self.work / 'unhooked/boot_a.img'
            raw.parent.mkdir(exist_ok=True)
            for name in main.TRIPLET:
                self.channel.download('/dev/disk/by-partlabel/' + name, raw.with_name(name + '.img'))
            if runpy.run_path(str(main.HOOK_TOOL))['inspect_hooked_boot'](raw.read_bytes()) is None:
                self.check_original_boot(raw.read_bytes())
                self.args.android_backup = raw.parent
        return self.backup(self.boot_info())

    # The transactions.

    def run_actions(self, actions, handlers):
        for step, operation, name in actions:
            key = operation + ':' + name
            if key in self.state['completed']:
                continue
            self.events.step(step)
            handlers[operation](name)
            self.state['completed'].append(key)
            self.save_state()

    def start(self, esp):
        """The saved state when it is this mode's and the GPT is the one it planned, else None."""
        state = esp.get('state')
        if not state or state.get('mode') != self.mode or state.get('serial') != self.args.serial:
            return None
        saved = state['table']
        table = Table(saved['sectors'], saved['last'], saved['guid'], [Partition(**p) for p in saved['parts']])
        need(table == self.table, 'The GPT differs from the one the stopped installation planned; restore Android or '
                                  'install anew')
        self.args.layout = state['layout']
        self.region = state.get('region', self.region)
        return state

    def install(self):
        keep = self.args.keep_android_linux
        self.events.step('check')
        self.check_power()
        self.check_memory()
        self.assembly()['preflight']()
        esp = self.read_esp()
        self.state = self.start(esp)
        resumed = self.resumed = self.state is not None
        if keep:
            need(self.installed_layout() is not None and esp.get('identity'),
                 'macOS is not installed here; choose install')
            self.args.layout = self.args.layout or self.installed_layout()
            need(self.args.layout == self.installed_layout(), 'Reinstalling macOS keeps the installed layout')
        need(self.args.layout in LAYOUT_SYSTEMS, 'Choose a layout')
        need(self.region in REGIONS, 'Choose a region')
        self.manifest['layout'] = self.args.layout
        if resumed:
            # The assembled ESP files lived only in RAM: re-run assemble before files:macos_esp (like main.py verify-boot).
            if f'assemble:{MACOS_NAME}' in self.state['completed'] and 'files:macos_esp' not in self.state['completed']:
                self.state['completed'] = [k for k in self.state['completed'] if k != f'assemble:{MACOS_NAME}']
            new = self.table
            cmd = None
        else:
            new = self.table if keep else plan(self.table, self.args.layout, 0)
            new.parts = [replace(p, guid=str(uuid.uuid4()).upper()) if not p.guid else p for p in new.parts]
            cmd = commands(self.table, new)
            if keep:
                self.keep_installed_files(self.work / 'kept')
            self.sensor_pack()
            self.identity_file()
            backup_dir = self.prepare_backup(esp)
            record = json.loads((backup_dir / 'backup.json').read_text())
            if 'android' in LAYOUT_SYSTEMS[self.args.layout] and record['android_source']:
                self.check_aux_boot(record['current'], record)
            self.state = dict(mode=self.mode, serial=self.args.serial, layout=self.args.layout, region=self.region,
                              table=asdict(new), completed=[], esp=False, keep_android_linux=keep,
                              debug_channel=bool(esp.get('debug')))
        actions = [('partition', 'table', 'gpt')] if cmd else []
        actions.append(('partition', 'format', 'macos_esp'))
        if not keep:
            actions += [('partition', 'erase', 'userdata'), ('partition', 'erase', 'metadata')]
            # Reserved for Ubuntu and left empty: no earlier system at the same place shows in the boot menu.
            if 'linux' in LAYOUT_SYSTEMS[self.args.layout]:
                actions += [('partition', 'erase', 'linux_rootfs'), ('partition', 'erase', 'linux_data')]
        actions += [('partition', 'flash', 'macos_nvram'), ('download', 'assemble', MACOS_NAME),
                    ('boot', 'files', 'macos_esp')]
        actions.append(('boot', 'boot', 'boot_a'))
        original = self.table
        handlers = dict(
            table=lambda name: self.write_table(original, new, cmd),
            format=lambda name: self.format_esp(new, keep),
            erase=lambda name: self.fb.run('erase', name),
            flash=lambda name: self.flash_nvram(new),
            assemble=lambda name: self.assemble(new),
            files=lambda name: self.write_esp_files(new, keep),
            boot=lambda name: self.write_boot(keep),
        )
        self.table = new
        self.run_actions(actions, handlers)
        self.finish()

    def format_esp(self, table, keep):
        """A fresh FAT32 ESP, or the installed one, with the backup, what
        a resumed installation needs and the state in EFI/erhai-installer/."""
        if not keep and not self.resumed:
            first = table.part('macos_esp').first
            self.channel.run('blockdev --setrw ' + CFG['disk'])
            self.channel.run(shlex.join(mkfs_esp(first, self.esp_device(table))))
        with self.esp(write=True, table=table) as root:
            for directory in ('EFI/DARWIN', 'EFI/UniXNU', DIR):
                (root / directory).mkdir(parents=True, exist_ok=True)
            self.esp_backup(root)
            self.saved_work(root)
            self.state['esp'] = True
            self.put_bytes(root, STATE, json.dumps(self.state, indent=2).encode() + b'\n')

    def flash_nvram(self, table):
        image = self.work / 'nvram-init.sparse'
        zero_image(image, table.part('macos_nvram').size)
        self.fb.flash('macos_nvram', image)

    def assemble(self, table):
        downloads = self.work / 'downloads'
        downloads.mkdir(exist_ok=True)
        recipe_path = self.work / 'recipe.toml'
        recipe_path.write_text(recipe(self.region))
        self.channel.run('blockdev --setrw ' + CFG['disk'])
        self.assembled = self.assembly()['assemble'](
            device=CFG['disk'] + str(table.part(MACOS_NAME).number), layout=self.args.layout, recipe=recipe_path,
            downloads=downloads, progress=self.events.transferred, model=self.model['name'],
            prebuilt_source=assets())
        print('Assembly: ' + json.dumps(self.assembled.get('stats')), flush=True)
        self.outputs.update(self.assembled['files'])

    def write_esp_files(self, table, keep):
        tree = Path(self.assembled['esp'])
        with self.esp(write=True, table=table) as root:
            self.saved_work(root)
            if keep:
                # The ESP the installed macOS used, but for the installer's own directory.
                for entry in sorted(root.iterdir()):
                    if entry.name != 'EFI':
                        shutil.rmtree(entry) if entry.is_dir() else entry.unlink()
                for entry in sorted((root / 'EFI').iterdir()):
                    if entry.name != 'erhai-installer':
                        shutil.rmtree(entry) if entry.is_dir() else entry.unlink()
            for path in sorted(p for p in tree.rglob('*') if p.is_file()):
                self.put(root, path.relative_to(tree).as_posix(), path)
            for local, rel in self.device_files():
                if rel != main.MENU:
                    self.put(root, rel, local)
            for role in ('stage0', 'uefi_esp'):
                self.put(root, f'{DIR}/{role}', self.file(role))
            self.installer_env(root)
            self.write_menu(root, self.kept_menu())

    def boot_inputs(self):
        """Stage 0 and the board UEFI this installation put on the ESP, for a resumed boot step."""
        for role in ('stage0', 'uefi_esp'):
            if role not in self.outputs:
                local = self.work / role
                with self.esp() as root:
                    shutil.copyfile(root / DIR / role, local)
                self.outputs[role] = local

    def write_boot(self, keep):
        """boot_a, last: the hooked image sealed with the boot version of the boot_a ABL accepts now."""
        self.boot_inputs()
        live = self.work / 'boot_a.img'
        live.unlink(missing_ok=True)
        self.channel.download('/dev/disk/by-partlabel/boot_a', live)
        if keep and self.keeps_boot(live):
            print('boot_a already carries this release\'s Stage 0 and UEFI; not written', flush=True)
            return
        backup = self.work / 'backup/android/boot_a.img'
        if not backup.is_file() and (self.work / 'esp-backup/android/boot_a.img').is_file():
            backup = self.work / 'esp-backup/android/boot_a.img'
        if not backup.is_file() and self.has_esp():
            with self.esp() as root:
                if (root / BACKUP / 'android/boot_a.img').is_file():
                    backup.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(root / BACKUP / 'android/boot_a.img', backup)
        android = 'android' in LAYOUT_SYSTEMS[self.args.layout]
        hook = runpy.run_path(str(main.HOOK_TOOL))
        target = self.work / 'boot-target.img'
        hook['hook_boot_image'](
            android_path=(backup if backup.is_file() else live) if android else None, no_android=not android,
            stage0_path=self.file('stage0'), uefi_path=self.file('uefi_esp'), output_path=target,
            board_path=self.board_toml, gop_path=self.gop_toml, avbtool_path=main.AVBTOOL)
        sealed = hook['seal_boot_version'](target, live, main.AVBTOOL, self.work / 'boot-sealed.img')
        need(Path(sealed).stat().st_size == live.stat().st_size,
             f'Hooked boot_a image ({Path(sealed).stat().st_size} B) differs from boot_a ({live.stat().st_size} B)')
        self.fb.flash('boot_a', sealed)
        if self.args.next_boot:
            self.channel.run('installer-device set-next-boot ' + self.args.next_boot)

    def finish(self):
        with self.esp(write=True) as root:
            (root / STATE).unlink(missing_ok=True)
        print('Installation written; boot_a written last and read back.', flush=True)
        self.fb.run('reboot')

    def update(self):
        self.events.step('check')
        self.check_power()
        self.assembly()['preflight']()
        layout = self.installed_layout()
        need(layout is not None, 'macOS is not installed here')
        self.args.layout = layout
        self.events.step('download')
        downloads = self.work / 'downloads'
        downloads.mkdir(exist_ok=True)
        with self.esp() as root:
            result = self.assembly()['update'](esp=root, layout=layout, downloads=downloads,
                                               progress=self.events.transferred, model=self.model['name'],
                                               prebuilt_source=assets())
        self.outputs.update(result['files'])
        version = json.loads(self.file('version').read_text())
        files = {}
        for role in main.update_files(layout):
            if role != 'installer':
                path = Path(self.file(role))
                files[role] = dict(name=path.name, bytes=path.stat().st_size, sha256=main.digest(path))
        self.manifest = dict(version, layout=layout, store_bytes=self.table.part(MACOS_NAME).size, files=files)
        self.events.step('boot')
        super().update()
        with self.esp(write=True) as root:
            self.installer_env(root)
            menu = root / main.MENU
            if menu.is_file() and 'id = "installer"' not in menu.read_text():
                self.put_bytes(root, main.MENU, (menu.read_text() + menu_entry()).encode())

    def installed_system(self):
        class Same:
            """Updating on the tablet keeps the installed system (no system disk is downloaded)."""
            image = None

            def differs(self):
                return False

            def system(self, volumes):
                return ('the installed system',)
            installed = None
        return Same()

    def update_boot(self, boot_target, backup, backed_up, replace, has_toml, esp_device, expected_boot):
        """boot_a re-hooked for this release, sealed with the boot version of the boot_a it replaces; on a failed write,
        boot_a and the ESP files as they were."""
        sealed = runpy.run_path(str(main.HOOK_TOOL))['seal_boot_version'](
            boot_target, backup / 'boot_a.img', main.AVBTOOL, self.work / 'boot-sealed.img')
        try:
            self.fb.flash('boot_a', sealed)
        except ValueError:
            if backed_up:
                self.install_files(backed_up, esp_device)
            self.fb.flash('boot_a', backup / 'boot_a.img')
            raise

    def restore_android(self):
        """The original Android triplet first, while the ESP holding the backup is still there; then the original GPT
        and the erase of userdata and metadata, as the host does."""
        self.events.step('check')
        self.check_power()
        backup, record = self.load_backup()
        need(record['serial'] == self.args.serial and record['disk_guid'] == self.table.guid,
             'Backup belongs to a different tablet or disk')
        need(main.digest(backup / 'table.txt') == record['table_sha256'] and
             main.digest(backup / 'gpt.bin') == record['gpt_sha256'], 'GPT backup differs from saved record')
        original = parse((backup / 'table.txt').read_text())
        validate(original)
        need(original.parts[:14] == self.table.parts[:14], 'Protected partitions differ from backup')
        need(record.get('android_source'), 'The backup holds no original Android boot')
        for name in main.TRIPLET:
            path = backup / 'android' / (name + '.img')
            need(path.stat().st_size == record['android'][name]['bytes'] and
                 main.digest(path) == record['android'][name]['sha256'], 'Original Android triplet backup differs')
        self.events.step('boot')
        for name in ('init_boot_a', 'vendor_boot_a', 'boot_a'):
            self.fb.flash(name, backup / 'android' / (name + '.img'))
        self.events.step('partition')
        shutil.copyfile(backup / 'gpt.bin', self.path('/run/restore-gpt.bin'))
        self.channel.run('blockdev --setrw ' + CFG['disk'])
        self.channel.run('sgdisk --load-backup=/run/restore-gpt.bin ' + CFG['disk'])
        need('No problems found' in self.channel.run('sgdisk --verify ' + CFG['disk']), 'Restored GPT is invalid')
        need(parse(self.channel.run('installer-device inspect')) == original, 'Restored GPT differs')
        for name in ('userdata', 'metadata'):
            self.fb.run('erase', name)
        print('Original Android boot and saved GPT restored. Complete Android setup again.', flush=True)
        self.fb.run('reboot')

    def run(self):
        self.connect()
        try:
            getattr(self, self.mode.replace('-', '_').replace('reinstall_macos', 'install'))()
        finally:
            # The installer's init keeps the disk read-only but while a transaction writes.
            self.channel.run('blockdev --setro ' + CFG['disk'])
