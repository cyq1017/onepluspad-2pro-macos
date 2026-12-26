# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The four transactions of the installer that runs on the tablet: install, reinstall macOS (Android and Linux kept),
update to this version (the data kept, and macOS too when it is this version's) and restore Android. They are the host installer's checks, plan and
steps (main.Installer) over the local backend (transport.LocalSerial, LocalFastboot), with what the tablet does
differently:

- the backup (GPT, A-slot boot, init_boot and vendor_boot) and the resume state live in EFI/erhai-installer/ on the ESP;
  nothing is written before the GPT changes, so the state starts there;
- boot_a is not parked and nothing is trial-booted: boot_a is written once, last, sealed with the AVB boot version of
  the boot_a ABL accepts now; a reset before then starts what boot_a held, and the installer, started again, carries
  on from the state on the ESP;
- the system disk is assembled in place in the macos partition, or for an update to another macOS beside the installed one, in
  blocks its container has free; the ESP files come from that assembly, and the ESP carries the installer and its boot menu
  entry.
"""
import argparse
from contextlib import contextmanager
from dataclasses import asdict, replace
import hashlib
import json
import os
from pathlib import Path
import re
import runpy
import shlex
import shutil
import struct
import tempfile
import urllib.request
import uuid
import zlib

import main
import macos_release
import system_disk
from layout import CFG, LAYOUT_SYSTEMS, MACOS_NAME, TYPES, Partition, Table, commands, mkfs_esp, need, plan, shares
from sparse import zero_image
from transport import ABL_CMDLINE, LocalFastboot, LocalSerial, cmdline_words, quote

REPO = main.REPO
DIR = 'EFI/erhai-installer'
STATE = DIR + '/state.json'
BACKUP = DIR + '/backup'
SAVED = DIR + '/work'
LOG = DIR + '/install.log'
# Not the /run/esp a host's tools/install mounts through installer-server in the same session.
ESP_MOUNT = '/run/setup-esp'
# The installer environment the boot menu entry starts, in a directory of its own (env_directory).
ENV = ('Image', 'initramfs.img', 'erhai.dtb', 'cmdline')
# Whatever an earlier installation left in RAM-only work that a resumed one still needs, kept beside the state.
SAVED_FILES = ('identity/IDENTITY.BIN', 'sensors/erhai-sensors.pack', 'kept/unixnu.toml')
MIN_BATTERY = 30
MODES = ('update', 'reinstall-macos', 'install', 'restore-android', 'update-installer')
RELEASES_API = 'https://api.github.com/repos/yzddmr6/onepluspad-2pro-macos/releases'
# Linux sends a SYN at 0, 1, 3 and 7 s (initial RTO 1 s, RFC 6298 2.1, doubled each time): four tries.
RELEASE_TIMEOUT = 15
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
DESKTOP = runpy.run_path(str(REPO / 'tools/build-support/desktop.py'))


def recipe(region, user=DESKTOP['DEFAULT_USER'], password=DESKTOP['DEFAULT_PASSWORD']):
    """The recipe (docs/BUILD.md, custom account and files) for REGION and the account, the default one unless given."""
    language, locale, zone = REGIONS[region]
    return (f'[settings]\nuser = {json.dumps(user)}\npassword = {json.dumps(password, ensure_ascii=False)}\n'
            'auto_login = true\naccessibility_keyboard = true\nskip_setup = true\n'
            f'language = "{language}"\nlocale = "{locale}"\ntime_zone = "{zone}"\n')


def env_directory(version, cmdline):
    """The ESP directory of the installer environment of VERSION whose kernel command line is CMDLINE. The initramfs digest there
    covers the kernel and device tree too, so another build of the same version gets a directory of its own."""
    return f'{DIR}/{version}-{cmdline_words(cmdline)["erhai.initrd_sha256"][:8]}'


def assets():
    """Where this version's release assets are, as the environment records it; None leaves the published release."""
    return json.loads(RELEASE.read_text()).get('assets') if RELEASE.is_file() else None


def parse_version(text):
    """Parse a release tag or version string ('v0.16.0' or '0.16.0') into (major, minor, patch), or None."""
    match = re.fullmatch(r'v?(\d+)\.(\d+)\.(\d+)', (text or '').strip())
    return tuple(int(part) for part in match.groups()) if match else None


def latest_release(releases_url=RELEASES_API):
    """Newest non-draft release from the GitHub Releases list (all releases are pre-releases, so /releases/latest
    skips them) that publishes both PREBUILT-SHA256SUMS and installer.img, or None."""
    request = urllib.request.Request(
        releases_url,
        headers={'Accept': 'application/vnd.github+json', 'User-Agent': 'onepluspad-2pro-macos'},
    )
    with urllib.request.urlopen(request, timeout=RELEASE_TIMEOUT) as response:
        entries = json.loads(response.read().decode('utf-8'))
    best = None
    for entry in entries if isinstance(entries, list) else ():
        if not isinstance(entry, dict) or entry.get('draft'):
            continue
        tag = entry.get('tag_name') or ''
        parsed = parse_version(tag)
        if not parsed:
            continue
        by_name = {a.get('name'): a for a in entry.get('assets') or () if isinstance(a, dict)}
        sums, img = by_name.get('PREBUILT-SHA256SUMS'), by_name.get('installer.img')
        if not (sums and img and sums.get('browser_download_url') and img.get('browser_download_url')):
            continue
        candidate = (parsed, dict(
            version='.'.join(str(n) for n in parsed),
            tag=tag,
            sums_url=sums['browser_download_url'],
            image_url=img['browser_download_url'],
        ))
        if best is None or candidate[0] > best[0]:
            best = candidate
    return best[1] if best else None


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


class RestoreReadOnlyError(RuntimeError):
    """Restoring the internal disk to read-only after an out-of-transaction ESP write failed."""


class TabletInstaller(main.Installer):
    def __init__(self, mode, layout=None, region=None, shell=None, fastboot=None, work=None, events=None,
                 assembly=None, board_toml=main.BOARD['TOML'], gop_toml=main.BOARD['GOP'], account=None,
                 target_release=None, sizes=None):
        """SIZES: the GiB of Android and Linux an installation makes, where they are not the default."""
        need(mode in MODES, f'Unknown mode {mode}')
        shell = shell or LocalSerial()
        fastboot = fastboot or LocalFastboot(shell, CFG['disk'])
        self.mode = mode
        self.region = region
        self.account = account or {}
        self.target_release = target_release
        self.events = events or Events()
        self.assembly_module = assembly
        self.outputs = {}
        self.env_bytes = 0
        self.resumed = False
        self.esp_checked = False
        self._in_run = False
        self.beside = None   # the system disk assembled beside the installed one: its layout and its place on the partition
        work = Path(work or tempfile.mkdtemp(prefix='erhai-installer-', dir='/run'))
        args = argparse.Namespace(
            serial=fastboot.variable('serialno'), fastboot='local', bundle=None, installer_image=None, port=None,
            layout=layout, action=mode, work=work, erase_android=True, execute=True, android_backup=None, backup=None,
            next_boot=None, reinstall_system=False, keep_android_linux=mode == 'reinstall-macos',
            android_gib=(sizes or {}).get('android'), linux_gib=(sizes or {}).get('linux'))
        super().__init__(args, fastboot, shell, board_toml=board_toml, gop_toml=gop_toml)
        self.work.mkdir(parents=True, exist_ok=True)

    # The local backend in place of the host's link and bundle.

    def connect(self, timeout=None):
        need(self.fb.variable('current-slot') == 'a', 'Only active slot A is supported')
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

    def open_esp(self):
        """Let this transaction write to the ESP, whose FAT is repaired before the first time: one that a power cut left
        inconsistent mounts, and Linux makes it read-only at the file that shows the damage."""
        self.channel.run('blockdev --setrw ' + CFG['disk'])
        if self.esp_checked:
            return
        device = self.fb.device('macos_esp')
        # An exclusive open is refused while the file system is mounted, and keeps it from being mounted meanwhile.
        claim = os.open(self.path(device), os.O_RDONLY | os.O_EXCL)
        try:
            # Exit status 1: it found errors and repaired them.
            print(self.channel.run(f'fsck.fat -a {device} || [ $? -eq 1 ]'), flush=True)
        finally:
            os.close(claim)
        self.esp_checked = True

    def need_writable(self, root):
        if os.statvfs(root).f_flag & os.ST_RDONLY:
            raise RuntimeError('macos_esp is read-only. The kernel logged: ' +
                               self.channel.run("dmesg | grep -E 'FAT-fs|I/O error' | tail -n 3"))

    @contextmanager
    def esp(self, write=False, table=None):
        """The ESP mounted at ESP_MOUNT for the duration."""
        restore_ro = write and not self._in_run
        try:
            if write:
                self.open_esp()
            # BusyBox's mount falls back to read-only without a word, also with -o rw; not with -w.
            self.channel.run(f'mkdir -p {ESP_MOUNT}; mount -t vfat {"-w" if write else "-o ro"} '
                             f'{self.esp_device(table)} {ESP_MOUNT}')
            root = self.path(ESP_MOUNT)
            try:
                if write:
                    self.need_writable(root)
                    for lost in root.glob('FSCK*.REC'):   # what fsck.fat found of files without a name
                        lost.unlink()
                try:
                    yield root
                finally:
                    if write:
                        self.need_writable(root)   # says why, where the write that failed only says that it did
            finally:
                self.channel.run(f'sync; umount {ESP_MOUNT}')
        finally:
            if restore_ro:
                try:
                    self.channel.run('blockdev --setro ' + CFG['disk'])
                except Exception as error:
                    raise RestoreReadOnlyError(str(error)) from error

    def mounted_esp(self, esp, write=False):
        if write:
            self.open_esp()
        return super().mounted_esp(esp, write)

    def read_esp(self):
        """The installer's state and backup record, the installed VERSION and identity, whether the boot menu turns the USB
        debug channel on, and whether this environment is there, from the ESP: {} without an ESP or one that does not mount."""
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
                found['environment'] = all((root / self.own_env()[1] / name).is_file() for name in ENV)
                try:
                    menu = (root / main.MENU).read_text()
                    found['debug'] = main.menu_config.debug_channel(menu)
                    found['systems'] = main.menu_config.parse_unixnu_toml(menu)['systems']
                except (OSError, ValueError):
                    pass   # none, or one edited into something the boot menu does not read either
                if 'backup' in found:
                    android = root / BACKUP / 'android'
                    found['android'] = all((android / (name + '.img')).is_file() for name in main.TRIPLET)
                return found
        except RuntimeError:
            return {}

    @staticmethod
    def inspect_boot(path):
        """(whole, hooked): whether the boot_a image at PATH is one, not what a power cut left of its replacement, and what
        inspect_hooked_boot finds in it."""
        try:
            return True, runpy.run_path(str(main.HOOK_TOOL))['inspect_hooked_boot'](Path(path).read_bytes())
        except (ValueError, struct.error, zlib.error):
            return False, None

    def installed_layout(self):
        """The layout installed now, from the GPT and boot_a, or None when macOS is not installed."""
        if self.existing not in ('macos', 'linux-macos'):
            return None
        boot = self.work / 'live-boot_a.img'
        if not boot.is_file():
            self.channel.download('/dev/disk/by-partlabel/boot_a', boot)
        whole, hooked = self.inspect_boot(boot)
        android = hooked['have_android'] if hooked else False
        if not whole:
            # The ESP was written before boot_a: its state or its menu says what boot_a was to hold.
            esp = self.read_esp()
            state = esp.get('state') or {}
            android = 'android' in (LAYOUT_SYSTEMS.get(state.get('layout')) or esp.get('systems', ()))
        return ('android-' if android else '') + ('linux-' if self.existing == 'linux-macos' else '') + 'macos'

    def modes(self, esp=None):
        esp = self.read_esp() if esp is None else esp
        installed = self.installed_layout()
        found = []
        if installed and esp.get('version') and esp.get('identity'):
            found.append('update')
        if installed and esp.get('identity'):
            found.append('reinstall-macos')
        found.append('install')
        if esp.get('android'):
            found.append('restore-android')
        state = esp.get('state')
        if state and state.get('mode') in MODES:
            # An installation that stopped part way: its own mode carries on from the ESP.
            found = [state['mode'], *(mode for mode in found if mode != state['mode'])]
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
        """Keep the first backup an installation made on this tablet: the one restore-android goes back to. A fresh ESP gets
        back the one it held."""
        if (root / BACKUP / 'backup.json').is_file():
            return
        first = self.work / 'esp-backup'
        source = first if first.is_dir() else self.work / 'backup'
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

    def own_env(self):
        """The version and installer.img URL of the environment that runs, and its directory on the ESP."""
        own = json.loads(self.path('/etc/erhai-installer.json').read_text())
        return own, env_directory(own['version'], self.path('/proc/cmdline').read_text())

    def fetch_env(self, table):
        """This release's installer environment on the ESP, started by the boot menu. It is fetched before the assembly, so that
        nothing after 13 GiB of downloads needs the network, and not when the ESP holds it."""
        own, directory = self.own_env()
        with self.esp(write=True, table=table) as root:
            if self.channel.run(f'if erhai-self-image {quote(root / directory)}; then echo present; fi') == 'present':
                self.start_env(root, directory)
            else:
                self.download_env(root, own['version'], own['url'])

    def download_env(self, root, version, url, sha256=None):
        """VERSION's installer.img from URL, put on the ESP for the boot menu: this release's, or, with its SHA256, another's."""
        module, staged, image = self.assembly(), self.work / 'installer-env', root / DIR / 'installer.img'
        image.parent.mkdir(parents=True, exist_ok=True)

        def arrived(name, done, total):
            self.env_bytes = done
            return self.events.transferred(name, done, None)   # its total comes with the assembly's

        def check(part):
            if sha256:
                need(main.digest(part) == sha256, f'{url}: SHA-256 {main.digest(part)}, expected {sha256}')
            self.channel.run(f'erhai-self-image {quote(staged)} --from {quote(part)}' + (' --any' if sha256 else ''))
        size = int(self.fb.variable('partition-size:boot_a'), 16)   # installer.img is sealed to it
        part = image.with_name(image.name + '.part')
        self.need_room(root, [size - part.stat().st_size if part.is_file() else size])
        module['download'](url, image, module['Progress'](arrived, 'download', size), check)
        image.unlink()
        self.start_env(root, env_directory(version, (staged / 'cmdline').read_text()), staged)

    def start_env(self, root, directory, staged=None):
        """Have the boot menu start the installer environment in DIRECTORY, written there first when it comes from STAGED. The
        whole environment is on the disk and read back before the menu, one file, names it in one rename; the one before goes
        after that. So the menu starts a whole one wherever this stops."""
        menu = root / main.MENU
        text = menu.read_text() if menu.is_file() else None   # write_menu() makes a fresh ESP's
        used = text and main.menu_config.installer_directory(text)
        self.drop_envs(root, used, None if staged else directory)
        if staged:
            self.need_room(root, [(staged / name).stat().st_size for name in ENV])
            for name in ENV:
                self.put(root, f'{directory}/{name}', staged / name)
            self.channel.run('sync')
        if used != directory and text is not None:
            self.put_bytes(root, main.MENU, main.menu_config.set_installer(text, directory).encode())
            self.channel.run('sync')
        if used and used != directory:
            for name in ENV:
                (root / used / name).unlink(missing_ok=True)
        self.drop_envs(root, directory)
        self.environment = directory   # for write_menu()

    @staticmethod
    def need_room(root, sizes):
        """Stop before anything is written when files of SIZES do not fit on the ESP beside what it holds."""
        disk = os.statvfs(root)
        blocks = 2 + sum(-(-size // disk.f_frsize) for size in sizes)   # and their directory and the new menu
        need(blocks <= disk.f_bavail, f'The new installation environment takes {blocks * disk.f_frsize >> 20} MiB on macos_esp, which '
             f'has {disk.f_bavail * disk.f_frsize >> 20} MiB free; the one there stays as it is')

    @staticmethod
    def drop_envs(root, *kept):
        """Remove the installer environments in directories of their own on the ESP, whole or not, but KEPT."""
        for path in sorted((root / DIR).iterdir()):
            if path.is_dir() and path.relative_to(root).as_posix() not in (BACKUP, SAVED, *kept):
                shutil.rmtree(path)

    def update_installer(self):
        """Another release's installer environment in the place of this one, and the next start in the boot menu. The one-time
        requests (boot/stage0/handoff.h) name the systems and the menu, not an entry of the menu."""
        self.events.step('check')
        self.check_power()
        self.events.step('download')
        module, release, sums = self.assembly(), self.target_release, self.work / 'PREBUILT-SHA256SUMS'
        module['download'](release['sums_url'], sums, module['Progress'](None, 'download', 0), lambda part: None)
        sha256 = module['parse_sha256sums'](sums.read_text()).get('installer.img')
        need(sha256, 'PREBUILT-SHA256SUMS lists no installer.img')
        with self.esp(write=True) as root:
            self.download_env(root, release['version'], release['image_url'], sha256)
        self.channel.run('installer-device set-next-boot menu')
        print(f'Installer environment updated to {release["version"]}.', flush=True)

    def transferred(self, name, done, total):
        """The assembly's progress, its download counted on from fetch_env's."""
        before = self.env_bytes if name == 'download' else 0
        return self.events.transferred(name, done + before, total + before)

    def write_menu(self, root, kept=None):
        """unixnu.toml: the user's kept one or the layout's, with the USB debug channel as the tablet had it and the
        installer's entry."""
        text = main.menu_config.set_debug_channel(kept.read_text() if kept else main.menu_config.generate_unixnu_toml(
            LAYOUT_SYSTEMS[self.args.layout], board_config=self.board_toml), self.state.get('debug_channel', False))
        self.put_bytes(root, main.MENU, main.menu_config.set_installer(text, self.environment).encode())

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
            if self.inspect_boot(raw) == (True, None):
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
        """The saved state of the same installation stopped part way, on the GPT it planned; None starts over."""
        state = esp.get('state')
        if not state or state.get('mode') != self.mode or state.get('serial') != self.args.serial or \
                self.args.layout not in (None, state['layout']):
            return None
        saved = state['table']
        table = Table(saved['sectors'], saved['last'], saved['guid'], [Partition(**p) for p in saved['parts']])
        if table != self.table:
            return None
        made = shares(table, state['layout'])
        if any(gib not in (None, made.get(system)) for system, gib in
               (('android', self.args.android_gib), ('linux', self.args.linux_gib))):
            return None
        self.args.layout = state['layout']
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
        if keep and not resumed:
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
            # This may be another version's environment than the one that stopped.
            self.state['completed'] = [key for key in self.state['completed'] if key != 'environment:macos_esp']
            if 'files:macos_esp' not in self.state['completed'] or self.state['region'] != self.region or \
                    self.account or self.state.get('account'):
                # The ESP files the assembly made were in RAM when the tablet reset, or the system disk is for another region or
                # account: the state says only that an account was set, never its password, so setting one assembles again.
                self.state['completed'] = [key for key in self.state['completed']
                                           if key not in ('assemble:' + MACOS_NAME, 'files:macos_esp')]
                self.state.update(region=self.region, account=bool(self.account))
                self.save_state()
        else:
            new = self.table if keep else plan(self.table, self.args.layout, 0, android_gib=self.args.android_gib,
                                               linux_gib=self.args.linux_gib)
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
                              account=bool(self.account), table=asdict(new), completed=[], esp=False, keep_android_linux=keep,
                              debug_channel=bool(esp.get('debug')))
        actions = [('partition', 'table', 'gpt')] if cmd else []
        actions.append(('partition', 'format', 'macos_esp'))
        if not keep:
            actions += [('partition', 'erase', 'userdata'), ('partition', 'erase', 'metadata')]
            # Reserved for Ubuntu and left empty: no earlier system at the same place shows in the boot menu.
            if 'linux' in LAYOUT_SYSTEMS[self.args.layout]:
                actions += [('partition', 'erase', 'linux_rootfs'), ('partition', 'erase', 'linux_data')]
        actions += [('partition', 'flash', 'macos_nvram'), ('download', 'environment', 'macos_esp'),
                    ('download', 'assemble', MACOS_NAME), ('boot', 'files', 'macos_esp')]
        actions.append(('boot', 'boot', 'boot_a'))
        original = self.table
        handlers = dict(
            table=lambda name: self.write_table(original, new, cmd),
            format=lambda name: self.format_esp(new, keep),
            erase=lambda name: self.fb.run('erase', name),
            flash=lambda name: self.flash_nvram(new),
            environment=lambda name: self.fetch_env(new),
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
        recipe_path = self.work / 'recipe.toml'
        try:
            DESKTOP['save_private'](recipe_path, recipe(self.region, **self.account))
            self.channel.run('blockdev --setrw ' + CFG['disk'])
            self.assembled = self.assembly()['assemble'](
                device=CFG['disk'] + str(table.part(MACOS_NAME).number), layout=self.args.layout, recipe=recipe_path,
                downloads=self.downloads(), progress=self.transferred, model=self.model['name'],
                prebuilt_source=assets())
        finally:
            recipe_path.unlink(missing_ok=True)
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
        """boot_a, last: the hooked image sealed with the boot version of the boot_a ABL accepts now, or accepted before a
        power cut left boot_a part written."""
        self.boot_inputs()
        live = self.work / 'boot_a.img'
        live.unlink(missing_ok=True)
        self.channel.download('/dev/disk/by-partlabel/boot_a', live)
        whole, _ = self.inspect_boot(live)
        if keep and whole and self.keeps_boot(live):
            print('this release does not change boot_a; not written', flush=True)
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
        need(whole or backup.is_file(), 'Writing boot_a was cut short, and the ESP holds no backup of the original one: install '
             'from a computer with --android-backup')
        hook = runpy.run_path(str(main.HOOK_TOOL))
        target = self.work / 'boot-target.img'
        hook['hook_boot_image'](
            android_path=(backup if backup.is_file() else live) if android else None, no_android=not android,
            stage0_path=self.file('stage0'), uefi_path=self.file('uefi_esp'), output_path=target,
            board_path=self.board_toml, gop_path=self.gop_toml, avbtool_path=main.AVBTOOL)
        sealed = hook['seal_boot_version'](target, live if whole else backup, main.AVBTOOL, self.work / 'boot-sealed.img')
        need(Path(sealed).stat().st_size == live.stat().st_size,
             f'Hooked boot_a image ({Path(sealed).stat().st_size} B) differs from boot_a ({live.stat().st_size} B)')
        self.fb.flash('boot_a', sealed)
        if self.args.next_boot:
            self.channel.run('installer-device set-next-boot ' + self.args.next_boot)

    def finish(self):
        # Before the state goes: a stop in between resumes here.
        self.mark_boot()
        with self.esp(write=True) as root:
            (root / STATE).unlink(missing_ok=True)
        print('Installation written; boot_a written last and read back.', flush=True)
        self.fb.run('reboot')

    def macos_device(self):
        return CFG['disk'] + str(self.table.part(MACOS_NAME).number)

    def macos_change(self, version):
        """The free pieces assemble_beside() works in, and what the interface shows of a change from VERSION's macOS."""
        assembly = self.assembly()
        sizes = dict(disk=assembly['BESIDE'], scratch=assembly['SCRATCH'])
        return sizes, {'from': version.get('macos'), 'to': macos_release.release()['macos'],
                       'gib': max(sizes.values()) // assembly['GIB']}

    def new_macos(self):
        """What an update to this version does to macOS: None when it keeps the installed one, the same by what the ESP records of
        the installation and by the System volume on the disk itself; otherwise the change, dict('from', 'to', 'gib': the size
        of each of the two pieces it takes, 'place': where the new system is assembled, build-support/tablet.py assemble_beside). Refused when there
        is no place for it. Reads only."""
        release, system = macos_release.release(), self.installed_system()
        staged, version = self.staged_files(system, self.esp_device())
        with self.esp() as root:
            def read(rel):
                path = root / (rel + '.NEW' if rel in staged else rel)
                return main.version_fields(path.read_text()) if path.is_file() else {}
            version = version or read('EFI/DARWIN/VERSION')
            disk, inventory = (read(f'{main.SCAN}/{name}') for name in ('disk.json', 'root-inventory.json'))
        if version.get('root_code_sha256') == macos_release.system_code(inventory.get('records', [])) == \
                release['root_code_sha256'] and system_disk.system_volumes(disk) == system.system(system.installed):
            return None
        sizes, change = self.macos_change(version)
        runs = system.set_aside(sizes.values())
        if not runs:
            free = sorted((blocks * system_disk.PAGE for _, blocks in system.free_runs()), reverse=True) + [0, 0]
            total, first, second = (f'{size * 10 // main.GIB / 10} GiB' for size in (sum(free), *free[:2]))
            computer = ('run tools/install update with the installation bundle on a computer, which takes about 20 GiB, not in one '
                        'piece, and keeps your files')
            raise ValueError(
                f'This version changes macOS{" " + change["from"] if change["from"] else ""} to {change["to"]}, which takes two '
                f'unbroken pieces of {change["gib"]} GiB of free space. This disk has {total} free, the largest pieces '
                f'{first} and {second}: {"" if sum(free) >= sum(sizes.values()) else "free some space in macOS, or "}{computer}. '
                'Nothing was written')
        place = {name: (first * system_disk.PAGE, blocks * system_disk.PAGE) for name, (first, blocks) in zip(sizes, runs)}
        return dict(change, place=dict(place, checkpoint=system.xid))

    def update(self):
        change = self.new_macos()
        self.events.step('check')
        self.check_power()
        self.assembly()['preflight']()
        layout = self.installed_layout()
        need(layout is not None, 'macOS is not installed here')
        self.args.layout = layout
        self.name_staged(self.installed_system(), self.esp_device())
        self.events.step('download')
        self.fetch_env(self.table)
        self.outputs.update(self.assemble_beside(change['place']) if change else self.boot_components())
        version = json.loads(self.file('version').read_text())
        files = {role: dict(name=Path(path).name, bytes=Path(path).stat().st_size, sha256=main.digest(path))
                 for role, path in self.outputs.items()}
        self.manifest = dict(version, layout=layout, store_bytes=self.table.part(MACOS_NAME).size, files=files)
        if not change:
            self.events.step('boot')
        if not self.inspect_boot(self.work / 'live-boot_a.img')[0]:
            self.write_boot(False)
        assembly = self.assembly()
        volumes = self.installed_system().complete_isc(assembly['PROGRAMS'] / 'mkapfs', assembly['build_volumes'].UUID)
        if volumes:
            self.write_store(volumes, volumes.STEPS)
        super().update()

    def downloads(self):
        path = self.work / 'downloads'
        path.mkdir(exist_ok=True)
        return path

    def boot_components(self):
        """This version's files for the installed macOS."""
        with self.esp() as root:
            return self.assembly()['update'](
                esp=root, layout=self.args.layout, downloads=self.downloads(), progress=self.transferred,
                model=self.model['name'], prebuilt_source=assets())['files']

    def assemble_beside(self, place):
        """This version's macOS assembled in PLACE, for the region the installation has, and the files that go with it."""
        region = self.work / 'recipe.toml'
        with self.esp() as root:
            installed = root / main.SCAN / 'recipe.toml'
            if installed.is_file():
                shutil.copyfile(installed, region)
        assembly = self.assembly()
        result = assembly['assemble_beside'](
            device=self.macos_device(), place=place, layout=self.args.layout, recipe=region if region.is_file() else None,
            downloads=self.downloads(), progress=self.transferred, model=self.model['name'], prebuilt_source=assets())
        print('Assembly: ' + json.dumps(result['stats']), flush=True)
        self.beside = result['layout'], place['disk']
        return dict(result['files'], **{role: result['esp'] / rel for role, rel, _ in main.ESP_FILES
                                        if (result['esp'] / rel).is_file()})

    def read_macos(self, blocks):
        blocks = set(blocks)
        self.blocks_read = getattr(self, 'blocks_read', 0) + len(blocks)
        with self.path(self.macos_device()).open('rb') as disk:
            return {block: os.pread(disk.fileno(), system_disk.PAGE, block * system_disk.PAGE) for block in blocks}

    def macos_digest(self, blocks):
        digest, data = hashlib.sha256(), self.read_macos(blocks)
        for block in blocks:
            digest.update(data[block])
        return digest.hexdigest()

    def installed_system(self):
        """The installed system disk, against the one assembled beside it if any."""
        record = disk = None
        held = []
        if self.beside:
            record, (offset, size) = self.beside
            disk = system_disk.PlainDisk(self.path(self.macos_device()), offset)
            held = [(offset // system_disk.PAGE, size // system_disk.PAGE)]
        return system_disk.SystemUpdate(self.read_macos, system_disk.store_pages(self.table.part(MACOS_NAME).size), record, disk, held)

    def put_system(self, update, steps):
        """Write STEPS of a StoreUpdate that replaces macOS, with the assembly's progress."""
        assembly, done = self.assembly(), 0

        def wrote(pages):
            nonlocal done
            done += pages
            before, stages = assembly['BESIDE_STAGES'], assembly['STAGES']
            self.transferred('assemble', before * update.pages + (stages - before) * done, stages * update.pages)
        self.write_store(update, steps, wrote)
        if 'pages' in steps:
            self.events.step('boot')

    def write_store(self, update, steps, wrote=None):
        """Write STEPS of a StoreUpdate to the partition, each on the disk before the next, and forget this kernel's copy of it."""
        device = self.macos_device()
        self.channel.run('blockdev --setrw ' + CFG['disk'])
        with self.path(device).open('r+b', buffering=0) as disk:
            for step in steps:
                for block, data in update.blocks(step):
                    need(os.pwrite(disk.fileno(), data, block * system_disk.PAGE) == len(data), f'Short write to {device}')
                    if wrote and step == 'pages':
                        wrote(len(data) // system_disk.PAGE)
                os.fsync(disk.fileno())
        self.channel.run(f'blockdev --flushbufs {device}')

    def update_boot(self, boot_target, backup, backed_up, replaced, esp_device):
        """boot_a re-hooked for this release, sealed with the boot version of the boot_a it replaces; on a failed write,
        boot_a as it was, and the ESP files unless the system they go with was REPLACED."""
        sealed = runpy.run_path(str(main.HOOK_TOOL))['seal_boot_version'](
            boot_target, backup / 'boot_a.img', main.AVBTOOL, self.work / 'boot-sealed.img')
        try:
            self.fb.flash('boot_a', sealed)
        except (ValueError, OSError):
            if backed_up and not replaced:
                self.install_files(backed_up, esp_device)
            self.fb.flash('boot_a', backup / 'boot_a.img')
            raise

    def restore_android(self):
        """The original Android triplet first, while the ESP holding the backup is still there; then the original GPT
        and the erase of userdata and metadata, as the host does."""
        self.events.step('check')
        self.check_power()
        backup, record = self.load_backup()
        original = self.original_table(backup, record)
        self.events.step('boot')
        for name in ('init_boot_a', 'vendor_boot_a', 'boot_a'):
            self.fb.flash(name, backup / 'android' / (name + '.img'))
        self.events.step('partition')
        self.write_table(self.table, original, commands(self.table, original))
        for name in ('userdata', 'metadata'):
            self.fb.run('erase', name)
        print('Original Android boot and GPT restored. Complete Android setup again.', flush=True)
        self.fb.run('reboot')

    def run(self):
        self.connect()
        self._in_run = True
        try:
            getattr(self, self.mode.replace('-', '_').replace('reinstall_macos', 'install'))()
        finally:
            self._in_run = False
            # The installer's init keeps the disk read-only but while a transaction writes.
            self.channel.run('blockdev --setro ' + CFG['disk'])
