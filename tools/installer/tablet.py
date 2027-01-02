# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The four transactions of the installer that runs on the tablet: install, reinstall macOS (Android and Linux kept),
update to this version (the data kept, and macOS too when it is this version's) and restore Android. They are the host installer's checks, plan and
steps (main.Installer) over the local backend (transport.LocalSerial, LocalFastboot), with what the tablet does
differently:

- the backup (GPT, A-slot boot, init_boot and vendor_boot) and the resume state live in EFI/erhai-installer/ on the ESP,
  which stays when the new GPT has it in the same place; before a GPT that takes the only backup away, Android's original
  boot images go back to their partitions;
- boot_a is not parked and nothing is trial-booted: the new boot_a is sealed with the AVB boot version of the boot_a ABL
  accepts now. An installation writes it last; a reset before then starts what boot_a held, and the installer, started
  again, carries on from the state on the ESP. An update writes it before the system and the ESP files change: a reset
  after that starts the old ones with it, as a fall back to them does, and VERSION is still the old one;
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
import stat
import tempfile
import urllib.request
import uuid

import isc_volumes
import main
import build_volumes
import macos_release
import store_move
import system_disk
from layout import CFG, ESP_NAME, ESP_WRITE, LAYOUT_SYSTEMS, MACOS_NAME, NVRAM_NAME, TYPES, Partition, Table, commands, \
    LEAST_GIB, give_to_macos, mkfs_esp, need, plan, shares
from sparse import zero_image
from transport import ABL_CMDLINE, LocalFastboot, LocalSerial, cmdline_words, quote

REPO = main.REPO
DIR = 'EFI/erhai-installer'
STATE = main.STATE
BACKUP = DIR + '/backup'
RECORD = 'backup.json'
SAVED = DIR + '/work'
LOG = DIR + '/install.log'
# Not the /run/esp a host's tools/install mounts through installer-server in the same session.
ESP_MOUNT = '/run/setup-esp'
UPDATE_DOWNLOADS = '/run/erhai/update-downloads'
# The update package userland/erhai-update leaves on macOS's Data volume, mounted at DATA_MOUNT.
PACKAGE = 'private/var/db/erhai-update'
DATA_MOUNT = '/run/macos-data'
# The installer environment the boot menu entry starts, in a directory of its own (env_directory).
ENV = ('Image', 'initramfs.img', 'erhai.dtb', 'cmdline')
# Whatever an earlier installation left in RAM-only work that a resumed one still needs, kept beside the state.
PACK = 'sensors/erhai-sensors.pack'
SAVED_FILES = ('identity/IDENTITY.BIN', PACK, 'kept/unixnu.toml')
MIN_BATTERY = 30
MODES = ('update', 'reinstall-macos', 'install', 'restore-android', 'update-installer', 'resize')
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
            'auto_login = true\nskip_setup = true\n'
            f'language = "{language}"\nlocale = "{locale}"\ntime_zone = "{zone}"\n')


def env_directory(version, cmdline):
    """The ESP directory of the installer environment of VERSION whose kernel command line is CMDLINE. The initramfs digest there
    covers the kernel and device tree too, so another build of the same version gets a directory of its own."""
    return f'{DIR}/{version}-{cmdline_words(cmdline)["erhai.initrd_sha256"][:8]}'


def only_roots(path, kind):
    """PATH is what KIND (stat.S_ISREG, S_ISDIR) says, not a link to one, and nobody but root can change it."""
    info = path.lstat()
    return kind(info.st_mode) and info.st_uid == 0 and not info.st_mode & 0o022


def assets():
    """Where this version's release assets are, as the environment records it; None leaves the published release."""
    return json.loads(RELEASE.read_text()).get('assets') if RELEASE.is_file() else None


def parse_version(text):
    """Parse a release tag or version string ('v0.16.0' or '0.16.0') into (major, minor, patch), or None."""
    match = re.fullmatch(r'v?(\d+)\.(\d+)\.(\d+)', (text or '').strip())
    return tuple(int(part) for part in match.groups()) if match else None


NET_GUARD = runpy.run_path(str(REPO / 'tools/build-support/net_guard.py'))


def latest_release(releases_url=RELEASES_API):
    """Newest non-draft release from the GitHub Releases list (/releases/latest skips the pre-releases before 1.0.0)
    that publishes installer.img with its digest, or None."""
    request = urllib.request.Request(
        releases_url,
        headers={'Accept': 'application/vnd.github+json', 'User-Agent': 'onepluspad-2pro-macos'},
    )
    with NET_GUARD['open_url'](request, timeout=RELEASE_TIMEOUT, allow_mirrors=False) as response:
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
        img = by_name.get('installer.img') or {}
        algorithm, _, sha256 = (img.get('digest') or '').partition(':')
        if not (algorithm == 'sha256' and sha256 and img.get('browser_download_url')):
            continue
        candidate = (parsed, dict(
            version='.'.join(str(n) for n in parsed),
            tag=tag,
            image_url=img['browser_download_url'],
            sha256=sha256,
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


class TabletInstaller(main.Installer):
    def __init__(self, mode, layout=None, region=None, shell=None, fastboot=None, work=None, events=None,
                 assembly=None, board_toml=main.BOARD['TOML'], gop_toml=main.BOARD['GOP'], account=None,
                 target_release=None, sizes=None, relays=(), first_relay=None):
        """SIZES: the GiB of Android and Linux an installation makes, where they are not the default. RELAYS: those the user
        allows for GitHub's files; FIRST_RELAY, the one to ask first."""
        need(mode in MODES, f'Unknown mode {mode}')
        shell = shell or LocalSerial()
        fastboot = fastboot or LocalFastboot(shell, CFG['disk'])
        self.mode = mode
        self.region = region
        self.account = account or {}
        self.target_release = target_release
        self.relays, self.first_relay, self.routes = relays, first_relay, None
        self.events = events or Events()
        self.assembly_module = assembly
        self.outputs = {}
        self.env_bytes = 0
        self.resumed = False
        self.esp_checked = False
        self.backup_source = None   # the directory a backup comes to a fresh ESP from
        self.beside = None   # the system disk assembled beside the installed one: its layout and its place on the partition
        serial = fastboot.variable('serialno')
        self._own_work = work is None
        if work is None:
            run_dir = shell.path('/run')
            run_dir.mkdir(parents=True, exist_ok=True)
            work = Path(tempfile.mkdtemp(prefix='erhai-installer-', dir=run_dir))
        else:
            work = Path(work)
        args = argparse.Namespace(
            serial=serial, fastboot='local', bundle=None, installer_image=None, port=None,
            layout=layout, action=mode, work=work, erase_android=True, execute=True, android_backup=None, backup=None,
            next_boot=None, reinstall_system=False, keep_android_linux=mode == 'reinstall-macos',
            android_gib=(sizes or {}).get('android'), linux_gib=(sizes or {}).get('linux'))
        try:
            super().__init__(args, fastboot, shell, board_toml=board_toml, gop_toml=gop_toml)
            self.work.mkdir(parents=True, exist_ok=True)
        except Exception:
            if self._own_work:
                shutil.rmtree(work, ignore_errors=True)
            raise

    def cleanup(self):
        if self._own_work:
            shutil.rmtree(self.work, ignore_errors=True)

    # The local backend in place of the host's link and bundle.

    def boot_identity(self, words):
        """Started from the boot menu, some versions of ABL leave oplusboot.prjname out of /chosen/bootargs. The serial number
        is still there, and the model is the GPT's."""
        projects = [w.removeprefix('oplusboot.prjname=') for w in words if w.startswith('oplusboot.prjname=')]
        if projects or 'androidboot.' in self.path('/proc/cmdline').read_text():
            return super().boot_identity(words)
        need(any(s in words for s in ('oplusboot.serialno=' + self.args.serial, 'androidboot.serialno=' + self.args.serial)),
             'Serial port belongs to a different tablet')
        return None

    def connect(self, timeout=None):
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
            if attribute(supply / 'scope') == 'Device':   # a pen's or a keyboard's
                continue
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
        if write:
            self.open_esp()
        self.channel.run(f'mkdir -p {ESP_MOUNT}; mount -t vfat {ESP_WRITE if write else "-o ro"} '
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
                for key, rel in (('state', STATE), ('backup', f'{BACKUP}/{RECORD}'), ('version', 'EFI/DARWIN/VERSION')):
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
                    parsed = main.menu_config.parse_unixnu_toml(menu)
                    found['systems'], found['default'] = parsed['systems'], parsed['default']
                except (OSError, ValueError):
                    pass   # none, or one edited into something the boot menu does not read either
                if 'backup' in found:
                    android = root / BACKUP / 'android'
                    found['android'] = all((android / (name + '.img')).is_file() for name in main.TRIPLET)
                return found
        except RuntimeError:
            return {}

    def boot_choices(self, esp, systems):
        # The menu checks boot files too: a Linux partition alone can still be empty.
        # boot/stage0/handoff.h: STAGE0_OS_* bits in a big-endian FDT cell.
        bits = {'android': 1 << 1, 'macos': 1 << 2, 'linux': 1 << 3}
        try:
            raw = self.path('/proc/device-tree/chosen/erhai,installed-os').read_bytes()
        except OSError:
            return None
        if len(raw) != 4:
            return None
        mask = int.from_bytes(raw, 'big')
        choices = [s for s in esp.get('systems', ()) if s in systems and mask & bits[s]]
        if len(choices) > 1:
            # BootHandoff.h: boot_filter_installed_indices selects the first remaining entry.
            return dict(systems=choices, default=esp['default'] if esp['default'] in choices else choices[0])

    def set_default_system(self, system):
        self.check_power()
        try:
            with self.esp(write=True) as root:
                menu = (root / main.MENU).read_bytes().decode()
                self.put_bytes(root, main.MENU, main.menu_config.set_default_system(menu, system).encode())
        finally:
            self.esp_checked = False
            self.channel.run('blockdev --setro ' + CFG['disk'])

    def installed_layout(self):
        """The layout installed now, from the GPT and boot_a, or None when macOS is not installed."""
        if self.existing not in ('macos', 'linux-macos'):
            return None
        boot = self.work / 'live-boot_a.img'
        if not boot.is_file():
            self.channel.download('/dev/disk/by-partlabel/boot_a', boot)
        _, hooked = self.inspect_boot(boot)
        android = bool(hooked and hooked['have_android'])
        if not hooked:
            # Half written, or Android's own full package replaced it: the ESP's state or its menu says what boot_a is to hold.
            esp = self.read_esp()
            state = esp.get('state') or {}
            android = 'android' in (LAYOUT_SYSTEMS.get(state.get('layout')) or esp.get('systems', ()))
        return ('android-' if android else '') + ('linux-' if self.existing == 'linux-macos' else '') + 'macos'

    def can_give(self, layout):
        """The system of LAYOUT before macOS that can give it space, (name, GiB, the least it keeps), or None."""
        name, gib = list(shares(self.table, layout).items())[-2:][0]
        return (name, gib, LEAST_GIB[name]) if name != 'macos' and gib > LEAST_GIB[name] else None

    def store_bytes(self):
        """What the store on the macos partition holds, in bytes."""
        with self.path(self.fb.device(MACOS_NAME)).open('rb') as device:
            return system_disk.present_pages(device.read(system_disk.PAGE)) * system_disk.PAGE

    @contextmanager
    def macos_data(self):
        """The Data volume of the installed macOS, read-only."""
        assembly = self.assembly()
        pages = system_disk.store_pages(self.table.part(MACOS_NAME).size)
        first, size = system_disk.geometry(pages * system_disk.PAGE)[1]
        device = assembly['loop'](self.path(self.macos_device()), (1 + system_disk.bitmap_blocks(pages)) * system_disk.PAGE + first,
                                  size, read_only=True)
        try:
            self.channel.run(f'[ -d /sys/module/apfs ] || insmod {assembly["MODULE"]}; mkdir -p {DATA_MOUNT}; '
                             f'mount -t apfs -o ro,vol={build_volumes.VOLUME["Data"]} {device} {DATA_MOUNT}')
            try:
                yield self.path(DATA_MOUNT)
            finally:
                self.channel.run(f'umount {DATA_MOUNT}')
        finally:
            assembly['detach'](device)

    def take_package(self):
        """The update package on macOS's Data volume, copied to memory, where update() looks for its downloads: its version, its
        installer.img, the directory that environment has on the ESP and whether GitHub's files may come from RELAYS. Whatever is
        wrong with it is an exception."""
        assembly, cache = self.assembly(), self.path(UPDATE_DOWNLOADS)
        prebuilt = runpy.run_path(str(REPO / 'tools/build-support/prebuilt.py'))
        manifest, image, sums = (prebuilt[name] for name in ('MANIFEST_NAME', 'INSTALLER_NAME', 'SUMS_NAME'))
        member, archives = assembly['update_files']()
        places = dict.fromkeys((manifest, image, sums, member['file'], 'relays'), cache) | dict.fromkeys(archives, cache / 'prebuilt')
        shutil.rmtree(cache, ignore_errors=True)
        (cache / 'prebuilt').mkdir(parents=True)
        with self.macos_data() as directory:
            for name in PACKAGE.split('/'):
                directory /= name
                need(only_roots(directory, stat.S_ISDIR), f'{name} on the way to the update package is not root\'s alone')
            files = [path for path in directory.iterdir() if path.name in places]
            for path in files:
                need(only_roots(path, stat.S_ISREG), f'{path.name} of the update package is not root\'s alone')
            for path in files:
                shutil.copyfile(path, places[path.name] / path.name)
        want = assembly['parse_sha256sums']((cache / sums).read_text())
        for name in (manifest, image):
            need(main.digest(cache / name) == want.get(name), f'{name} of the update package is damaged')
        version = json.loads((cache / manifest).read_text())['version']
        need(parse_version(version), f'The update package has no version: {version!r}')
        with (cache / image).open('rb') as stream:
            words = stream.read(576)[64:].split(b'\0', 1)[0].decode()   # of an Android v2 boot image
        return dict(version=version, image=cache / image, environment=env_directory(version, words), relays=(cache / 'relays').is_file())

    def update_held(self):
        """Whether an update that keeps macOS has all its downloads."""
        return self.assembly()['update_held'](self.path(UPDATE_DOWNLOADS))

    def modes(self, esp=None):
        esp = self.read_esp() if esp is None else esp
        installed = self.installed_layout()
        found = []
        if installed and esp.get('version') and esp.get('identity'):
            found.append('update')
        if installed and esp.get('identity'):
            found.append('reinstall-macos')
        if installed and esp.get('version') and esp.get('identity') and self.can_give(installed):
            found.append('resize')
        found.append('install')
        if esp.get('android'):
            found.append('restore-android')
        state = esp.get('state')
        if state and state.get('mode') in MODES:
            # An installation that stopped part way: its own mode carries on from the ESP.
            found = [state['mode'], *(mode for mode in found if mode != state['mode'])]
        return found

    # Files on the ESP.

    def _stage_put(self, root, rel, write_to, digest):
        """Write to REL on the mounted ESP beside the target, read it back from the disk, and rename it over the target."""
        target = root / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        staged = target.with_name(target.name + '.NEW')
        with staged.open('wb') as dst:
            write_to(dst)
            dst.flush()
            os.fsync(dst.fileno())
            os.posix_fadvise(dst.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
        need(main.digest(staged) == digest, f'{rel} reads back differently')
        staged.replace(target)
        directory = os.open(target.parent, os.O_RDONLY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)

    @staticmethod
    def drop_others(root, *kept):
        """Remove everything on the ESP but the files and directories KEPT."""
        kept = [rel.casefold() + '/' for rel in kept]   # FAT ignores case
        for path in sorted(root.rglob('*'), reverse=True):
            rel = path.relative_to(root).as_posix().casefold() + '/'
            if not any(rel.startswith(name) or name.startswith(rel) for name in kept):
                path.rmdir() if path.is_dir() else path.unlink()

    def put(self, root, rel, source):
        """Copy the file SOURCE to REL on the mounted ESP."""
        def copy_to(dst):
            with Path(source).open('rb') as src:
                shutil.copyfileobj(src, dst, 4 << 20)
        self._stage_put(root, rel, copy_to, main.digest(source))

    def put_bytes(self, root, rel, data):
        self._stage_put(root, rel, lambda dst: dst.write(data), hashlib.sha256(data).hexdigest())

    def save_state(self):
        if self.state.get('esp'):
            with self.esp(write=True) as root:
                self.put_bytes(root, STATE, json.dumps(self.state, indent=2).encode() + b'\n')

    def esp_backup(self, root):
        """Keep the first backup an installation made on this tablet, the one restore-android goes back to, until Android itself
        is installed again. backup.json is its last file: a directory without it is no backup."""
        source, kept = self.backup_source, root / BACKUP
        if source and not ((kept / RECORD).is_file() and (kept / RECORD).read_bytes() == (source / RECORD).read_bytes()):
            (kept / RECORD).unlink(missing_ok=True)
            self.channel.run('sync')
            shutil.rmtree(kept, ignore_errors=True)
            for path in sorted(p for p in source.rglob('*') if p.is_file() and p.name != RECORD):
                if path.parent.name != 'current' or not (source / 'android' / path.name).is_file() or \
                        main.digest(path) != main.digest(source / 'android' / path.name):
                    self.put(root, f'{BACKUP}/{path.relative_to(source).as_posix()}', path)
            self.channel.run('sync')
            self.put(root, f'{BACKUP}/{RECORD}', source / RECORD)
        self.keep_bootloader(root)

    def keep_bootloader(self, root):
        """Add the bootloader's partitions to a backup made without them."""
        kept, info = root / BACKUP, self.boot_info()
        names = [n for n in main.BOOTLOADER if n in info and not (kept / 'bootloader' / (n + '.img')).is_file()]
        if names and (kept / RECORD).is_file():
            self.save(names, info, self.work / 'bootloader')
            for name in names:
                self.put(root, f'{BACKUP}/bootloader/{name}.img', self.work / 'bootloader' / (name + '.img'))

    def load_backup(self):
        """The ESP's backup, copied into work/esp-backup: (directory, record)."""
        target = self.work / 'esp-backup'
        shutil.rmtree(target, ignore_errors=True)
        with self.esp() as root:
            need((root / BACKUP / RECORD).is_file(), 'The ESP holds no backup of the original Android')
            shutil.copytree(root / BACKUP, target)
        record = json.loads((target / RECORD).read_text())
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

    def routed(self, url):
        """The sources of URL, a file of a release, in the order to ask them, which is measured once."""
        if not self.relays or not url.startswith('https://github.com/'):
            return url
        if self.routes is None:
            image = (self.target_release or {}).get('image_url') or self.own_env()[0]['url']
            self.routes = self.assembly()['routes'](image, self.relays, self.first_relay)
        return [prefix + url for prefix in self.routes]

    def release_assets(self):
        """Where the assembly gets this release's archives."""
        return self.routed(assets() or self.own_env()[0]['url'].rpartition('/')[0])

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
        module, staged, image = self.assembly(), None, root / DIR / 'installer.img'
        image.parent.mkdir(parents=True, exist_ok=True)

        def arrived(name, done, total):
            self.env_bytes = done
            return self.events.transferred(name, done, None)   # its total comes with the assembly's

        def check(part):
            nonlocal staged
            if sha256:
                need(main.digest(part) == sha256, f'{url}: SHA-256 {main.digest(part)}, expected {sha256}')
            staged = self.unpack_env(part, own=not sha256)
        size = int(self.fb.variable('partition-size:boot_a'), 16)   # installer.img is sealed to it
        part = image.with_name(image.name + '.part')
        self.need_room(root, [size - part.stat().st_size if part.is_file() else size])
        module['download'](self.routed(url), image, module['Progress'](arrived, 'download', size), check)
        image.unlink()
        self.put_env(root, version, staged)

    def unpack_env(self, image, own=False):
        """IMAGE, the installer.img of this environment (OWN) or of another release, as the files the boot menu starts."""
        staged = self.work / 'installer-env'
        self.channel.run(f'erhai-self-image {quote(staged)} --from {quote(image)}' + ('' if own else ' --any'))
        return staged

    def put_env(self, root, version, staged):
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
        """Another release's installer environment in the place of this one, from the update package or the network. The next start
        is in it, and the update goes on there (setup_server.py carry_on)."""
        self.events.step('check')
        self.check_power()
        self.events.step('download')
        release = self.target_release
        staged = self.unpack_env(release['image']) if 'image' in release else None
        with self.esp(write=True) as root:
            if staged:
                self.put_env(root, release['version'], staged)
            else:
                self.download_env(root, release['version'], release['image_url'], release['sha256'])
        self.channel.run('installer-device set-next-boot update')
        print(f'Installer environment updated to {release["version"]}.', flush=True)

    def transferred(self, name, done, total):
        """The assembly's progress, its download counted on from fetch_env's."""
        before = self.env_bytes if name == 'download' else 0
        return self.events.transferred(name, done + before, total + before)

    def write_menu(self, root, menu):
        """unixnu.toml from MENU, the user's kept one or the assembly's, with the USB debug channel as the tablet had it and the
        installer's entry."""
        text = main.menu_config.set_debug_channel(menu.read_text(), self.state.get('debug_channel', False))
        self.put_bytes(root, main.MENU, main.menu_config.set_installer(text, self.environment).encode())

    def no_android_backup(self, refusal):
        if refusal:
            raise refusal
        print('WARNING No original Android boot is on this tablet; restore-android stays unavailable', flush=True)

    def prepare_backup(self, esp):
        """The host's backup. The ESP's from an earlier installation stays the one to keep, unless Android was installed again."""
        kept = None
        if esp.get('android'):
            self.earlier_backup, kept = self.load_backup()
        made = self.backup(self.boot_info())
        record = json.loads((made / RECORD).read_text())
        renewed = record['android_source'] == 'current-stock-layout' and kept and record['android'] != kept['android']
        self.backup_source = self.earlier_backup if kept and not renewed else made
        return record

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
            cmd, stays, returns = None, True, []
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
            self.check_slot('android' in LAYOUT_SYSTEMS[self.args.layout], keep)
            new = self.table if keep else plan(self.table, self.args.layout, 0, android_gib=self.args.android_gib,
                                               linux_gib=self.args.linux_gib)
            new.parts = [replace(p, guid=str(uuid.uuid4()).upper()) if not p.guid else p for p in new.parts]
            cmd = commands(self.table, new)
            place = lambda table: [(p.first, p.last) for p in table.parts if p.name == 'macos_esp']
            stays = bool(esp) and place(self.table) == place(new)
            if keep:
                self.keep_installed_files(self.work / 'kept')
            self.sensor_pack()
            self.identity_file()
            record = self.prepare_backup(esp)
            if 'android' in LAYOUT_SYSTEMS[self.args.layout] and record['android_source']:
                self.check_aux_boot(record['current'], record)
            returns = [] if stays and esp.get('android') else [
                name for name in ('init_boot_a', 'vendor_boot_a', 'boot_a')
                if record['android'].get(name, record['current'][name]) != record['current'][name]]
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
            table=lambda name: self.repartition(original, new, cmd, returns),
            format=lambda name: self.format_esp(new, stays, keep),
            erase=lambda name: self.fb.run('erase', name),
            flash=lambda name: self.flash_nvram(new),
            environment=lambda name: self.fetch_env(new),
            assemble=lambda name: self.assemble(new),
            files=lambda name: self.write_esp_files(new),
            boot=lambda name: self.write_boot(keep),
        )
        self.table = new
        self.run_actions(actions, handlers)
        self.finish()

    def repartition(self, original, new, cmd, returns):
        """The GPT. Android's original images of the partitions RETURNS are only on what that takes away: they go back first, where
        the next start finds them if this one stops before the new ESP holds them; boot_a, which may start the boot menu, last, and
        vendor_boot_a after init_boot_a, which original_android() has nothing to check against."""
        if returns:
            self.unchanged(original)
        for name in returns:
            self.fb.flash(name, self.work / f'backup/android/{name}.img')
        self.write_table(original, new, cmd)

    def format_esp(self, table, stays, keep):
        """The ESP with the backup, what a resumed installation needs and the state in EFI/erhai-installer/: a fresh FAT32, or the
        one there when it STAYS in its place, whose boot menu then starts the installer again wherever this stops."""
        if not stays:
            first = table.part('macos_esp').first
            self.channel.run('blockdev --setrw ' + CFG['disk'])
            self.channel.run(shlex.join(mkfs_esp(first, self.esp_device(table))))
        with self.esp(write=True, table=table) as root:
            if not self.resumed:
                (root / STATE).unlink(missing_ok=True)   # before the files an earlier run's calls written
                if not keep:
                    self.drop_others(root, 'EFI/UniXNU', DIR)
            for directory in ('EFI/DARWIN', 'EFI/UniXNU', DIR):
                (root / directory).mkdir(parents=True, exist_ok=True)
            self.esp_backup(root)
            if not self.resumed:
                # A reinstall reuses the ESP. Its last run's work must not become this run's resume data, but for the sensor pack:
                # that is the tablet's, and this run may not have been able to build one.
                for rel in SAVED_FILES:
                    if (self.work / rel).is_file():
                        self.put(root, f'{SAVED}/{rel}', self.work / rel)
                    elif rel != PACK:
                        (root / SAVED / rel).unlink(missing_ok=True)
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
                downloads=self.downloads(), progress=self.transferred, out=self.work / 'out',
                model=self.model['name'], product=self.product or self.model['product'], prebuilt_source=self.release_assets())
        finally:
            recipe_path.unlink(missing_ok=True)
        print('Assembly: ' + json.dumps(self.assembled.get('stats')), flush=True)
        self.outputs.update(self.assembled['files'])

    def write_esp_files(self, table):
        """The new files over the old ones, the menu after what it starts, and what is left of the old ones last: the boot menu
        and the installer start wherever this stops."""
        tree = Path(self.assembled['esp'])
        with self.esp(write=True, table=table) as root:
            for rel in SAVED_FILES:
                if (root / SAVED / rel).is_file():
                    (self.work / rel).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(root / SAVED / rel, self.work / rel)
            files = {path.relative_to(tree).as_posix(): path for path in sorted(tree.rglob('*')) if path.is_file()}
            files.update((rel, local) for local, rel in self.device_files())
            files.update((f'{DIR}/{role}', self.file(role)) for role in ('stage0', 'uefi_esp'))
            menu = files.pop(main.MENU)
            (root / 'EFI/DARWIN/BOOT.PREV.BIN').unlink(missing_ok=True)   # for the system this installation replaced
            for rel, local in files.items():
                self.put(root, rel, local)
            self.write_menu(root, menu)
            self.drop_others(root, *files, main.MENU, DIR)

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
        self.complete()
        print('Installation written; boot_a written last and read back.', flush=True)
        self.fb.run('reboot')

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
        with self.esp(write=True) as root:
            self.keep_bootloader(root)
        super().update()
        self.channel.run('installer-device set-next-boot macos')   # whichever system is the default
        shutil.rmtree(self.path(UPDATE_DOWNLOADS), ignore_errors=True)

    def downloads(self):
        path = self.work / 'downloads'
        path.mkdir(exist_ok=True)
        return path

    def product_from(self, esp):
        """The tablet's name; what the installation recorded where this boot does not tell."""
        record = json.loads((esp / 'EFI/DARWIN/VERSION').read_text())
        return self.product or record.get('product') or self.model['product']

    def boot_components(self):
        """This version's files for the installed macOS."""
        cache = self.path(UPDATE_DOWNLOADS)
        cache.mkdir(parents=True, exist_ok=True)
        with self.esp() as root:
            return self.assembly()['update'](
                esp=root, layout=self.args.layout, downloads=cache, progress=self.transferred,
                out=self.work / 'out', model=self.model['name'], product=self.product_from(root), prebuilt_source=self.release_assets())['files']

    def assemble_beside(self, place):
        """This version's macOS assembled in PLACE, for the region the installation has, and the files that go with it."""
        region = self.work / 'recipe.toml'
        with self.esp() as root:
            product = self.product_from(root)
            installed = root / main.SCAN / 'recipe.toml'
            if installed.is_file():
                shutil.copyfile(installed, region)
        assembly = self.assembly()
        result = assembly['assemble_beside'](
            device=self.macos_device(), place=place, layout=self.args.layout, recipe=region if region.is_file() else None,
            downloads=self.downloads(), progress=self.transferred, out=self.work / 'out',
            model=self.model['name'], product=product, prebuilt_source=self.release_assets())
        print('Assembly: ' + json.dumps(result['stats']), flush=True)
        self.beside = result['layout'], place['disk']
        return dict(result['files'], **{role: result['esp'] / rel for role, rel, _ in main.ESP_FILES
                                        if (result['esp'] / rel).is_file()})

    def read_macos(self, blocks):
        blocks = set(blocks)
        self.blocks_read = getattr(self, 'blocks_read', 0) + len(blocks)
        return isc_volumes.read_blocks(self.path(self.macos_device()), blocks)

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
        isc_volumes.write_store(self.channel, self.macos_device(), update, steps, wrote)
        if 'pages' in steps:
            self.events.step('boot')

    def write_boot_first(self, boot_target, backup):
        """boot_a re-hooked for this release, sealed with the boot version of the boot_a it replaces; on a failed write,
        boot_a as it was."""
        sealed = runpy.run_path(str(main.HOOK_TOOL))['seal_boot_version'](
            boot_target, backup / 'boot_a.img', main.AVBTOOL, self.work / 'boot-sealed.img')
        try:
            self.fb.flash('boot_a', sealed)
        except (ValueError, OSError):
            self.fb.flash('boot_a', backup / 'boot_a.img')
            raise
        return True

    def resize(self):
        """Give macOS, its data kept, the space the sizes chosen take from Linux or Android (store_move.py): everything is written
        beside what is in use and checked there, and the partition table comes last."""
        self.events.step('check')
        self.check_power()
        esp = self.read_esp()
        need(self.installed_layout() and esp.get('version') and esp.get('identity'), 'macOS is not installed here')
        need(not esp.get('state'), 'An installation stopped part way: finish it first')
        self.name_staged(self.installed_system(), self.esp_device())
        old, new = self.table, give_to_macos(self.table, android_gib=self.args.android_gib, linux_gib=self.args.linux_gib)
        shrink = self.linux_shrinks(new)
        run = lambda table, name: (table.part(name).first, table.part(name).last - table.part(name).first + 1)
        others = (ESP_NAME, NVRAM_NAME)
        # The table can only be written while no partition is in use: known now, not after the copy.
        for option in ('--setrw', '--rereadpt'):
            self.channel.run(f'blockdev {option} {CFG["disk"]}')
        with self.path(CFG['disk']).open('r+b', buffering=0) as disk:
            move = store_move.StoreMove(disk, run(old, MACOS_NAME), run(new, MACOS_NAME), [run(old, name) for name in others],
                                        [run(new, name) for name in others])
            self.events.step('partition')
            if self.args.android_gib is not None:   # what stays of it starts as new, also after a stop from here on
                self.fb.run('erase', 'userdata')
                self.fb.run('erase', 'metadata')
            if shrink:
                self.channel.run(shrink, timeout=None)
            for name in others:
                store_move.copy_blocks(disk.fileno(), run(old, name), run(new, name)[0])
            self.resize_esp(new, move)
            done = 0

            def wrote(pages):
                nonlocal done
                done += pages * system_disk.PAGE
                self.transferred('partition', done, 2 * move.used)
            move.copy(wrote)
            move.finish()
        self.write_table(old, new, commands(old, new))
        self.table = new
        before, now = (pages * system_disk.PAGE / main.GIB for pages in (move.store.pages, move.pages))
        print(f'macOS now has {now:.1f} GiB, before {before:.1f}', flush=True)
        self.fb.run('reboot')

    def linux_shrinks(self, new):
        """The command that makes the file system on linux_data fit the partition NEW gives it, None where it does; refused when what
        it holds does not fit."""
        if not any(p.name == 'linux_data' for p in new.parts):
            return None
        part, device = new.part('linux_data'), self.fb.device('linux_data')
        with self.path(device).open('rb') as start:
            blocks, block = store_move.ext4_size(start.read(128 << 10))
        if blocks * block <= part.size:
            return None
        least = int(self.channel.run(f'resize2fs -P {device} 2>/dev/null').split()[-1]) * block
        need(least <= part.size, f'What is in /home of Ubuntu needs {least / main.GIB:.1f} GiB and would have '
             f'{part.size / main.GIB:.1f}: give macOS less, or delete something there. Nothing was written')
        return f'installer-device shrink-ext4 {device} {part.size >> 10}K'

    def resize_esp(self, new, move):
        """The copy of the ESP at its new place: its first sector in the file system, and the disk's size in the files that hold it."""
        assembly, first = self.assembly(), new.part(ESP_NAME).first
        sizes = [pages * system_disk.PAGE for pages in (move.store.pages, move.pages)]
        store_move.set_hidden_sectors(move.fd, first)
        device = assembly['loop'](self.path(CFG['disk']), first * system_disk.PAGE, new.part(ESP_NAME).size)
        try:
            print(self.channel.run(f'fsck.fat -a {device} || [ $? -eq 1 ]'), flush=True)
            self.channel.run(f'mkdir -p {ESP_MOUNT}; mount -t vfat {ESP_WRITE} {device} {ESP_MOUNT}')
            root = self.path(ESP_MOUNT)
            try:
                self.need_writable(root)
                store_move.resize_files(root, *sizes)
            finally:
                self.channel.run(f'sync; umount {ESP_MOUNT}')
        finally:
            assembly['detach'](device)

    def restore_android(self):
        self.events.step('check')
        self.check_power()
        backup, record = self.load_backup()
        original, images = self.original_table(backup, record), self.original_boot(backup, record)
        self.events.step('boot')
        if images:
            self.restore_boot(images)
        self.events.step('partition')
        self.restore_table(original)

    def run(self):
        try:
            self.connect()
            try:
                getattr(self, self.mode.replace('-', '_').replace('reinstall_macos', 'install'))()
            finally:
                # The installer's init keeps the disk read-only but while a transaction writes.
                self.channel.run('blockdev --setro ' + CFG['disk'])
        finally:
            self.cleanup()
