# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Generate Data overlay entries from seed settings and the original preference files."""
import datetime
import hashlib
import os
from pathlib import Path
import plistlib
import re
import runpy
import uuid

LOGIN = 'Library/Preferences/com.apple.loginwindow.plist'
DISABLED_DIR = 'private/var/db/com.apple.xpc.launchd'
DISABLED = DISABLED_DIR + '/disabled.plist'
USERS = 'private/var/db/dslocal/nodes/Default/users'
STAFF = 'private/var/db/dslocal/nodes/Default/groups/staff.plist'
ADMIN = 'private/var/db/dslocal/nodes/Default/groups/admin.plist'
# The same relative path holds the system-wide and each account's global preferences.
GLOBAL = 'Library/Preferences/.GlobalPreferences.plist'
HITOOLBOX = 'Library/Preferences/com.apple.HIToolbox.plist'
DISPLAYS = 'Library/Preferences/com.apple.windowserver.displays.plist'
TEMPLATE = 'Library/User Template'

# Jobs that do harm when they run on this tablet (the image applies the same list at every boot): system-domain labels,
# and labels after gui/ for each account's session.
JOBS = [line.split('#', 1)[0].strip() for line in Path(__file__).with_name('disabled-jobs').read_text().splitlines()]
DESKTOP_DISABLED = tuple(job for job in JOBS if job and not job.startswith('gui/'))
USER_DISABLED = tuple(job.removeprefix('gui/') for job in JOBS if job.startswith('gui/'))
# Mac Blue: a still picture (no light, dark or solar variants), so the image extension shows it without animating.
WALLPAPER = 'file:///System/Library/Desktop%20Pictures/Mac%20Blue.heic'
WALLPAPER_INDEX = 'Library/Application Support/com.apple.wallpaper/Store/Index.plist'


# With Setup Assistant skipped, the recipe's language goes where the assistant writes it: AppleLanguages and
# AppleLocale in the system-wide domain (read by the login window) and in the account's.
LANGUAGE = 'zh-Hans'
LOCALES = {'zh-Hans': 'zh_CN', 'en': 'en_US'}
# Localized user templates that still carry pre-ISO folder names.
LEGACY_TEMPLATES = {'en': 'English', 'ja': 'Japanese', 'fr': 'French', 'de': 'German',
                    'es': 'Spanish', 'it': 'Italian', 'nl': 'Dutch'}
# Input method modes enabled beside the ABC layout, which stays selected.
INPUT_MODES = {'zh-Hans': ('com.apple.inputmethod.SCIM', 'com.apple.inputmethod.SCIM.ITABC')}
# The time zone Setup Assistant would set from the location, by the locale's region (recipe key time_zone overrides):
# unlocking Date & Time in System Settings needs Apple's credential manager, which this hardware lacks.
TIME_ZONES = {'CN': 'Asia/Shanghai'}
# Recipe options for the account's Accessibility > Display switches, by their com.apple.universalaccess keys.
DISPLAY_OPTIONS = {'reduce_transparency': 'reduceTransparency', 'reduce_motion': 'reduceMotion'}
SYMLINK = 0o120755
# Short names a new account cannot take: every name without a leading underscore in the Data template's user records (a
# service account such as _www also answers to www), and Shared, which on the case-insensitive Data volume is the same
# home folder.
RESERVED = (
    'root daemon nobody shared amavisd appowner appserver atsserver calendar clamav cyrusimap devdocs eppc ftp jabber lp '
    'mailman mcxalr mysql postfix qtss sandbox securityagent spotlight sshd teamsserver tokend unknown windowserver www'
).split()
ABC = {'InputSourceKind': 'Keyboard Layout', 'KeyboardLayout ID': 252, 'KeyboardLayout Name': 'ABC'}


def account_fault(name, password):
    """What keeps NAME and PASSWORD from being an account: 'user', 'reserved' or 'password'; None when nothing does."""
    if not re.fullmatch(r'[a-z][a-z0-9_]{0,30}', name):
        return 'user'
    if name in RESERVED:
        return 'reserved'
    return 'password' if not password or '\0' in password else None


def skips_setup(settings):
    return settings.get('skip_setup', bool(settings.get('user')))


def localization(settings):
    """AppleLanguages, AppleLocale and the user template folders to try, for the recipe's language."""
    language = settings.get('language', LANGUAGE)
    locale = settings.get('locale', LOCALES.get(language, ''))
    parts = re.fullmatch(r'[a-z]{2,3}(?:[-_][A-Z][a-z]{3})?_([A-Z]{2})', locale)
    if not re.fullmatch(r'[a-z]{2,3}(?:-[A-Z][a-z]{3})?', language) or not parts:
        raise ValueError(f'set language and locale, as in zh-Hans and zh_CN (got {language!r}, {locale!r})')
    base, region = language.split('-')[0], parts[1]
    languages = [f'{language}-{region}'] + ([] if base == 'en' else [f'en-{region}'])
    templates = [f'{locale}.lproj', f'{base}.lproj', f'{LEGACY_TEMPLATES.get(base, base)}.lproj']
    return languages, locale, list(dict.fromkeys(templates))


def user_templates(settings):
    """Localized user template folders for the seeded home, first present wins; English.lproj after them."""
    return localization(settings)[2] if skips_setup(settings) else []


def input_sources(language):
    if language not in INPUT_MODES:
        return None
    bundle, mode = INPUT_MODES[language]
    enabled = [ABC, {'Bundle ID': bundle, 'InputSourceKind': 'Keyboard Input Method'},
               {'Bundle ID': bundle, 'Input Mode': mode, 'InputSourceKind': 'Input Mode'}]
    return {'AppleEnabledInputSources': enabled, 'AppleSelectedInputSources': [ABC],
            'AppleCurrentKeyboardLayoutInputSourceID': 'com.apple.keylayout.ABC'}


def launchd_overrides(previous, jobs=DESKTOP_DISABLED):
    original = plistlib.loads(previous) if previous is not None else {}
    disabled = original.copy()
    disabled.update(dict.fromkeys(jobs, True))
    if disabled == original:
        return previous
    return plistlib.dumps(disabled, fmt=plistlib.FMT_BINARY)


def wallpaper_index(now):
    """WallpaperAgent's store with the still picture on every display and space; the screen saver stays macOS's."""
    image = {'type': 'imageFile', 'url': {'relative': WALLPAPER}}
    choice = {'Configuration': plistlib.dumps(image, fmt=plistlib.FMT_BINARY), 'Files': [{'relative': WALLPAPER}],
              'Provider': 'com.apple.wallpaper.choice.image'}
    desktop = {'Content': {'Choices': [choice], 'Shuffle': '$null'}, 'LastSet': now, 'LastUse': now}
    index = {'AllSpacesAndDisplays': {'Desktop': desktop, 'Type': 'individual'}, 'Displays': {}, 'Spaces': {}}
    return plistlib.dumps(index, fmt=plistlib.FMT_BINARY)


def board_values(board):
    """What the seed takes from board.toml, all that a cached seed depends on."""
    display = board['display']
    return {'keyboard_types': board['desktop']['keyboard_types'], 'panel': display['hidpi']['uuid'],
            'pixels': display['panel']['active'], 'hz': display['panel']['modes'][0]['hz']}


def display_default(values):
    """WindowServer's default for accounts that chose no size: the panel at 2x. Its own choice for a 1440 pixels wide panel is 1x."""
    width, height = (n // 2 for n in values['pixels'])
    info = dict(Wide=width, High=height, Scale=2, Hz=values['hz'], Depth=4, OriginX=0, OriginY=0, IsGenlock=False,
                IsLink=False, IsVRR=False)
    config = {'ConfigVersion': 1, 'DefaultConfigVersion': 1,
              'DisplayConfig': [{'UUID': values['panel'], 'Rotation': 0, 'CurrentInfo': info, 'UnmirrorInfo': info}]}
    return {'DisplayAnyUserSets': {'Version': 2, 'Configs': [config]}}


def files(settings, originals):
    """Yield (path, bytes, mode, uid, gid) for an optional local desktop account."""
    def updated(path, additions, mode=0o644, uid=0, gid=0):
        values = plistlib.loads(originals[path]) if path in originals else {}
        values.update(additions)
        return path, plistlib.dumps(values, fmt=plistlib.FMT_BINARY), mode, uid, gid

    previous = originals.get(DISABLED)
    disabled = launchd_overrides(previous)
    if disabled != previous:
        yield DISABLED, disabled, 0o644, 0, 0
    now = datetime.datetime.now(datetime.timezone.utc).replace(tzinfo=None, microsecond=0)
    # Accounts made later start from the Data volume's user template (/System/Library/User Template links to it).
    yield f'{TEMPLATE}/Non_localized/{WALLPAPER_INDEX}', wallpaper_index(now), 0o644, 0, 0
    board = board_values(runpy.run_path(str(Path(__file__).resolve().parents[1] / 'tools/board.py'))['CONFIG'])
    yield updated(DISPLAYS, display_default(board))
    yield updated('Library/Preferences/com.apple.keyboardtype.plist', {'keyboardtype': dict(board['keyboard_types'])})
    if skips_setup(settings):
        yield 'private/var/db/.AppleSetupDone', b'', 0o644, 0, 0
        languages, locale, templates = localization(settings)
        yield updated(GLOBAL, {'AppleLanguages': languages, 'AppleLocale': locale})
        zone = settings.get('time_zone', TIME_ZONES.get(locale.rsplit('_', 1)[-1]))
        if zone:
            if not re.fullmatch(r'[A-Za-z_]+(?:/[A-Za-z0-9_+-]+)*', zone):
                raise ValueError(f'invalid time zone {zone!r}')
            yield 'private/etc/localtime', ('/var/db/timezone/zoneinfo/' + zone).encode(), SYMLINK, 0, 0
    # macOS updates need Apple's personalised boot, which this hardware cannot take; security data files stay on.
    yield updated('Library/Preferences/com.apple.SoftwareUpdate.plist', {
        'AutomaticDownload': False, 'AutomaticallyInstallMacOSUpdates': False,
        'ConfigDataInstall': True, 'CriticalUpdateInstall': True})
    name = settings.get('user')
    if not name:
        if any(settings.get(key) for key in ('auto_login', *DISPLAY_OPTIONS)):
            raise ValueError('desktop options require a user')
        return
    fault = account_fault(name, settings['password'])
    if fault:
        raise ValueError({'user': 'invalid local account name', 'reserved': f'{name} is an account or folder of macOS',
                          'password': 'supply a nonempty account password'}[fault])
    password = settings['password'].encode()
    uid = 501
    accounts = [plistlib.loads(data) for path, data in originals.items() if path.startswith(USERS + '/')]
    if any(name in a.get('name', []) or str(uid) in a.get('uid', []) for a in accounts):
        raise ValueError(f'user name {name} or UID {uid} already present in Data template')
    home = 'Users/' + name
    salt = os.urandom(32)
    rounds = 100000
    verifier = hashlib.pbkdf2_hmac('sha512', password, salt, rounds, 128)
    shadow = plistlib.dumps({'SALTED-SHA512-PBKDF2': dict(entropy=verifier, iterations=rounds, salt=salt)},
                            fmt=plistlib.FMT_BINARY)
    # Omit ;DisabledTags;SecureToken so opendirectoryd (PlistFile.bundle) grants a software SecureToken via
    # KeyStoreStandIn aks_fv_* on authentication, matching accounts created in System Settings.
    record = dict(name=[name], realname=[name], uid=[str(uid)], gid=['20'], home=['/' + home],
                  shell=['/bin/zsh'], generateduid=[str(uuid.uuid4()).upper()], passwd=['********'],
                  authentication_authority=[';ShadowHash;HASHLIST:<SALTED-SHA512-PBKDF2>'],
                  ShadowHashData=[shadow])
    yield updated(f'{USERS}/{name}.plist', record, 0o600)
    # The account's own overrides, as `launchctl disable gui/501/...` records them.
    yield f'{DISABLED_DIR}/disabled.{uid}.plist', launchd_overrides(None, USER_DISABLED), 0o644, 0, 0
    yield f'{home}/{WALLPAPER_INDEX}', wallpaper_index(now), 0o600, uid, 20
    # The only account is an administrator, as the first account Setup Assistant creates on a Mac.
    for group in (STAFF, ADMIN):
        if group in originals:
            members = plistlib.loads(originals[group])
            for key, member in (('users', name), ('groupmembers', record['generateduid'][0])):
                if member not in members.setdefault(key, []):
                    members[key].append(member)
            yield updated(group, members, 0o600)
    if skips_setup(settings):
        yield home + '/.skipbuddy', b'', 0o600, uid, 20
        languages, locale, templates = localization(settings)
        # The home starts from the first localized template present (data-template.sh): keep its values.
        copied = next((originals[p] for p in (f'{TEMPLATE}/{t}/{GLOBAL}' for t in templates + ['English.lproj'])
                       if p in originals), None)
        values = plistlib.loads(copied) if copied else {}
        values.update(AppleLanguages=languages, AppleLocale=locale)
        yield f'{home}/{GLOBAL}', plistlib.dumps(values, fmt=plistlib.FMT_BINARY), 0o600, uid, 20
        sources = input_sources(settings.get('language', LANGUAGE))
        if sources:
            yield f'{home}/{HITOOLBOX}', plistlib.dumps(sources, fmt=plistlib.FMT_BINARY), 0o600, uid, 20
    login = {}
    if settings.get('auto_login'):
        login['autoLoginUser'] = name
        yield 'private/var/db/erhai-build-utc', now.strftime('%m%d%H%M%Y.%S\n').encode(), 0o644, 0, 0
        key = bytes.fromhex('7d895223d2bcddeaa3b91f')
        padded = password + b'\0'
        padded += bytes(-len(padded) % 12)
        encoded = bytes(b ^ key[i % len(key)] for i, b in enumerate(padded))
        yield 'private/etc/kcpassword', encoded, 0o600, 0, 0
    access = {key: True for option, key in DISPLAY_OPTIONS.items() if settings.get(option)}
    if access:
        yield updated(home + '/Library/Preferences/com.apple.universalaccess.plist', access, uid=uid, gid=20)
    if login:
        yield updated(LOGIN, login)
