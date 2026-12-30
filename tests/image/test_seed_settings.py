#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Data seed: macOS defaults kept (screen saver, lock delay) or changed (still wallpaper); the language."""
from pathlib import Path
import plistlib
import sys
import unittest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'image'))
import seed_settings as seed

HOME = 'Users/erhai'
ACCOUNT = 'private/var/db/dslocal/nodes/Default/users/erhai.plist'


SYSTEM_GLOBAL = 'Library/Preferences/.GlobalPreferences.plist'
USER_GLOBAL = HOME + '/Library/Preferences/.GlobalPreferences.plist'
HITOOLBOX = HOME + '/Library/Preferences/com.apple.HIToolbox.plist'
# As in the macOS 27.3 Data template, System/Library/Templates/Data/Library/User Template.
TEMPLATES = {'zh_CN.lproj': {'AppleAntiAliasingThreshold': 4, 'AppleLanguages': ['zh-Hans']},
             'English.lproj': {'AppleAntiAliasingThreshold': 4}, 'Japanese.lproj': {'AppleAntiAliasingThreshold': 4}}
ORIGINALS = {f'Library/User Template/{name}/Library/Preferences/.GlobalPreferences.plist': plistlib.dumps(values)
             for name, values in TEMPLATES.items()}


def seeded(originals=None, **settings):
    entries = seed.files({'user': 'erhai', 'password': 'secret', **settings}, originals or {})
    return {path: (plistlib.loads(data) if path.endswith('.plist') else data, mode, uid, gid)
            for path, data, mode, uid, gid in entries}


class NativeDefaults(unittest.TestCase):
    def test_desktop_keeps_default_media_routing(self):
        overrides = plistlib.loads(seed.launchd_overrides(None))
        self.assertNotIn('com.apple.audiomxd', overrides)
        for job in ('com.apple.watchdogd', 'com.apple.mobileactivationd', 'com.apple.prngseedd'):
            self.assertIs(overrides[job], True)

    def test_a_carried_over_disabled_list_keeps_its_entries(self):
        # The seed adds its own disables to a recipe's disabled.plist and changes nothing else in it.
        for cryptex_val in (True, False):
            previous = plistlib.dumps({'com.apple.audiomxd': True, 'com.apple.apsd': True,
                                       'com.apple.security.cryptexd': cryptex_val,
                                       'com.apple.filesystems.fskitd': True, 'other.job': True})
            with self.subTest(cryptexd=cryptex_val):
                updated = seed.launchd_overrides(previous)
                overrides = plistlib.loads(updated)
                self.assertIs(overrides['com.apple.audiomxd'], True)
                self.assertIs(overrides['com.apple.apsd'], True)
                self.assertIs(overrides['com.apple.security.cryptexd'], cryptex_val)
                self.assertIs(overrides['com.apple.filesystems.fskitd'], True)
                self.assertIs(overrides['other.job'], True)
                self.assertIs(overrides['com.apple.mobileactivationd'], True)
                self.assertEqual(seed.launchd_overrides(updated), updated)

    def test_still_wallpaper_for_the_account_and_later_ones(self):
        # The animated default keeps an extension of about 164 MB, 100 MB of it GPU memory, resident.
        for auto in (True, False):
            entries = seeded(auto_login=auto)
            for path, owner in ((f'{HOME}/{seed.WALLPAPER_INDEX}', [0o600, 501, 20]),
                                (f'{seed.TEMPLATE}/Non_localized/{seed.WALLPAPER_INDEX}', [0o644, 0, 0])):
                index, *mode = entries[path]
                self.assertEqual(mode, owner)
                choice, = index['AllSpacesAndDisplays']['Desktop']['Content']['Choices']
                self.assertEqual(choice['Provider'], 'com.apple.wallpaper.choice.image')
                self.assertEqual(choice['Files'], [{'relative': seed.WALLPAPER}])
                self.assertEqual(plistlib.loads(choice['Configuration']),
                                 {'type': 'imageFile', 'url': {'relative': seed.WALLPAPER}})
                self.assertNotIn('Idle', index['AllSpacesAndDisplays'])
            self.assertFalse([p for p in entries if p.endswith('com.apple.screensaver.plist')])

    def test_display_options_are_the_accessibility_switches(self):
        path = HOME + '/Library/Preferences/com.apple.universalaccess.plist'
        self.assertNotIn(path, seeded())
        access, *owner = seeded(reduce_transparency=True, reduce_motion=True)[path]
        self.assertEqual(owner, [0o644, 501, 20])
        self.assertEqual(access, {'reduceTransparency': True, 'reduceMotion': True})
        with self.assertRaises(ValueError):
            list(seed.files({'reduce_motion': True}, {}))

    def test_an_account_takes_no_name_macos_uses(self):
        for name in ('root', 'nobody', 'shared', '_mbsetupuser', 'Local'):
            with self.subTest(name=name), self.assertRaises(ValueError):
                seeded(user=name)
        self.assertIn('Users/local_1/' + seed.WALLPAPER_INDEX, seeded(user='local_1'))

    def test_account_agents_are_disabled_in_its_overrides(self):
        self.assertIn('com.apple.ModelCatalogAgent', seed.USER_DISABLED)
        # Spotlight's interface is Siri AI (com.apple.campo) on this macOS: the account's session must load it.
        self.assertNotIn('com.apple.campo', seed.USER_DISABLED)
        self.assertFalse([job for job in seed.DESKTOP_DISABLED + seed.USER_DISABLED if '/' in job or '#' in job])
        overrides, *owner = seeded()[f'{seed.DISABLED_DIR}/disabled.501.plist']
        self.assertEqual(owner, [0o644, 0, 0])
        self.assertEqual(overrides, dict.fromkeys(seed.USER_DISABLED, True))
        self.assertFalse(set(seed.USER_DISABLED) & set(plistlib.loads(seed.launchd_overrides(None))))

    def test_apsd_and_cryptexd_stay_enabled(self):
        self.assertFalse(hasattr(seed, 'OFFLINE_SERVICES'))
        self.assertNotIn('com.apple.apsd', seed.DESKTOP_DISABLED)
        self.assertNotIn('com.apple.security.cryptexd', seed.DESKTOP_DISABLED)
        entries = seeded(auto_login=True)
        disabled, *_ = entries[seed.DISABLED]
        self.assertNotIn('com.apple.apsd', disabled)
        self.assertNotIn('com.apple.security.cryptexd', disabled)
        self.assertFalse([p for p in entries if p.startswith('Library/LaunchDaemons/')])
        self.assertFalse([p for p in entries if p.startswith('Library/Scripts/')])

    def test_bluetooth_scan_enhancements_are_not_turned_off(self):
        # With ScanEnhancements.DisableScanEnhancements set, Classic inquiry ends in error 0x1 and pairing in 0x1f.
        for auto in (True, False):
            self.assertNotIn('Library/Preferences/com.apple.MobileBluetooth.debug.plist', seeded(auto_login=auto))

    def test_seeded_account_allows_software_securetoken(self):
        entries = seeded(auto_login=True)
        auth = entries[ACCOUNT][0]['authentication_authority']
        self.assertIn(';ShadowHash;HASHLIST:<SALTED-SHA512-PBKDF2>', auth)
        self.assertNotIn(';DisabledTags;SecureToken', auth)


class ScreenLock(unittest.TestCase):
    def assertForcesNothing(self, entries):
        self.assertFalse([p for p in entries if '/dslocal/nodes/Default/computers/' in p])
        self.assertLessEqual(set(entries.get(seed.LOGIN, ({},))[0]), {'autoLoginUser'})
        self.assertFalse([p for p, (v, *_) in entries.items() if isinstance(v, dict) and 'mcx_settings' in v])
        self.assertFalse([p for p, (v, *_) in entries.items() if isinstance(v, dict) and 'mcx_flags' in v])

    def test_lock_delay_is_the_keybags(self):
        # The keybag's configuration carries the grace period; the seed forces none of loginwindow's defaults.
        for auto in (True, False):
            entries = seeded(auto_login=auto)
            self.assertForcesNothing(entries)
            self.assertNotIn('oneTimeSSMigrationComplete', entries.get(seed.LOGIN, ({},))[0])
            self.assertFalse({'mcx_settings', 'mcx_flags'} & set(entries[ACCOUNT][0]))
            self.assertFalse(any(path.startswith('Library/Managed Preferences/com.apple.loginwindow') for path in entries))


class Language(unittest.TestCase):
    ABC = {'InputSourceKind': 'Keyboard Layout', 'KeyboardLayout ID': 252, 'KeyboardLayout Name': 'ABC'}

    def test_default_is_simplified_chinese_with_pinyin(self):
        entries = seeded(ORIGINALS, auto_login=True)
        system, *owner = entries[SYSTEM_GLOBAL]
        self.assertEqual(owner, [0o644, 0, 0])
        self.assertEqual(system, {'AppleLanguages': ['zh-Hans-CN', 'en-CN'], 'AppleLocale': 'zh_CN'})
        account, *owner = entries[USER_GLOBAL]
        self.assertEqual(owner, [0o600, 501, 20])
        # The template's own values stay; the language and region are the seed's.
        self.assertEqual(account, {'AppleAntiAliasingThreshold': 4, 'AppleLanguages': ['zh-Hans-CN', 'en-CN'],
                                   'AppleLocale': 'zh_CN'})
        sources, *owner = entries[HITOOLBOX]
        self.assertEqual(owner, [0o600, 501, 20])
        self.assertEqual(sources, {
            'AppleEnabledInputSources': [
                self.ABC,
                {'Bundle ID': 'com.apple.inputmethod.SCIM', 'InputSourceKind': 'Keyboard Input Method'},
                {'Bundle ID': 'com.apple.inputmethod.SCIM', 'Input Mode': 'com.apple.inputmethod.SCIM.ITABC',
                 'InputSourceKind': 'Input Mode'}],
            'AppleSelectedInputSources': [self.ABC],
            'AppleCurrentKeyboardLayoutInputSourceID': 'com.apple.keylayout.ABC'})
        self.assertEqual(seed.user_templates({'user': 'erhai'})[0], 'zh_CN.lproj')

    def test_recipe_language(self):
        for settings, languages, locale, template in (
                ({'language': 'en'}, ['en-US'], 'en_US', 'English.lproj'),
                ({'language': 'en', 'locale': 'en_GB'}, ['en-GB'], 'en_GB', 'en_GB.lproj'),
                ({'language': 'ja', 'locale': 'ja_JP'}, ['ja-JP', 'en-JP'], 'ja_JP', 'Japanese.lproj')):
            with self.subTest(settings):
                entries = seeded(ORIGINALS, **settings)
                expected = {'AppleLanguages': languages, 'AppleLocale': locale}
                self.assertEqual(entries[SYSTEM_GLOBAL][0], expected)
                self.assertEqual(entries[USER_GLOBAL][0], {'AppleAntiAliasingThreshold': 4, **expected})
                self.assertNotIn(HITOOLBOX, entries)
                self.assertIn(template, seed.user_templates({'user': 'erhai', **settings}))
        with self.assertRaises(ValueError):
            seeded(language='ja')

    def test_setup_assistant_chooses_when_it_runs(self):
        entries = seeded(skip_setup=False)
        self.assertFalse({SYSTEM_GLOBAL, USER_GLOBAL, HITOOLBOX} & set(entries))
        self.assertEqual(seed.user_templates({'user': 'erhai', 'skip_setup': False}), [])

    def test_keyboard_types_are_seeded_with_or_without_setup_assistant(self):
        expected = {'keyboardtype': {'14441-8921-0': 40, '1-13066-0': 40, '20565-6900-0': 40}}
        for skip in (True, False):
            with self.subTest(skip_setup=skip):
                value, *mode = seeded(skip_setup=skip)['Library/Preferences/com.apple.keyboardtype.plist']
                self.assertEqual(value, expected)
                self.assertEqual(mode, [0o644, 0, 0])


if __name__ == '__main__':
    unittest.main()
