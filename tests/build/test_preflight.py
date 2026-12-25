#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline tests for tools/build-support/preflight.py."""
from pathlib import Path
import runpy
import subprocess
import tempfile
import tomllib
import unittest
from unittest.mock import patch

REPO = Path(__file__).resolve().parents[2]
PREFLIGHT = REPO / 'tools/build-support/preflight.py'


def _load_preflight():
    return runpy.run_path(str(PREFLIGHT))


def _base_pin():
    return tomllib.loads((REPO / 'pins/kernel-build.lock.toml').read_text())


class TestPreflightUnshare(unittest.TestCase):
    def test_unshare_required_in_prebuilt(self):
        mod = _load_preflight()
        entries = [row for row in mod['PROGRAMS'] if row[0] == 'unshare']
        self.assertEqual(len(entries), 1)
        _, package, _, in_prebuilt = entries[0]
        self.assertEqual(package, 'util-linux')
        self.assertTrue(in_prebuilt)

    def test_unshare_problems_passes_when_unshare_succeeds(self):
        mod = _load_preflight()
        ok = subprocess.CompletedProcess(['unshare', '-r', 'true'], 0, '', '')
        with tempfile.TemporaryDirectory() as tmp:
            sysctl = Path(tmp) / 'apparmor_restrict_unprivileged_userns'
            sysctl.write_text('1\n')
            with patch.object(subprocess, 'run', return_value=ok) as run:
                self.assertEqual(mod['unshare_problems'](sysctl), [])
            run.assert_called_once_with(['unshare', '-r', 'true'], capture_output=True, text=True)

    def test_unshare_problems_mentions_apparmor_sysctl_when_restricted(self):
        mod = _load_preflight()
        fail = subprocess.CompletedProcess(
            ['unshare', '-r', 'true'],
            1,
            '',
            'unshare: write failed /proc/self/uid_map: Operation not permitted\n',
        )
        with tempfile.TemporaryDirectory() as tmp:
            sysctl = Path(tmp) / 'apparmor_restrict_unprivileged_userns'
            sysctl.write_text('1\n')
            with patch.object(subprocess, 'run', return_value=fail):
                problems = mod['unshare_problems'](sysctl)
        self.assertEqual(len(problems), 1)
        self.assertIn('unshare -r', problems[0])
        self.assertIn('Operation not permitted', problems[0])
        self.assertIn('kernel.apparmor_restrict_unprivileged_userns=0', problems[0])

    def test_unshare_problems_omits_apparmor_hint_when_unrestricted_or_missing(self):
        mod = _load_preflight()
        fail = subprocess.CompletedProcess(
            ['unshare', '-r', 'true'],
            1,
            '',
            'unshare: unshare failed: Operation not permitted\n',
        )
        with tempfile.TemporaryDirectory() as tmp:
            zero = Path(tmp) / 'zero'
            zero.write_text('0\n')
            missing = Path(tmp) / 'missing'
            for sysctl in (zero, missing):
                with self.subTest(sysctl=sysctl.name):
                    with patch.object(subprocess, 'run', return_value=fail):
                        problems = mod['unshare_problems'](sysctl)
                    self.assertEqual(len(problems), 1)
                    self.assertIn('unshare -r', problems[0])
                    self.assertIn('Operation not permitted', problems[0])
                    self.assertNotIn('apparmor_restrict_unprivileged_userns', problems[0])

    def _run_check(self, *, platform_name, which_unshare, unshare_returncode):
        mod = _load_preflight()
        ns = mod['check'].__globals__
        pin = _base_pin()
        calls = []

        def fake_which(name):
            if name == 'unshare':
                return '/usr/bin/unshare' if which_unshare else None
            return f'/usr/bin/{name}'

        def fake_run(cmd, *args, **kwargs):
            calls.append(list(cmd))
            if cmd == ['unshare', '-r', 'true']:
                stderr = 'unshare: write failed /proc/self/uid_map: Operation not permitted\n' if unshare_returncode else ''
                return subprocess.CompletedProcess(cmd, unshare_returncode, '', stderr)
            if cmd == ['tar', '--version']:
                return subprocess.CompletedProcess(cmd, 0, 'tar (GNU tar) 1.35\n', '')
            if cmd[:2] == ['file', '-L']:
                return subprocess.CompletedProcess(cmd, 0, 'ELF statically linked\n', '')
            return subprocess.CompletedProcess(cmd, 0, '', '')

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output = root / 'out'
            inputs = root / 'in'
            output.mkdir()
            inputs.mkdir()
            with (
                patch.object(ns['sys'], 'platform', platform_name),
                patch.object(ns['platform'], 'machine', return_value='x86_64'),
                patch.object(ns['shutil'], 'which', side_effect=fake_which),
                patch.object(ns['subprocess'], 'run', side_effect=fake_run),
                patch.object(ns['os'], 'access', return_value=True),
                patch.dict(ns, {
                    'library': lambda _name: True,
                    'apple_members': lambda _o, _i, _p: [],
                    'free_gib': lambda path: (100.0, path),
                }),
            ):
                problems = mod['check'](output, inputs, pin, lambda _p: '', prebuilt=True)
        return problems, calls

    def test_check_skips_unshare_probe_on_non_linux(self):
        problems, calls = self._run_check(platform_name='darwin', which_unshare=True, unshare_returncode=1)
        self.assertNotIn(['unshare', '-r', 'true'], calls)
        self.assertFalse(any('unshare -r' in p for p in problems), problems)

    def test_check_skips_unshare_probe_when_missing_from_path(self):
        problems, calls = self._run_check(platform_name='linux', which_unshare=False, unshare_returncode=1)
        self.assertNotIn(['unshare', '-r', 'true'], calls)
        missing = [p for p in problems if 'not found' in p and 'unshare' in p]
        self.assertEqual(len(missing), 1, problems)
        self.assertFalse(any('unshare -r' in p for p in problems), problems)

    def test_check_reports_unshare_probe_failure_on_linux(self):
        problems, calls = self._run_check(platform_name='linux', which_unshare=True, unshare_returncode=1)
        self.assertIn(['unshare', '-r', 'true'], calls)
        unshare_errs = [p for p in problems if 'unshare -r' in p]
        self.assertEqual(len(unshare_errs), 1, problems)


if __name__ == '__main__':
    unittest.main()
