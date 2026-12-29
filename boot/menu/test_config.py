#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host unit tests for boot/menu unixnu.toml generation and updates."""
import contextlib
from functools import partial
import io
from pathlib import Path
import sys
import tempfile
import tomllib
import unittest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from boot.menu import (  # noqa: E402
    DEBUG_ARGS,
    DEFAULT_FALLBACK_TIMEOUT,
    DEFAULT_MULTI_TIMEOUT,
    LAYOUTS,
    LinuxEntry,
    MacosEntry,
    debug_channel,
    generate_unixnu_toml,
    installer_directory,
    parse_unixnu_toml,
    set_debug_channel,
    set_default_system,
    set_installer,
)
from boot.menu.config import main as cli_main  # noqa: E402

generate = partial(generate_unixnu_toml, title="OnePlus Pad 2 Pro")


class MenuConfigTests(unittest.TestCase):
    def test_single_os_hides_menu_by_default(self):
        text = generate(LAYOUTS["macos"])
        doc = tomllib.loads(text)
        self.assertEqual(doc["version"], 1)
        self.assertEqual(doc["boot"]["default"], "macos")
        self.assertEqual(doc["boot"]["timeout"], 0)
        self.assertEqual(doc["boot"]["fallback_timeout"], DEFAULT_FALLBACK_TIMEOUT)
        self.assertEqual(doc["ui"]["title"], "OnePlus Pad 2 Pro")
        ids = [e["id"] for e in doc["entry"]]
        self.assertEqual(ids, ["macos", "reset", "shutdown", "fastboot"])
        mac = doc["entry"][0]
        self.assertEqual(mac["type"], "xnu")
        self.assertEqual(mac["path"], "/EFI/DARWIN/BOOT.BIN")

    def test_all_four_installer_layouts(self):
        expected = {
            "macos": (["macos", "reset", "shutdown", "fastboot"], 0, False),
            "android-macos": (["macos", "android", "reset", "shutdown", "fastboot"], DEFAULT_MULTI_TIMEOUT, False),
            "linux-macos": (["macos", "linux", "reset", "shutdown", "fastboot"], DEFAULT_MULTI_TIMEOUT, True),
            "android-linux-macos": (
                ["macos", "linux", "android", "reset", "shutdown", "fastboot"],
                DEFAULT_MULTI_TIMEOUT,
                True,
            ),
        }
        for layout_name, (want_ids, want_timeout, has_linux) in expected.items():
            text = generate(LAYOUTS[layout_name])
            doc = tomllib.loads(text)
            self.assertEqual([e["id"] for e in doc["entry"]], want_ids)
            self.assertEqual(doc["boot"]["timeout"], want_timeout)
            self.assertEqual(doc["boot"]["default"], "macos")
            if has_linux:
                self.assertEqual(doc["driver"], [{"path": "/EFI/UniXNU/Ext4Dxe.efi", "connect": True}])
                linux = next(e for e in doc["entry"] if e["id"] == "linux")
                self.assertEqual(linux["volume"], "linux_rootfs")
                self.assertEqual(linux["path"], "/boot/erhai/vmlinuz")
                self.assertEqual(linux["initrd"], "/boot/erhai/initrd.img")
                self.assertEqual(linux["dtb"], "/boot/erhai/dtb")
                self.assertEqual(linux["args_file"], "/boot/erhai/cmdline")
            else:
                self.assertNotIn("driver", doc)

    def test_multi_os_mac_style_zero_timeout_and_android_action(self):
        text = generate(
            ("android", "macos", "linux"),
            default="linux",
            timeout=0,
            linux=LinuxEntry(
                title="Ubuntu 24.04",
                path="/EFI/LINUX/Image",
                initrd="/EFI/LINUX/initrd.img",
                dtb="/EFI/LINUX/sm8750-erhai.dtb",
                args="root=PARTLABEL=linux_rootfs rw quiet",
            ),
        )
        parsed = parse_unixnu_toml(text)
        self.assertEqual(parsed["systems"], ("macos", "linux", "android"))
        self.assertEqual(parsed["default"], "linux")
        self.assertEqual(parsed["timeout"], 0)
        by_id = {e["id"]: e for e in parsed["entries"]}
        self.assertEqual(by_id["android"], {
            "id": "android",
            "title": "Android",
            "type": "action",
            "action": "android",
        })
        self.assertEqual(by_id["linux"]["args"], "root=PARTLABEL=linux_rootfs rw quiet")
        self.assertEqual(by_id["linux"]["dtb"], "/EFI/LINUX/sm8750-erhai.dtb")

    def test_set_default_preserves_comments_drivers_and_custom_fields(self):
        initial = (
            generate(
                LAYOUTS["android-linux-macos"],
                macos=MacosEntry(path="/EFI/DARWIN/BOOT.BIN", args="-v"),
                linux=LinuxEntry(args="console=tty0"),
            )
            + "# operator note preserved across default switches\n"
        )
        initial = initial.replace('default = "macos"', 'default = "macos" # initial default', 1)
        updated = set_default_system(initial, "android")
        self.assertIn("# operator note preserved across default switches\n", updated)
        self.assertIn('default = "android" # initial default', updated)
        parsed = parse_unixnu_toml(updated)
        self.assertEqual(parsed["default"], "android")
        self.assertEqual(parsed["timeout"], DEFAULT_MULTI_TIMEOUT)
        doc = tomllib.loads(updated)
        self.assertEqual(doc["driver"], [{"path": "/EFI/UniXNU/Ext4Dxe.efi", "connect": True}])
        by_id = {e["id"]: e for e in parsed["entries"]}
        self.assertEqual(by_id["macos"]["args"], "-v")
        self.assertEqual(by_id["linux"]["args"], "console=tty0")

        macos_only = generate(LAYOUTS["macos"])
        with self.assertRaises(ValueError):
            set_default_system(macos_only, "linux")
        with self.assertRaises(ValueError):
            set_default_system(macos_only, "fastboot")

    def test_validation_errors(self):
        with self.assertRaises(ValueError):
            generate(())
        with self.assertRaises(ValueError):
            generate(("windows",))
        with self.assertRaises(ValueError):
            generate(("macos", "macos"))
        with self.assertRaises(ValueError):
            generate(("macos",), default="android")
        with self.assertRaises(ValueError):
            generate(("macos",), macos=MacosEntry(path="relative/BOOT.BIN"))
        with self.assertRaises(ValueError):
            generate(("linux",), linux=LinuxEntry(dtb="firmware"))
        with self.assertRaises(ValueError):
            generate(("macos",), timeout=-2)
        with self.assertRaises(ValueError):
            generate(("macos",), fallback_timeout=0)

        custom_fb = parse_unixnu_toml(generate(("macos",), fallback_timeout=20))
        self.assertEqual(custom_fb["fallback_timeout"], 20)

    def test_debug_channel_on_and_off_in_place(self):
        for layout in LAYOUTS:
            with self.subTest(layout=layout):
                plain = generate(LAYOUTS[layout])
                on = set_debug_channel(plain, True)
                self.assertFalse(debug_channel(plain))
                self.assertTrue(debug_channel(on))
                # The setter writes what generate writes for the same args, and off gives back the menu it started from.
                self.assertEqual(on, generate(LAYOUTS[layout], macos=MacosEntry(args=DEBUG_ARGS)))
                self.assertEqual(set_debug_channel(on, True), on)
                self.assertEqual(set_debug_channel(on, False), plain)
                self.assertEqual(set_debug_channel(plain, False), plain)

        commented = '  [[entry]] # macOS\nid = "macos"\n'
        on = set_debug_channel(commented, True)
        self.assertEqual(on, commented + f'args = "{DEBUG_ARGS}"\n')
        self.assertEqual(set_debug_channel(on, False), commented)

        # Other macOS arguments, comments, the default and the other entries stay; a conflicting value of one of the
        # arguments is not on, and turning the channel on replaces it.
        initial = generate(
            LAYOUTS["android-linux-macos"], default="linux",
            macos=MacosEntry(args="-v sm8750-usb-shell=0 erhai-reset-after=180"),
            linux=LinuxEntry(args="console=tty0 erhai-touch-inject=1"),
        ) + "# operator note\n"
        self.assertFalse(debug_channel(initial))
        on = set_debug_channel(initial, True)
        self.assertTrue(debug_channel(on))
        self.assertIn("# operator note\n", on)
        by_id = {e["id"]: e for e in parse_unixnu_toml(on)["entries"]}
        self.assertEqual(by_id["macos"]["args"], f"-v erhai-reset-after=180 {DEBUG_ARGS}")
        self.assertEqual(by_id["linux"]["args"], "console=tty0 erhai-touch-inject=1")
        self.assertEqual(parse_unixnu_toml(on)["default"], "linux")
        off = parse_unixnu_toml(set_debug_channel(on, False))
        self.assertEqual({e["id"]: e for e in off["entries"]}["macos"]["args"], "-v erhai-reset-after=180")
        self.assertEqual({e["id"]: e for e in off["entries"]}["linux"]["args"], "console=tty0 erhai-touch-inject=1")

        # A menu with no macOS entry cannot turn it on; an args value written over two lines is refused, not rewritten.
        no_macos = "version = 1\n[boot]\ndefault = \"linux\"\n[[entry]]\nid = \"linux\"\ntype = \"linux\"\n"
        self.assertFalse(debug_channel(no_macos))
        self.assertEqual(set_debug_channel(no_macos, False), no_macos)
        with self.assertRaises(ValueError):
            set_debug_channel(no_macos, True)
        multiline = no_macos.replace('id = "linux"\ntype = "linux"', 'id = "macos"\ntype = "xnu"\nargs = """-v\n"""')
        self.assertFalse(debug_channel(multiline))
        with self.assertRaises(ValueError):
            set_debug_channel(multiline, True)

    def test_installer_entry_added_and_moved_in_place(self):
        plain = generate(LAYOUTS["android-linux-macos"], default="linux")
        self.assertIsNone(installer_directory(plain))
        first = set_installer(plain, "EFI/erhai-installer")
        self.assertTrue(first.startswith(plain))
        self.assertEqual(installer_directory(first), "EFI/erhai-installer")

        # The user's title, comments and the entries around it stay.
        edited = first.replace("Install and update", "Setup") + "# operator note\n[[entry]]\nid = \"last\"\ntype = \"linux\"\npath = \"/x\"\n"
        moved = set_installer(edited, "EFI/erhai-installer/0.17.0-0123abcd")
        self.assertEqual(moved, edited.replace("/EFI/erhai-installer/", "/EFI/erhai-installer/0.17.0-0123abcd/"))
        entry = next(e for e in parse_unixnu_toml(moved)["entries"] if e["id"] == "installer")
        self.assertEqual([entry[key].rpartition("/")[2] for key in ("path", "initrd", "dtb", "args_file")],
                         ["Image", "initramfs.img", "erhai.dtb", "cmdline"])
        with self.assertRaises(ValueError):
            set_installer(edited.replace("initrd = \"/EFI/erhai", "# initrd = \"/EFI/erhai"), "EFI/erhai-installer/0.17.0-0123abcd")

        # Indented table headers are valid TOML: moving the installer must leave every other entry untouched.
        indented = edited.replace("[[entry]]", "  [[entry]]")
        moved_indented = set_installer(indented, "EFI/erhai-installer/0.17.0-0123abcd")
        self.assertEqual(moved_indented, indented.replace("/EFI/erhai-installer/", "/EFI/erhai-installer/0.17.0-0123abcd/"))
        before_others = {e["id"]: e for e in parse_unixnu_toml(indented)["entries"] if e["id"] != "installer"}
        after_others = {e["id"]: e for e in parse_unixnu_toml(moved_indented)["entries"] if e["id"] != "installer"}
        self.assertEqual(after_others, before_others)

    def test_debug_cli(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "unixnu.toml"
            self.assertEqual(cli_main(["generate", "--title", "Pad", "--layout", "linux-macos", "-o", str(cfg)]), 0)
            plain = cfg.read_text()
            for state, expected in (("on", True), ("on", True), ("off", False)):
                self.assertEqual(cli_main(["debug", str(cfg), state]), 0)
                self.assertEqual(debug_channel(cfg.read_text()), expected)
                out = io.StringIO()
                with contextlib.redirect_stdout(out):
                    self.assertEqual(cli_main(["debug", str(cfg), "status"]), 0)
                self.assertEqual(out.getvalue(), "on\n" if expected else "off\n")
            self.assertEqual(cfg.read_text(), plain)

    def test_cli_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "unixnu.toml"
            self.assertEqual(cli_main(["generate", "--title", "Pad", "--layout", "android-macos", "-o", str(cfg)]), 0)
            self.assertEqual(parse_unixnu_toml(cfg.read_text())["default"], "macos")
            self.assertEqual(cli_main(["default", str(cfg), "android"]), 0)
            self.assertEqual(parse_unixnu_toml(cfg.read_text())["default"], "android")

    def test_write_atomic_unlinks_temp_on_error(self):
        from unittest import mock

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cfg = root / "unixnu.toml"
            self.assertEqual(cli_main(["generate", "--title", "Pad", "--layout", "android-macos", "-o", str(cfg)]), 0)
            original = cfg.read_text(encoding="utf-8")

            with mock.patch.object(Path, "replace", side_effect=OSError("rename failed")):
                with self.assertRaisesRegex(OSError, "rename failed"):
                    cli_main(["default", str(cfg), "android"])
            self.assertEqual(cfg.read_text(encoding="utf-8"), original)
            self.assertEqual(sorted(p.name for p in root.iterdir()), ["unixnu.toml"])

            real_ntf = tempfile.NamedTemporaryFile

            class FailingWriter:
                def __init__(self, inner):
                    self._inner = inner
                    self.name = inner.name

                def __enter__(self):
                    self._inner.__enter__()
                    return self

                def __exit__(self, *args):
                    return self._inner.__exit__(*args)

                def write(self, _data):
                    raise OSError("disk full")

            with mock.patch.object(tempfile, "NamedTemporaryFile", side_effect=lambda *a, **kw: FailingWriter(real_ntf(*a, **kw))):
                with self.assertRaisesRegex(OSError, "disk full"):
                    cli_main(["default", str(cfg), "android"])
            self.assertEqual(cfg.read_text(encoding="utf-8"), original)
            self.assertEqual(sorted(p.name for p in root.iterdir()), ["unixnu.toml"])


if __name__ == "__main__":
    unittest.main()
