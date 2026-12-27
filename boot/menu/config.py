#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Generate and update EFI/UniXNU/unixnu.toml from installed operating systems."""
import argparse
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
import re
import runpy
import sys
import tempfile
import tomllib
from typing import Sequence

REPO = Path(__file__).resolve().parents[2]
SCHEMA_VERSION = 1
# Default multi-OS menu countdown in seconds (UniXNU unixnu.toml specification): long enough to reach a Volume key
# and pick another entry before the default boots.
DEFAULT_MULTI_TIMEOUT = 5
# Idle wait limit before returning to countdown or cancelling Confirm/Tools.
# 15 s fits inside the 30 s Gunyah watchdog bark (drivers/watchdog/gunyah_wdt.c)
# even after a 5 s main-menu feed.
DEFAULT_FALLBACK_TIMEOUT = 15
SYSTEM_ORDER = ("macos", "linux", "android")
UTILITY_ACTIONS = (
    ("reset", "Restart", "reset"),
    ("shutdown", "Power off", "shutdown"),
    ("fastboot", "Fastboot", "fastboot"),
)
LAYOUTS = {
    "macos": ("macos",),
    "android-macos": ("macos", "android"),
    "linux-macos": ("macos", "linux"),
    "android-linux-macos": ("macos", "linux", "android"),
}
EXT4_DRIVER_PATH = "/EFI/UniXNU/Ext4Dxe.efi"
LINUX_BOOT_DIR = "/boot/erhai"
# The USB debug channel (SECURITY.md): each argument defaults to 0 and a release BOOT.BIN carries none, so a device has the
# channel only when its own menu's macOS entry adds them.
DEBUG_ARGS = "sm8750-usb-shell=1 sm8750-usb-hid=1 erhai-touch-inject=1 erhai-keyboard-sim=1"
_DEBUG_KEYS = frozenset(token.split("=", 1)[0] for token in DEBUG_ARGS.split())


@dataclass(frozen=True)
class MacosEntry:
    title: str = "macOS"
    path: str = "/EFI/DARWIN/BOOT.BIN"
    args: str | None = None


@dataclass(frozen=True)
class LinuxEntry:
    title: str = "Ubuntu"
    volume: str | None = None
    path: str = f"{LINUX_BOOT_DIR}/vmlinuz"
    initrd: str | None = f"{LINUX_BOOT_DIR}/initrd.img"
    dtb: str | None = f"{LINUX_BOOT_DIR}/dtb"
    args_file: str | None = f"{LINUX_BOOT_DIR}/cmdline"
    args: str | None = None


def _toml_quote(value: str, field: str) -> str:
    if not isinstance(value, str):
        raise ValueError(f"{field} must be a string")
    out = ['"']
    for ch in value:
        code = ord(ch)
        if code < 0x20 or code >= 0x7F:
            raise ValueError(f"{field} must be printable ASCII (got U+{code:04X})")
        if ch == "\\":
            out.append("\\\\")
        elif ch == '"':
            out.append('\\"')
        else:
            out.append(ch)
    out.append('"')
    return "".join(out)


def _require_volume_path(path: str, field: str) -> str:
    if not path or path[0] not in ("/", "\\"):
        raise ValueError(f"{field} must be a volume-absolute path starting with '/' or '\\'")
    return path


def _board_title(board_config: Path | None) -> str:
    path = board_config or runpy.run_path(str(REPO / "tools/board.py"))["TOML"]
    data = tomllib.loads(path.read_text(encoding="utf-8"))
    return data["adt"]["product"]["string"]["product-name"]


def _normalize_systems(systems: Sequence[str]) -> tuple[str, ...]:
    seen = set()
    ordered = []
    for item in systems:
        name = item.strip().lower()
        if name not in SYSTEM_ORDER:
            raise ValueError(f"Unknown operating system {item!r}; expected one of {', '.join(SYSTEM_ORDER)}")
        if name in seen:
            raise ValueError(f"Duplicate operating system {name!r}")
        seen.add(name)
        ordered.append(name)
    if not ordered:
        raise ValueError("At least one operating system must be installed")
    return tuple(s for s in SYSTEM_ORDER if s in seen)


def generate_unixnu_toml(
    systems: Sequence[str],
    *,
    default: str | None = None,
    timeout: int | None = None,
    fallback_timeout: int | None = None,
    title: str | None = None,
    board_config: Path | None = None,
    macos: MacosEntry | None = None,
    linux: LinuxEntry | None = None,
) -> str:
    """Render unixnu.toml for the given set of installed operating systems."""
    installed = _normalize_systems(systems)
    chosen_default = installed[0] if default is None else default.strip().lower()
    if chosen_default not in installed:
        raise ValueError(f"Default system {default!r} is not among installed systems {installed}")

    if timeout is None:
        chosen_timeout = 0 if len(installed) == 1 else DEFAULT_MULTI_TIMEOUT
    else:
        if isinstance(timeout, bool) or not isinstance(timeout, int) or timeout < -1:
            raise ValueError("timeout must be an integer >= -1")
        chosen_timeout = timeout

    if fallback_timeout is None:
        chosen_fallback_timeout = DEFAULT_FALLBACK_TIMEOUT
    else:
        if isinstance(fallback_timeout, bool) or not isinstance(fallback_timeout, int) or fallback_timeout < 1:
            raise ValueError("fallback_timeout must be an integer >= 1")
        chosen_fallback_timeout = fallback_timeout

    ui_title = title if title is not None else _board_title(board_config)
    macos_spec = macos or MacosEntry()
    linux_spec = linux or LinuxEntry()

    lines = [
        "# SPDX-License-Identifier: BSD-2-Clause-Patent",
        f"version = {SCHEMA_VERSION}",
        "",
        "[boot]",
        f"default = {_toml_quote(chosen_default, 'default')}",
        f"timeout = {chosen_timeout}",
        f"fallback_timeout = {chosen_fallback_timeout}",
        "connect_all = true",
        "",
        "[ui]",
        f"title = {_toml_quote(ui_title, 'ui.title')}",
        'console = "graphics"',
        'layout = "auto"',
    ]

    if "linux" in installed:
        lines.extend([
            "",
            "[[driver]]",
            f"path = {_toml_quote(EXT4_DRIVER_PATH, 'driver.path')}",
            "connect = true",
        ])

    for system in installed:
        lines.append("")
        lines.append("[[entry]]")
        if system == "macos":
            lines.append('id = "macos"')
            lines.append(f"title = {_toml_quote(macos_spec.title, 'macos.title')}")
            lines.append('type = "xnu"')
            lines.append(f"path = {_toml_quote(_require_volume_path(macos_spec.path, 'macos.path'), 'macos.path')}")
            if macos_spec.args is not None:
                lines.append(f"args = {_toml_quote(macos_spec.args, 'macos.args')}")
        elif system == "linux":
            volume = linux_spec.volume or runpy.run_path(str(REPO / "tools/installer/layout.py"))["LINUX_ROOTFS_NAME"]
            lines.append('id = "linux"')
            lines.append(f"title = {_toml_quote(linux_spec.title, 'linux.title')}")
            lines.append('type = "linux"')
            lines.append(f"volume = {_toml_quote(volume, 'linux.volume')}")
            lines.append(f"path = {_toml_quote(_require_volume_path(linux_spec.path, 'linux.path'), 'linux.path')}")
            if linux_spec.initrd is not None:
                lines.append(
                    f"initrd = {_toml_quote(_require_volume_path(linux_spec.initrd, 'linux.initrd'), 'linux.initrd')}"
                )
            if linux_spec.dtb is not None:
                lines.append(
                    f"dtb = {_toml_quote(_require_volume_path(linux_spec.dtb, 'linux.dtb'), 'linux.dtb')}"
                )
            if linux_spec.args_file is not None:
                lines.append(
                    f"args_file = {_toml_quote(_require_volume_path(linux_spec.args_file, 'linux.args_file'), 'linux.args_file')}"
                )
            if linux_spec.args is not None:
                lines.append(f"args = {_toml_quote(linux_spec.args, 'linux.args')}")
        elif system == "android":
            lines.append('id = "android"')
            lines.append('title = "Android"')
            lines.append('type = "action"')
            lines.append('action = "android"')

    for entry_id, entry_title, action in UTILITY_ACTIONS:
        lines.extend([
            "",
            "[[entry]]",
            f"id = {_toml_quote(entry_id, 'entry.id')}",
            f"title = {_toml_quote(entry_title, 'entry.title')}",
            'type = "action"',
            f"action = {_toml_quote(action, 'entry.action')}",
        ])

    rendered = "\n".join(lines) + "\n"
    tomllib.loads(rendered)
    return rendered


def parse_unixnu_toml(text: str) -> dict:
    """Parse unixnu.toml and return its boot settings and installed OS entries."""
    doc = tomllib.loads(text)
    if doc.get("version") != SCHEMA_VERSION:
        raise ValueError(f"Unsupported unixnu.toml schema version: {doc.get('version')!r}")
    boot = doc.get("boot") or {}
    entries = doc.get("entry") or []
    systems = tuple(e["id"] for e in entries if e.get("id") in SYSTEM_ORDER and e.get("enabled", True))
    if not systems:
        raise ValueError("unixnu.toml contains no operating system entries")
    default = boot.get("default", systems[0])
    if default not in systems:
        raise ValueError(f"Default entry {default!r} is not an installed operating system ({systems})")
    return {
        "version": SCHEMA_VERSION,
        "default": default,
        "timeout": int(boot.get("timeout", DEFAULT_MULTI_TIMEOUT)),
        "fallback_timeout": int(boot.get("fallback_timeout", DEFAULT_FALLBACK_TIMEOUT)),
        "title": (doc.get("ui") or {}).get("title", "UniXNU"),
        "systems": systems,
        "entries": entries,
    }


_DEFAULT_LINE_RE = re.compile(r'^(\s*default\s*=\s*)(?:"(?:\\.|[^"\\])*"|\'[^\']*\')(\s*(?:#.*)?)$', re.M)


def set_default_system(text: str, system_id: str) -> str:
    """Update [boot].default in place in unixnu.toml."""
    parsed = parse_unixnu_toml(text)
    target = system_id.strip().lower()
    if target not in parsed["systems"]:
        raise ValueError(f"Operating system {system_id!r} is not installed (available: {', '.join(parsed['systems'])})")
    updated, count = _DEFAULT_LINE_RE.subn(rf'\g<1>{_toml_quote(target, "default")}\g<2>', text, count=1)
    if count != 1 or parse_unixnu_toml(updated)["default"] != target:
        raise ValueError("Expected a [boot] default = \"...\" assignment in unixnu.toml")
    return updated


_ARGS_LINE_RE = re.compile(r'^(\s*args\s*=\s*)(?:"(?:\\.|[^"\\])*"|\'[^\']*\')(\s*(?:#.*)?)$')
_MACOS_ID_RE = re.compile(r'^\s*id\s*=\s*(?:"macos"|\'macos\')\s*(?:#.*)?$')


def _macos_entry(doc: dict) -> dict | None:
    return next((e for e in doc.get("entry") or [] if isinstance(e, dict) and e.get("id") == "macos"), None)


def _debug_tokens(args: str) -> list[str]:
    return [token for token in args.split() if token.split("=", 1)[0] in _DEBUG_KEYS]


def debug_channel(text: str) -> bool:
    """Whether the macOS entry of unixnu.toml turns the USB debug channel on: its args hold DEBUG_ARGS and no other value
    of the same arguments."""
    entry = _macos_entry(tomllib.loads(text))
    return entry is not None and sorted(_debug_tokens(entry.get("args", ""))) == sorted(DEBUG_ARGS.split())


def set_debug_channel(text: str, on: bool) -> str:
    """Turn the USB debug channel on or off in place in the macOS entry's args of unixnu.toml; its other arguments and the
    rest of the file stay as they are."""
    doc = tomllib.loads(text)
    entry = _macos_entry(doc)
    if entry is None:
        if on:
            raise ValueError("unixnu.toml has no macOS entry")
        return text
    args = entry.get("args", "")
    if debug_channel(text) == on and (on or not _debug_tokens(args)):
        return text
    value = " ".join([t for t in args.split() if t.split("=", 1)[0] not in _DEBUG_KEYS] + (DEBUG_ARGS.split() if on else []))

    lines = text.splitlines(keepends=True)
    headers = [i for i, line in enumerate(lines) if line.lstrip().startswith("[")] + [len(lines)]
    block = next(((first, end) for first, end in zip(headers, headers[1:])
                  if lines[first].strip() == "[[entry]]" and any(_MACOS_ID_RE.match(l) for l in lines[first + 1:end])), None)
    if block is None:
        raise ValueError('Expected an [[entry]] with id = "macos" in unixnu.toml')
    first, end = block
    at = next((i for i in range(first + 1, end) if re.match(r"\s*args\s*=", lines[i])), None)
    if at is not None:
        match = _ARGS_LINE_RE.match(lines[at].rstrip("\r\n"))
        if match is None:
            raise ValueError("Expected the macOS entry's args as a one-line string in unixnu.toml")
        newline = lines[at][len(lines[at].rstrip("\r\n")):]
        lines[at:at + 1] = [f"{match[1]}{_toml_quote(value, 'macos.args')}{match[2]}{newline}"] if value else []
    else:
        last = max(i for i in range(first, end) if lines[i].strip())
        if not lines[last].endswith("\n"):
            lines[last] += "\n"
        lines.insert(last + 1, f"args = {_toml_quote(value, 'macos.args')}\n")
    updated = "".join(lines)

    if value:
        entry["args"] = value
    else:
        entry.pop("args", None)
    if tomllib.loads(updated) != doc:
        raise ValueError("Could not change the macOS entry's args in place in unixnu.toml")
    return updated


INSTALLER_FILES = dict(path="Image", initrd="initramfs.img", dtb="erhai.dtb", args_file="cmdline")


def installer_directory(text: str) -> str | None:
    """The ESP directory of the installer environment that unixnu.toml's "Install and update" starts, or None."""
    entry = next((e for e in tomllib.loads(text).get("entry", []) if e.get("id") == "installer"), None)
    return entry and str(PurePosixPath(entry["path"]).parent).lstrip("/")


def set_installer(text: str, directory: str) -> str:
    """unixnu.toml with "Install and update", added when it has none, starting the environment in DIRECTORY on the ESP."""
    files = {key: f"/{directory}/{name}" for key, name in INSTALLER_FILES.items()}
    if installer_directory(text) is None:
        updated = text + '\n[[entry]]\nid = "installer"\ntitle = "Install and update"\ntype = "linux"\n' + "".join(
            f"{key} = {_toml_quote(path, key)}\n" for key, path in files.items())
    else:
        blocks = re.split(r"^(?=[ \t]*\[)", text, flags=re.M)
        at = next(i for i, block in enumerate(blocks) if re.search(r"""^\s*id\s*=\s*["']installer["']""", block, re.M))
        for key, path in files.items():
            blocks[at] = re.sub(rf"^(\s*{key}\s*=\s*).*$", lambda match: match[1] + _toml_quote(path, key), blocks[at], flags=re.M)
        updated = "".join(blocks)
    entry = next(e for e in tomllib.loads(updated)["entry"] if e["id"] == "installer")
    if {key: entry.get(key) for key in files} != files:
        raise ValueError("Could not change the installer entry in place in unixnu.toml")
    return updated


def _write_atomic(path: Path, content: str) -> None:
    path = path.resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=path.parent, delete=False) as tmp:
            tmp_path = Path(tmp.name)
            tmp.write(content)
        tmp_path.replace(path)
        tmp_path = None
    finally:
        if tmp_path is not None:
            tmp_path.unlink(missing_ok=True)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    gen = sub.add_parser("generate", help="generate unixnu.toml for installed systems or an installer layout")
    group = gen.add_mutually_exclusive_group(required=True)
    group.add_argument("--layout", choices=tuple(LAYOUTS), help="named installer layout")
    group.add_argument("--systems", help="comma-separated list of installed OS IDs (macos,linux,android)")
    gen.add_argument("--default", help="default OS ID")
    gen.add_argument("--timeout", type=int, help="menu timeout in seconds (0 = boot immediately)")
    gen.add_argument("--title", help="override UI header title")
    gen.add_argument("--board-config", type=Path)
    gen.add_argument("--macos-path", default="/EFI/DARWIN/BOOT.BIN")
    gen.add_argument("--macos-args")
    gen.add_argument("--linux-title", default="Ubuntu")
    gen.add_argument("--linux-path", default=f"{LINUX_BOOT_DIR}/vmlinuz")
    gen.add_argument("--linux-initrd", default=f"{LINUX_BOOT_DIR}/initrd.img")
    gen.add_argument("--linux-dtb", default=f"{LINUX_BOOT_DIR}/dtb")
    gen.add_argument("--linux-args")
    gen.add_argument("-o", "--output", type=Path, help="output file (stdout if omitted)")

    lst = sub.add_parser("list", help="list installed systems and default from unixnu.toml")
    lst.add_argument("config", type=Path)
    lst.add_argument("--installed", help="comma-separated installed OS IDs from firmware inventory")

    sdef = sub.add_parser("default", help="update the persistent default OS in unixnu.toml")
    sdef.add_argument("config", type=Path)
    sdef.add_argument("system", help="installed OS ID (macos, linux, android)")

    sdbg = sub.add_parser("debug", help="turn the USB debug channel on or off in the macOS entry, or show whether it is on")
    sdbg.add_argument("config", type=Path)
    sdbg.add_argument("state", choices=("on", "off", "status"))

    args = parser.parse_args(argv)
    if args.cmd == "generate":
        systems = LAYOUTS[args.layout] if args.layout else [s for s in args.systems.split(",") if s.strip()]
        text = generate_unixnu_toml(
            systems,
            default=args.default,
            timeout=args.timeout,
            title=args.title,
            board_config=args.board_config,
            macos=MacosEntry(path=args.macos_path, args=args.macos_args),
            linux=LinuxEntry(
                title=args.linux_title,
                path=args.linux_path,
                initrd=args.linux_initrd or None,
                dtb=args.linux_dtb or None,
                args=args.linux_args,
            ),
        )
        if args.output:
            _write_atomic(args.output, text)
        else:
            sys.stdout.write(text)
        return 0

    if args.cmd == "list":
        info = parse_unixnu_toml(args.config.read_text(encoding="utf-8"))
        allowed = None if args.installed is None else {s.strip().lower() for s in args.installed.split(",") if s.strip()}
        for sys_id in info["systems"]:
            if allowed is not None and sys_id not in allowed:
                continue
            mark = "*" if sys_id == info["default"] else " "
            print(f"{mark} {sys_id}")
        print(f"timeout={info['timeout']}")
        return 0

    if args.cmd == "default":
        updated = set_default_system(args.config.read_text(encoding="utf-8"), args.system)
        _write_atomic(args.config, updated)
        return 0

    if args.cmd == "debug":
        text = args.config.read_text(encoding="utf-8")
        if args.state == "status":
            print("on" if debug_channel(text) else "off")
        else:
            updated = set_debug_channel(text, args.state == "on")
            if updated != text:
                _write_atomic(args.config, updated)
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
