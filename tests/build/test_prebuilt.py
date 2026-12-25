#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline tests for prebuilt release packing, compliance gating, hydration, and preflight."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import shutil
import struct
import subprocess
import sys
import tarfile
import tempfile
import tomllib
import unittest
from unittest.mock import patch

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'image'))


def _minimal_clean_arm64_macho():
    """Minimal valid 64-bit ARM64 MH_EXECUTE Mach-O with one clean __TEXT segment."""
    sect = struct.pack('<16s16sQQIIIIIIII', b'__text', b'__TEXT', 0xfffffe0007004000, 16, 4096, 2, 0, 0, 0, 0, 0, 0)
    seg = struct.pack('<II16sQQQQiiii', 0x19, 72 + 80, b'__TEXT', 0xfffffe0007004000, 0x4000, 0, 0x4000, 5, 5, 1, 0)
    hdr = struct.pack('<8I', 0xfeedfacf, 0x0100000c, 2, 2, 1, len(seg) + len(sect), 0, 0)
    return hdr + seg + sect + b'\0' * 128


def _populate_synthetic_output(output, build):
    """Create a complete synthetic build output tree covering every Tier A & Tier B item."""
    prebuilt = runpy.run_path(str(REPO / 'tools/build-support/prebuilt.py'))
    utilities = runpy.run_path(str(REPO / 'tools/build-support/utilities.py'))
    wifi = runpy.run_path(str(REPO / 'tools/build-support/wifi.py'))
    rotate = runpy.run_path(str(REPO / 'tools/build-support/rotate.py'))
    collection = runpy.run_path(str(REPO / 'tools/build-support/collection.py'))

    # Boot artifacts
    for rel, content in (
        ('stage0.bin', b'STAGE0' * 16),
        ('erhai-esp.fd', b'UEFIFD' * 16),
        ('UniXNU.efi', b'MZUNIXNU' * 16),
        ('Ext4Dxe.efi', b'MZEXT4' * 16),
        ('ram-installer/installer.img', b'INST' * 16 + b'AVBf' + b'\0' * 60),
        ('ram-installer/build.json', b'{"ok": true}\n'),
        ('boot-inputs/erhai-abl.dtb', b'FDT' * 16),
        ('boot-inputs/esp-shim.bin', b'SHIM' * 16),
        ('boot-inputs/erhai-hw.dtb', b'FDT' * 16),
        ('boot-inputs/.parts-version', build['boot_parts_version']().encode()),
    ):
        p = output / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(content)

    # Graphics artifacts
    for rel, content, mode in (
        ('graphics/TurnipMetal.bundle/Contents/Info.plist', b'<plist/>', 0o644),
        ('graphics/TurnipMetal.bundle/Contents/MacOS/TurnipMetal', b'METAL', 0o755),
        ('graphics/TurnipMetal.bundle/Contents/Resources/libAdrenoCompiler.dylib', b'COMPILER', 0o755),
        ('graphics/TurnipMetal.bundle/Contents/Resources/compiler.identity', b'IDENTITY', 0o644),
        ('graphics/adreno-firmware', b'FWLOADER', 0o755),
        ('graphics/erhai-metal-probe', b'PROBE', 0o755),
    ):
        p = output / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(content)
        p.chmod(mode)

    # Utilities (including DEV_BINARIES in output; pack() must strip DEV_BINARIES!)
    for rel in utilities['REQUIRED']:
        p = output / 'utilities/install' / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(f'util:{rel}'.encode())
        p.chmod(0o755 if rel in (*utilities['BINARIES'], *utilities['DEV_BINARIES']) else 0o644)

    # Wi-Fi (including WCN7860 vendor firmware in output; pack() must exclude Library/Firmware/!)
    wifi_root = output / 'wifi/install'
    for path, mode in wifi['install_entries'](wifi_root):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(f'wifi:{path.name}'.encode())
        path.chmod(mode)

    # Rotate
    rot_root = output / 'rotate/install'
    for path, mode in rotate['install_entries'](rot_root):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(f'rot:{path.name}'.encode())
        path.chmod(mode)

    # Kernel + 33 unlinked persistent kexts
    kmacho = output / 'builder/out/k27/kernel.macho'
    kmacho.parent.mkdir(parents=True, exist_ok=True)
    kmacho.write_bytes(_minimal_clean_arm64_macho())
    for mod in collection['MODULES']:
        prefix = 'persistent-kexts' if mod == 'NativeUfs' else 'native-kexts'
        mod_dir = output / prefix / mod
        mod_dir.mkdir(parents=True, exist_ok=True)
        obj = mod_dir / f'{mod}.o'
        obj.write_bytes(b'\xcf\xfa\xed\xfe' + mod.encode())
        (mod_dir / 'objects.json').write_text(json.dumps([f'/build/{prefix}/{mod}/{mod}.o']) + '\n')
        spec = {'name': mod, 'bundle': f'org.erhai.driver.{mod}', 'objects': f'/build/{prefix}/{mod}/objects.json'}
        (output / prefix / f'{mod}.json').write_text(json.dumps(spec) + '\n')
    (output / 'native-kexts/Sm8750UsbHostStackA2.json').write_text('{"name":"Sm8750UsbHostStackA2","bundle":"org.erhai.driver.Sm8750UsbHostStackA2"}\n')

    # Host APFS tools
    identity = prebuilt['_host_tools_identity']()
    ht = output / 'prebuilt-host-tools'
    ht.mkdir(parents=True, exist_ok=True)
    ko_name = f"apfs-{identity['guest_release']}.ko"
    files = {}
    for name, mode in (('mkapfs', 0o755), ('apfsck', 0o755), ('macho-inventory', 0o755), (ko_name, 0o644)):
        p = ht / name
        p.write_bytes(f'ELF:{name}'.encode())
        p.chmod(mode)
        files[name] = hashlib.sha256(p.read_bytes()).hexdigest()
    (ht / 'host-tools.json').write_text(json.dumps(dict(identity, files=files), indent=2, sort_keys=True) + '\n')


class PrebuiltTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.build = runpy.run_path(str(REPO / 'tools/build'))
        cls.prebuilt = runpy.run_path(str(REPO / 'tools/build-support/prebuilt.py'))

    def _pack_fresh(self, root):
        src_out = root / 'src-out'
        inputs = root / 'inputs'
        dist = root / 'dist'
        src_out.mkdir()
        inputs.mkdir()
        _populate_synthetic_output(src_out, self.build)
        self.prebuilt['pack'](src_out, inputs, dist, self.build, build_missing=False)
        return src_out, inputs, dist

    def test_pack_verify_and_hydrate_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            src_out, inputs, dist = self._pack_fresh(root)
            manifest = self.prebuilt['verify_clean_prebuilt'](dist)
            self.assertEqual(manifest['version'], (REPO / 'VERSION').read_text().strip())

            # Hydrate into a brand-new output directory (zero Xcode, zero sources).
            hydrated = root / 'hydrated-out'
            host_tools = self.prebuilt['hydrate'](str(dist), inputs, hydrated, self.build)
            self.assertEqual(host_tools, hydrated / 'prebuilt-host-tools')

            # The installation environment is a release asset of its own, listed with the archives' digests.
            boot = tarfile.open(fileobj=__import__('io').BytesIO(subprocess.run(
                ['zstd', '-dc', dist / self.prebuilt['ARCHIVE_NAMES']['boot']], check=True, capture_output=True).stdout))
            self.assertNotIn('ram-installer/installer.img', boot.getnames())
            sums = (dist / self.prebuilt['SUMS_NAME']).read_text()
            self.assertIn(f"{hashlib.sha256((dist / 'installer.img').read_bytes()).hexdigest()}  installer.img\n", sums)
            self.assertEqual((hydrated / 'ram-installer/installer.img').read_bytes(), (src_out / 'ram-installer/installer.img').read_bytes())

            # Verify release utilities are present while DEV_BINARIES were stripped!
            utilities = runpy.run_path(str(REPO / 'tools/build-support/utilities.py'))
            for rel in utilities['REQUIRED_RELEASE']:
                self.assertTrue((hydrated / 'utilities/install' / rel).is_file(), f'missing {rel}')
            for rel in utilities['DEV_BINARIES']:
                self.assertFalse((hydrated / 'utilities/install' / rel).exists(), f'dev probe leaked: {rel}')

            # Verify WCN7860 firmware was merged locally from git clone (NOT from tarball) and verified.
            wifi = runpy.run_path(str(REPO / 'tools/build-support/wifi.py'))
            for fw in wifi['board']()['CONFIG']['wifi']['firmware']:
                merged = hydrated / 'wifi/install/Library/Firmware/WCN7860' / fw['name']
                self.assertTrue(merged.is_file())
                self.assertEqual(hashlib.sha256(merged.read_bytes()).hexdigest(), fw['sha256'])

            # Verify build stamps satisfy reuse checks without recompiling anything.
            self.assertEqual((hydrated / 'builder/out/k27/kernel.inputs.sha256').read_text(), self.build['kernel_version']())
            self.assertEqual((hydrated / 'erhai-esp.inputs.sha256').read_text(), self.build['firmware_version'](True))
            self.assertEqual((hydrated / '.stage0-version').read_text(), self.build['stage0_version']())
            self.assertEqual((hydrated / 'boot-inputs/.parts-version').read_text(), self.build['boot_parts_version']())
            self.assertEqual(self.build['boot_parts'](hydrated, inputs),
                             [hydrated / 'boot-inputs/esp-shim.bin', hydrated / 'boot-inputs/erhai-hw.dtb'])
            self.assertEqual((hydrated / 'graphics.inputs.sha256').read_text(),
                             f"{self.build['graphics_versions']()['graphics']}\nprebuilt")

            # Verify repeat hydrate is an idempotent no-op.
            self.assertEqual(self.prebuilt['hydrate'](str(dist), inputs, hydrated, self.build), host_tools)

            # Verify apfs_vm.Tools and trust_gate.prepare_scanner honor APFS_PREBUILT_DIR and reject tampering.
            import apfs_vm
            import trust_gate
            with patch.dict(os.environ, {'APFS_PREBUILT_DIR': str(host_tools)}):
                tools = apfs_vm.Tools(root / 'vm-work')
                self.assertEqual(tools.mkapfs(), host_tools / 'mkapfs')
                self.assertEqual(tools.apfsck(), host_tools / 'apfsck')
                self.assertEqual(tools.module(), host_tools / f'apfs-{tools.release}.ko')
                self.assertEqual(trust_gate.prepare_scanner(root / 'scan-work'), host_tools / 'macho-inventory')
                # Tampering with a prebuilt binary must fail immediately!
                (host_tools / 'mkapfs').write_bytes(b'CORRUPTED')
                with self.assertRaises(apfs_vm.Failed):
                    apfs_vm.Tools(root / 'vm-work2').mkapfs()

    def _inject_and_rehash(self, dist, role, extra_name, extra_bytes):
        filename = self.prebuilt['ARCHIVE_NAMES'][role]
        zst_path = dist / filename
        with tempfile.TemporaryDirectory(dir=dist) as tmp:
            t = Path(tmp)
            tar_in = t / 'in.tar'
            tar_out = t / 'out.tar'
            self.prebuilt['_zstd']('-d', '-f', zst_path, '-o', tar_in)
            with tarfile.open(tar_in, 'r') as src, tarfile.open(tar_out, 'w') as dst:
                for member in src.getmembers():
                    if member.name == extra_name:
                        continue
                    data = src.extractfile(member) if member.isfile() else None
                    dst.addfile(member, data)
                info = tarfile.TarInfo(extra_name)
                info.size = len(extra_bytes)
                info.mode = 0o644
                dst.addfile(info, __import__('io').BytesIO(extra_bytes))
            self.prebuilt['_zstd']('-1', '-f', tar_out, '-o', zst_path)
        manifest = json.loads((dist / self.prebuilt['MANIFEST_NAME']).read_text())
        manifest['archives'][role]['bytes'] = zst_path.stat().st_size
        manifest['archives'][role]['sha256'] = self.prebuilt['sha256_file'](zst_path)
        (dist / self.prebuilt['MANIFEST_NAME']).write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n')
        sums = [f'{self.prebuilt["sha256_file"](dist / n)}  {n}\n'
                for n in sorted([self.prebuilt['MANIFEST_NAME'], *self.prebuilt['ARCHIVE_NAMES'].values(),
                                     self.prebuilt['INSTALLER_NAME']])]
        (dist / self.prebuilt['SUMS_NAME']).write_text(''.join(sums))

    def test_compliance_gate_rejects_every_forbidden_class(self):
        cases = [
            ('kernel', 'kernelcollection-persistent.bin', b'KC'),
            ('boot', 'BOOT.BIN', b'PAYLOAD'),
            ('boot', 'disk.sparse', b'DISK'),
            ('boot', 'apple.trustcache', b'TC'),
            ('userland', 'utilities/install/usr/local/bin/erhai-bt-probe', b'DEV'),
            ('userland', 'utilities/install/usr/local/bin/erhai-abi-probe', b'DEV'),
            ('userland', 'wifi/install/Library/Firmware/WCN7860/amss.bin', b'VENDOR'),
            ('kernel', 'native-kexts/include/IOMobileFramebufferABI.h', b'APPLE'),
            ('kernel', 'driver-inputs/desktop_collection.bin', b'APPLE'),
            ('boot', 'erhai-sensors.pack', b'CAL'),
            ('boot', 'IDENTITY.BIN', b'ID'),
            ('kernel', 'MacOSX26.1.sdk/SDKSettings.json', b'{}'),
            ('kernel', 'Kernel_Debug_Kit_26.5.2.dmg', b'DMG'),
            ('boot', '../escape.bin', b'BAD'),
            ('host_tools', 'leak.bin', b'\x7fELF' + f'{Path.home()}/secret/src.c\0'.encode()),
            ('host_tools', 'leak-macos.bin', b'\x7fELF/Users/builder/secret/src.c\x00'),
        ]
        for role, bad_name, payload in cases:
            with self.subTest(role=role, bad_name=bad_name), tempfile.TemporaryDirectory() as tmp:
                _, _, dist = self._pack_fresh(Path(tmp))
                self._inject_and_rehash(dist, role, bad_name, payload)
                with self.assertRaisesRegex(ValueError, 'compliance gate failed'):
                    self.prebuilt['verify_clean_prebuilt'](dist)

    def test_compliance_gate_rejects_apple_pgo_runtime_in_kernel_macho(self):
        with tempfile.TemporaryDirectory() as tmp:
            _, _, dist = self._pack_fresh(Path(tmp))
            # Inject an Apple compiler-rt __llvm_prf_data section into kernel.macho.
            sect = struct.pack('<16s16sQQIIIIIIII', b'__llvm_prf_data', b'__DATA', 0xfffffe0007004000, 16, 4096, 2, 0, 0, 0, 0, 0, 0)
            seg = struct.pack('<II16sQQQQiiii', 0x19, 72 + 80, b'__DATA', 0xfffffe0007004000, 0x4000, 0, 0x4000, 3, 3, 1, 0)
            hdr = struct.pack('<8I', 0xfeedfacf, 0x0100000c, 2, 2, 1, len(seg) + len(sect), 0, 0)
            tainted = hdr + seg + sect + b'\0' * 128
            self._inject_and_rehash(dist, 'kernel', 'builder/out/k27/kernel.macho', tainted)
            with self.assertRaisesRegex(ValueError, '__llvm_prf_data'):
                self.prebuilt['verify_clean_prebuilt'](dist)

    def test_hydrate_rejects_mismatched_manifest(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            _, inputs, dist = self._pack_fresh(root)
            manifest_path = dist / self.prebuilt['MANIFEST_NAME']
            manifest = json.loads(manifest_path.read_text())
            manifest['components']['kernel'] = '0' * 64
            manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n')
            sums = [f'{self.prebuilt["sha256_file"](dist / n)}  {n}\n'
                    for n in sorted([self.prebuilt['MANIFEST_NAME'], *self.prebuilt['ARCHIVE_NAMES'].values(),
                                     self.prebuilt['INSTALLER_NAME']])]
            (dist / self.prebuilt['SUMS_NAME']).write_text(''.join(sums))
            with self.assertRaisesRegex(ValueError, 'does not match this repository checkout'):
                self.prebuilt['hydrate'](str(dist), inputs, root / 'out', self.build)

    def test_preflight_prebuilt_mode_skips_xcode_kdk_compilers_and_docker(self):
        preflight = runpy.run_path(str(REPO / 'tools/build-support/preflight.py'))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out, inputs = root / 'out', root / 'inputs'
            out.mkdir()
            inputs.mkdir()
            # Prebuilt preflight must NOT ask for Xcode, KDK, gcc-13, make, cc, git, patch, libelf or Docker.
            absent = ('git', 'patch', 'make', 'cc', 'gcc-13', 'docker')
            with patch.object(shutil, 'which', side_effect=lambda cmd: None if cmd in absent else f'/usr/bin/{cmd}'), \
                 patch('subprocess.run', side_effect=lambda cmd, **kw: subprocess.CompletedProcess(cmd, 0, stdout='GNU tar\nstatically linked\n/var/lib/docker\n', stderr='')), \
                 patch('os.access', return_value=True), \
                 patch('os.statvfs', return_value=os.statvfs_result((4096, 4096, 100 << 20, 50 << 20, 50 << 20, 0, 0, 0, 0, 255))):
                problems = preflight['check'](out, inputs, self.build['PIN'], self.build['digest'], prebuilt=True)
            joined = '\n'.join(problems)
            for forbidden in ('Xcode', 'Kernel_Debug_Kit', 'gcc-13', 'libelf', 'make', 'libc6-dev', 'docker', 'Docker'):
                self.assertNotIn(forbidden, joined)

    def test_cli_rejects_prebuilt_with_development_or_from_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            out, inputs = Path(tmp) / 'out', Path(tmp) / 'inputs'
            for extra in (['--prebuilt', 'auto', '--development'], ['--prebuilt', 'auto', '--from-source']):
                res = subprocess.run(
                    [sys.executable, REPO / 'tools/build', 'bundle', '--inputs', inputs, '--output', out,
                     '--layout', 'macos', *extra],
                    capture_output=True, text=True,
                )
                self.assertNotEqual(res.returncode, 0)


if __name__ == '__main__':
    unittest.main()
