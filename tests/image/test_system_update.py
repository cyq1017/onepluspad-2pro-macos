#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The update of an installed system disk (image/system_disk.py): what it takes for the same disk."""
from pathlib import Path
import struct
import sys
import tempfile
import types
import unittest
import uuid

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'image'))
import system_disk  # noqa: E402

TOOLS = system_disk.volume_tools()


def superblock(role, volume_uuid, incompat):
    apsb = bytearray(system_disk.PAGE)
    struct.pack_into('<Q', apsb, TOOLS.APSB_INCOMPAT, incompat)
    struct.pack_into('<H', apsb, TOOLS.APSB_ROLE, role)
    apsb[TOOLS.APSB_UUID:TOOLS.APSB_UUID + 16] = volume_uuid.bytes
    return apsb


class KeptVolumes(unittest.TestCase):
    DATA = uuid.UUID('8748FE31-7E7F-4BFA-A7E2-7A4F5E14D0F6')

    def volumes(self, incompat):
        txn = types.SimpleNamespace(volumes=lambda: [(1, 0x404, 7, superblock(0x40, self.DATA, incompat))])
        return system_disk.volumes_of(txn, TOOLS)

    def test_a_data_volume_that_was_used_is_the_volume_that_was_installed(self):
        # apfs_raw.h: APFS_INCOMPAT_CASE_INSENSITIVE as mkapfs makes it; DATALESS_SNAPS and EXTENT_PREALLOC_FLAG with use.
        self.assertEqual(self.volumes(0x1 | 0x2 | 0x80), self.volumes(0x1))

    def test_a_feature_nobody_knows_is_refused(self):
        with self.assertRaisesRegex(ValueError, 'incompatible features 0x200'):
            self.volumes(0x201)


class StoreImageShortRead(unittest.TestCase):
    def test_intact_and_truncated_raw_chunks(self):
        pages = 1
        base = 1 + system_disk.bitmap_blocks(pages)
        payload = bytes(range(256)) * (system_disk.PAGE // 256)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'store.img'
            writer = system_disk.SparseWriter(path, base + pages)
            writer.put(base, payload)
            writer.close()
            store = system_disk.StoreImage(path, pages)
            try:
                self.assertEqual(store.pages(0, 1), payload)
            finally:
                store.handle.close()
            size = path.stat().st_size
            for cut in (1, system_disk.PAGE):
                with path.open('r+b') as handle:
                    handle.truncate(size - cut)
                store = system_disk.StoreImage(path, pages)
                try:
                    with self.assertRaisesRegex(OSError, 'short read'):
                        store.pages(0, 1)
                finally:
                    store.handle.close()


if __name__ == '__main__':
    unittest.main()
