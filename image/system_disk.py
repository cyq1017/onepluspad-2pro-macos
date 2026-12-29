# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The system disk: Apple's System volume and the Data volume in one APFS container, a volume group as on a Mac.

The disk is what the native block driver serves from the macOS partition. Like a Mac's internal disk it holds a GUID
partition table (512-byte sectors, the driver's block size) with the iBoot system container (Apple_APFS_ISC: the volumes that
launchd's mount phase looks for in a container of its own) and the main container. The main container
is Apple's OS image, grown in place to fill its partition, with the Data, Preboot and VM volumes added and the Data volume
in a group with Apple's System volume (image/apfs-tools/scripts/apfs-add-volumes.py): of the System volume only its group
UUID changes, as a restore leaves it.

The macOS partition holds the disk as a self-contained store (drivers/common/ramblock/PersistOverlay.h): block 0 the
header, then a presence bitmap with a bit per page of the disk, then page i at block 1 + bitmap blocks + i. A clear bit reads
as a zero page, so an installation writes the header, the bitmap and the pages that hold data, nothing else. It writes them in
two images, as the driver initialises a store: the first clears the header block and writes the bitmap and the pages, the second
writes only the header. An installation stopped before the second leaves no valid header, and the driver opens no store there.
"""
import bisect
from contextlib import contextmanager
import errno
import hashlib
import importlib.util
import os
from pathlib import Path
import stat
import struct
import sys
import tempfile
import uuid
import zlib

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from packed_ramdisk import data_ranges, logical_hash  # noqa: E402

PAGE = 4096
SECTOR = 512
MIB = 1 << 20
ISC_BYTES = 1024 * MIB
# The volumes of the iBoot system container by role (apfs-add-volumes.py ROLES), and the volumes it has room for, as many as a
# Mac's: mkapfs allows one per 512 MiB. launchd's first mount phase waits 30 s for each of iSCPreboot and Hardware it does not find.
ISC_VOLUMES, ISC_SLOTS = {'xART': 'X', 'Hardware': 'H', 'iSCPreboot': 'B'}, 4
APFS = uuid.UUID('7c3457ef-0000-11aa-aa11-00306543ecac')
APFS_ISC = uuid.UUID('69646961-6700-11aa-aa11-00306543ecac')
# The disk's own GUIDs are derived from these names, so the same inputs give the same bytes.
NAMESPACE = uuid.UUID('6a1b2c3d-4e5f-4061-8a72-93b4c5d6e7f8')
# Store header extension flags (PersistOverlay.h): every page of the disk is in the store, and the store is the system disk.
SELF_CONTAINED, SYSTEM = 1, 4


def store_pages(partition_bytes):
    """The pages of the largest disk whose store fits a partition of this size, in whole MiB."""
    blocks = partition_bytes // PAGE
    pages = blocks - 1 - -(-blocks // (8 * PAGE + 1))
    while 1 + -(-pages // (8 * PAGE)) + pages > blocks:
        pages -= 1
    return pages // (MIB // PAGE) * (MIB // PAGE)


def geometry(logical):
    """(first byte, bytes) of the iBoot system container and of the main container on a disk of LOGICAL bytes."""
    if logical % MIB or logical < 24 * 1024 * MIB:   # macOS 27.3 (26C62) with the default account fills 22.2 GiB
        raise ValueError('the system disk must be whole MiB and at least 24 GiB')
    isc = (MIB, ISC_BYTES)
    main = (MIB + ISC_BYTES, logical - MIB - ISC_BYTES - MIB)
    return isc, main


def _gpt_name(name):
    return name.encode('utf-16-le').ljust(72, b'\0')


def gpt(logical):
    """The protective MBR and both GPT copies of the disk: [(byte offset, bytes)]."""
    sectors = logical // SECTOR
    isc, main = geometry(logical)
    entries = bytearray(128 * 128)
    for index, (kind, name, (first, size)) in enumerate([(APFS_ISC, 'iBootSystemContainer', isc), (APFS, 'Container', main)]):
        struct.pack_into('<16s16sQQQ72s', entries, 128 * index, kind.bytes_le, uuid.uuid5(NAMESPACE, name).bytes_le,
                         first // SECTOR, (first + size) // SECTOR - 1, 0, _gpt_name(name))
    entries_crc = zlib.crc32(entries)

    def header(current, backup, table):
        block = bytearray(SECTOR)
        struct.pack_into('<8sIIIIQQQQ16sQIII', block, 0, b'EFI PART', 0x10000, 92, 0, 0, current, backup, 34, sectors - 34,
                         uuid.uuid5(NAMESPACE, 'disk').bytes_le, table, 128, 128, entries_crc)
        struct.pack_into('<I', block, 16, zlib.crc32(block[:92]))
        return bytes(block)

    mbr = bytearray(SECTOR)
    struct.pack_into('<8BII', mbr, 446, 0, 0, 2, 0, 0xee, 0xff, 0xff, 0xff, 1, min(sectors - 1, 0xffffffff))
    mbr[510:512] = b'\x55\xaa'
    return [(0, bytes(mbr)), (SECTOR, header(1, sectors - 1, 2)), (2 * SECTOR, bytes(entries)),
            ((sectors - 33) * SECTOR, bytes(entries)), ((sectors - 1) * SECTOR, header(sectors - 1, 1, sectors - 33))]


def size_of(path):
    """The bytes of a file or a block device."""
    with open(path, 'rb') as handle:
        return os.lseek(handle.fileno(), 0, os.SEEK_END)


def copy_into(source, disk, offset):
    """Copy the data regions of SOURCE into DISK at OFFSET; its holes stay holes (on a block device: are not written)."""
    size = Path(source).stat().st_size
    with open(source, 'rb') as src, open(disk, 'r+b') as dst:
        copy_range = getattr(os, 'copy_file_range', None) if stat.S_ISREG(os.fstat(dst.fileno()).st_mode) else None
        for start, end in data_ranges(src, size):
            done = start
            while done < end:
                if copy_range:
                    try:
                        done += copy_range(src.fileno(), dst.fileno(), end - done, done, offset + done)
                    except OSError as error:
                        if error.errno != errno.EXDEV:
                            raise
                        copy_range = None
                else:
                    done += os.pwrite(dst.fileno(), os.pread(src.fileno(), min(end - done, 4 * MIB), done), offset + done)


def volume_tools(mkapfs=None):
    """macOS-DroidVM's apfs-add-volumes.py, with the pinned mkapfs (which only adding a volume needs)."""
    spec = importlib.util.spec_from_file_location('apfs_add_volumes', HERE / 'apfs-tools/scripts/apfs-add-volumes.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if mkapfs:
        module.MKAPFS = Path(mkapfs)
    return module


def isc_container(tools, mkapfs, path, uuids):
    """The iBoot system container. mkapfs makes the first volume; its role is set in place."""
    with open(path, 'xb') as handle:
        handle.truncate(ISC_BYTES)
    tools.subprocess.run(['unshare', '-r', str(mkapfs), '-L', 'xART', '-u', uuids['xART'], str(path)], check=True,
                         stdout=tools.subprocess.DEVNULL)
    image = tools.Image(path)
    (_, _, block, apsb), = tools.Container(image).volumes()
    struct.pack_into('<H', apsb, tools.APSB_ROLE, tools.ROLES['X'])
    image.put(block, apsb)
    txn = tools.Transaction(tools.Blocks(image))
    complete_isc(tools, txn, uuids)
    txn.apply(image)


def isc_missing(tools, txn):
    """The volumes of ISC_VOLUMES that TXN's container lacks: [(name, role)]."""
    present = {struct.unpack_from('<H', apsb, tools.APSB_ROLE)[0] for _, _, _, apsb in txn.volumes()}
    return [(name, tools.ROLES[role]) for name, role in ISC_VOLUMES.items() if tools.ROLES[role] not in present]


def complete_isc(tools, txn, uuids):
    """Add the volumes of ISC_VOLUMES that TXN's container lacks. False when it has them all."""
    missing = [(name, role, False, uuids[name]) for name, role in isc_missing(tools, txn)]
    struct.pack_into('<I', txn.sb, tools.NX_MAX_FS, ISC_SLOTS)
    if missing:
        tools.put_volumes(txn, missing)
    return bool(missing)


def assemble(os_image, disk, logical, uuids, mkapfs, container=None, scratch=None):
    """Write the system disk DISK (LOGICAL bytes) from Apple's OS container OS_IMAGE: the partition table, the iBoot system
    container and the main container with its added volumes. UUIDS names the volumes' UUIDs. Returns the volume layout.

    An existing DISK (a block device) is written in place, with OS_IMAGE None when Apple's container is already at the main
    container's place; CONTAINER then is the bytes the main container grows to now, the rest of the disk not written until
    finish() grows it to its partition. SCRATCH: a directory for the iBoot system container while it is made."""
    isc, main = geometry(logical)
    tools = volume_tools(mkapfs)
    if not Path(disk).exists():
        with open(disk, 'xb') as handle:
            handle.truncate(logical)
    end = main[0] + container if container else logical
    with open(disk, 'r+b') as handle:
        for offset, data in gpt(logical):
            if offset < end:
                handle.seek(offset)
                handle.write(data)
    with tempfile.TemporaryDirectory(dir=scratch or Path(disk).parent) as folder:
        isc_path = Path(folder) / 'isc.img'
        isc_container(tools, mkapfs, isc_path, uuids)
        copy_into(isc_path, disk, isc[0])
    if os_image:
        copy_into(os_image, disk, main[0])
    image = tools.Image(disk, main[0], container or main[1])
    tools.add_volumes(image, [('Data', tools.ROLES['D'], False, uuids['Data']),
                              ('Preboot', tools.ROLES['B'], False, uuids['Preboot']),
                              ('VM', tools.ROLES['V'], False, uuids['VM'])], grow_to=container or main[1], group_with=0)
    image.map.flush()
    image.handle.close()
    return volumes(disk, mkapfs)


def gpt_pages(logical, start):
    """{page: its bytes} of the whole pages holding the partition table's parts from byte START on (zeros around them)."""
    pages = {}
    for offset, data in gpt(logical):
        if offset >= start:
            for at in range(offset, offset + len(data), SECTOR):
                pages.setdefault(at // PAGE, bytearray(PAGE))[at % PAGE:at % PAGE + SECTOR] = data[at - offset:at - offset + SECTOR]
    return pages


def write_metadata(fd, blocks):
    """Write one stage of an in-place assembly, on the disk before the next. BLOCKS maps each first page to whole pages."""
    for page, data in blocks.items():
        written = os.pwrite(fd, data, page * PAGE)
        if written != len(data):
            raise OSError(f'short write at page {page}: {written} of {len(data)} bytes')
    os.fsync(fd)


def finish(disk, mkapfs):
    """Grow the main container of a disk assemble() laid out smaller to its whole partition and write the end of the partition
    table. Returns the pages it wrote, each written whole."""
    logical = size_of(disk)
    _, main = geometry(logical)
    tools = volume_tools(mkapfs)
    image = tools.Image(disk, main[0], main[1])
    tools.grow.grow_container(image, main[1] // PAGE)
    image.map.flush()
    image.handle.close()
    written = {main[0] // PAGE + block for block in image.changed}
    pages = gpt_pages(logical, main[0] + main[1])
    with open(disk, 'r+b') as handle:
        write_metadata(handle.fileno(), pages)
    return written | set(pages)


def volumes(disk, mkapfs):
    """For each container of the disk, its window and its volumes: index (the Linux driver's vol=), name, role, UUID, group
    UUID and feature flags, read from the latest checkpoint."""
    tools = volume_tools(mkapfs)
    logical = size_of(disk)
    result = {}
    for name, (offset, size) in zip(('isc', 'main'), geometry(logical)):
        image = tools.Image(disk, offset, size)
        entries = []
        for index, _, _, apsb in tools.Container(image).volumes():
            role, = struct.unpack_from('<H', apsb, tools.APSB_ROLE)
            entries.append(dict(
                index=index, name=bytes(apsb[tools.APSB_NAME:tools.APSB_NAME + 256]).split(b'\0')[0].decode(), role=role,
                uuid=str(uuid.UUID(bytes=bytes(apsb[tools.APSB_UUID:tools.APSB_UUID + 16]))).upper(),
                group=str(uuid.UUID(bytes=bytes(apsb[tools.APSB_GROUP:tools.APSB_GROUP + 16]))).upper(),
                features=tools.u64(apsb, tools.APSB_FEATURES)))
        image.handle.close()
        result[name] = dict(offset=offset, size=size, volumes=entries)
    return result


def _crc(data):
    return zlib.crc32(bytes(data))


def store_header(pages, present):
    """The store's block 0: a version 1 header for the empty seed of this size, generation 1, with the extension saying the
    store is self-contained and is the system disk."""
    block = bytearray(PAGE)
    struct.pack_into('<8sIIQ32sI', block, 0, b'SHNGDATA', 1, 64, pages, bytes.fromhex(logical_hash(pages * PAGE, [])), 1)
    struct.pack_into('<I', block, 60, _crc(block[:60]))
    struct.pack_into('<8sIIQ', block, 64, b'SHNGEXT1', SELF_CONTAINED | SYSTEM, 0, present)
    struct.pack_into('<I', block, 124, _crc(block[:60] + block[64:124]))
    return bytes(block)


def present_pages(header):
    """The pages the store with this HEADER holds."""
    return struct.unpack_from('<Q', header, 80)[0]


def empty_seed(path, logical):
    """The packed RAM disk the boot bundle carries for the system disk: its size and no pages (the store holds every page)."""
    Path(path).write_bytes(struct.pack('<8sIIQQ', b'DBRDISK1', 1, PAGE, logical, 0))


SPARSE_MAGIC, RAW, DONT_CARE = 0xED26FF3A, 0xCAC1, 0xCAC3
RUN = 1024   # pages per RAW chunk (4 MiB)


def store_image(disk, destination, partition_bytes):
    """The Android sparse image that installs the store of DISK on a partition of PARTITION_BYTES, all but its header: a zero
    header block, the whole bitmap (its clear bits too, over whatever the partition held), and each page that holds data; the
    rest is left as it is. store_header_image writes the header after it. Returns (pages, present pages, SHA-256 of the store's
    header and bitmap)."""
    logical = Path(disk).stat().st_size
    pages = logical // PAGE
    bitmap_blocks = -(-pages // (8 * PAGE))
    blocks = partition_bytes // PAGE
    if logical % MIB or 1 + bitmap_blocks + pages > blocks:
        raise ValueError(f'a disk of {logical} bytes does not fit a store on {partition_bytes} bytes')
    zero = bytes(PAGE)
    bitmap = bytearray(bitmap_blocks * PAGE)
    chunks = 0
    first_page = 1 + bitmap_blocks
    with open(disk, 'rb') as src, open(destination, 'xb') as out:
        out.write(bytes(28))
        out.write(struct.pack('<HHII', RAW, 0, 1 + bitmap_blocks, 12 + (1 + bitmap_blocks) * PAGE))
        meta_at = out.tell()
        out.write(bytes((1 + bitmap_blocks) * PAGE))
        chunks += 1
        cursor = first_page   # the next partition block the image describes
        present = 0

        def skip_to(block):
            nonlocal chunks, cursor
            if block > cursor:
                out.write(struct.pack('<HHII', DONT_CARE, 0, block - cursor, 12))
                chunks += 1
                cursor = block

        def raw(index, run):
            nonlocal chunks, cursor, present
            skip_to(first_page + index)
            out.write(struct.pack('<HHII', RAW, 0, len(run), 12 + len(run) * PAGE))
            out.write(b''.join(run))
            chunks += 1
            cursor += len(run)
            present += len(run)
            for i in range(index, index + len(run)):
                bitmap[i >> 3] |= 1 << (i & 7)

        for start, end in data_ranges(src, logical):
            # Each range starts in a page after the last one written (the data ranges of a file on a 4 KiB block filesystem).
            if first_page + start // PAGE < cursor:
                raise ValueError(f'{disk}: data at byte {start} shares a page with the data before it')
            src.seek(start // PAGE * PAGE)
            index = start // PAGE
            run, run_start = [], None
            while index * PAGE < end:
                data = src.read(min(RUN * PAGE, -(-end // PAGE) * PAGE - index * PAGE))
                for at in range(0, len(data), PAGE):
                    page = data[at:at + PAGE]
                    if page != zero:
                        if run and (run_start + len(run) != index or len(run) == RUN):
                            raw(run_start, run)
                            run = []
                        if not run:
                            run_start = index
                        run.append(page)
                    index += 1
            if run:
                raw(run_start, run)
        skip_to(blocks)
        out.seek(meta_at + PAGE)
        out.write(bitmap)
        out.seek(0)
        out.write(struct.pack('<IHHHHIIII', SPARSE_MAGIC, 1, 0, 28, 12, PAGE, blocks, chunks, 0))
    return pages, present, hashlib.sha256(store_header(pages, present) + bytes(bitmap)).hexdigest()


def store_header_image(destination, partition_bytes, pages, present):
    """The Android sparse image written after store_image's: the store's header in block 0 and nothing else. It describes the
    whole partition (the rest DONT_CARE): given a shorter image, the bootloader writes zeros over the rest of the partition."""
    blocks = partition_bytes // PAGE
    if blocks < 2:
        raise ValueError(f'a partition of {partition_bytes} bytes holds no store')
    with open(destination, 'xb') as out:
        out.write(struct.pack('<IHHHHIIII', SPARSE_MAGIC, 1, 0, 28, 12, PAGE, blocks, 2, 0))
        out.write(struct.pack('<HHII', RAW, 0, 1, 12 + PAGE) + store_header(pages, present))
        out.write(struct.pack('<HHII', DONT_CARE, 0, blocks - 1, 12))


def bitmap_blocks(pages):
    return -(-pages // (8 * PAGE))


def main_window():
    """The first page of the main container on the disk (geometry: after the partition table's MiB and the iBoot system
    container)."""
    return (MIB + ISC_BYTES) // PAGE


class Store:
    """An installed store, read through READ(partition blocks) -> {block: bytes}: its header, its bitmap and so the disk's
    pages, of which a clear bit reads as zero (PersistOverlay.h). PAGES: the disk's pages; another size, or a store that is not a
    self-contained system disk, is refused."""

    def __init__(self, read, pages):
        self.read_blocks, self.pages = read, pages
        header = read([0])[0]
        magic, version, size, stored = struct.unpack_from('<8sIIQ', header)
        flags, = struct.unpack_from('<I', header, 72)
        if (magic, version, size) != (b'SHNGDATA', 1, 64) or header[64:72] != b'SHNGEXT1' or \
                struct.unpack_from('<I', header, 124)[0] != _crc(header[:60] + header[64:124]):
            raise ValueError('the macos partition holds no installed system disk')
        if stored != pages or flags & (SELF_CONTAINED | SYSTEM) != SELF_CONTAINED | SYSTEM:
            raise ValueError(f'the installed system disk has {stored} pages (flags {flags:#x}), this one {pages}: install anew')
        blocks = read(range(1, 1 + bitmap_blocks(pages)))
        self.bitmap = bytearray(b''.join(blocks[b] for b in range(1, 1 + bitmap_blocks(pages))))

    def has(self, page):
        return self.bitmap[page >> 3] >> (page & 7) & 1

    def block(self, page):
        """The partition block that holds page PAGE of the disk."""
        return 1 + bitmap_blocks(self.pages) + page

    def window(self, first):
        """The blocks of the container whose block 0 is page FIRST of the disk."""
        store = self

        class Window:
            def read(self, numbers):
                present = {n: store.block(first + n) for n in numbers if store.has(first + n)}
                data = store.read_blocks(sorted(set(present.values()))) if present else {}
                return {n: data[present[n]] if n in present else bytes(PAGE) for n in numbers}
        return Window()


class DiskWindow:
    """The blocks of the container whose block 0 is page FIRST of DISK (StoreImage, PlainDisk): read() by the batch, data() by
    the run."""

    def __init__(self, disk, first):
        self.disk, self.first = disk, first

    def read(self, numbers):
        return {n: self.disk.pages(self.first + n, 1) for n in numbers}

    def data(self, start, count):
        return self.disk.pages(self.first + start, count)


class PlainDisk:
    """The system disk whose page 0 is at byte OFFSET of the file or device PATH."""

    def __init__(self, path, offset):
        self.handle, self.offset = open(path, 'rb', buffering=0), offset

    def pages(self, page, count):
        data = os.pread(self.handle.fileno(), count * PAGE, self.offset + page * PAGE)
        if len(data) != count * PAGE:
            raise OSError(f'{self.handle.name}: short read at page {page} of the disk at {self.offset}')
        return data


class StoreImage:
    """The system disk held by an installation's store image (store_image) of a disk of PAGES pages: page i of the disk at
    partition block 1 + bitmap blocks + i; a page the image does not hold is zero."""

    def __init__(self, path, pages):
        self.base = 1 + bitmap_blocks(pages)
        self.handle = open(path, 'rb')
        magic, major, _, file_header, chunk_header, block, total, count, _ = struct.unpack('<IHHHHIIII', self.handle.read(28))
        if (magic, major, file_header, chunk_header, block) != (SPARSE_MAGIC, 1, 28, 12, PAGE):
            raise ValueError(f'{path}: not a store image')
        self.starts, self.chunks = [], []   # each RAW chunk: its first partition block; its blocks and file offset
        cursor, offset = 0, 28
        for _ in range(count):
            kind, _, blocks, size = struct.unpack('<HHII', self.handle.read(12))
            if kind == RAW:
                self.starts.append(cursor)
                self.chunks.append((blocks, offset + 12))
            elif kind != DONT_CARE:
                raise ValueError(f'{path}: chunk type {kind:#x} in a store image')
            offset += size
            self.handle.seek(offset)
            cursor += blocks

    def pages(self, page, count):
        """COUNT pages of the disk from page PAGE."""
        out = bytearray()
        block, end = self.base + page, self.base + page + count
        while block < end:
            i = bisect.bisect_right(self.starts, block) - 1
            if i >= 0 and block < self.starts[i] + self.chunks[i][0]:
                blocks, offset = self.chunks[i]
                n = min(end, self.starts[i] + blocks) - block
                self.handle.seek(offset + (block - self.starts[i]) * PAGE)
                data = self.handle.read(n * PAGE)
                if len(data) != n * PAGE:
                    raise OSError(f'{self.handle.name}: short read at block {block} of the store image')
                out += data
            else:
                n = min(end, self.starts[i + 1] if i + 1 < len(self.starts) else end) - block
                out += bytes(n * PAGE)
            block += n
        return bytes(out)


class SparseWriter:
    """An Android sparse image of a partition of BLOCKS blocks, written block by block in increasing order: RAW chunks of up to
    RUN blocks, DONT_CARE between and after them (the partition keeps what it holds there)."""

    def __init__(self, path, blocks):
        self.out, self.blocks = open(path, 'xb'), blocks
        self.out.write(bytes(28))
        self.cursor, self.chunks, self.run, self.run_start = 0, 0, [], None

    def _flush(self):
        if self.run:
            if self.run_start > self.cursor:
                self.out.write(struct.pack('<HHII', DONT_CARE, 0, self.run_start - self.cursor, 12))
                self.chunks += 1
            self.out.write(struct.pack('<HHII', RAW, 0, len(self.run), 12 + len(self.run) * PAGE))
            self.out.write(b''.join(self.run))
            self.chunks += 1
            self.cursor = self.run_start + len(self.run)
            self.run = []

    def put(self, block, data):
        if block < (self.run_start or 0) + len(self.run) or block >= self.blocks:
            raise ValueError(f'block {block} out of order in a sparse image')
        if self.run and (self.run_start + len(self.run) != block or len(self.run) == RUN):
            self._flush()
        if not self.run:
            self.run_start = block
        self.run.append(bytes(data))

    def close(self):
        self._flush()
        if self.cursor < self.blocks:
            self.out.write(struct.pack('<HHII', DONT_CARE, 0, self.blocks - self.cursor, 12))
            self.chunks += 1
        self.out.seek(0)
        self.out.write(struct.pack('<IHHHHIIII', SPARSE_MAGIC, 1, 0, 28, 12, PAGE, self.blocks, self.chunks, 0))
        self.out.close()


class StoreUpdate:
    """What writes a committed transaction of the container at page FIRST of the disk into STORE (Store), in the order of STEPS,
    which is the store's (PersistOverlay.h: a bit never names a page not yet written): 'pages', every page the transaction
    writes; 'bitmap', the bitmap blocks that mark them present; 'commit', the checkpoint superblock, which commits the
    transaction; 'copy', block 0's copy of it. Every page of the first step is free in the container, which stays as it was
    until 'commit' is written. WRITES, COMMIT: {container block: data}; COPIES: [(source, start, target, count)]. CHECK: the
    partition blocks of the metadata pages and bitmap blocks written before the commit, and the SHA-256 of their contents in
    block order, to read back before committing."""
    STEPS = ('pages', 'bitmap', 'commit', 'copy')

    def __init__(self, store, first, writes, copies, commit):
        self.store, self.first, self.commit = store, first, commit
        before = bytes(store.bitmap)
        # a commit page not yet in the store is written as zeros first: what the partition holds there is no superblock of ours
        metadata = {**writes, **{b: bytes(PAGE) for b in commit if not store.has(first + b)}}
        self.segments = sorted([(b, 1, None, d) for b, d in metadata.items()] + [(t, n, s, start) for s, start, t, n in copies],
                               key=lambda segment: segment[0])
        self.pages = sum(count for _, count, _, _ in self.segments)
        for target, count, _, _ in self.segments:
            for page in range(first + target, first + target + count):
                store.bitmap[page >> 3] |= 1 << (page & 7)
        self.bitmap = {1 + i: bytes(store.bitmap[i * PAGE:(i + 1) * PAGE]) for i in range(len(before) // PAGE)
                       if before[i * PAGE:(i + 1) * PAGE] != store.bitmap[i * PAGE:(i + 1) * PAGE]}
        check = {**self.bitmap, **{store.block(first + b): data for b, data in metadata.items()}}
        self.check = sorted(check), hashlib.sha256(b''.join(check[block] for block in sorted(check))).hexdigest()

    def blocks(self, step):
        """What STEP writes: (first partition block, data of up to RUN blocks), in block order."""
        if step == 'pages':
            for target, count, source, data in self.segments:
                for at in range(0, count, RUN):
                    yield (self.store.block(self.first + target + at),
                           data if source is None else source.data(data + at, min(RUN, count - at)))
        elif step == 'bitmap':
            yield from sorted(self.bitmap.items())
        else:
            for block, data in self.commit.items():
                if (step == 'copy') == (block == 0):
                    yield self.store.block(self.first + block), data

    def image(self, step, path, partition_bytes):
        """The Android sparse image PATH of what STEP writes, for a partition of PARTITION_BYTES."""
        image = SparseWriter(path, partition_bytes // PAGE)
        for block, data in self.blocks(step):
            for k in range(0, len(data), PAGE):
                image.put(block + k // PAGE, data[k:k + PAGE])
        image.close()


# The volumes a system update replaces, by their slot in the main container (build_volumes.VOLUME): the System and Preboot
# volumes. The Data and VM volumes, and any volume macOS added (its Update volume), stay as they are.
SYSTEM_SLOTS = {0: 0x1, 2: 0x10}
# The incompatible features of a volume that are known: linux-apfs-rw's APFS_SUPPORTED_INCOMPAT_MASK (apfs_raw.h). macOS turns
# some on as a volume is used (dataless snapshots, preallocated extents), so an installed volume has others than a new one.
KNOWN_INCOMPAT = 0x1ff


def system_volumes(record):
    """{slot: UUID text} of the volumes a system update replaces, in RECORD, what the build wrote of a system disk (disk.json)."""
    return {v['index']: v['uuid'] for v in record.get('main', {}).get('volumes', []) if v['index'] in SYSTEM_SLOTS}


def volumes_of(txn, tools):
    """{slot: (role, UUID text)} of the volumes of a container's latest checkpoint; one with an incompatible feature that is not
    known is refused."""
    result = {}
    for index, _, _, apsb in txn.volumes():
        if unknown := tools.u64(apsb, tools.APSB_INCOMPAT) & ~KNOWN_INCOMPAT:
            raise ValueError(f'volume {index} of the system disk has incompatible features {unknown:#x}, which this '
                             'version does not know; nothing was written')
        role, = struct.unpack_from('<H', apsb, tools.APSB_ROLE)
        result[index] = (role, str(uuid.UUID(bytes=bytes(apsb[tools.APSB_UUID:tools.APSB_UUID + 16]))).upper())
    return result


class SystemUpdate:
    """The installed system disk, read from its store on the macos partition through READ(partition blocks) -> {block: bytes},
    a disk of PAGES pages, and the system disk to update it to: RECORD what the build wrote of it (disk.json) and DISK the disk
    itself (StoreImage, PlainDisk), each None where there is none. The layout is checked: the store's size and kind, and the
    System and Preboot volumes where an update puts them.
    HELD: the runs (first partition block, blocks) of free blocks DISK is read from, when it lies in the installed one's."""

    def __init__(self, read, pages, record=None, disk=None, held=()):
        with self.refusal():
            self.tools = volume_tools()
            self.store = Store(read, pages)
            self.first = main_window()
            self.live = self.store.window(self.first)
            self.disk = disk and DiskWindow(disk, self.first)
            base = self.store.block(self.first)
            self.held = sorted((first - base, blocks) for first, blocks in held)
            installed = self.tools.Transaction(self.live)
            self.xid = installed.old_xid
            self.installed = volumes_of(installed, self.tools)
            # apfs_modified_by: the programs that last wrote each volume, newest first
            self.writers = {index: [bytes(apsb[at:at + 32]).split(b'\0')[0].decode(errors='replace')
                                    for at in range(320, 704, 48) if apsb[at]] for index, _, _, apsb in installed.volumes()}
        self.new = record and {v['index']: (v['role'], v['uuid']) for v in record['main']['volumes']}
        if any(self.installed.get(slot, (None,))[0] != role for slot, role in SYSTEM_SLOTS.items()):
            raise ValueError(f'the installed system disk has no System and Preboot volume in slots {sorted(SYSTEM_SLOTS)}: '
                             'install anew')

    @staticmethod
    @contextmanager
    def refusal():
        """What apfs-add-volumes.py refuses is a refusal of this update."""
        try:
            yield
        except SystemExit as refusal:
            raise ValueError(f'{refusal}; nothing of this change was written to the system disk') from None

    def system(self, volumes):
        return {slot: volumes[slot][1] for slot in SYSTEM_SLOTS}

    def differs(self):
        """The bundle's System and Preboot volumes are not the installed ones (by their UUIDs: Apple's System volume has its own
        for each macOS build)."""
        return self.new is not None and self.system(self.installed) != self.system(self.new)

    def free_runs(self):
        """The runs of free blocks of the installed container, [(first partition block, blocks)] in block order. Refused when the
        installed volumes cannot be replaced at all."""
        with self.refusal():
            txn = self.tools.Transaction(self.live)
            self.tools.replaceable(txn, SYSTEM_SLOTS)
            return [(self.store.block(self.first + start), count) for start, count in txn.free_runs()]

    def set_aside(self, sizes):
        """A run of free blocks for each of SIZES (bytes), the last ones that hold them: [(first partition block, blocks)], None
        when there are none."""
        free, found = self.free_runs(), []
        for size in sizes:
            blocks = -(-size // PAGE)
            index = next((i for i in reversed(range(len(free))) if free[i][1] >= blocks), None)
            if index is None:
                return None
            start, count = free[index]
            free[index] = start, count - blocks
            found.append((start + count - blocks, blocks))
        return found

    def replace(self):
        """Put the bundle's System and Preboot volumes in place of the installed ones; the rest of the disk stays (the Data volume
        and its blocks, the other volumes, the partition table, the iBoot system container). Returns what it frees and writes,
        and the StoreUpdate that writes it."""
        with self.refusal():
            sources = {index: self.tools.Volume(self.disk, block, apsb, files=True)
                       for index, _, block, apsb in self.tools.Transaction(self.disk).volumes() if index in SYSTEM_SLOTS}
            txn = self.tools.replace_volumes(self.live, sources, self.held)
            writes, commit = txn.commit()
        return dict(installed=self.system(self.installed), new=self.system(self.new), xid=(txn.old_xid, txn.xid),
                    preboot_writers=self.writers[2],
                    metadata_blocks=len(writes), data_blocks=sum(count for _, _, _, count in txn.copies),
                    freed_blocks=sum(count for _, count in txn.freed)), StoreUpdate(self.store, self.first, writes, txn.copies, commit)

    def isc_missing(self):
        """The names of the volumes the installed iBoot system container lacks."""
        with self.refusal():
            return [name for name, _ in isc_missing(self.tools, self.tools.Transaction(self.store.window(MIB // PAGE)))]

    def complete_isc(self, mkapfs, uuids):
        """The StoreUpdate that adds to the installed iBoot system container the volumes it lacks; None when it has them all."""
        first = MIB // PAGE
        with self.refusal():
            tools = volume_tools(mkapfs)
            txn = tools.Transaction(self.store.window(first))
            if not complete_isc(tools, txn, uuids):
                return None
            writes, commit = txn.commit()
        return StoreUpdate(self.store, first, writes, txn.copies, commit)
