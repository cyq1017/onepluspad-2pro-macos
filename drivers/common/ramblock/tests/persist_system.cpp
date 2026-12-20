// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan tests of the system disk store (PersistOverlay.h kSystem): the store the installer writes (its header made by
// image/system_disk.py store_header, read from argv[1], with the empty seed's digest in argv[2]) is resumed with that empty seed,
// and a seed change leaves every byte of the window as it was. An empty seed never makes a store of its own.
// The two images an installation flashes (store_image, then store_header_image; argv[3] the disk, argv[4] and argv[5] the images)
// are applied as the bootloader does: with only the first, over a blank window or an earlier store, no store is opened and
// nothing written; with both, the disk's pages are the store's and no earlier page comes back.
#include "../PersistOverlay.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

struct Device {
  std::vector<uint8_t> blocks;
  unsigned writes = 0, syncs = 0;
  explicit Device (uint64_t count) : blocks (count * persist::kBlock) {}
  bool read (uint64_t block, uint32_t count, void *dst)
  {
    if ((block + count) * persist::kBlock > blocks.size ()) return false;
    memcpy (dst, blocks.data () + block * persist::kBlock, count * persist::kBlock);
    return true;
  }
  bool write (uint64_t block, uint32_t count, const void *src)
  {
    ++writes;
    if ((block + count) * persist::kBlock > blocks.size ()) return false;
    memcpy (blocks.data () + block * persist::kBlock, src, count * persist::kBlock);
    return true;
  }
  bool sync () { ++syncs; return true; }
};

std::vector<uint8_t> readFile (const char *path)
{
  std::vector<uint8_t> data;
  FILE *f = fopen (path, "rb");
  assert (f);
  uint8_t buffer[4096];
  size_t n;
  while ((n = fread (buffer, 1, sizeof buffer, f)) > 0) data.insert (data.end (), buffer, buffer + n);
  fclose (f);
  return data;
}

int hexNibble (uint8_t c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool hexDigest (const std::vector<uint8_t> &text, uint8_t out[32])
{
  if (text.size () < 64) return false;
  for (int i = 0; i < 32; ++i) {
    const int hi = hexNibble (text[2 * i]);
    const int lo = hexNibble (text[2 * i + 1]);
    if (hi < 0 || lo < 0) return false;
    out[i] = uint8_t ((hi << 4) | lo);
  }
  return true;
}

void testHexDigest ()
{
  const char *sample = "0123456789abcdefFEDCBA9876543210"
                       "00112233445566778899aabbccddeeff";
  std::vector<uint8_t> exact (reinterpret_cast<const uint8_t *> (sample),
                              reinterpret_cast<const uint8_t *> (sample) + 64);
  uint8_t out[32] = {};
  assert (hexDigest (exact, out));
  const uint8_t want[32] = {
    0x01, 0x23, 0x45, 0x67, 0x89, 0xab, 0xcd, 0xef,
    0xfe, 0xdc, 0xba, 0x98, 0x76, 0x54, 0x32, 0x10,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
    0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff,
  };
  assert (!memcmp (out, want, sizeof want));
  std::vector<uint8_t> shortText (exact.begin (), exact.begin () + 63);
  assert (!hexDigest (shortText, out));
  std::vector<uint8_t> badLetter = exact;
  badLetter[63] = 'g';
  assert (!hexDigest (badLetter, out));
  std::vector<uint8_t> badSpace = exact;
  badSpace[0] = ' ';
  assert (!hexDigest (badSpace, out));
}

struct Case {
  uint64_t pages;
  std::vector<uint8_t> header;
  uint8_t empty[32];
};

// A system store as the installer writes it: the header, every page present (bitmap all ones), each page tagged with its index.
Device systemStore (const Case &c)
{
  Device d (persist::windowBlocks (c.pages));
  memcpy (d.blocks.data (), c.header.data (), persist::kBlock);
  for (uint64_t i = 0; i < c.pages; ++i) {
    d.blocks[persist::kBlock + i / 8] |= uint8_t (1u << (i & 7));
    memset (d.blocks.data () + persist::pageBlock (c.pages, i) * persist::kBlock, int (0x40 + i), persist::kBlock);
  }
  return d;
}

persist::Open openWith (Device &d, persist::Overlay &o, std::vector<uint8_t> &bits, uint64_t pages, const uint8_t seed[32],
                        bool systemSeed, bool ro = false)
{
  bits.assign (persist::bitmapBlocks (pages) * persist::kBlock, 0);
  d.writes = d.syncs = 0;
  return o.open (d, pages, seed, ro, bits.data (), systemSeed);
}

void testHeaderFromTheBuild (const Case &c)
{
  persist::HeaderInfo info;
  assert (persist::parseHeader (c.header.data (), &info) == 0);
  assert (info.pages == c.pages);
  assert (info.flags == (persist::kSelfContained | persist::kSystem));
  assert (!memcmp (info.seed, c.empty, 32));
  assert (info.flattened == c.pages);
  uint64_t generation = 0;
  assert (persist::checkHeader (c.header.data (), c.pages, c.empty, &generation) == 0 && generation == 1);
}

void testResumedWithItsEmptySeed (const Case &c)
{
  Device d = systemStore (c);
  const std::vector<uint8_t> before = d.blocks;
  persist::Overlay o;
  std::vector<uint8_t> bits;
  assert (openWith (d, o, bits, c.pages, c.empty, true) == persist::Open::Resumed);
  assert (o.selfContained && o.system && o.sameSeed && o.present == c.pages);
  assert (d.writes == 0 && d.blocks == before);
}

void testSeedChangeKeepsIt (const Case &c)
{
  uint8_t other[32];
  memcpy (other, c.empty, 32);
  other[31] ^= 1;
  for (int systemSeed = 0; systemSeed < 2; ++systemSeed) {
    // Another seed of the same size, a data seed or another empty one: kept untouched.
    Device d = systemStore (c);
    const std::vector<uint8_t> before = d.blocks;
    persist::Overlay o;
    std::vector<uint8_t> bits;
    assert (openWith (d, o, bits, c.pages, other, systemSeed) == persist::Open::Kept);
    assert (o.system && !o.active && o.present == c.pages);
    assert (d.writes == 0 && d.syncs == 0 && d.blocks == before);
  }
  // A seed of another size (an empty seed of another partition size, or a data seed): kept as well.
  Device d = systemStore (c);
  const std::vector<uint8_t> before = d.blocks;
  persist::Overlay o;
  std::vector<uint8_t> bits;
  assert (openWith (d, o, bits, c.pages - 1, c.empty, true) == persist::Open::Kept);
  assert (d.writes == 0 && d.blocks == before);
  assert (openWith (d, o, bits, c.pages - 1, c.empty, false) == persist::Open::Kept);
  assert (d.writes == 0 && d.blocks == before);
}

void testEmptySeedMakesNoStore (const Case &c)
{
  // Blank, damaged, and a valid store that is not a system disk: the empty seed writes nothing.
  for (int kind = 0; kind < 4; ++kind) {
    Device d (persist::windowBlocks (c.pages));
    if (kind == 1) memcpy (d.blocks.data (), "SHNGDATA", 8);
    if (kind == 2) persist::encodeHeader (d.blocks.data (), c.pages, c.empty, 7);
    if (kind == 3) persist::encodeHeader (d.blocks.data (), c.pages, c.empty, 7, persist::kSystem, c.pages);   // not self-contained
    const std::vector<uint8_t> before = d.blocks;
    persist::Overlay o;
    std::vector<uint8_t> bits;
    const persist::Open result = openWith (d, o, bits, c.pages, c.empty, true);
    assert (result == (kind < 2 ? persist::Open::Missing : persist::Open::Kept));
    assert (!o.active);
    assert (d.writes == 0 && d.syncs == 0 && d.blocks == before);
  }
}

// Applies an Android sparse image (RAW and DONT_CARE chunks, as system_disk.py writes them) to the window, as fastboot flash does.
void flash (Device &d, const std::vector<uint8_t> &image)
{
  auto u16 = [&] (size_t at) { return unsigned (image[at] | image[at + 1] << 8); };
  auto u32 = [&] (size_t at) { return uint32_t (u16 (at) | u16 (at + 2) << 16); };
  assert (image.size () >= 28 && u32 (0) == 0xed26ff3a && u32 (12) == persist::kBlock);
  assert (uint64_t (u32 (16)) * persist::kBlock == d.blocks.size ());   // the image describes the whole partition
  size_t at = 28;
  uint64_t block = 0;
  for (uint32_t chunk = 0, chunks = u32 (20); chunk < chunks; ++chunk) {
    const unsigned kind = u16 (at);
    const uint32_t count = u32 (at + 4), bytes = u32 (at + 8);
    assert (kind == 0xcac1 || kind == 0xcac3);
    if (kind == 0xcac1) {
      assert (bytes == 12 + uint64_t (count) * persist::kBlock);
      memcpy (d.blocks.data () + block * persist::kBlock, image.data () + at + 12, size_t (count) * persist::kBlock);
    }
    at += bytes;
    block += count;
  }
  assert (at == image.size () && block * persist::kBlock == d.blocks.size ());
}

void testInterruptedInstall (const Case &c, const std::vector<uint8_t> &disk, const std::vector<uint8_t> &data,
                             const std::vector<uint8_t> &header)
{
  std::vector<uint64_t> written;
  for (uint64_t i = 0; i < c.pages; ++i)
    for (uint64_t at = i * persist::kBlock; at < (i + 1) * persist::kBlock; ++at)
      if (disk[at]) { written.push_back (i); break; }
  assert (!written.empty () && written.size () < c.pages);
  for (int earlier = 0; earlier < 2; ++earlier) {
    // Over a blank window, and over an earlier installation's complete store (every page present).
    Device d = earlier ? systemStore (c) : Device (persist::windowBlocks (c.pages));
    flash (d, data);
    const std::vector<uint8_t> before = d.blocks;
    persist::Overlay o;
    std::vector<uint8_t> bits;
    assert (openWith (d, o, bits, c.pages, c.empty, true) == persist::Open::Missing);
    assert (!o.active && o.header == 1);
    assert (d.writes == 0 && d.syncs == 0 && d.blocks == before);
    flash (d, header);
    assert (openWith (d, o, bits, c.pages, c.empty, true) == persist::Open::Resumed);
    assert (o.system && o.selfContained && o.present == written.size () && d.writes == 0);
    for (uint64_t i : written) {
      assert (o.has (i));
      assert (!memcmp (d.blocks.data () + persist::pageBlock (c.pages, i) * persist::kBlock, disk.data () + i * persist::kBlock,
                       persist::kBlock));
    }
  }
}

void testOrdinaryStoresUnchanged (const Case &c)
{
  // Without kSystem and without an empty seed, a blank window gets a new store, which the next open resumes.
  uint8_t seed[32];
  memset (seed, 0x5a, 32);
  Device d (persist::windowBlocks (c.pages));
  persist::Overlay o;
  std::vector<uint8_t> bits;
  assert (openWith (d, o, bits, c.pages, seed, false) == persist::Open::Fresh && o.generation == 1 && !o.system);
  assert (openWith (d, o, bits, c.pages, seed, false) == persist::Open::Resumed && o.generation == 1);
}

void testAnotherSeedsStoreKept (const Case &c)
{
  // An ordinary store of one seed, opened read-write with another: never applied, never started over, every byte kept.
  uint8_t seed[32], other[32];
  memset (seed, 0x5a, 32);
  memset (other, 0xa5, 32);
  Device d (persist::windowBlocks (c.pages));
  persist::Overlay o;
  std::vector<uint8_t> bits;
  assert (openWith (d, o, bits, c.pages, seed, false) == persist::Open::Fresh);
  assert (o.writeRun (d, 3, 1, std::vector<uint8_t> (persist::kBlock, 0x77).data ()));
  const std::vector<uint8_t> before = d.blocks;
  assert (openWith (d, o, bits, c.pages, other, false) == persist::Open::Kept);
  assert (!o.active && !o.sameSeed && o.header == 3);
  assert (o.generation == 1 && o.present == 1);
  assert (d.writes == 0 && d.syncs == 0 && d.blocks == before);
  assert (persist::seedTag (o.storeSeed) == persist::seedTag (seed));
  // Read-only over a blank window: reported, nothing written.
  Device blank (persist::windowBlocks (c.pages));
  assert (openWith (blank, o, bits, c.pages, seed, false, true) == persist::Open::Blank);
  assert (!o.active && blank.writes == 0 && blank.syncs == 0);
}

}  // namespace

int main (int argc, char **argv)
{
  if (argc != 6) {
    fprintf (stderr, "usage: %s <store header> <empty seed digest> <disk> <store image> <store header image>\n", argv[0]);
    return 2;
  }
  testHexDigest ();
  Case c;
  c.header = readFile (argv[1]);
  assert (c.header.size () == persist::kBlock);
  assert (hexDigest (readFile (argv[2]), c.empty));
  persist::HeaderInfo info;
  assert (persist::parseHeader (c.header.data (), &info) == 0);
  c.pages = info.pages;
  testHeaderFromTheBuild (c);
  testResumedWithItsEmptySeed (c);
  testSeedChangeKeepsIt (c);
  testEmptySeedMakesNoStore (c);
  testOrdinaryStoresUnchanged (c);
  testAnotherSeedsStoreKept (c);
  const std::vector<uint8_t> disk = readFile (argv[3]);
  assert (disk.size () == c.pages * persist::kBlock);
  testInterruptedInstall (c, disk, readFile (argv[4]), readFile (argv[5]));
  puts ("persist_system: ok");
  return 0;
}
