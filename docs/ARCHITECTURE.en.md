<!-- SPDX-License-Identifier: BSD-2-Clause-Patent -->
# Architecture

[中文](ARCHITECTURE.md)

This page explains how it works: how the tablet gets from its stock bootloaders to the macOS desktop, why the installation on the tablet and the build on the computer work the way they do, and where the code lives. For the procedures, see [Installation, upgrades and recovery](INSTALL.en.md) and [Building](BUILD.en.md).

```text
Computer (any system, Google platform-tools)
└─▶ fastboot boot installer.img (run once)
                       │
                       ▼
Installation environment (installer.img, running in the tablet's memory)
│  Inputs: members of Apple's macOS 27.3.1 (26C91) restore image from Apple's servers; the Release's prebuilt archives
└─▶ assembles the system disk in place on the macos partition, writes the ESP, then boot_a last; layouts with Linux only get the Linux partitions
                       │
                       ▼
OnePlus Pad 2 Pro
│  Stock bootloaders XBL → ABL (unlocked, unmodified); the stock Gunyah hypervisor stays at EL2
│
└─▶ boot_a: Stage 0
     ├─▶ stock Android kernel (layouts with Android: charging, recovery, or Android chosen)
     └─▶ board UEFI → UniXNU boot menu on macos_esp
          ├─▶ Ubuntu: Ext4Dxe reads /boot/erhai from linux_rootfs
          └─▶ macOS: DarwinLoader reads EFI/DARWIN/BOOT.BIN, computes the memory map, hands over the Apple device tree
               └─▶ XNU (EL1, 4 KiB pages) + the kept Apple kernel extensions + this project's drivers
                    └─▶ macOS desktop (system disk on the macos partition)
```

## Boot chain

On a Mac, iBoot hands the kernel, the device tree, the memory information and the trust cache to XNU. This tablet has no iBoot and its stock bootloaders cannot be changed, so the boot chain is split into stages, each doing only what its layer has to.

### Stage 0

The stock ABL only boots an Android boot image from `boot_a`. Stage 0 is a small piece of code inside that image; ABL starts it as the kernel, and it decides where to go:

- layouts with Android: the installer uses `tools/boot-hook.py --android` to attach Stage 0 and the board UEFI to the stock Android v4 kernel, which stays unchanged behind them. When the device tree's boot mode is charging or recovery, Stage 0 jumps straight back to the stock kernel;
- layouts without Android: `tools/boot-hook.py --no-android` builds an image with only Stage 0 and the board UEFI, and the boot menu opens the charging screen;
- otherwise, Stage 0 reads the one-time boot request kept across resets in the PMIC's SDAM2, reads the volume keys, leaves the result in a block of retained memory for UEFI and starts the board UEFI. A request for Android makes Stage 0 jump back to the stock kernel.

The image is sealed with an AVB footer to the size of `boot_a`. This tablet's ABL refuses `fastboot boot` when `boot_a` has no AVB footer, so `boot_a` must never be erased. Stage 0's board addresses are filled into its parameter block by `tools/boot-hook.py` from `boards/erhai/board.toml`, not hard-coded.

### Board UEFI and boot menu

The board UEFI gives the boot menu and DarwinLoader a standard environment: UFS reads, FAT reads and writes, display and keys. It finds `macos_esp` by GPT type and name and starts `EFI/UniXNU/UniXNU.efi` on it, falling back to the previous version, `UniXNU.prev.efi`.

UniXNU is a bilingual (Chinese/English) boot menu that works by touch and with the keys. The touch controller has no flash, so the menu downloads its firmware while it waits for a key, about 20 ms at a time at the most, and the keys respond throughout. The steps are the ones the system driver takes (`drivers/board/erhai/touch/Nt36536Protocol.h`); when one fails, the keys still work. It reads the systems, the default and the countdown from `EFI/UniXNU/unixnu.toml`:

- macOS: hands over to DarwinLoader with the payload `EFI/DARWIN/BOOT.BIN`;
- Ubuntu: reads the kernel, initrd, device tree and command line in `/boot/erhai/` on `linux_rootfs` through `Ext4Dxe.efi`, carries the calibration data and memory information over from ABL's live device tree, and starts the kernel through its EFI stub; when any of the four files cannot be read, the menu does not list Ubuntu and the automatic boot does not pick it;
- Android: records a one-time request and resets, and Stage 0 enters the stock kernel.

`boot-switch next` in a running system records the same one-time request, so everyday switching never writes `boot_a`. One of the requests is "update": the user confirmed an update in a running system, and the menu starts the [installation environment](#installation-environment) without waiting, with `erhai.update` among its kernel arguments, by which that environment knows to finish it.

### DarwinLoader

DarwinLoader does what iBoot does on a Mac:

1. reads `BOOT.BIN` from the ESP (the kernel collection, the Apple device tree, the system disk's empty seed, the project image and the trust caches);
2. computes the memory map from the live device tree ABL passed on; see [Memory map at boot](#memory-map-at-boot);
3. reads the tablet's identity `EFI/DARWIN/IDENTITY.BIN` from the ESP (the ECID, serial number, MLB and Wi‑Fi address generated at random at installation) and fills it into the Apple device tree and NVRAM;
4. hands the boot arguments, the device tree and the memory information to XNU at EL1.

The bulk of the Apple device tree is generated at build time by `boot/adt/` from the board parameters and travels in `BOOT.BIN`; DarwinLoader fills in only what is known at boot.

### XNU

The stock Gunyah hypervisor holds EL2 and cannot be replaced, so XNU runs at EL1. Apple's released kernels use 16 KiB pages, and the SM8750's CPU hardware does not support the 16 KiB granule (`TGran16` of `ID_AA64MMFR0_EL1` is 0); the kernel is therefore a 4 KiB-page arm64e kernel built from Apple's open XNU source, with the patches in `kernel/patches/`. 64-bit processes still have 16 KiB pages, four of the kernel's each, as on a Mac, so stock macOS programs run unchanged.

### Boot guard and fallback

The system in a bundle is built with `--reset-after 0`, which turns the boot guard on:

- during boot the kernel keeps the Gunyah watchdog armed and resets if WindowServer has not started within 180 seconds, returning to Stage 0;
- 30 seconds after the login window or the desktop is up, `org.erhai.boot-healthy` runs `boot-switch clear-attempts`, which clears the attempt counters, so a version that crashes right on the desktop counts as one that did not start; Ubuntu runs it at its login too. That one, like asking for the next system by name or entering fastboot from the menu, clears only the counters that pause the menu, not the one of `BOOT.BIN`;
- UniXNU and DarwinLoader fall back by these counters: after two starts in a row of `BOOT.BIN` that did not reach the desktop, `BOOT.PREV.BIN` (the previous version) starts instead. The firmware cannot tell a hang from a start that an empty battery or the power key cut short, so the start after `BOOT.PREV.BIN` tries `BOOT.BIN` once more. If it reaches the desktop, it is used as before; if not, `BOOT.PREV.BIN` is back, and once that reaches the desktop every later start uses it directly, until an update replaces the failing `BOOT.BIN`. An update does not keep a `BOOT.BIN` whose last start did not reach the desktop when there is a `BOOT.PREV.BIN`; when that update is rolled back, the `BOOT.BIN` it puts back counts as failed again. When there is no `BOOT.PREV.BIN` that loads, `BOOT.BIN` is tried again. One number, `boot_bin`, holds all of this; see `boot/guard/boot_guard.h`. After four starts of macOS in a row without the desktop (two without a `BOOT.PREV.BIN`), its automatic boot pauses and the menu selects "Install and update" instead; see [Installation environment](#installation-environment).

The attempt counters are kept in two 4 KiB slots at the start of the `macos_nvram` partition. Each slot holds one record with a sequence number and a CRC32; writes alternate between the slots and use forced unit access (FUA). A read takes the valid record with the newer sequence, and all counters are zero when neither is valid, so a power loss loses at most the last update. The board UEFI, the macOS driver and `boot-switch` on Ubuntu recognise the partition by its GPT type and name and write only that partition. The PMIC's SDAM2 keeps only what may be lost without harm: a lost one-time boot request just boots the default entry, and the other bytes are diagnostics.

The computer route's trial boot uses the same counters: a new boot image is written to `boot_a` only once the counters were cleared, that is, once the default system really reached the desktop.

## Memory map at boot

The 8 GB, 12 GB and 16 GB models differ in memory size and reserved regions, and all of this is in the live device tree ABL hands to the kernel. At every boot, the board UEFI's early phase and DarwinLoader parse that device tree with the same rules (`boot/darwin/ErhaiMemoryFdt.c`) to produce the UEFI memory map and the memory properties in `/chosen` of the Apple device tree. The area of the crash log has an address that every model has, and Linux gets it in its device tree. One bundle therefore serves all three memory sizes, and the build does not need the tablet.

`tools/erhai-memory.py` implements the same rules. Before writing, the installer applies them to the tablet's `/sys/firmware/fdt` (the computer route downloads it from the installation environment first); if no memory map results, it refuses and writes nothing.

## Kernel collection

macOS loads its kernel and kernel extensions as one kernel collection. Here the kernel collection is based on Apple's 26C91 `kernelcache.release.mac17j`:

- closed-source Apple kernel extensions such as APFS, AMFI, sandbox, IOHIDFamily and IOUSBHostFamily are kept where they were; the list is `kernel/config/desktop-kc-keep.txt`. Their code is changed in one place only: `AppleUSBXHCI` sends transfer completion events to interrupters 1 and 2, SM8750 wires only interrupter 0 to the interrupt controller, so the build sets those interrupter numbers to 0 (`drivers/soc/usb/host/tooling/k27/xhci-abi.py route-ir0`), and the handler of interrupter 0 also hands back completed isochronous transfers, those of sound cards and cameras (`Sm8750XhciHost`);
- Apple's kernel is replaced by the self-built XNU, and the rest of the base is dropped;
- this project's drivers are linked in on the host by the linker in `tools/build-support/kc/`; the module list is `MODULES` in `tools/build-support/collection.py`.

The linking has to happen on the user's own device (the installer on the tablet, or the computer on the computer route): the result holds Apple's files together with GPL-2.0-only drivers linked against the APSL-2.0 XNU, and cannot be distributed; see the [FAQ](FAQ.en.md#why-is-there-no-system-image-to-download). The prebuilt archives carry only unlinked object files.

## System disk

macOS needs a system disk like a Mac's internal disk. `image/system_disk.py` assembles it:

- its GPT holds two APFS containers: the iBoot system container (the xART, Hardware and iSCPreboot volumes, which launchd's mount phase looks for in a container of their own, waiting 30 s for one that is missing) and the main container;
- the main container is the OS image from Apple's restore image, grown in place to the partition size, with Data, Preboot and VM volumes added and the Data volume grouped with Apple's System volume. Only the System volume's group identifier changes, as after a restore from the restore image;
- the OS and App cryptexes go into `Cryptexes/` on the Preboot volume, where the `/System/Cryptexes` link of the System volume points;
- the kernel mounts as root the System volume recorded at build time.

The computer cannot write APFS directly, so the build writes the files inside the volumes in a disposable Linux helper virtual machine (QEMU/KVM); container layout, growing and adding volumes are done by `image/system_disk.py` directly on the image file. The installation environment on the tablet is Linux itself, loads the same APFS module and assembles the disk in place on the `macos` partition; see [Assembling the system disk in place](#assembling-the-system-disk-in-place).

The system disk is not written to the `macos` partition as it is, but as a store:

- block 0 is the header, followed by a bitmap with one bit per 4 KiB page of the system disk, then the pages;
- a page whose bit is clear reads as zeros, so an installation writes only the header, the bitmap and the pages holding data: a system disk of hundreds of GiB takes a few tens of GiB to write;
- the installation writes in two passes: first the bitmap and the pages, with the header block zeroed; then only the header. An installation stopped in between has no valid header, and the driver does not open it;
- `BOOT.BIN` carries an empty seed of the same size, which only states how big the system disk is. The driver accepts only a partition of GPT type Apple APFS named `macos`, the seed matches only a store of its own size, and the driver never creates or resets a store.

Partitions:

| Partition | Type | Content |
| --- | --- | --- |
| `macos_esp` | EFI System, FAT32, 1 GiB | `EFI/DARWIN/BOOT.BIN`, `VERSION`, the tablet's identity, the sensor calibration pack, `EFI/DARWIN/scan/` (the trust cache scan, for updates on the tablet), and the boot menu with its configuration under `EFI/UniXNU/`; when installed on the tablet, also `EFI/erhai-installer/` (the installation environment, the backup, the resume state and the log) |
| `macos_nvram` | A fixed project-defined type GUID, 8 MiB | The first 8 KiB hold the boot guard counters, the rest is reserved for NVRAM; zeroed at installation |
| `macos` | Apple APFS type, at least 64 GiB | The system disk's store |

The storage safety rules are in [Contributing: sources, data and storage](../CONTRIBUTING.en.md#sources-data-and-storage).

## Trust cache

macOS's AMFI decides by the trust caches which programs belong to the system. On a Mac the trust caches reach the kernel through Apple's signed boot chain; here there is no such chain, so the boot payload carries its own trust caches, which DarwinLoader hands to the kernel:

- `apple.trustcache`: the static trust caches Apple publishes with the restore image;
- `graphics.trustcache`: generated at build time by scanning, read-only, every Mach-O in the system disk's System, Preboot and Data volumes and in the project image, with XNU's CodeDirectory algorithm.

Packing checks entry by entry that the trust cache in the boot payload covers every program found by the scan; a single missing entry fails the build, and so does an unsigned arm64 user program. When programs on the system disk change, the trust cache has to be generated again.

## Project image

This project's own components (the user-space parts of the drivers, the graphics plug-in, the Wi‑Fi and Bluetooth services, the camera app, command-line tools, peripheral firmware, startup scripts) are packed into a read-only project image inside `BOOT.BIN`. At boot it is shown read-only over the project's own directories, such as `/opt/erhai`, `/Library/Application Support/onepluspad-2pro-macos` and a few firmware directories; the list is `PROJECT_MOUNTS` in `tools/build-support/desktop.py`. Shared directories such as `/usr/local/bin` and Applications stay writable and hold only links into `/opt/erhai`, checked at every boot.

The reason: an update that keeps macOS replaces only the boot components, adds the volumes the iBoot system container lacks, if any, and never writes the System and Data volumes. With the components in `BOOT.BIN`, replacing `BOOT.BIN` replaces them together with their trust cache, and the user data on the system disk is not touched.

## Graphics

Applications draw through the system's Metal.framework, and the device driver it needs is [TurnipMetal](https://github.com/yzddmr6/TurnipMetal), in its own repository: Metal's rules, the backend on Mesa's Turnip, the shader compiler, and the kernel core that owns memory, order and timelines. Its structure and design are in its [Architecture](https://github.com/yzddmr6/TurnipMetal/blob/main/docs/ARCHITECTURE.en.md). The build takes it as `pins/turnipmetal.lock.toml` pins it, and this repository has only the tablet's part:

| Part | Location | Responsible for |
| --- | --- | --- |
| Hardware driver | `drivers/soc/gpu/Sm8750Gpu/adreno830/` | Power, firmware, frequency, SMMU and command rings of the Adreno 830; to the kernel core it is the interface in `GpuHardware.h` |
| Board | `drivers/soc/gpu/Sm8750Gpu/board/` | The IOKit services, the inputs from the device tree and the stock partitions, sleep and thermal limits |
| Userland | `userland/firmware-loader/`, `userland/metal-probe/` | Hands the GPU's firmware to the kernel at boot; checks that the system uses this driver |

The kernel core and the hardware driver are compiled into one kernel extension. The display driver takes `SurfacePixels.h` from TurnipMetal, which says how the pixels of a surface lie in memory.

When a pipeline is created, Metal.framework looks in the system's shader cache first; only on a miss does the compiler service run the compiler, and the result goes into the cache.

A frame goes like this:

1. while the application encodes, the driver records the GPU's commands directly, with a barrier only where a later access conflicts with an earlier one;
2. a submission names the IOSurfaces it uses and how, and the kernel runs a job that reads one after the jobs that write it, across processes too;
3. when the GPU is done, the kernel writes the progress into a shared page that each process maps read-only; a waiting thread sees it there and finishes the work itself, and with no thread waiting the queue's background thread does;
4. WindowServer composes the whole screen in the same way, and the display driver waits until the GPU has written that picture before it goes on the screen.

The GPU has four rings. WindowServer's jobs go on the first and always run before the others. Each of the other three holds the jobs of one program at a time, and the programs take turns by the GPU time they have had: one that had nothing to do goes at once, and the job it interrupts goes on where it stopped. Jobs of one program never interrupt each other. The GPU can leave a computation between two workgroups, a drawing only when its job ends. A job that does not give way within five seconds counts as hung. When the desktop always has work, the others get 2 ms every 100 ms.

Only the kernel decides when memory can be taken back: what a process frees while the GPU still uses it goes once the GPU is done.

## Prebuilt archives

This is where the distributable part of the build is separated from the rest. Whatever can be made from this project's source and public toolchains alone (boot firmware, the XNU kernel, the drivers' unlinked object files, userland components, APFS tools) is offered as prebuilt archives in the Release; whatever involves Apple's files or links Apple's kernel extensions with GPL code (the kernel collection, the system disk, the trust caches, `BOOT.BIN`, the bundle) is always made on the user's own tablet or computer. The installation environment `installer.img` is prebuilt too, and embeds the SHA-256 list of this version's other prebuilt archives.

Each component in the prebuilt archives carries a version identifier computed from its source. On the computer route, the build computes them again from the local source before use and requires every one to match, so the prebuilt archives are exactly what the same source would produce locally; a version or source mismatch is refused. The installer on the tablet checks them against the embedded list. The file list, the checks and what they rely on are in [Building: prebuilt archives](BUILD.en.md#prebuilt-archives).

## Building and installing

Building and installing are one flow code with two backends:

| | Tablet backend (the user route) | Host backend (the computer route, for developers) |
| --- | --- | --- |
| Where it runs | The installation environment on the tablet, `tools/installer/erhai-setup` driving the touch interface | `tools/build` and `tools/install` on a computer |
| Commands | Run locally (`transport.LocalSerial`) | Sent to the installation environment over a USB ACM serial port (`transport.Serial`) |
| Writing partitions | Local block devices, with the same sparse writer (`LocalFastboot`) | `fastboot flash` |
| Writing APFS volumes | `apfs.ko` loaded locally on loop devices (`apfs_vm.Local`) | A disposable helper virtual machine (`apfs_vm.Tools`) |
| System disk | Assembled in place on the `macos` partition | Assembled as an image file and packed into a sparse bundle |

Both backends take the same checks, partition plan and write steps of `tools/installer/main.py`, and the same assembly steps of `tools/build` and `image/` (the tablet's entry is `tools/build-support/tablet.py`). The tablet installs the Release's prebuilt archives only and builds nothing from source; extra files in the system and source builds are offered by the host backend only.

### Assembling the system disk in place

The tablet has no room for a whole system disk image, so the disk is assembled directly on the `macos` partition. The partition holds the system disk's store (header, bitmap, pages; see [System disk](#system-disk)); the installer maps the page area after the header and bitmap as a loop device and runs the host's assembly steps on it:

1. the header is written as zeros first, so a store stopped midway is never opened by the driver;
2. the **workspace** [0, W) (W = 40 GiB, or on a small partition what is left after 24 GiB for the scratch area; 26C91 with the default account ends at about 22.2 GiB) is zeroed: first by punching a hole with `fallocate` (which the kernel guarantees reads back as zeros), and by writing zeros with `BLKZEROOUT` where the device does not support that; the main container grows only within W;
3. the **scratch area** for the downloads is a temporary ext4 at the end of the partition, [W, end) (at least 24 GiB). Apple's OS image is decrypted as it is downloaded straight to the main container's place on the system disk, with no intermediate file;
4. after the assembly the scratch area goes, the container grows to the whole partition and the end of the partition table is written, and the pages this step wrote are recorded;
5. `apfsck` checks both containers;
6. the **bitmap** is [0, W) plus the pages recorded in step 4; the bitmap is written first and the header last.

A clear page reads as zeros, as a hole in the host route's image file does, so the driver reads the same system disk as the host assembles. The installer keeps the trust cache scan in `EFI/DARWIN/scan/` on the ESP; from it, later updates on the tablet with the same macOS make a new `BOOT.BIN` and download only the one Apple file of the kernel collection and the prebuilt archives.

### Enlarging the macOS partition

When space before macOS is given to it (`image/store_move.py`), the new partition starts where that space starts and overlaps the old one, yet the new copy lies entirely before the old: every block to be written is known before the first write and compared, and any overlap is refused. Where the space comes from Ubuntu, `resize2fs` first shrinks the file system of `/home`. Written in turn are the copies of `macos_esp` and `macos_nvram`, the pages of the system disk in use, the metadata of the enlarged main container, the partition table inside the disk, the store's bitmap and its header. The size in the empty seed of `BOOT.BIN`, in `VERSION` and in `scan/disk.json` is changed on the copy of the ESP. All of it is then read back from the disk: the new store opens, the main container's counts of free blocks agree with its bitmaps, and the blocks in use are those of the installed system, with the internal pool at its new place. Only then is the partition table written. `apfsck` is not used here: it does not know some of the records macOS 27 writes.

`tools/installer/gpt_write.py` writes the partition table: `sgdisk` computes it, the copy at the end of the disk is written and flushed, then the one at the start, so one copy is whole at any moment. Installing and restoring take the same path; it refuses while a partition is in use.

### Replacing macOS

An update to another macOS version replaces the System and Preboot volumes and keeps the container's other volumes, Data among them. Both routes run the same code (`image/system_disk.py` `SystemUpdate`, `tools/installer/main.py` `write_system`), and only one write takes effect:

1. every block the new volumes take is free in the installed container; free is what the space manager says, and its free counts have to agree with its bitmaps, or nothing is written;
2. the pages are written, then the store's bitmap blocks that mark them present; the metadata pages and bitmap blocks are read back;
3. the new `UniXNU.efi`, `BOOT.BIN`, `VERSION` and scan are already on the ESP as `.NEW`, and on the tablet a new `boot_a` is already written;
4. the checkpoint superblock commits the new volumes and frees the old ones' blocks; its copy in block 0 follows;
5. the ESP files take their names, the scan's `disk.json` last. An update that finds the System volume of a staged `disk.json` on the disk goes on here.

The computer route brings the new system disk in the installation bundle. The tablet assembles it in the container's own free space, in two runs of 24 GiB, one for a system disk of that size and one for the downloads, the last ones that hold them; the downloads go before the volumes are copied, and the replacement keeps clear of the other run. The downloads are kept for the next attempt as long as the container's checkpoint is the same, that is, until macOS has run.

### Installation environment

`installer.img` is an asset of its own in the Release, holds no Apple files and fits in one piece into the 96 MiB `boot_a` (`fastboot boot` takes it sealed to `boot_a`'s size). `tools/installer-build` makes it from:

- the kernel, device tree and firmware of the pinned OnePlus Ubuntu release's setup image, with the display, touch and Wi‑Fi drivers built into the kernel; `socinfo` and `apfs.ko` compiled from the kernel source at the same commit;
- pinned Ubuntu arm64 packages for the userland: BusyBox, partitioning and filesystem tools, GNU tar, wpa_supplicant, CA certificates, Python 3.12 with cryptography, liblzfse;
- the touch interface `erhai-installer-ui` (LVGL, with its own on-screen keyboard, in the boot menu's colours and font), statically linked `mkapfs`, `apfsck` and `macho-inventory`;
- the repository sources the installer runs, under `/opt/erhai/src` at their repository paths, and the SHA-256 list of this version's prebuilt archives (`/opt/erhai/prebuilt.sha256`).

The backend `erhai-setup` and the interface exchange one JSON message a line: the interface holds every text in both languages, the backend sends identifiers and numbers. `erhai-net` joins Wi‑Fi with the country code of the chosen region.

The ESP carries the same environment (`Image`, `initramfs.img`, `erhai.dtb` and `cmdline` in `EFI/erhai-installer/<version>-<first 8 digits of the initramfs SHA-256>/`, from this version's `installer.img`, written by `erhai-self-image` after it checks, piece by piece, that the image is the one running), and the boot menu's "Install and update" entry starts it. When the boot guard pauses macOS, the menu selects this entry instead and starts it after an idle wait; the entry itself is never counted or paused.

Without Android, this environment is also the charging screen of a tablet that is off. When plugging in the charger started the tablet and no volume key is held, the boot menu starts this entry at once with `erhai.charging` on the kernel command line. Charging is the work of the firmware on the ADSP, which an operating system has to load, so UEFI has no such screen of its own. The screen shows the battery level and turns the backlight off after 60 seconds without a touch; the power key restarts into the default system, and 10 seconds after the charger is unplugged the tablet powers off.

On the tablet, an installation, an update and "Check for update" replace this environment with the same function: it checks that the new one fits on the ESP, writes all of it into a directory of its own and reads it back, replaces `EFI/UniXNU/unixnu.toml` in one rename so that "Install and update" points to the new directory, and then removes the old one. Wherever the power goes, the entry points to a whole environment. "Check for update" looks in the GitHub release list for a version newer than the running one; its `installer.img` is checked against that version's `PREBUILT-SHA256SUMS`, then `erhai-self-image --any` checks its format and unpacks it. It writes only to the ESP and records the one-time boot request `update`. The boot files and the system of macOS are replaced by the new version's environment itself.

The one-time boot request `update` means that the user has just confirmed an update: the menu starts this environment at once, with `erhai.update` on the kernel command line. The environment keeps no progress. Each time it works out the next step from three things: the installed version, its own version, and the update package in `/private/var/db/erhai-update/` on macOS's Data volume (the new version's `installer.img`, and the few files an update that keeps macOS needs).

| Case | What it does |
| --- | --- |
| The package is newer than the installed version, and the environment in it is not the one running | Puts the package's environment on the ESP, requests `update` again and restarts |
| The installed version is older than the running environment | Updates at once, without another confirmation. Files in the package are used and only missing ones are downloaded; when that takes a network and there is none, the Wi‑Fi screen comes first |
| Anything else, an installation that stopped part way included | Shows the welcome screen |

While [the previous `BOOT.BIN` is in use](#boot-guard-and-fallback), the installed version is the one that does not start, and a package of the same version counts as an update too. A package older than the running environment is not used, and then the version that does not start is not installed again by itself.

The request is cleared as it is used, so after a failure or a power cut the tablet starts its default system as usual; confirm once more, and this table takes it on from there. The package is copied into memory from the Data volume, mounted read-only and unmounted at once. Every directory from `private` down to the package and every file in it must belong to root, be writable by nobody else and be no symbolic link; otherwise it counts as no package. `installer.img` and the manifest are checked against the package's `PREBUILT-SHA256SUMS`, the other files against the digests the running environment carries.

`erhai-update` (`userland/update/`) downloads the package on macOS, as root; Update in the status panel runs it too. It goes by `prebuilt-manifest.json`: when the new version's macOS is the one running, it downloads the prebuilt archives and `installer.img`, and the kernel collection's part of Apple's file from Apple's server; otherwise only `installer.img`, and the new environment downloads the rest. The digests always come from GitHub itself. Mirrors only bring files; their list is the installer's, written into the script at build time. When the user allowed them, the package has the empty file `relays`, and the installation environment uses them too for what is missing.

`installer.img` is fetched once the ESP is ready, before the system files, and not at all when the ESP already holds this one. Once the system disk is assembled, the download area is part of it; every step from then on only reads and writes the tablet's own disk, so a lost network cannot waste the 13 GiB. The image and the prebuilt archives arrive in a `.part` file: a connection that drops is retried and taken up where it stopped, and what is there when the retries run out is kept for the next attempt.

## Installer safety design

The installer assumes any step can be interrupted, so after every step the tablet is in a state it can return from. What follows is the installer on the tablet; the last paragraph is how the computer route differs.

**Installation environment**: started with `fastboot boot` or from "Install and update" on the ESP, it runs in memory. It sets the disk read-only at start and opens it for writing only after the user holds to start on the confirmation screen; it mounts no file system by default. With no touch for 900 seconds it restarts normally; it keeps feeding the Gunyah watchdog, so a kernel hang also resets it.

**Checks before writing**: the active slot, the lock state, the model, project ID and serial number; the first 14 stock partitions and the start of `userdata` exactly as in the known layout; a memory map computable from the device tree; for a layout with Android that erases `userdata`, Android whole in slot A (see below); a battery of at least 30% or a charger. Downloaded prebuilt archives are checked against the list embedded in the environment, Apple's files against the lock file, and Ubuntu against the SHA-256 of the pinned release.

**Which slot Android is in**: the active slot does not tell, as `fastboot --set-active` changes it alone. `tools/installer/slots.py` looks at the contents: the systems of both slots share the space in `super`, and only the one written last is whole. Each slot's vbmeta names the root of every partition's hash tree, whose top block is in the partition; where the two agree, the partition is whole. Android's own record in `misc` says whether an update is still in its snapshots. There are four answers: `a`, `b`, an unfinished update, and not known (the active slot's vbmeta does not describe the system partitions or has verification off, or both slots are whole with different vbmetas), which is treated as slot A.

**Backup first, on the ESP**: right after the partition table changes, the table before it and slot A's three boot partitions are backed up to `EFI/erhai-installer/backup/` on the ESP, checked against the SHA-256 computed on the tablet. `backup.json` is written last, and a directory without it is no backup. The stock Android boot partitions come from the tablet as it is (a `boot_a` that neither Linux nor Stage 0 has changed, and the `vendor_boot_a` that slot A's vbmeta describes), else an existing backup on the ESP, else the copies of Ubuntu's switcher. Later installations keep the first backup until Android is installed again.

**No gap in the backup or the boot menu**: when a later installation leaves the ESP where it is, the ESP is not formatted; only the files outside `EFI/erhai-installer/` and `EFI/UniXNU/` are removed. The backup, the installation environment and the boot menu are there all the time, and after a power cut the menu's "Install and update" carries on. When the ESP moves, or the stock images are only in the copies of Ubuntu's switcher, the new partition table takes that one set away, so slot A's three boot partitions are restored to stock before the table changes: only the ones that are not stock now are written, `boot_a` last; on a tablet with macOS the boot menu is there until then. If the power goes before the new ESP holds a backup, the three stock images are in their partitions, and the next start backs them up from there. Only Ubuntu replaces `init_boot_a` and `vendor_boot_a`, so they are written only where it has, by an installation that does not keep it.

**Writing files on the ESP**: installations and updates alike write a file as `.NEW`, read it back from the disk, and rename it over the old one. An installation writes the boot menu after the files it starts and removes old files that the new version does not have last; when a macOS reinstall loses power half way through them, the boot menu and the installation environment still work.

**No parked environment, no trial boot**: an installation writes the new `boot_a` in the last step and reads the whole partition back. A reset before then starts what `boot_a` held, and running `fastboot boot installer.img` again, or "Install and update" where the boot menu is still there, carries on.

**AVB properties inherited**: the final `boot_a` is sealed with the `os_version` and `security_patch` of the `boot_a` it replaces (`seal_boot_version` in `tools/boot-hook.py`). Whether ABL accepts a boot image depends only on these fields, so no trial boot is needed. The failures left are ABL refusing the image, a broken Stage 0, and a power cut while `boot_a` is written. The remedy is the same: enter fastboot and run the same `fastboot boot` again. A half-written `boot_a` cannot pass on its properties, so the layout is read from the records on the ESP and the properties come from the stock `boot_a` in the ESP's backup; without that backup the installer refuses to write, and the computer route with `--android-backup` is needed.

**Marking slot A**: on both routes, installations and updates end by marking `boot_a` as started successfully in the GPT of the disk that holds it, also when this run did not write `boot_a`; without the mark, ABL starts slot A only 7 times and then stops in fastboot. Only the eight A/B attribute bits of the `boot_a` entry and the two CRCs over them change (`tools/installer/boot_slot.py`). Before that, both copies of the table must be intact and equal, `boot_a` must be where the kernel has it and slot A must be the active one, and the sectors about to change are saved to `EFI/erhai-installer/backup/lun4-gpt/` on the ESP. The two copies are written one after the other, the second only once the first reads back correctly. If a check fails nothing is written; the installation still counts as complete, and the installer says what to do.

**Writing the system disk**: assembled in place, with the store's header written last; see [Assembling the system disk in place](#assembling-the-system-disk-in-place).

**Resumable**: every finished step is recorded in `EFI/erhai-installer/state.json` on the ESP, and the log is copied to `install.log`. Started again, the environment puts the stopped operation first on the welcome screen. If the partition table matches the saved plan and the layout is the same, only the unfinished steps are done; otherwise the installation is planned anew. Another region, or an account of your own entered then or now, assembles the system disk again. A finished installation removes the state file and clears the boot guard counters. So does a successful update: it needs a whole system disk and the tablet's identity and stops before writing without them, so after it there is no stopped installation left to go on with.

**Updates**: files on the ESP are first all written as `.NEW` and read back. When `boot_a` has to change, it is written next: it inherits the AVB properties the same way and is read back, and on failure the original `boot_a` is put back, with nothing else changed yet. Then the files take their names: `UniXNU.efi`, `Ext4Dxe.efi`, `BOOT.BIN` and, last, `VERSION`; the old `BOOT.BIN` and `UniXNU.efi` stay as `.PREV`. When macOS stays the same, a reset in between leaves new parts in front of old ones, which start as they do when the firmware falls back to the previous files, and `VERSION` still names the old version, so the update is offered again. Another macOS version is put on the disk before the files take their names; see [Replacing macOS](#replacing-macos).

**Restoring Android**: the three stock boot partitions are written first, then the partition table is restored and `userdata` and `metadata` are erased. The backup lives on the ESP, which restoring the partition table overwrites, hence this order: a reset after the boot partitions and before the partition table leaves the ESP in place to try again. From a computer the order is the same. The backup's `vendor_boot` has to be the one slot A's vbmeta describes; otherwise nothing is written. The types and attributes of the first 14 partitions change with Android's updates and stay as they are. For an Android in slot B, no boot partitions are written, and the tablet stops in fastboot for the user to run `fastboot --set-active=b`: that changes the attributes of every A/B partition and the UFS boot LUN, while the installer changes `boot_a`'s entry alone.

**The computer route**: the environment runs the computer's commands over a USB ACM serial port and returns to fastboot when the computer sends none for 900 seconds. It does not write `EFI/erhai-installer/` or add "Install and update" to `EFI/UniXNU/unixnu.toml` (neither `tools/installer-pack` nor `tools/installer/main.py` calls `set_installer`). The backup is downloaded to the computer's `--work`; before repartitioning, the environment is written to `boot_a`, so any reset starts the read-only environment; before writing `boot_a`, the final boot image is trial-booted with `fastboot boot`, and it is written only once the boot guard counters in `macos_nvram` show the default system reached the desktop; the resume state is `--work/install-state.json`.

## Repository layout and where changes go

| Layer / kind of change | Location | Boundary and notes |
| --- | --- | --- |
| Board UEFI and boot menu | `firmware/` | Board UEFI patches and the `UniXNU.efi` boot menu; the stock XBL, TZ, Gunyah and ABL are not modified |
| Boot and device tree | `boot/` | Stage 0, DarwinLoader, Apple device tree generation, boot menu configuration and the installation environment (`boot/installer/`, the touch interface in `ui/`) |
| Board parameters | `boards/<board>/` | `board.toml` is the single source of fixed addresses, GPIOs, buses, voltages and timings; never constants in shared code. `modules.toml` lists the drivers the board links. Build code takes the board's paths and parameters only from `tools/board.py`; for a board in another repository see [Building for another board](BUILD.en.md#building-for-another-board) |
| XNU kernel (EL1, 4 KiB pages) | `kernel/patches/<xnu version>/` | One topic-named patch per change; order is only that of `series` |
| SoC-common drivers and shared infrastructure | `drivers/soc/`, `drivers/common/` | `drivers/soc/` depends only on the SM8750 SoC; infrastructure shared by drivers is in `drivers/common/` |
| Board device drivers | `drivers/board/<board>/` | Drivers for devices found only on this board |
| macOS userland and system disk | `userland/`, `image/` | Userland tools, the Metal driver, system disk assembly and the project image |
| External inputs and host tools | `pins/`, `tools/` | External inputs with URL, version and SHA-256 in `pins/`; build, install and check tools in `tools/` |

Drivers are source maintained directly in the tree. Directories imported whole from upstream carry an `ORIGIN.toml` at their root with the source commit, and `tools/upstream-diff` compares them with upstream; TurnipMetal is not copied into the repository but fetched by the build as pinned in `pins/`. Hardware addresses, timings and power-up sequences follow this model's mainline Linux drivers and device tree.

## How each subsystem is implemented

| Subsystem | Reference | Implementation | Code |
| --- | --- | --- | --- |
| CPU, memory and thermal | macOS: XNU, `IOPlatformExpert`; Linux: `scmi-cpufreq`, `tsens-v2`, `qcom-spmi-adc5-gen3` | All eight CPU cores enabled; usable memory follows the memory map computed at boot, about 15.2 GiB on the 16 GB model (see [Memory map at boot](#memory-map-at-boot)); Sm8750Thermal reads hardware temperatures, scales frequency with load and keeps thermal protection | `kernel/`, `boot/darwin/`, `drivers/soc/thermal/` |
| System root volume | macOS: `IOBlockStorageDevice`; Linux: `ufs-qcom` | macOS is read from internal UFS storage | `drivers/soc/ufs/`, `drivers/common/ramblock/` |
| Display and graphics | macOS: Metal; Linux: `drm/msm`, Turnip | Rendered by the Adreno 830 GPU, see [Graphics](#graphics), with native 4-LM DPU zero-copy flips (also of the ten-bit frames a full-screen application hands over, BGR10A2 and BGR10_XR; what the DPU cannot read is composed by the CPU; one that is smaller than the panel or of another shape is scaled to its place by the pipes, with black around it), `DMA4+DMA5` hardware cursor plane, neutral PCC color matrix, and the True Tone and Night Shift matrix applied in linear light by the pipes' UCSC; the panel's refresh rate is chosen in System Settings, 120, 144, 90 or 60 Hz, 120 by default (measured about 119.876 Hz; `userland/panel-rate` starts a new combination of displays at 120 or the rate the panel had, and takes it to 120 while the pen is in use); a still picture is refreshed at 30 Hz | `drivers/soc/gpu/`, `drivers/soc/display/`, `userland/panel-rate/` |
| Applications | macOS: XNU, AppKit | Command-line programs and AppKit graphical apps, including ad-hoc signed applications | `kernel/`, `image/` |
| Touchscreen | macOS: `IOHIDDevice`; Linux: `nt36536` | Controller initialization, firmware communication and native multi-touch HID input; the on-screen keyboard `ErhaiTouchKeyboard` types through a virtual HID keyboard: on the desktop it is an input method of the palette kind, rises when a finger taps in a text field and goes when nothing takes text any more. The position comes from the touch screen's HID device; at a few moments after the tap it is compared with the field that has the focus, which Accessibility tells, or, where an application does not tell (Electron), with the place the caret came to; at the login window and on the lock screen it is always up, its window in a space above the lock screen's; on the desktop, with the keyboard cover on or once an external keyboard was typed on, only its menu bar icon raises it; beside a physical keyboard at the login window and on the lock screen a finger does; in landscape, holding its hide key splits it into two halves and joins them again; its pointer key turns it into a trackpad, whose pointer and buttons go through a virtual HID mouse, and which scrolls by events in pixels. `erhai-osk` sets which of these it is, and turns to the system's Accessibility Keyboard when this one does not start or show within 5 seconds | `drivers/common/touch/`, `drivers/board/erhai/touch/`, `drivers/soc/qup/`, `userland/osk/` |
| Active pen | macOS: `IOHIDEventService`; Linux: `nt36536` | Tablet events with position, pressure, tilt, eraser and side button; scan type; `ErhaiPen` connects to the pen over Bluetooth after login and activates it; the touch controller does not hear the pen at 144 Hz, so the panel stays at 120 Hz while the pen is in hand; no pointer is shown while the tip is on the screen | `drivers/board/erhai/touch/`, `userland/stylus/` |
| Keyboard cover | macOS: `IOHIDDevice`; Linux: `oneplus-pogo-keyboard`, `hid-magicmouse` | Keyboard, media keys, Caps state synchronization and sleep quiescing; the cover MCU's touchpad switch is turned on at each control session; a separate HID child delivers five absolute slots and mechanical clicks in MT2 USB format through AppleMultitouchTrackpadHIDEventDriver and AppleMultitouchDevice to WindowServer for gesture recognition; `erhai-cover` finds the cover over Bluetooth while it is attached, the system asks whether to pair it, and from then on macOS connects it by itself, without a scan when it is attached again; the battery level the attached cover reports is registered as an accessory power source; off the tablet the driver takes its Bluetooth reports | `drivers/board/erhai/keyboard/`, `drivers/soc/qup/`, `userland/cover/` |
| Wi‑Fi | macOS: CoreWLAN; Linux: `ath12k` | Sm8750Wifi, WCN7860 firmware, supplicant, desktop toggle and CoreWLAN join program; open, WPA2, WPA3 and enterprise (802.1X) networks on 5 GHz, association through the system interface, DHCP, DNS and HTTPS access | `drivers/soc/wifi/`, `userland/wifi-services/` |
| Bluetooth | macOS: `IOBluetooth`; Linux: `hci_qca` | WCN7860 firmware loaded from the stock `bluetooth_a` partition, connected through an in-kernel POSIX H4 UART compatibility shim to stock `BlueTool` and `bluetoothd` (Classic and BLE discovery, pairing, A2DP audio transport and the microphones of headsets, AirPods included). The chip keeps its power in sleep, so connections stay; when it reports a failure or sends what is no packet, it is brought up from the start and `bluetoothd` opens it again | `drivers/soc/bluetooth/`, `userland/bt-probe/` |
| Sound | macOS: CoreAudio; Linux: `qdsp6`, `aw88261`, `wcd939x` | Native system audio output, six AW88261 amplifiers; ADSP firmware loaded read-only from the stock `modem_a` partition; WCD9390 dual microphones with 48 kHz stereo recording; a HAL plug-in with the device `AOP Audio-1`, which [listens for "Hey Siri"](VOICE-TRIGGER.en.md) through a read-only tap of the microphones (off by default) | `drivers/soc/adsp/`, `drivers/soc/audio/`, `drivers/soc/audio-output/`, `drivers/soc/audio-input/`, `userland/aop-audio-plugin/` |
| Battery and charging | macOS: `IOPMPowerSource`; Linux: `qcom_battmgr`, `sc8547a`, `bq27xxx_battery` (the EU OPD2415's bq27z561 gauge) | System battery level, external power connection and net charging/discharging state; a charging path chosen by source: the stock SUPERVOOC charger and PPS charge directly through the two SC8547A charge pumps, standard PD and QC at a fixed 9 V, back to 5 V with a backoff when a path fails; cell supervision: full and recharge detection, charge voltage and current by temperature, over-voltage stop; the System Settings charge limit, served by an AppleSMC endpoint in `ErhaiPower` (the `CHLS` key only): charging stops at the limit while the source powers the system (a SUPERVOOC charger through the charge pumps, whose current follows the load), and resumes 5 % below it; Bypass Power in the menu bar (`erhai-charge-hold`) stops it at the level of that moment, until the charger is unplugged; the system stays awake while it charges | `drivers/soc/power/`, `drivers/board/erhai/pump/`, `drivers/soc/adsp/` |
| Backlight | Linux: `ktz8866` | System brightness control, synchronized dual backlights (two KTZ8868) and display off/on | `drivers/board/erhai/backlight/` |
| Sensors (auto-brightness, True Tone and auto-rotation) | macOS: `IOHIDEventService` | Ambient-light sensor exposed as a native HID event service to CoreBrightness for automatic brightness, with the color of the light for True Tone; accelerometer-driven four-edge screen rotation with synchronized touch coordinate mapping; the temperatures of the CPU clusters, the GPU and the battery and the current and voltage of the battery as HID sensor services, for apps that read the hardware | `drivers/soc/sensors/`, `drivers/soc/adsp/`, `drivers/common/hid/` |
| Low Power Mode | macOS: Low Power Mode; Linux: the power-saver profile of Ubuntu on the same tablet | With Low Power Mode on in System Settings, Sm8750Policy switches to its power-saving profile: Sm8750Thermal caps both CPU clusters at about 2.4 GHz (the prime cluster at its nearest level, about 2.25 GHz) and Sm8750Gpu caps the GPU at 607 MHz, the lowest level that draws the whole desktop within a 120 Hz refresh | `drivers/common/policy/`, `drivers/soc/thermal/`, `drivers/soc/gpu/` |
| Memory bandwidth | Linux: `drivers/interconnect/qcom`, `dpu_core_perf.c`, `ufs-qcom.c`, `icc-bwmon.c`; the vendor device tree's `qcom,memlat` | Each user of the memory says how much it needs: the display by its refresh rate, the storage by its link's speed while commands run, the two CPU clusters by their frequencies. Sm8750Gpu adds the averages up and takes the highest peak as one vote for the memory controller; more for the display or the storage is voted at once, more for a cluster once it has lasted 8 ms, less after 64 ms. The GPU's GMU votes for the GPU itself. `sysctl machdep.sm8750_bandwidth` shows what each needs and the current vote | `drivers/common/include/Sm8750Bandwidth.h`, `drivers/soc/gpu/`, `drivers/soc/thermal/`, `drivers/soc/display/`, `drivers/soc/ufs/` |
| Sleep and wake | macOS: `IOPMrootDomain`; Linux: `pm8941-pwrkey` | `s2idle` deep sleep (core power domain off). What wakes it: the power key, opening the cover, a key of the attached cover while it is open (the cover stays powered for that, as with the stock system; a report of its own battery is not a key), a change of the USB-C port's power, and a time the user scheduled; maintenance the system schedules for itself does not. Whether a closed cover means sleep is macOS's decision, by the rule of a Mac: the drivers only report the cover and the power. Wi‑Fi rejoins after wake | `kernel/`, `drivers/soc/input/`, `drivers/soc/power/` |
| USB-C | macOS: `IOUSBHostFamily`; Linux: `ucsi_glink`, `dwc3`, `phy-qcom-qmp-combo` | One thread runs the whole port: Type-C UCSI role notifications, the SBU switch, the combo PHY shared by USB 3 and the display, and xHCI host controller loan/return switching; CDC-NCM networking and kernel logs are on by default, while the USB root shell, input injection and `erhai-bt-probe` require `--development`, see [Security](../SECURITY.en.md) | `drivers/soc/usb/`, `drivers/soc/power/`, `userland/usb-shell/` |
| Video codecs | macOS: VideoToolbox; Linux: `qcom/iris` | Iris VPU 3.5 driver attached to VideoToolbox by default: hardware decode for H.264, HEVC (8/10-bit), VP9 and AV1 plus hardware encode for H.264 and HEVC (8/10-bit); Chrome 158 or earlier decodes in software | `drivers/soc/video/`, `userland/video-service/` |
| External displays | Linux: `drm/msm/dp`, `phy-qcom-qmp-combo` | Sm8750Dp follows the plug, trains the link and sends the picture; Sm8750Dpu scans WindowServer's frames (eight bits, ten bits and BGR10_XR) out on mixers of the board's `[display.external]` without a copy, the pointer on its own pipe; the pipes of those mixers do not scale and do not read WindowServer's other formats (half floats, BGRA10_XR and B5G6R5), so a frame of one of those, or of another size than the mode, is first drawn at the mode's size by the 2D engine of Sm8750Gpu; to mirror a virtual display, as for AirPlay, WindowServer hands the copies to Apple's scaler, for which Sm8750Gpu answers under the same name, with the 2D engine as well; NativeGopDisplay is a second framebuffer with the modes of the display's EDID that the link carries: up to 5K at 60 Hz and 1440p at 144 Hz uncompressed, and beyond that with display stream compression (DSC) and forward error correction, such as 4K at 120 Hz; the driver's default is the largest uncompressed mode of at least 50 Hz that is no larger than the display itself, or the display's own size at 60 Hz compressed where the link carries it no other way; for a display less than 3840 wide the native modes are listed a second time at twice the size, from which macOS makes the HiDPI desktop of that size, while the hardware stays in the native mode. A display whose EDID says it plays sound is a sound output of its own while it is connected, 48 kHz stereo at 24 bits: the ADSP feeds the DisplayPort controller, and the volume is the display's | `drivers/soc/dp/`, `drivers/soc/display/`, `drivers/soc/audio/` |
| Cameras | macOS: CoreMediaIO, AVFoundation; Linux: `qcom/camss`, `sc1300cs`, `sc820cs` | Front and rear cameras registered as system cameras through a CoreMediaIO extension (`ErhaiCameraExtension`, `Front Camera` as default and `Back Camera`; one active stream at a time with immediate busy reporting on the other) that any app can use, at 30 fps, set upright by gravity, with 50/60 Hz anti-banding and autofocus of the rear camera; front/rear PNG capture through `ErhaiCamera.app` / `erhai-camera` (run with `sudo`); no concurrent dual-camera streaming | `drivers/soc/camera/`, `userland/camera/`, `userland/camera-extension/` |
| Torch | Linux: `leds-qcom-flash` | Both rear LED pairs lit steady at their rated 500 mA each (the second pair reads open on the maintainer's tablet, where only the first lights), derated by the module temperature at turn-on; controlled from the status panel and with `erhai-torch`, by root and the console user | `drivers/soc/torch/`, `userland/torch/` |

## Names

The OnePlus Pad 2 Pro's codename is `erhai`. Code common to the SM8750 / Adreno 830 uses the `Sm8750` / `sm8750-` (or `Adreno830`) prefix, and modules and tools specific to this tablet use `Erhai` / `erhai-`; everything new is named this way. Class and service names that stock macOS components match or look up (such as `AppleSmartBattery`) stay as macOS expects them; the project's own class names, service names and boot arguments are not stable during the preview, and the release notes mention a renaming.
