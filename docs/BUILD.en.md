<!-- SPDX-License-Identifier: BSD-2-Clause-Patent -->
# Building

[中文](BUILD.md)

This page is for developers: the computer route (building a bundle on a computer, installing, upgrading and recovering from it over USB), what a build needs and takes as input, the build targets and what they produce. To install on a tablet, installing on the tablet itself as in [Installation, upgrades and recovery](INSTALL.en.md) is all you need. Why the parts are designed the way they are is in [Architecture](ARCHITECTURE.en.md).

`tools/build` runs only on x86_64 Linux, from the source directory. `--inputs` and `--output` must both be outside the source directory: build products contain Apple and stock files that must not enter the repository.

## Two ways to build

| | Prebuilt mode (`--prebuilt auto`) | Source build (no `--prebuilt`, or `--from-source`) |
| --- | --- | --- |
| Local compilation | None. Boot firmware, kernel, driver objects, userland components and APFS tools come from the Release's prebuilt archives | Every component is compiled locally |
| Still done locally | Downloading Apple's system files, linking the kernel collection, assembling the system disk, scanning for the trust cache, packing the boot payload and the bundle | As on the left |
| Needs | See [Build computer](#build-computer) | In addition Docker, the Xcode SDKs and the KDK; see [Source build](#source-build) |
| Output directory space | 35 GiB | 75 GiB, plus 8 GiB on Docker's file system |

Only the `bundle` target accepts `--prebuilt` and `--from-source`; every other target builds from source.

## Preparing the computer route

The computer route runs the same flow code as the installer on the tablet: `tools/build` on the computer assembles a bundle, and `tools/install` drives `installer.img`, booted temporarily on the tablet, over the USB serial port, writing the same system partitions, except that it does not write the installer environment `EFI/erhai-installer/` to the ESP or add the "Install and update" boot menu entry (see [Upgrading from a computer](#upgrading-from-a-computer)). It also does what the tablet's installer does not: put extra files in the system, and install versions built from source.

### Build computer

| Item | Requirement |
| --- | --- |
| System | x86_64 Linux. `/dev/kvm` exists and the current user can read and write it (is in the `kvm` group) |
| Python | 3.12 or newer |
| Programs | On Ubuntu 24.04: `sudo apt install git tar cpio dpkg zstd file busybox-static qemu-system-x86 mtools python3-cryptography liblzfse1`. The check at the start of the build lists everything that is missing |
| Space | 35 GiB free on the file system of `--output`, which must support sparse files (ext4, XFS and Btrfs do). Building again in the same output directory needs about 25 GiB |
| Network | The first build downloads about 13 GiB of system files from Apple's servers and the prebuilt archives from this repository's GitHub Release |

Prebuilt mode needs no Docker, no Xcode, no KDK and no Apple account.

### Install computer

| Item | Requirement |
| --- | --- |
| System | Linux or macOS. It can be the build computer |
| Python | 3.11 or newer |
| Programs | `fastboot` (Android platform-tools; on Ubuntu, `sudo apt install fastboot adb`) |
| Files | The source of the same version used for the build, and the bundle directory the build produced |
| Connection | A USB-C data cable |

On Linux, install the udev rule once (run in the source directory). It lets the current user open the USB serial port of the installer environment and keeps ModemManager away from that port. Without it, or with an older copy, the installer stops before booting the tablet and prints these two commands. A macOS computer does not need this step.

```sh
sudo install -m 644 tools/installer/70-onepluspad-2pro-macos-installer.rules /etc/udev/rules.d/
sudo udevadm control --reload
```

### Getting the source

```sh
mkdir -p ~/erhai-macos
cd ~/erhai-macos
git clone --branch main https://github.com/yzddmr6/onepluspad-2pro-macos.git
cd onepluspad-2pro-macos
cat VERSION
```

The `main` branch changes only at a release and holds the latest [Release](https://github.com/yzddmr6/onepluspad-2pro-macos/releases); `cat VERSION` must print the version at the top of the Releases page. `dev` is work in progress: it does not match the Release's prebuilt archives and cannot be used to install. The source archive attached to a Release works as well.

Run every command below in the source directory. The examples on this page keep the download cache, the build output and the installation backups under `~/erhai-macos`, outside the source directory:

| Directory | Purpose |
| --- | --- |
| `~/erhai-macos/onepluspad-2pro-macos` | Source |
| `~/erhai-macos/inputs` | `--inputs`: download and product caches, reused by later builds |
| `~/erhai-macos/build` | `--output`: build output; the bundle is its `bundle-<layout>` |
| `~/erhai-macos/install-1` | `--work`: backups of the first installation, kept for good; every later installation uses a new directory |

## Building the bundle

Choose a layout (`--layout`) first. The installer shrinks Android's `userdata` to 16 GiB by default; layouts with Linux split the remaining space evenly between Linux and macOS.

| `--layout` | Systems | 512 GB model | 256 GB model |
| --- | --- | --- | --- |
| `macos` | macOS only (`userdata` keeps a 16 GiB placeholder) | macOS about 443 GiB | macOS about 201 GiB |
| `android-macos` | Stock Android and macOS | Android 16 GiB, macOS about 443 GiB | Android 16 GiB, macOS about 201 GiB |
| `linux-macos` | Ubuntu and macOS | Linux system 60 GiB and data about 162 GiB, macOS about 221 GiB | Linux system 60 GiB and data about 41 GiB, macOS about 100 GiB |
| `android-linux-macos` | Stock Android, Ubuntu and macOS | Android 16 GiB, Linux as in the row above, macOS about 221 GiB | Android 16 GiB, Linux as in the row above, macOS about 100 GiB |

The macOS figure is the size of the system disk; a 1 GiB `macos_esp` and an 8 MiB `macos_nvram` come in addition. Layouts with Linux only create empty Linux partitions; Ubuntu has to be prepared separately, see [Adding Ubuntu](#layouts-with-linux-adding-ubuntu).

**Language and region**: the installed system defaults to Simplified Chinese and China's time zone, and Wi‑Fi follows China's (CN) rules; all of this is decided at build time. To use the tablet in another country, or to replace the default account, write a recipe before building and pass it with `--recipe`; the format is in the [build guide](#custom-account-and-files).

Run with `--dry-run` first: it only checks and lists the steps it would run.

```sh
tools/build bundle --prebuilt auto --layout macos \
  --inputs ~/erhai-macos/inputs --output ~/erhai-macos/build --dry-run
```

When the check passes, build without `--dry-run`:

```sh
tools/build bundle --prebuilt auto --layout macos \
  --inputs ~/erhai-macos/inputs --output ~/erhai-macos/build
```

| Option | Meaning |
| --- | --- |
| `--prebuilt auto` | Downloads the prebuilt archives from the Release whose number is in `VERSION`. Without this option the build is a full source build, and the check reports missing SDKs, KDK and Docker |
| `--layout` | One of the four above. The installation must use the same layout |
| `--model` | The tablet model: `opd2413` (default, OnePlus Pad 2 Pro), `opd2409` (OPPO Pad 4 Pro), `opd2415` (OnePlus Pad 3). The stock partition tables give `super` a different size on each, and so the macOS partition, and the OnePlus Pad 3 has Wi‑Fi board data of its own: a bundle serves only the model it was built for |
| `--disk-gib 256` | **Required on the 256 GB model.** Without it the bundle is built for 512 GB, and the installer refuses it. Not every 256 GB tablet has the same number of sectors: [read it](#capacity-and-partitions) before building |
| `--android-gib N`, `--linux-gib N` | Optional sizes in GiB for Android's `userdata` (at least 16) and for Linux in total (more than 60, of which the system takes a fixed 60; at least 68 is recommended for a fresh installation). If you use them, pass the same values to the installer |
| `--inputs` | May be a new, empty directory. Downloaded prebuilt archives go to its `prebuilt/v<version>/`, cached build products to `products/` |
| `--output` | Must be outside the source directory. Keep it on the same file system as `--inputs`; otherwise the cache keeps a second copy of the system disk in `--inputs` |
| `--recipe` | Optional; sets the account, language and region (the region sets the Wi‑Fi country); see “Language and region” above |

The first step checks host programs, KVM, disk space and inputs, lists every problem at once and builds nothing:

```text
Preflight found 2 problem(s); nothing was built:
  - host: liblzfse not found (... Debian/Ubuntu package liblzfse1)
  - disk: /home has 20 GiB free; this build needs about 35 GiB
```

Fix them as described under [messages](#while-building) and run again. Each later step prints a `==>` line; a successful build ends with:

```text
==> Preflight: host tools, KVM, disk space and inputs are in place (prebuilt release mode: no Xcode, KDK or Docker)
==> Hydrated prebuilt artifacts (…) from …
==> XNU kernel (reused)
==> RAM installer
==> Desktop with the system disk sized for the macos layout; up-to-date products are reused
==> Stage 0 boot selector
==> Install bundle
Bundle: /home/you/erhai-macos/build/bundle-macos
Preview the installation (read-only), then add --erase-android to install:
  python3 tools/install --serial SERIAL --bundle /home/you/erhai-macos/build/bundle-macos --layout macos --work /path/to/private-install
```

The `Desktop` step takes longest: it downloads Apple's system files (printing progress), decrypts them and assembles the system disk inside a temporary Linux virtual machine. On failure the terminal ends with a Python error; the last `==>` line above it names the step. Running the same command again with the same output directory reuses what is finished and resumes unfinished downloads.

The bundle is in `~/erhai-macos/build/bundle-<layout>`, about 22 GiB. It holds Apple's files and the account data of this build: use it on your own computer only and do not upload or share it.

`bundle` runs, in order: the check → fetching the prebuilt archives (prebuilt mode only) → the XNU kernel → the RAM installer environment → the desktop (kernel collection, graphics, system disk, `BOOT.BIN`) → Stage 0 → packing. Each step prints a `==>` line; the build ends with `Bundle: <path>` and a command that previews the installation. The bundle is written to `bundle-<layout>` under `--output`.

Before the first step, `bundle` checks host programs and libraries, `/dev/kvm`, free space for the output directory and the inputs the mode needs (a source build also checks Docker and the space on its file system), lists every problem and exits without building anything. The complete list of checks is in [`tools/build-support/preflight.py`](../tools/build-support/preflight.py).

When an output directory already holds a `desktop` build, the kernel, drivers, firmware, graphics and system disk are reused once their inputs check out, and the system disk is rebuilt when its size or layout differs; the RAM installer environment, boot images and the bundle are regenerated every time. Build products are also cached by content hash under `products/` in `--inputs`, shared by all output directories, keeping the latest two of each kind; with `--inputs` and `--output` on the same file system, the system disk is cached as a hard link and takes no extra space.

| Option | Meaning |
| --- | --- |
| `--layout` | Required. `macos`, `android-macos`, `linux-macos` or `android-linux-macos`; sets the system disk size and the boot files in the bundle |
| `--disk-gib`, `--disk-sectors`, `--android-gib`, `--linux-gib` | The target tablet's capacity and partition sizes; see [Capacity and partitions](#capacity-and-partitions) |
| `--prebuilt auto\|DIR\|URL`, `--from-source` | How to build; see [Prebuilt archives](#prebuilt-archives) |
| `--recipe` | Account settings and extra files; see [Custom account and files](#custom-account-and-files) |
| `--update-only` | Packs only what `tools/install update` uses, as `update-<layout>`, without the system disk and the whole-ESP image |
| `--esp-files` | A directory of ESP files, by relative path, that are the same on every tablet. The installer generates the sensor calibration pack and the identity file per tablet: do not put them here, or every tablet would use one tablet's calibration |
| `--cryptex-in-system` | Lays the OS cryptex over the System volume instead of into Preboot; this changes Apple's System volume and is off by default |
| `--development` | A development build; see [Development builds](#development-builds). Cannot be combined with `--prebuilt` |
| `--dry-run` | After the check, only lists the commands it would run and whether the system disk would be reused or rebuilt |

A bundle can be large and contains Apple files and the account data of the build; keep it local.

### Capacity and partitions

The system disk's size follows from the layout and the target tablet's partitions, so the build needs to know the tablet's capacity:

- `--model`: `opd2413` (default, OnePlus Pad 2 Pro), `opd2409` (OPPO Pad 4 Pro) or `opd2415` (OnePlus Pad 3). The model decides the size of the macOS partition and the model's own stock files; the installer identifies the model from the tablet's partition table and refuses a bundle for another;
- `--disk-gib 256` or `512` (default 512) picks a standard capacity, 60817408 or 124196864 sectors of 4096 bytes; when the tablet has another number, give it with `--disk-sectors`, which takes precedence over `--disk-gib`. Some 256 GB tablets have 61716480 sectors. To read it, download `installer.img` from the Release, [enter fastboot](INSTALL.en.md#entering-fastboot) and run `python3 tools/install inspect --serial SERIAL --installer-image installer.img` (read-only): the number is in the line `Disk: N sectors`;
- `--android-gib`: the size of Android's `userdata`, at least 16, default 16;
- `--linux-gib`: the total size of the two Linux partitions, more than 60, of which `linux_rootfs` takes a fixed 60; at least 68 is recommended for a fresh installation. To upgrade an installed system, pass the actual total of the tablet's two Linux partitions (65 for the 64 + 1 GiB of older versions); by default the space after `userdata` is split evenly between Linux and macOS (within 8 MiB).

The installer reads the actual capacity from the tablet and accepts neither `--disk-gib` nor `--disk-sectors`; `--android-gib` and `--linux-gib`, when used, must be passed to it with the same values. The partition sizes of each layout are listed in [Building the bundle](#building-the-bundle). To enlarge macOS after the installation, use the installer on the tablet, which keeps the data of macOS; see [More space for macOS](INSTALL.en.md#more-space-for-macos). For a bundle built after that, pass the present sizes as `--android-gib` and `--linux-gib`.

The `macos` partition holds the system disk's store: a header block, a bitmap with one bit per page, then the pages (format in [Architecture](ARCHITECTURE.en.md#system-disk)). For a system disk of `N = ceil(disk bytes / 4096)` pages, the `macos` partition needs at least `4096 × (1 + ceil(N / 32768) + N)` bytes; the build takes the largest system disk the partition holds, rounded down to a whole MiB. On 512 GB the system disk is 453578 MiB for `macos` and `android-macos`, and 226273 MiB for `linux-macos` and `android-linux-macos`. To query it without the tablet:

```sh
python3 tools/installer-pack --print-disk-size-mib --layout linux-macos
```

### Custom account and files

`--recipe /path/to/recipe.toml` names a TOML file; `bundle`, `desktop` and `volumes` accept it. **A recipe replaces the default account settings as a whole**: keys missing from its `[settings]` are not filled in from the defaults, and a recipe with only `[[file]]` entries produces a system with no account that goes through Setup Assistant.

The defaults amount to:

```toml
[settings]
user = "erhai"
password = "yzddmr6"
auto_login = true
skip_setup = true
```

| `[settings]` key | Meaning |
| --- | --- |
| `user`, `password` | Short name (starts with a lowercase letter; lowercase letters, digits and underscores only) and password of the local administrator account, UID 501 |
| `auto_login` | Log in to this account automatically at startup |
| `reduce_transparency`, `reduce_motion` | Turn on the account's Reduce transparency and Reduce motion (Accessibility > Display); off by default, as on macOS |
| `skip_setup` | Skip Setup Assistant; defaults to true when `user` is set |
| `language`, `locale` | System language and region, default `zh-Hans` and `zh_CN`; with `language = "en"` the region defaults to `en_US`, other languages need `locale` too |
| `time_zone` | Time zone, such as `Europe/Berlin`; defaults to `Asia/Shanghai` when the region is `CN` and is otherwise left unset |

**The Wi‑Fi country follows `locale`**: the build takes the region part of `locale` as the Wi‑Fi regulatory country (default `CN`) and writes it into the boot argument `sm8750-wifi-country`. Changing the region in System Settings later does not affect it. To use the tablet in another country, set the matching `locale` in the recipe.

Each `[[file]]` puts a local file into the system disk or the project image:

| Key | Meaning |
| --- | --- |
| `source` | The local file; a relative path is taken from the recipe's directory |
| `path` | Where it goes, without a leading `/` |
| `volume` | `Data` (the system disk's data volume, the usual choice) or `Project` (the read-only project image; the path must be in one of the [project image](ARCHITECTURE.en.md#project-image)'s directories) |
| `mode` | Permissions such as `0o755`; the source file's permissions when omitted |
| `uid`, `gid` | Owner, default 0 |

An example in English with a German time zone:

```toml
[settings]
user = "alice"
password = "change-me"
auto_login = true
language = "en"
locale = "en_DE"
time_zone = "Europe/Berlin"

[[file]]
source = "files/motd"
path = "private/etc/motd"
volume = "Data"
mode = 0o644
```

The recipe and the build output contain the password and other account data; keep them on your own computer.

### Prebuilt archives

Values of `--prebuilt`:

- `auto`: downloads from `https://github.com/yzddmr6/onepluspad-2pro-macos/releases/download/v<VERSION>/`, where `<VERSION>` is the content of `VERSION` at the source root. The environment variable `ERHAI_PREBUILT_URL` replaces this address (with a mirror, for example); the file names stay the same;
- a URL: downloads the same files from that address;
- a local directory: uses the files in it.

The prebuilt archives are seven files, all attached to the Release:

| File | Content |
| --- | --- |
| `erhai-prebuilt-boot.tar.zst` | Stage 0, the board UEFI, the UniXNU boot menu, `Ext4Dxe.efi` and the device tree for the boot image |
| `erhai-prebuilt-userland.tar.zst` | The graphics driver, command-line tools, Wi‑Fi services, automatic rotation, the virtual machine tool and other userland components (no stock firmware) |
| `erhai-prebuilt-kernel.tar.zst` | The self-built XNU kernel and the unlinked object files of this project's drivers |
| `erhai-prebuilt-host-tools.tar.zst` | Statically linked APFS tools and the APFS kernel module for the helper virtual machine that assembles the system disk |
| `prebuilt-manifest.json` | The version, the build container and each component's version identifier, and for the upgrade on the desktop the macOS version and where to download the kernel collection |
| `installer.img` | The installation environment, an asset of its own: installing on the tablet starts it with `fastboot boot`, and the computer route starts the tablet with it too. It embeds the SHA-256 list of the four archives and the manifest above |
| `PREBUILT-SHA256SUMS` | The SHA-256 of the six files above |

If GitHub is slow, download these seven files into a directory by hand and use `--prebuilt /path/to/dir`. Files downloaded by `auto` or a URL are cached in `prebuilt/v<version>/` under `--inputs` and are not downloaded again.

Checks before use:

1. `PREBUILT-SHA256SUMS` must list exactly the other six files, and every SHA-256 must match;
2. a compliance check: the archives must contain no Apple files, no linked kernel collection, `BOOT.BIN` or system disk, no stock firmware, no development probes and no device calibration, and the kernel no trace of Apple's compiler runtime;
3. the version in `prebuilt-manifest.json` must equal the local `VERSION`, and the build container and every component's version identifier must equal those computed from the local source. Any difference stops the build with `Prebuilt release does not match this repository checkout`.

These checks catch damaged files, a wrong version and modified source, but they do not prove who made the files: the checksums come from the same Release as the archives, with no separate signature. Trusting the prebuilt archives means trusting this repository's Releases. If you do not, build from source.

The installer on the tablet does not recompute version identifiers: it checks the four archives it downloads against the list embedded in `installer.img` (`/opt/erhai/prebuilt.sha256` in the environment), so an installer image accepts the prebuilt archives of its own version only.

Apple's files are always handled on the user's own devices: they are downloaded from Apple's servers and checked against the SHA-256 in the lock file; linking the kernel collection, assembling the system disk and generating the trust cache happen on the tablet (or, on the computer route, on the computer).

Maintainers make the prebuilt archives from the output directory of a source build:

```sh
tools/build prebuilt --inputs /path/to/inputs --output /path/to/build --dist /path/to/dist
```

It completes any missing products, writes the four archives, the manifest and `PREBUILT-SHA256SUMS` first, then builds that list into `installer.img` with `tools/installer-build --prebuilt-sums`, appends `installer.img` to `PREBUILT-SHA256SUMS` and finally runs the same compliance check. Building the installation environment alone takes the same option:

```sh
python3 tools/installer-build --inputs /path/to/inputs --output /path/to/ram-installer \
  --prebuilt-sums /path/to/dist/PREBUILT-SHA256SUMS
```

Without `--prebuilt-sums` the environment carries no such list; the computer route can drive it, but it cannot install on the tablet.

### Trying an unpublished version on the tablet

The released `installer.img` fetches this version's assets (itself and the four prebuilt archives) from `v<VERSION>/` of the GitHub Release. To try a version that is not published yet on the tablet, build a test installer image that fetches them from your host:

1. Make the prebuilt archives from the output directory of a source build (see the previous section):

   ```sh
   tools/build prebuilt --inputs /path/to/inputs --output /path/to/build --dist /path/to/serve/v$(cat VERSION)
   ```

2. Build the test image from the same source, with `--release-base` set to an address the tablet can reach (without `v<VERSION>`), and put it in place of the output directory's `installer.img`:

   ```sh
   python3 tools/installer-build --inputs /path/to/inputs --output /path/to/test-installer \
     --prebuilt-sums /path/to/serve/v$(cat VERSION)/PREBUILT-SHA256SUMS --release-base http://192.168.1.10:8000
   cp /path/to/test-installer/installer.img /path/to/serve/v$(cat VERSION)/installer.img
   ```

3. Serve `/path/to/serve` from the host with any HTTP server, for example `python3 -m http.server 8000 --directory /path/to/serve`, reachable from the tablet's Wi‑Fi;
4. `fastboot boot` the test image and follow [Installing on the tablet](INSTALL.en.md#installing-on-the-tablet).

The environment downloads the prebuilt archives (checked against the embedded list) and the installation environment it writes to the ESP (`installer.img`, checked to be the one running) from `<URL>/v<VERSION>/`. Apple's files still come from Apple. Release images are built without `--release-base`.

## Installing from a computer

Put the tablet in bootloader fastboot and connect it.

### Preview first

```sh
python3 tools/install --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --layout macos --work ~/erhai-macos/install-1
```

The preview writes nothing. The installer starts a read-only RAM installer environment with `fastboot boot`, checks the model, project ID, serial number and partition table over USB serial, checks that the boot firmware can compute a memory map from this tablet's device tree, and then prints:

- `Model: …`, the model and project ID it recognized;
- the current partition table;
- `Proposed layout (all Android, Linux and macOS user data will be lost):` and the table after installation;
- a series of `PLAN` lines, each a step the execution will take;
- `Read-only plan. Add --erase-android to execute this destructive installation.`;
- `Returned to fastboot without issuing storage write commands.`, with the tablet back in fastboot.

Use a new, empty directory outside the source directory for `--work`; the execution stores its backups there.

**Where the stock Android boot partitions come from**: the installer keeps a copy of stock Android's `boot_a`, `init_boot_a` and `vendor_boot_a`, needed to restore Android and by the layouts with Android. The preview must show one of these `PLAN` lines:

| `PLAN` line | Source |
| --- | --- |
| `retain current stock triplet` | The tablet has the stock partition table; the current three partitions are used |
| `installer-device android-archive` | Ubuntu is installed (`linux_rootfs` exists); the stock partitions saved by Ubuntu's switcher are used |
| `copy original host Android triplet` | The files given with `--android-backup` |

If this project has been installed on the tablet before, always add `--android-backup` pointing to `backup/android/` in the `--work` of the earlier installation, such as `--android-backup ~/erhai-macos/install-1/backup/android`. Layouts without Linux are refused without it; layouts with Linux otherwise look for the stock partitions saved by Ubuntu's switcher on the Linux partition, and if they are not there, the execution fails only at its backup step. These files must be full partition images of this tablet's stock partitions; a modified boot image is not a stock backup. Leave it out when Android was installed again after this project (its full package wrote slot A's boot partitions): the installer then backs up what is on the tablet now.

If the earlier installation's `--work` is lost, extract `boot.img`, `init_boot.img` and `vendor_boot.img` from the full update package of the same version as the Android on the tablet, rename them to `boot_a.img`, `init_boot_a.img` and `vendor_boot_a.img` in one directory, and use that as `--android-backup`; the installer checks that each file's size equals its partition's.

### Then execute

When the preview is right, execute it by adding `--erase-android`. **This erases the user data of Android, Linux and macOS.**

```sh
python3 tools/install --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --layout macos --work ~/erhai-macos/install-1 --erase-android
```

If the preview had `--android-backup`, `--android-gib` or `--linux-gib`, keep them. To start a particular system on the first boot after installation, add `--next-boot macos|linux|android` (a system of this layout); it applies once and does not change the menu default.

### What happens during installation

1. **Bundle check**: the installer first computes the SHA-256 of the bundle files; this prints nothing.
2. **Tablet check**: it reads the fastboot variables, starts the RAM installer environment, checks the tablet and reads the sensor calibration.
3. **Backup**: it downloads the partition table and the three boot partitions of slot A to `--work/backup/`, and the stock Android boot partitions to `backup/android/`.
4. **Protecting `boot_a`**: it writes the RAM installer environment to `boot_a` and reads it back. From here on any reset only starts the read-only RAM installer environment, never the old system on changed partitions.
5. **Partitioning and writing**: it erases `userdata` and `metadata` and writes `macos_esp`, `macos_nvram` and `macos`; the system disk's header block is written last. The `fastboot flash` of `macos` prints nothing until it ends; one command may take up to 30 minutes.
6. **Tablet files**: it writes this tablet's identity and sensor calibration pack to the ESP.
7. **Trial boot**: it starts the new boot image with `fastboot boot`. The tablet starts macOS once and resets itself within 180 seconds back into the RAM installer environment; the computer waits up to 300 seconds and prints nothing meanwhile.
8. **Writing `boot_a`**: only after the default system started correctly does it write `boot_a` and read back the whole partition, then prints `Installation written and boot_a verified by temporary boot + full readback. Keep the host backup.` and restarts the tablet into the default system.

The tablet restarts by itself several times. Do not unplug the cable, press keys or interrupt the command; if it was interrupted, see [Installation stopped midway](#installation-stopped-midway).

Line prefixes in the output:

| Prefix | Meaning |
| --- | --- |
| `PLAN` | In a preview, an operation the execution will perform |
| `SERIAL` | A command run in the tablet's RAM installer environment |
| `HOST` | A `fastboot` command run on the computer; its output follows |
| `WARNING` | A problem that does not stop the run |
| `NEXT` | Something you have to do next |

On an error the output ends with a Python error; the useful part is the last line, such as `ValueError: …`. Look it up under [messages](#messages-on-the-computer-route).

### Partitions written

| Partition | On a fresh installation |
| --- | --- |
| `userdata`, `metadata` | Erased. `userdata` shrinks to 16 GiB or the size given with `--android-gib` |
| The space after `userdata` | Repartitioned: with Linux, `linux_rootfs` (60 GiB) and `linux_data`; then `macos_esp` (1 GiB), `macos_nvram` (8 MiB) and `macos` |
| `boot_a` | First the RAM installer environment; after the trial boot passes, the final boot image, read back in full, then [marked as started successfully](INSTALL.en.md#partitions-written) |
| `init_boot_a`, `vendor_boot_a` | Not written. Layouts with Android require them to be stock and refuse otherwise |
| Stock bootloaders and firmware (xbl, abl, tz, hyp, aop, devcfg, uefi), Android system partitions, slot B, vbmeta, persist and calibration partitions, dtbo, recovery, misc | Not written |

### After installation

- **Boot**: the `macos` layout starts macOS directly; multi-boot layouts show the boot menu and start macOS after 5 seconds. A computer installation does not add "Install and update"; see [Updating on the tablet](INSTALL.en.md#updating-on-the-tablet) when you want it.
- **Account**: logs in automatically as `erhai`, password `yzddmr6`, an administrator. Change the password by running `passwd` in Terminal.
- **Version**: in Terminal, `sw_vers` must show `ProductVersion` `27.3.1` and `BuildVersion` `26C91`; `ioreg -p IODeviceTree -n chosen -r -l | grep system-firmware-version` shows this project's version and a 12-digit commit.
- **Sensors**: if the installation printed `WARNING No sensor pack was built`, automatic brightness and rotation are off. Running an [upgrade](#upgrading-with-update) once with the same bundle adds the pack; the warning prints that command.
- **Backups**: keep the whole `--work` directory and this bundle. Restoring Android and resuming an installation need them.
- **Layouts with Linux**: the Linux partitions are empty; see [Adding Ubuntu](#layouts-with-linux-adding-ubuntu).

### Layouts with Linux: adding Ubuntu

The installer creates two empty partitions, `linux_rootfs` (60 GiB) and `linux_data`; this project does not supply an Ubuntu image, and an earlier Ubuntu and its data are not kept. At the end of the installation the installer prints the `NEXT` steps to add Ubuntu:

1. Prepare an Ubuntu root file system image and a data partition image for this tablet, from the [OnePlus Pad 2 Pro Ubuntu project](https://github.com/yzddmr6/onepluspad-2pro-mainline). The root file system must hold the boot files that project's switcher keeps for Ubuntu (`/var/lib/erhai/switch/ubuntu/`).
2. Mount the root file system image on the computer and install this repository's boot switch components into it; they generate `/boot/erhai/`, which the boot menu uses to start Ubuntu. `boot-switch` runs on the tablet, so build it with an arm64 cross compiler (Ubuntu package `gcc-aarch64-linux-gnu`):

   ```sh
   sudo env DESTDIR=/mnt/rootfs CC=aarch64-linux-gnu-gcc tools/boot-switch/linux/install
   ```

3. Unmount the image and, with the tablet in fastboot, erase and flash both partitions with the printed commands, for example:

   ```sh
   fastboot -s SERIAL erase linux_rootfs
   fastboot -s SERIAL -S 256M flash linux_rootfs /path/to/linux_rootfs.img
   fastboot -s SERIAL erase linux_data
   fastboot -s SERIAL -S 256M flash linux_data /path/to/linux_data.img
   ```

None of this writes `boot_a`.

## Upgrading from a computer

A tablet installed from a release does not need this chapter: from 1.3.0 on it upgrades on the macOS desktop, see [Updating on the tablet](INSTALL.en.md#updating-on-the-tablet). Installing from a computer or upgrading with `tools/install update` never writes `EFI/erhai-installer/` or adds "Install and update" to the boot menu; to add it, run `fastboot boot` on the new version's `installer.img` once and choose "Update to N" (not a reinstallation). This chapter is about upgrading with a bundle of your own.

Every upgrade starts with these three steps:

1. Keep the old bundle. A build in the same output directory replaces the `bundle-<layout>` of the same name, while going back and resuming need the old one:

   ```sh
   mv ~/erhai-macos/build/bundle-macos ~/erhai-macos/bundle-macos-old
   ```

2. Update the source:

   ```sh
   git fetch origin main
   git checkout --detach origin/main
   cat VERSION
   ```

3. Build the new version as in [Building the bundle](#building-the-bundle), with the installed layout, size options and recipe.

Then, as the new version's changelog says, [upgrade with update](#upgrading-with-update) or [reinstall macOS only](#reinstalling-macos-only).

### Upgrading with update

`update` keeps your files and settings: it never writes the Data volume, which holds them, and it does not change the partition layout or touch Android or Linux. It replaces the boot components, `BOOT.BIN`, `VERSION` and `UniXNU.efi` on the ESP (and `Ext4Dxe.efi` with Linux) with the scan of the system that an update on the tablet needs, and `boot_a` when needed. When the new version brings another macOS (or another assembly of it), it also replaces the system on the `macos` partition: the System and Preboot volumes, in the same APFS container as the Data volume. It also adds the iSCPreboot volume that the iBoot system container of an earlier version lacks, which costs 30 seconds at every start. It reads the installed system disk to decide: a disk laid out otherwise (another size, or System and Preboot volumes not where this version replaces them) is refused, with nothing written, and then needs [reinstalling macOS only](#reinstalling-macos-only).

Replacing the system needs the installation bundle `bundle-<layout>`, which carries the system disk, and as much free space in the container as the new system takes (about 20 GiB), and on the host as much as the bundle's `disk.sparse`. `--update-only` on `tools/build bundle` writes `update-<layout>`, without the system disk: it only updates the boot components of the same system and adds the volumes its iBoot system container lacks. Put the tablet in fastboot and preview:

```sh
python3 tools/install update --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --work ~/erhai-macos/update
```

The preview prints `Installed VERSION: …`, `Candidate VERSION: …`, `Project image: … -> …`, a `System: …` line (`System: OLD -> NEW: the System and Preboot volumes are replaced …` with how much it writes, or that the System and Preboot volumes are not written), `boot_a: unchanged` or `boot_a: re-hook required`, and ends with `Read-only update plan. Add --execute to apply updates; the Android partitions and the Data volume are untouched.`. Then execute:

```sh
python3 tools/install update --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --work ~/erhai-macos/update --execute
```

| Content | During an upgrade |
| --- | --- |
| System and Preboot volumes | Replaced when the system changes: the new system is written to free space first, its metadata and the store's bitmap are read back and compared, and it takes over in one step at the end; stopped before that step, the old system is still there and starts |
| `BOOT.BIN`, `UniXNU.efi` on the ESP | The old ones are renamed to `BOOT.PREV.BIN` and `UniXNU.prev.efi`, then the new ones take their names; when the system is replaced, `BOOT.PREV.BIN` is removed instead (it is for the old system); a `BOOT.BIN` whose last start did not reach the desktop is not kept when there is a `BOOT.PREV.BIN`, which then stays |
| `VERSION`, `Ext4Dxe.efi`, `EFI/DARWIN/scan/` (the scan of the system) on the ESP | Replaced |
| `boot_a` | Left alone when it matches the new bundle; otherwise the new boot image is trial-booted first and written only once the system starts, then read back in full; on failure the old `boot_a` and ESP files are restored. Either way it is [marked as started successfully](INSTALL.en.md#partitions-written) |
| Menu configuration `EFI/UniXNU/unixnu.toml`, the tablet's identity, the sensor calibration pack | Kept; a missing sensor calibration pack is added. `EFI/erhai-installer/` is not written, and "Install and update" is not added to the boot menu |
| Data volume (your files and settings), NVRAM, Android, Linux, the partition layout | Not touched by `update`. On the first start of a new system, the Data volume follows the system's template of it: what System Integrity Protection reserves for Apple's installers (such as `/Library/Apple`) becomes the template's, and elsewhere only entries the Data volume lacks are added, nothing it has changed |

The ESP files it replaces are first saved to `--work/update-backup/<time>/`, so the same `--work` can serve every upgrade. It ends with a line such as `ESP boot components updated. boot_a and the Data volume were not written.` and restarts the tablet into the new version. If it stops midway, run the same command again. The new ESP files are put on the ESP beside the old ones, as `.NEW`, before the system is switched; stopped after the switch, the next `update` finds them there and gives them their names. Stopped while replacing `boot_a`, which then holds the RAM installer or part of an image, it takes the previous `boot_a` from the backup in the same `--work` and finishes. With another `--work` it refuses and prints how to write the backup back.

`--reinstall-system` replaces the System and Preboot volumes even when they are the bundle's, keeping the Data volume: a repair.

The project's own components (graphics driver, Wi‑Fi and Bluetooth services, camera app, command-line tools, peripheral firmware) are all inside `BOOT.BIN`, so `update` replaces them too; see [Architecture](ARCHITECTURE.en.md#project-image).

**Layouts with Linux**: after an upgrade from 1.2.0 or earlier, update `boot-switch` in Ubuntu once more, even if you did so before. The old one clears the count of macOS's failed starts whenever Ubuntu starts, so a new version that does not start is not replaced by the previous one when Ubuntu is used in between. One from before 0.14.0 does not know the counts in the `macos_nvram` partition either, and Ubuntu stops at the boot menu after starting twice. Get the same version's source in the tablet's Ubuntu, run `sudo apt install gcc python3`, then `sudo tools/boot-switch/linux/install` in the source directory.

**Going back**: when a new version fails to start twice in a row, the boot firmware switches to `BOOT.PREV.BIN`, the previous version, by itself, tries the new version once more at the next start, and if that fails too stays with the previous one until the next update. After the first upgrade from 1.2.0 or earlier it does not stay: that older version clears the count of failed starts, so every start tries the new one twice first; later upgrades behave as described. There is no previous version after an update that replaced the system. To go back to an earlier version, run `update` with its installation bundle and the `tools/install` of the same version: it keeps the Data volume, and puts the earlier macOS back when that version has another. What applications of the newer macOS have upgraded, such as the Photos or Mail library, may not open in the earlier one.

### Reinstalling macOS only

When `update` cannot be used, you can reinstall only macOS: Android and Linux stay, with their data, and the files and settings on macOS are erased. Add `--keep-android-linux` to the installation command with the installed `--layout`, and preview:

```sh
python3 tools/install --serial SERIAL --bundle ~/erhai-macos/build/bundle-android-linux-macos \
  --layout android-linux-macos --work ~/erhai-macos/install-2 --keep-android-linux \
  --android-backup ~/erhai-macos/install-1/backup/android
```

The preview must show `Proposed layout (Android and Linux are kept; macOS user data will be lost):` and `PLAN GPT unchanged`, and no `erase userdata` or `erase metadata`. Then execute with `--execute` (not `--erase-android`):

```sh
python3 tools/install --serial SERIAL --bundle ~/erhai-macos/build/bundle-android-linux-macos \
  --layout android-linux-macos --work ~/erhai-macos/install-2 --keep-android-linux \
  --android-backup ~/erhai-macos/install-1/backup/android --execute
```

| Content | When reinstalling macOS only |
| --- | --- |
| Partition layout | Not changed |
| Android and Linux data (`userdata`, `metadata`, `linux_*`) | Kept |
| macOS system disk, ESP, NVRAM | Rewritten as in a fresh installation: **all files and settings on macOS are erased** |
| The tablet's identity and the menu configuration `EFI/UniXNU/unixnu.toml` | Read from the ESP first and written back after the ESP is rewritten |
| `boot_a` | Left alone when it already holds this bundle's boot image; otherwise trial-booted and written as by `update`. Either way it is [marked as started successfully](INSTALL.en.md#partitions-written) |

Conditions:

- macOS is installed, and every partition the bundle implies matches the tablet exactly. If the installation used `--android-gib` or `--linux-gib`, pass the same values to both the build and the installer; where macOS was given more space since, pass the present sizes;
- `--layout` has Android exactly when the installed layout has it; this command does not add or remove systems;
- add `--android-backup`; see [Preview first](#preview-first);
- `--work` is a new directory.

If it stops midway, run `resume` with the same bundle and `--work`, again with `--execute`; see [Installation stopped midway](#installation-stopped-midway).

## Recovering from a computer

Nearly every recovery needs the backups the installer left on the computer. Find where the tablet stopped, then follow that section.

### Where the backups are

| Location in `--work` | Content | Use |
| --- | --- | --- |
| `backup/gpt.bin`, `backup/table.txt`, `backup/backup.json` | The partition table before installation and its record | Restoring the partition table when restoring Android |
| `backup/current/` | Slot A's `boot_a.img`, `init_boot_a.img` and `vendor_boot_a.img` before installation | Returning to the previous system while the partition table is unchanged |
| `backup/android/` | The three stock Android boot partitions | Restoring Android; `--android-backup` for later reinstallations of layouts without Linux |
| `backup/bootloader/` | This tablet's own `abl_a`, `abl_b`, `engineering_cdt_a` and `engineering_cdt_b` | Kept only: the installer does not write these partitions |
| `install-state.json` | How far the installation got | `resume` after an interruption |
| `identity/IDENTITY.BIN` | The identity generated for this tablet | Record |
| `update-backup/<time>/` | The ESP files before each upgrade; when `boot_a` was replaced, the previous `boot_a.img` and its record, `backup.json` | Going on after an interrupted upgrade; going back after an upgrade |

Keep the whole `--work` directory of every installation and upgrade, and the matching bundle (recovery uses its `installer.img`). These backups hold only the partition table and the boot partitions, not your files. Slot B is not a fallback.

### The tablet does not boot

When a new version fails to start twice in a row, the boot firmware first switches to the previous `BOOT.PREV.BIN`; if that fails as well, it stops in the boot menu with `failed twice in a row; automatic boot paused`. You can then choose another system or `Fastboot` in the menu. If the menu does not come up, hold the power key to force a restart, [enter fastboot](INSTALL.en.md#entering-fastboot), and then:

- See the tablet's current state (read-only, writes nothing):

  ```sh
  python3 tools/install inspect --serial SERIAL --installer-image ~/erhai-macos/build/bundle-macos/installer.img
  ```

  It starts the RAM installer environment, prints the current partition table, checks the memory map and returns to fastboot.
- After an upgrade: run `update` again with the old installation bundle and the `tools/install` of the same version.
- Back to stock Android: see [Restoring Android](#restoring-android-from-a-computer); this erases data.
- Install again: follow [Installation](#installing-from-a-computer) with a new `--work`; this erases data.

### Installation stopped midway

The installer stops at the first error and does not retry writes. Judge from the last output how far it got; if unsure, run `inspect` from the previous section first.

| Stage | Where the tablet is | How to return |
| --- | --- | --- |
| Preview, or execution before the first write | RAM installer environment; it returns to fastboot after 900 seconds without a command from the computer | Nothing changed. Once it is back in fastboot, `fastboot -s SERIAL reboot` returns to the previous system |
| `boot_a` holds the RAM installer environment, the partition table is unchanged | Every restart enters the RAM installer environment and then fastboot | Flash back the saved `boot_a` (commands below) |
| The partition table is changed, erasing or flashing unfinished | As above | `resume` with the same bundle and `--work` (commands below) |
| The trial boot failed | As above; `boot_a` still holds the RAM installer environment | Run `resume` once; if it fails again, [restore Android](#restoring-android-from-a-computer) and open an issue |
| The partition table is incomplete | As above | `resume` refuses. Write no partition, keep the whole `--work` and open an issue with the installer's full output |

While the partition table is unchanged, flash back the saved `boot_a`:

```sh
fastboot -s SERIAL flash boot_a ~/erhai-macos/install-1/backup/current/boot_a.img
fastboot -s SERIAL reboot
```

Once the partition table is changed, resume with the same bundle and the same `--work`. Preview without `--erase-android` first, then execute with it; an installation that keeps Android and Linux uses `--execute`. The `resume` command the installer prints on an error can be used as is.

```sh
python3 tools/install resume --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --work ~/erhai-macos/install-1
```

```sh
python3 tools/install resume --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --work ~/erhai-macos/install-1 --erase-android
```

`resume` requires the tablet's partition table to equal the saved plan exactly and does only the steps not yet recorded as done. It is for new installations not yet in use, never for a system already in daily use.

**Do not erase `boot_a` yourself**: this tablet's ABL refuses `fastboot boot` (`Load Error`) when `boot_a` has no AVB footer, and the installation can then not continue.
### Restoring Android from a computer

This restores the partition table from before installation and stock Android. **It erases `userdata` and `metadata`.** With the tablet in fastboot, preview the plan first:

```sh
python3 tools/install restore-android --serial SERIAL \
  --installer-image ~/erhai-macos/build/bundle-macos/installer.img \
  --backup ~/erhai-macos/install-1/backup
```

Then execute with `--erase-android`:

```sh
python3 tools/install restore-android --serial SERIAL \
  --installer-image ~/erhai-macos/build/bundle-macos/installer.img \
  --backup ~/erhai-macos/install-1/backup --erase-android
```

For `--backup`, use `--work/backup` of the first installation, which records the partition table from before this project changed it; a later backup already has the macOS partitions, and with one the stock partition table is restored. The installer checks that the backup belongs to this tablet and disk, flashes the three stock boot partitions back, restores the partition table, erases `userdata` and `metadata`, starts Android (for one in slot B it flashes no boot partitions and switches to slot B at the end) and prints `Original Android boot and GPT restored. Complete Android setup again.`. Erased Android files and earlier Linux and macOS installations cannot be recovered. The bootloader stays unlocked.

## Messages on the computer route

Look up the start of the message the tool printed. When the installer fails, the terminal ends with a Python error: read its last line. Build check problems are listed one per line, starting with `  - `. For a message not listed here, keep the full output and open an issue; see [How to collect logs](FAQ.en.md#how-to-collect-logs).

When the installer fails after starting the RAM installer environment (a preview included), the tablet stays in that environment and returns to fastboot after 900 seconds without a command. Running the installer again before then stops at `HOST fastboot … getvar is-userspace` and fails with `TimeoutExpired` after 120 seconds; wait for fastboot, or hold the power key to force a restart and [enter fastboot](INSTALL.en.md#entering-fastboot) again.

### While building

| Message | Meaning | What to do |
| --- | --- | --- |
| `host: x86_64 Linux is required` | Not an x86_64 Linux computer | Use an x86_64 Linux computer |
| `host: Python 3.12 or newer is required` | Python is too old | Install Python 3.12 and run the build with it: `python3.12 tools/build bundle …` |
| `host: … not found (…; Debian/Ubuntu package …)` | A program is missing | Install the package named in parentheses |
| `host: tar is not GNU tar`, `host: a statically linked busybox is needed` | GNU tar or a static busybox is missing | Install `tar` and `busybox-static` |
| `host: liblzfse not found` | liblzfse is missing | Install `liblzfse1` |
| `host: Python package cryptography not found` | Python cryptography is missing | Install `python3-cryptography` |
| `host: /dev/kvm is missing or not readable and writable by this user` | KVM is not usable | Enable virtualization (Intel VT-x or AMD-V) in the firmware settings, run `sudo usermod -aG kvm $USER` and log in again |
| `input: … missing from …`, `host: docker not found`, `the Docker daemon is not usable` | These are the SDKs, KDK and Docker of a source build | Most likely `--prebuilt auto` is missing; for a real source build see [Source build](#source-build) |
| `disk: … has N GiB free; this build needs about M GiB` | Not enough space for the output directory | Free space, or move `--output` to a larger disk |
| `project: pins/kernel-build.lock.toml [container] image must end in …` | The source was modified and no longer matches the lock file | Use an unmodified release checkout |
| `Build outside the source repository to keep Apple and stock files local` | `--output` is inside the source directory | Move it outside |
| `argument --disk-gib: invalid choice` | Only 256 and 512 are accepted | For other capacities use `--disk-sectors`; see [Capacity and partitions](#capacity-and-partitions) |
| `Prebuilt release does not match this repository checkout` | The source is not the version of the Release | Use the `main` branch as in [Getting the source](#getting-the-source); with modified source, do a full source build |
| `Failed to download …`, `SHA-256 mismatch downloading …`, `… is missing …` | The prebuilt archives failed to download or are incomplete | Check the network and proxy and run again; or download them by hand, see the [build guide](#prebuilt-archives) |
| `Prebuilt directory not found` | The local directory given to `--prebuilt` does not exist | Fix the path |
| `Prebuilt compliance gate failed` | The prebuilt archives' content is not what it must be | Do not use these files; open an issue |
| `…: the download keeps failing (…); run again to resume`, `…: incomplete download; run again to resume` | A download from Apple was interrupted | Run the same command again; the download resumes |
| `cannot download the decryption key of Apple's system image from …` | Apple's key server cannot be reached, after about 4 minutes of automatic retries; the downloaded system image is kept | Check that the network reaches the server named in the message, or set a proxy, and run the same command again; if you have the key file, place it as in [Reuse encrypted Apple images](#reuse-encrypted-apple-images) |
| `…: not enough free space in … for N MiB` | Not enough space to download or decrypt | Free space and run again |
| `…: no local header at …: the IPSW no longer has the pinned layout` | The file on Apple's server changed | Open an issue; the files can also be placed in `--inputs` as the [build guide](#inputs) describes |
| `set language and locale`, `desktop options require a user`, `invalid local account name`, `supply a nonempty account password` | The `[settings]` of `--recipe` are wrong | Fix them as the [build guide](#custom-account-and-files) describes |

### Before the installer starts the tablet

| Message | Meaning | What to do |
| --- | --- | --- |
| `argument action: invalid choice`, `unrecognized arguments` | The command has an option the installer does not know | The capacity options `--disk-gib` and `--disk-sectors` belong to the build only; the installer reads the actual capacity from the tablet |
| `--execute applies to update and install --keep-android-linux; …`, `update erases nothing and executes with --execute`, `--keep-android-linux applies to install, …` | The wrong execute option | A fresh installation, `resume` and `restore-android` use `--erase-android`; `update` and reinstalling macOS only use `--execute` |
| `--android-gib and --linux-gib apply to install`, `--linux-gib requires a Linux layout` | A size option in the wrong place | Give them to an installation (not `update`) only, and `--linux-gib` only with a Linux layout |
| `--next-boot … is not in layout …` | The layout does not have that system | Pick a system of the layout |
| `Only active slot A is supported` | Slot B is active | Without this project installed, return to slot A as described under [Tablet](INSTALL.en.md#tablet); with it installed, run `fastboot --set-active=a` |
| `Use bootloader fastboot, not fastbootd` | The tablet is in fastbootd | `fastboot -s SERIAL reboot bootloader`, then the checks in [Entering fastboot](INSTALL.en.md#entering-fastboot) |
| `Unlock the tablet before installation` | The bootloader is locked | Unlock it first |
| `TimeoutExpired` (stopped at `HOST fastboot … getvar`) | The tablet is not in fastboot, or the serial number is wrong | Check `fastboot devices` |
| `… digest differs`, `… file size differs`, `Missing …` | The bundle is damaged or incomplete | Build it again, or copy the bundle directory again |
| `Unknown bundle format`, `Expected installer bundle format 2` | The bundle and the source are different versions | Build again from this source |
| `An update bundle requires update without --installer-image` | An `--update-only` bundle was used to install | Build a full bundle without `--update-only` |
| `This user cannot open the installer USB serial port`, `ModemManager is running …` | The udev rule is missing or outdated | Install the [udev rule](#install-computer) as printed and retry |

### While checking the tablet and the bundle

| Message | Meaning | What to do |
| --- | --- | --- |
| `Installer USB serial did not appear` | The USB serial port of the installer environment did not appear within 120 seconds | Try another cable or USB port and make sure the udev rule is installed; otherwise name the port with `--port` (Linux `/dev/ttyACM0`, macOS `/dev/cu.usbmodem…`) |
| `Multiple serial devices; select one with --port` | The computer has more than one candidate port | Name it with `--port` |
| `Wrong tablet model`, `Wrong board project ID`, `Serial port belongs to a different tablet` | Not a supported model, or `--serial` is not this tablet | Check the model and the serial number in `fastboot devices` |
| `The GPT matches no supported model: super ends at sector N …` | `super` does not end where the stock table of any supported model ends it, so the model is not known | Nothing was written. Open an issue with the full output |
| `Project ID … is not one of the …'s` | The model the partition table shows and the project ID do not agree | Nothing was written. Open an issue with the full output |
| `This bundle is for the …; build one for this tablet with --model …` | The bundle was built for another model | Rebuild with the `--model` given |
| `The boot firmware cannot build a memory map from this tablet's device tree` | The boot firmware cannot handle this tablet's device tree | Nothing was written. Open an issue |
| `This changes the partition table, which holds partitions the installer does not know: …` | You made partitions of your own. Updates and reinstalling macOS only do not change the partition table: they work and leave those partitions alone. A fresh installation, a change of the sizes and restoring Android write the table anew | Back up and delete the partitions listed, then try again |
| `Only supported UFS disk geometries …`, `Protected partition N differs …`, `Unrecognized partition layout`, `Overlapping or out-of-order partitions` and the other partition table checks | Another tool changed the partition table into one the installer does not know | Stop, do not edit the partition table yourself, and open an issue with the full output |
| `Bundle was built for a different layout` | `--layout` differs from the build | Use the layout of the build |
| `This bundle is for a N-byte macos partition; the plan gives M` | The bundle was built for another capacity or other partition sizes | Build again for this tablet: add the `--disk-sectors` the message names, and pass the same `--android-gib` and `--linux-gib` as the installation |
| `android-gib must be at least 16 GiB`, `linux-gib must be more than the 60 GiB of linux_rootfs`, `The macos partition needs at least 64 GiB`, `No room for …`, `The system disk store needs …` | Partition sizes out of range | Adjust `--android-gib` and `--linux-gib`, and build again with the same values |
| `boot_a holds the Android kernel, and layout … would drop it`, `boot_a has no Android kernel, and layout … would add it` | When reinstalling macOS only, the layout differs from the installed one | Use the installed layout; to add or remove Android, install afresh |
| `The ESP has no EFI/DARWIN/IDENTITY.BIN`, `The ESP holds an unreadable …` | An earlier installation stopped before it wrote the identity | Run `resume` with that bundle and `--work`; for an installation on the tablet, start `installer.img` and go on there |
| `Keeping Android and Linux needs partition N …` | With this bundle, reinstalling macOS only would move a partition | Pass the `--android-gib` and `--linux-gib` of the installation and build with the same values; switch to a fresh installation only if erasing all data is acceptable |

### While writing

| Message | Meaning | What to do |
| --- | --- | --- |
| `Backup already exists; choose a new --work directory and retain the old backup` | This `--work` has been used | Use a new directory and keep the old one |
| `Reinstallation needs the original --android-backup triplet` | The tablet has no stock Android boot partitions to take | Add `--android-backup` pointing to the earlier installation's `--work/backup/android`; see [Preview first](#preview-first) |
| `Supply a full original boot_a.img in --android-backup` (or `init_boot_a`, `vendor_boot_a`) | A file is missing from `--android-backup`, or its size differs from the partition | Use full-size stock partition images |
| `boot_a holds the RAM installer that an earlier installation put there before it stopped` | An earlier installation stopped midway; `boot_a` is not stock | Use that installation's `--android-backup` as printed, or flash its `backup/current/boot_a.img` first |
| `Current boot is Linux; supply --android-backup`, `Current boot already carries Stage 0; supply --android-backup` | `boot_a` is not stock Android | Add `--android-backup` |
| `RuntimeError` right after `SERIAL installer-device android-archive` | The Linux partition has no stock Android boot partitions saved by Ubuntu's switcher | Use a new `--work` and add `--android-backup` |
| `Android is in slot B …`, `Android has not finished a system update …` | Android would not start after the installation | Nothing was written. See the [FAQ](FAQ.en.md#the-installer-says-that-android-is-in-slot-b-or-has-not-finished-an-update) |
| `Live init_boot_a, vendor_boot_a differ from stock Android` | Layouts with Android require these two partitions to be stock | Restore stock Android first |
| `… transfer mismatch`, `… readback mismatch`, `Incomplete … backup` | A USB transfer failed its check | Try another cable or USB port. Run again (with a new `--work`) while the partition table is unchanged, otherwise `resume` |
| `Fastboot has stale geometry for …` | fastboot still uses the old partition sizes | `fastboot -s SERIAL reboot bootloader`, then `resume` |
| `Trial boot did not return to the RAM installer within 300 s` | The trial boot did not come back to the installer environment; `boot_a` was not written | Hold the power key to force a restart, enter fastboot and run the `resume` command in the message |
| `Temporary boot of hooked boot_a did not clear the boot guard counters; boot_a was not written` | The trial boot did not reach the desktop; `boot_a` was not written | Run `resume` once; if it fails again, restore Android and open an issue |
| `boot_a readback differed from the written image` | `boot_a` read back differently after writing; the installer environment was put back into `boot_a` | Run `resume` as the `NEXT` lines say |
| `GPT verification failed`, `Written GPT differs from plan`, `Active slot changed` | The partition table or active slot is not as expected | Stop, keep `--work` and open an issue with the full output |
| `Resume requires the original tablet and bundle`, `Live GPT differs from saved plan` | `resume` got another bundle, `--work` or tablet | Use the original bundle and `--work` |
| `This installation erases userdata and metadata; resume it with --erase-android` | The wrong option to resume a fresh installation | Use `--erase-android` |
| `subprocess.CalledProcessError: … fastboot …` | A fastboot command failed; the reason is in the output above it | Check the cable and USB port, then `resume` |
| `WARNING No sensor pack was built` | The sensor calibration could not be read; installation goes on | Run `update` once with the same bundle after installation |
| `WARNING boot_a is not marked as started successfully: …` | The installation or update is complete, but `boot_a` could not be marked as started successfully in the partition table, so the bootloader starts slot A only 7 times | Use the tablet as usual. If it later stops in fastboot, run `fastboot --set-active=a && fastboot reboot` |
| `Do not restart or power off the tablet: …` | One copy of the partition table on the disk of `boot_a` could not be restored; the other is complete. The installer stops, and the tablet stays in the installer environment without returning to fastboot after 900 seconds | Do not restart, power off or hold the power key; keep the tablet powered and open an issue with the full output |

### While upgrading

| Message | Meaning | What to do |
| --- | --- | --- |
| `the installed system disk has no System and Preboot volume in slots …: install anew`, `the installed system disk has … pages …: install anew` | The installed system disk is laid out otherwise than this version replaces | [Reinstall macOS only](#reinstalling-macos-only) or install afresh |
| `The installed system is not this bundle's and an update bundle carries none` | The new version brings another system, and `update-<layout>` has no system disk | Use the installation bundle `bundle-<layout>` |
| `not enough free space in the container` | The Data volume leaves less free space than the new system takes | Free space in macOS, or reinstall macOS only |
| `macos partition size differs from bundle` | The bundle's size options differ from the installation's | Build again with the `--disk-gib`, `--android-gib` and `--linux-gib` of the installation; where macOS was given more space since, pass the present sizes for the last two |
| `Linux presence differs from bundle layout` | The layout differs from the installed one | Build again with the installed layout |
| `Missing typed macOS partitions` | No recognisable installation of this project on the tablet | Install afresh |
| `boot_a does not carry the unified Stage 0 boot image; reinstall with a full bundle` | A very early version is installed | Install afresh |
| `Temporary boot of updated boot_a did not clear the boot guard counters; original boot_a and ESP updates were rolled back` | The new boot image did not reach the desktop; everything was restored | Nothing changed. Open an issue |
| `Trial boot did not return to the RAM installer within 300 s` | The trial boot did not come back | Force a restart into fastboot and flash back the saved `boot_a` named in the message, or run `update` again |
| `Updated boot_a readback mismatch; restored original boot_a and ESP files` | `boot_a` read back differently and was restored | Check the cable and run `update` again |

### While restoring

| Message | Meaning | What to do |
| --- | --- | --- |
| `Backup belongs to a different tablet or disk` | The backup is not this tablet's | Use this tablet's backup |
| `GPT backup differs from saved record`, `Original Android triplet backup differs` | Backup files were changed or damaged | Use an intact backup |
| `Android was updated after this backup was made …` | Android took a system update after the backup; the boot partitions in the backup do not fit the updated system, which would not start | Nothing was written and macOS works as before. Take the three boot images from the full package of the version there now, put them in a directory as in [Preview first](#preview-first), and run again with `--android-backup` |
| `Protected partitions differ from backup` | The stock partitions differ from the time of the backup | Stop and open an issue |
| `GPT verification failed`, `Written GPT differs from plan` | The restored partition table failed its check | Stop, keep the backup and open an issue |

## Source build

### Host requirements

On top of the [build computer](#build-computer) requirements:

- Docker, usable by the current user (in the `docker` group). Every compiler runs in the build container `erhai-macos-build`, an ordinary unprivileged container whose CPU limit follows the host's available CPUs; with `ERHAI_PULL_IMAGE=1` the pinned image is pulled from GHCR, otherwise it is built locally from `tools/build-support/Dockerfile`;
- host tools: on Ubuntu 24.04, `sudo apt install git patch tar xz-utils cpio dpkg zstd file busybox-static qemu-system-x86 mtools python3-cryptography liblzfse1 docker.io`;
- space: 75 GiB for the output directory and 8 GiB on Docker's file system, plus the SDKs and KDK in `--inputs`.

Parallelism defaults to the host's available CPUs; the environment variable `ERHAI_BUILD_JOBS` changes it.

### Inputs

The stock firmware shipped with the repository is in `firmware/vendor/erhai/`: the C.34 UEFI configuration, four Adreno firmware files, six WCN7860 files, the NT36536 touch firmware and the Iris VPU video firmware. The build reads and checks them directly. Their stock partitions, member paths and SHA-256 are in the [firmware manifest](../pins/vendor-firmware.lock.toml). Other firmware is not packed but read by the drivers from the tablet's stock partitions: the ADSP firmware from `modem_a` (`modem_b` if that fails) and the Bluetooth firmware from `bluetooth_a`; the installer reads the sensor calibration from `persist` and generates a pack per tablet.

Every other input goes into the directory given by `--inputs`; the build downloads missing pinned dependencies as needed. Versions, URLs, file names and SHA-256 are in `pins/kernel-build.lock.toml`, `pins/apple.lock.toml` and `pins/firmware.lock.toml`; TurnipMetal, the Metal driver, is in `pins/turnipmetal.lock.toml`, and its own `pins/` has the Mesa and LLVM it uses.

| Path in `--inputs` | Source and use |
| --- | --- |
| `iPhoneOS26.5.sdk/` | Source build only. The iPhoneOS SDK of Xcode 26.5, for XNU. Extract it from the `.xip` with `tools/apple-sdk` (see [below](#apple-sdks-on-linux)) |
| `MacOSX26.1.sdk/` | Source build only. The macOS SDK of Xcode 26.1, for kernel extensions and desktop programs. Extract it with `tools/apple-sdk`; when copying from a Mac, copy the SDK directory's contents and keep its symbolic links |
| `Kernel_Debug_Kit_26.5.2_build_25F84.dmg` | Source build only. The matching KDK from Apple Developer Downloads (sign-in required), as the unchanged `.dmg`; the build reads it directly and checks its SHA-256 |
| `apple/<build>/<file name>` | Optional members extracted from the IPSW named in the lock file. The kernel collection uses `26C91/kernelcache.release.mac17j`. If Apple's download address stops working, put 26C91's three system images (plain names in the lock file), the static trust cache and the System and App trust caches here |
| `ubuntu-pad2pro-v1.0.2-setup-boot.img` | Optional: the pinned setup boot image of the OnePlus Ubuntu release. The installation environment uses its Linux kernel, device tree and firmware, the boot image its device tree; both are checked by SHA-256 |

For an SDK, only `SDKSettings.json` is checked, against `settings_sha256` in the lock file, not the whole SDK.

For an offline build, put the other pinned files into the input directory under their `filename`; the three LLVM source archives TurnipMetal uses go there under the names in their download URLs: `llvm-21.1.8.src.tar.xz`, `cmake-21.1.8.src.tar.xz` and `third-party-21.1.8.src.tar.xz`. Optional Git caches go under `git/`, named `builder`, `xnu`, `refer-libdispatch`, `refer-libplatform`, `refer-AvailabilityVersions`, `ArmCpu`, `ArmDTPlatform`, `TurnipMetal`, `mesa`, `krunkit`, `libkrun` and `edk2`; `git/uefi/` holds the UEFI source with its submodules checked out at the paths of the firmware lock file. The helper virtual machine's three Ubuntu packages (`guest.debs` in `pins/image-tools.lock.toml`) and the APFS tool sources (`apfsprogs-1bd1c1c2.tar.gz`, `linux-apfs-rw-03187127.tar.gz`) can also be placed in the input directory under their original names. The crates of krunkit and libkrun are Cargo's to fetch, into `krunkit/cargo/` of the output directory; offline, copy that directory from an output directory that has it.

### Apple SDKs on Linux

Download the `.xip` of Xcode 26.5 and Xcode 26.1 from Apple Developer Downloads (links in `pins/kernel-build.lock.toml`, sign-in required) and extract them with one command:

```sh
tools/apple-sdk --inputs /path/to/inputs Xcode_26.5_Apple_silicon.xip Xcode_26.1_Apple_silicon.xip
```

The tool decompresses the `.xip`'s pbzx stream in parallel, reads the cpio archive in it directly and keeps only `iPhoneOS*.sdk` and `MacOSX*.sdk`, placing them in the input directory only when the SHA-256 of `SDKSettings.json` matches the lock file; SDKs of other versions are reported and dropped, and SDKs already in place are skipped. The Xcode archives are not needed afterwards. A Command Line Tools `.pkg` has the same structure and can be read the same way.

### Reuse encrypted Apple images

Put the `.dmg.aea` files named in the lock file in `inputs/apple/<build>/`. If you have the matching Apple FCS PEM, put it at `inputs/apple/<build>/keys/<full .aea file name>.fcs.pem`. The build checks the ciphertext and key digests and decrypts in the output directory; without a local key it fetches the key from Apple. Decrypted images can also be placed in the same directory under the plain names in the lock file. [Apple members and digests](../pins/apple.lock.toml)

### Reproduce the bundled stock firmware

A normal build does not need this. The command below reproduces the bundled C.34 UEFI configuration and the four Adreno firmware files from the tablet's Ubuntu into a separate input directory, for comparison or maintenance:

```sh
python3 tools/stock-inputs.py --ssh user@tablet --inputs /path/to/inputs
```

The tablet needs Python 3, `lsblk` and SSH access; compressed firmware is unpacked with the tablet's `zstd`. The SSH account must be able to read the active UEFI partition; without direct read access the tool tries `sudo -n cat`, and if needed it queries partition attributes with a read-only `sudo -n blkid -p`; all output stays on the build host. The tool checks the active slot from the kernel command line, bootconfig and device tree; when the bootloader omits the slot, it identifies the slot from the GPT active and unbootable bits of the two boot partitions, then extracts `SecParti.cfg` from the matching `uefi_a` or `uefi_b`. GPU firmware is read from `/usr/lib/firmware/qcom`, including the model-signed ZAP under `sm8750/erhai`; generic Linux firmware may differ from C.34 even under the same name.

## Developer targets

`tools/build <target> --inputs /path/to/inputs --output /path/to/build`. `bundle` calls the targets below in turn; run one by hand to change or debug that step alone.

| Target | Products |
| --- | --- |
| `kernel` | The patched arm64e XNU: `builder/out/k27/kernel.macho` |
| `kernel-update` | When only implementation changes were appended to the XNU patches: fast-forwards the derived tree and recompiles the changed kernel objects |
| `collection` | The kernel collection `kernelcollection.bin` (`kernelcollection-persistent.bin` with `--persistent-data`) |
| `firmware` | The board UEFI with DarwinBoot, `erhai.fd`; with `--esp`, `erhai-esp.fd`, which starts the boot menu from the ESP, together with `UniXNU.efi` and `Ext4Dxe.efi` |
| `stage0` | `stage0.bin` |
| `boot` | A boot image; without a system disk, a diagnostic kernel boot |
| `volumes` | The system disk and the project image |
| `desktop` | The complete desktop: graphics, tools, system disk, kernel collection and boot payload |
| `graphics` | The Metal driver `graphics/TurnipMetal.bundle`, the GPU firmware loader and the probe |
| `utilities`, `wifi`, `rotate`, `krunkit`, `torch`, `virt`, `dp`, `camera` | Single userland components or driver groups, for debugging |
| `prebuilt` | The prebuilt archives; see [Prebuilt archives](#prebuilt-archives) |

Use a new output directory after changing the toolchain, the kernel headers or the recipe.

### Complete desktop

```sh
tools/build desktop --inputs /path/to/inputs --output /path/to/build --esp --persistent-data \
  --reset-after 0 --layout linux-macos
```

`desktop` requires `--persistent-data` and `--esp`: the system disk is read from and written to the store on the `macos` partition, and `BOOT.BIN` and the tablet's identity are read from the ESP; `--reset-after 0` turns the timed reset off and the boot guard on, which is how the system in a bundle is built (without it the system resets after 300 seconds, for experiments). `--layout` sizes the system disk for a layout; instead of a layout, `--disk-size-mib` (default 102400) can be given.

Products:

- `BOOT.BIN`: the kernel collection, the Apple device tree, the system disk's empty seed, the project image and the trust cache;
- `boot-esp-persistent.img`: the boot image that loads `BOOT.BIN` from the ESP (BootShim, board UEFI and device tree);
- `desktop/volumes/disk.img`: the system disk, written to the `macos` partition as a store;
- `desktop/volumes/scratch-disk.img`: an empty seed of the same size, which only states the system disk's size; the content is all in the store;
- `desktop/volumes/scratch-project.img`: the project image.

The desktop build first completes bundle metadata, signing and the recipe's files, then assembles the system disk, and finally scans every Mach-O in the system disk's System, Preboot and Data volumes and in the project image, read-only, to generate the trust cache. Packing checks every entry of the trust cache in the boot payload; missing entries are listed and fail the build, and so does any unsigned arm64 user program. `inventory.json` keeps the scan's list; `non-user-executable.json` lists separately the GPU shaders, kernels and unselected x86 slices without a user-space CodeDirectory. If programs are replaced on the system disk afterwards, the trust cache must be generated again from the new content.

### Kernel, firmware and boot image

```sh
tools/build boot --inputs /path/to/inputs --output /path/to/build
```

It builds XNU, links ArmCpu and ArmDTPlatform, compiles the native drivers, generates the kernel collection with the linker in `tools/build-support/kc/` and builds it into the board UEFI with DarwinBoot; the product `boot.img` is an Android v2 image for temporary boots. To pack an existing desktop, add `--esp --persistent-data --data-seed /path/to/scratch-disk.img --project-image /path/to/scratch-project.img --trust-cache /path/to/graphics.trustcache --root-image /path/to/disk.img`; these must match each other, and `desktop` generates a matching set by itself. The products are then `BOOT.BIN` and `boot-esp-persistent.img`; [Temporary boot of a build](#temporary-boot-of-a-build) shows how to boot them.

The default boot arguments are in [`tools/build`](../tools/build). When the command line exceeds 896 bytes, `tools/boot-build-kc.py` writes the arguments that do not fit into `/chosen/erhai-boot-args` of the Apple device tree, which XNU merges into its 4096-byte argument buffer.

### Temporary boot of a build

To try a build on an installed tablet without changing the ESP, put `BOOT.BIN` and the `UniXNU.efi` that boots it into an image for `fastboot boot` only (no AVB footer, at most 240 MiB). Such a boot reads only the tablet's identity and menu from the ESP, and a reset returns the tablet to the installed system.

```sh
python3 tools/boot-hook.py --no-android --stage0 /path/to/build/stage0.bin \
  --uefi /path/to/build/boot-esp-persistent.img \
  --bundle /path/to/build/BOOT.BIN --boot-manager /path/to/build/UniXNU.efi -o /path/to/ram.img
```

```sh
fastboot -s SERIAL boot /path/to/ram.img
```

### APFS system volumes

```sh
tools/build volumes --inputs /path/to/inputs --output /path/to/build --layout linux-macos
```

The host cannot write APFS itself, so files inside the volumes are written in a disposable Linux helper virtual machine: the build takes the helper's kernel and headers from a pinned Ubuntu snapshot (three packages, about 31.5 MiB), compiles the APFS module in the build container (prebuilt mode uses the module from the prebuilt archives) and starts it with QEMU/KVM. Container layout, growing, adding volumes and joining the volume group are done by `image/system_disk.py` directly on the image file; writing files inside a volume goes only through `volume_job` in `image/apfs_vm.py`.

Products: `volumes/disk.img` (the system disk), `volumes/disk.json` (where the two containers and their volumes are), `volumes/scratch-disk.img` (the empty seed), `volumes/scratch-project.img` (the project image) and `volumes/apple.trustcache` (Apple's trust cache).

### Graphics userland

```sh
tools/build graphics --inputs /path/to/inputs --output /path/to/build
```

It takes the [TurnipMetal](https://github.com/yzddmr6/TurnipMetal) that `pins/turnipmetal.lock.toml` pins into `turnipmetal/source` of the output directory, builds `TurnipMetal.bundle` with TurnipMetal's own `tools/build`, then compiles the firmware loader and the probe. How TurnipMetal is built, and what a change makes it repeat, is in its [Building](https://github.com/yzddmr6/TurnipMetal/blob/main/docs/BUILDING.en.md); the container, the SDK, the downloads and the compile cache are this repository's.

To change TurnipMetal at the same time, name a local checkout instead of the pinned commit; changes not yet committed count:

```sh
tools/build graphics --turnipmetal /path/to/TurnipMetal --inputs /path/to/inputs --output /path/to/build
```

`--turnipmetal` works with every target: the GPU's kernel extension and the display driver take sources from there as well. When it is right, commit it in TurnipMetal first, then change the pinned commit.

`graphics`, `utilities` and `rotate` all link arm64e Mach-O in the build container with `ld64` and `apple-libtapi` and sign with `rcodesign`. [ErhaiStatus](https://github.com/yzddmr6/ErhaiStatus) in `utilities` is not compiled here: it is the release pinned in `pins/erhaistatus.lock.toml`, re-signed with `rcodesign` to add the Accessibility entitlement.

`krunkit` builds the [virtual machine tool](../userland/virt/README.en.md): it takes the sources and the Rust toolchain that `pins/krunkit.lock.toml` pins and the crates the two `Cargo.lock` files list (about 210 MB to download the first time), applies the patches in `userland/virt/patches/`, and compiles the UEFI firmware, `libkrun` and `krunkit` offline in the build container.

### Kernel source

```sh
python3 tools/xnu-tree sync /path/to/xnu
```

The kernel lock file fixes Apple's commit; patches are named by topic and their order is only that of `series`. With an existing XNU checkout, add `--reference /path/to/xnu-git` to reuse it. After changing and committing in the generated tree, run `python3 tools/xnu-tree export /path/to/xnu` to export patches and update `series`. Use the same checkout: `sync` records patch names in `refs/notes/xnu-tree`, which Git copies on `git commit --amend` and `git rebase`. Export keeps those names and leaves patches with unchanged diffs untouched. Only new local commits without a note are named by subject. Export stops when the series has changed since the tree was made; sync a new directory then and move your commits there. When only implementation changes were appended, run `tools/build kernel-update` to recompile incrementally, then `boot` or `desktop` to relink the kernel collection.

### Packing step by step

The RAM installer environment:

```sh
python3 tools/installer-build --inputs /path/to/inputs --output /path/to/ram-installer
```

It writes `installer.img`, `build.json`, `initramfs.list` and `esp/` (`Image`, `initramfs.img`, `erhai.dtb`, `cmdline`) for "Install and update" on the ESP. It uses the Linux kernel, device tree and firmware of the pinned OnePlus Ubuntu release's setup image (`[linux_boot]` in `pins/kernel-build.lock.toml`); `socinfo` and `apfs.ko` are compiled in the build container from the kernel source at the same commit with the kernel's own toolchain (`[[kernel_tool]]` in `pins/installer.lock.toml`), and the build stops when their configuration differs from the one the kernel carries; `apfs.ko` also gets the compatibility patch in `boot/installer/patches/`. The userland is the Ubuntu arm64 packages pinned in `pins/installer.lock.toml` (BusyBox, partitioning and filesystem tools, Wi‑Fi, Python 3.12), plus the touch interface (`boot/installer/ui/`, inputs in `pins/installer-ui.lock.toml`), statically linked APFS tools and the repository sources the installer runs. It needs Docker. `--session-seconds` changes the idle exit time (default 900 seconds); for `--prebuilt-sums` and `--release-base` see [Prebuilt archives](#prebuilt-archives) and [Trying an unpublished version on the tablet](#trying-an-unpublished-version-on-the-tablet).

The bundle:

```sh
python3 tools/installer-pack \
  --installer-image /path/to/ram-installer/installer.img \
  --disk /path/to/build/desktop/volumes/disk.img --payload /path/to/build/BOOT.BIN \
  --stage0 /path/to/build/stage0.bin --uefi-esp /path/to/build/boot-esp-persistent.img \
  --esp-files /path/to/esp-files \
  --layout linux-macos --version "$(cat VERSION)" --output /path/to/bundle
```

`--esp-files` must contain `EFI/UniXNU/UniXNU.efi` (and `Ext4Dxe.efi` for layouts with Linux). The size of `disk.img` and of the empty seed in `BOOT.BIN` must both equal the system disk size of the layout, which the packer checks; the capacity options are those of `tools/build`. The bundle holds:

- `disk.sparse`: an Android sparse image covering the whole `macos` partition, with the header block zeroed, the bitmap and every page that holds data;
- `disk-header.sparse`: only the header block, which the installer flashes last;
- `esp.fat`: a 1 GiB FAT ESP, adjusted to its actual position and converted to sparse at installation;
- `BOOT.BIN`, `VERSION`, `stage0.bin`, `uefi-esp.img`, `UniXNU.efi`, `unixnu.toml` (and `Ext4Dxe.efi` with Linux), `installer.img`;
- `disk.json`, `root-inventory.json`, `apple.trustcache`, `recipe.toml`: the scan of this system and the recipe's region, written to `EFI/DARWIN/scan/` on the ESP, from which the tablet's "Update" makes a new `BOOT.BIN`;
- `install.json`: format version 2, with each file's size and SHA-256.

`VERSION` records the version, the macOS version and build, the system disk size and the system's program identity (`root_code_sha256`, one for each macOS build, the programs on the Data volume left out). `update` compares it, and the installed system disk itself, with the bundle's to decide whether it replaces the system. The identity is also pinned in `[macos_system]` of `pins/kernel-build.lock.toml`, which the tablet's "Update" goes by; a new macOS changes both, and the desktop build checks them and stops with the new value when they differ.

### Transfer files to the tablet over USB NCM

The default boot argument `sm8750-usb-net=1` enables a USB network interface: MAC `02:50:49:41:4e:02` on the tablet's side and `02:50:49:41:4e:03` on the computer's. On a Linux computer, give that interface a temporary IPv6 link-local address and serve files on it:

```sh
ncm=$(ip -o link | awk '/link\/ether 02:50:49:41:4e:03 / {gsub(/:$/, "", $2); print $2; exit}')
test -n "$ncm" || exit 1
managed=$(LC_ALL=C nmcli -g GENERAL.NM-MANAGED device show "$ncm" 2>/dev/null) || managed=no
if [ "$managed" = yes ]; then sudo nmcli device set "$ncm" managed no || exit 1; fi
sudo ip link set "$ncm" up && sudo ip -6 addr add fe80::1/64 dev "$ncm" nodad || exit 1
python3 -m http.server 8765 --bind "fe80::1%$ncm" --directory /path/to/files
```

macOS configures a link-local address by itself. On the tablet, find the interface by MAC address and download:

```sh
ncm=$(/sbin/ifconfig -a | awk '/^[^[:space:]]/ {n=$1; sub(/:$/, "", n)} /ether 02:50:49:41:4e:02/ {print n; exit}')
test -n "$ncm" || exit 1
/usr/bin/curl --noproxy '*' --interface "$ncm" -fS "http://[fe80::1%25${ncm}]:8765/file.tar" -o /private/tmp/file.tar
```

When done, press Ctrl-C on the Linux computer to stop the server, then, in the same terminal, remove the temporary address and restore NetworkManager's previous management state:

```sh
sudo ip -6 addr del fe80::1/64 dev "$ncm"
if [ "$managed" = yes ]; then sudo nmcli device set "$ncm" managed yes; fi
```

### Development builds

`--development` applies only to source builds of `boot`, `desktop` and `bundle`. It additionally opens the unauthenticated USB root shell and remote HID, touch and keyboard injection, and stages `erhai-bt-probe`; it is for debugging test devices only. Leave it off on tablets in daily use; the boundaries are in [Security](../SECURITY.en.md).

A development `boot` or `desktop` build also accepts `--boot-arg NAME[=VALUE]` (repeatable), which adds a kernel boot argument or replaces the default of the same name. For example, `--boot-arg sm8750-video-vt=0` returns video to software decoding.

### Building for another board

`--board-dir <directory>` builds for the board that directory describes; the default is `boards/erhai`. The directory may be in another repository:

| File | Contents |
| --- | --- |
| `board.toml`, `gop.toml`, one `.dts` | The board parameters, the boot framebuffer and the device tree |
| `modules.toml` | The drivers the kernel collection links, in order, and the directories of the board's own drivers, vendor firmware and input lock files |
| `status-profile.json5` | The device profile of the menu bar application |
| `uefi.patch` | Optional; applied after `firmware/erhai/uefi-erhai.patch` |

Hardware the board does not have is left out: its whole section in `board.toml` and its driver in `modules.toml`. This covers the keyboard cover (`[keyboard]`), the pen (`[stylus.charger]`), the charge pump (`[power.pump]`), the lid's hall sensor (`hall_gpio` in `[sleep]`), the display on the USB-C port (`[display.external]`, the two mixers it may use) and the NT36536 touch controller, which the boot menu can start (`[touch]`; without it the menu takes only the keys). PMIC SDAM bytes that are not given are neither read nor written.

`device_tree` in `[boot]` names the device tree that a boot image without Android gives the bootloader, in an Android v2 header. Without it the image has a v4 header and no device tree, and the bootloader uses the one in flash. `arguments` lists the kernel boot arguments of this board's desktop: each replaces the default of the same name, or is added.

`[display.panel]` gives the number of DSI links (`links`, 1 or 2) and how the panel takes its picture (`mode`): a `video` panel is scanned continuously, a `command` panel keeps the last frame and is sent a new one only when there is one. A command-mode panel also states the DCS registers that identify it (`identity`), the commands that switch it to each refresh rate (`switch`) and its brightness command, range and nits (`[display.panel.brightness]`); its brightness then comes from the display driver, without a backlight driver of the board. `drivers/soc/display/tests/command-panel/board.toml` is an example.

`[power.cell]` gives the battery's numbers for the charge supervision, voltages per cell; `series` is the number of cells in series. A board with charge pumps has `[power.pump]`, and its charge curves and `BatteryLimit.h` are in `charge` of its drivers directory. A board without them gives the battery current by charger, battery voltage and temperature region in `[power.wired]`. A board whose charger firmware runs SUPERVOOC itself adds `[power.adsp_pump]`, which says when it may start. `drivers/soc/power/tests/wired/board.toml` is an example.

For a device without an ESP, use `tools/build boot` without `--esp`, which puts the kernel collection behind the UEFI, without a system disk, and then `tools/boot-hook.py --no-android --ram`, which puts Stage 0 in front. The image is for `fastboot boot` only. Its Stage 0 can be built with `tools/build stage0 --reboot-to-bootloader`: it first sets the PMIC's reboot reason to bootloader, so that every later reset stops in fastboot. Leave the option out for what goes into `boot_a`.

`tools/build bundle` builds the tablet's installation environment by default. For a board that has its own, `--installer-image <file>` names it: a boot image, AVB sealed to fill `boot_a`, with `erhai.installer=1` on the kernel command line of its header and of the running system, which after `fastboot boot` runs `boot/installer/server` on its USB serial port and carries `boot/installer/device`, `boot/installer/reboot-bootloader.S` and what `slots.py`, `boot_slot.py` and `isc_volumes.py` in `tools/installer/` need: Python, `mkapfs` and `unshare`, with the repository's sources in `/opt/erhai/src` and `mkapfs` in `/opt/erhai/bin`.

The board's own drivers are in the `drivers` directory of `modules.toml`, one subdirectory with a `compile.py` per group. Backlight, touchscreen and keyboard drivers register under the service names in `drivers/common/include/Sm8750BoardServices.h`, by which the shared drivers and tools find them. Drivers of touch controllers share `drivers/common/touch`: the SPI bus on GPIO pins, the HID touch screen and the sleep and wake state machine. A group that uses it lists the directory in `uses`.

### Version identity

The project version is read only from `VERSION` at the source root; the commit is read from Git HEAD at build time, and a source archive without `.git` builds as well. XNU, the kernel collection, the camera app and the system disk share this source; how to see it on the tablet is in [How to check the version](FAQ.en.md#how-to-check-the-version).

The `copyright` field of each driver's JSON description is mandatory and gives the bundle's copyright; the camera uses the field of the same name in `APP_CONFIG`. Purely original components set an empty string, to which the build appends the project copyright; a missing or non-string field fails the build.

## Checks

`tools/pr-check` is the one gate for a change: contributors, CI and the release run the same command (see [Contributing](../CONTRIBUTING.en.md#submitting-and-review)). The host tests it runs need the tools named at the top of `tests/host-tests.toml` (`sudo apt install gdisk mtools llvm libssl-dev libfdt-dev gcc-aarch64-linux-gnu g++-aarch64-linux-gnu qemu-user`); the inputs pinned in `pins/` it fetches itself.

The `gpu-*` and `display` tests use the pinned TurnipMetal commit. Its own tests run in its repository (`tools/test`), see its [Testing](https://github.com/yzddmr6/TurnipMetal/blob/main/docs/TESTING.en.md). `TURNIPMETAL_DIR=/path/to/TurnipMetal` makes the tests here use a local checkout.

Offline regressions do not touch devices:

```sh
python3 tests/installer/test_install.py --logs /path/to/private-test-logs -v
python3 tests/installer/test_transport.py -v
```

The first command also accepts `--recorded-gpt /path/to/private-gpt-capture.txt` containing this tablet's `sgdisk --print`, `--info` and `lsblk` capture. Source fixtures retain only shared geometry; real device GUIDs remain in local logs.
