<!-- SPDX-License-Identifier: BSD-2-Clause-Patent -->
# 构建

[English](BUILD.en.md)

本页写给开发者，讲电脑路线（在电脑上构建安装包、经 USB 从电脑安装、升级和恢复）、构建的要求和输入、各个构建目标和它们的产物。只是想装到平板上的，按[安装、升级与恢复](INSTALL.md)在平板上安装就够了。各部件为什么这样设计，见[架构](ARCHITECTURE.md)。

`tools/build` 只在 x86_64 Linux 上运行，在源码目录里执行。`--inputs` 和 `--output` 都要在源码目录之外：构建产物里有 Apple 和原厂的文件，不能进仓库。

## 两种构建方式

| | 预构建模式（`--prebuilt auto`） | 源码构建（不加 `--prebuilt`，或加 `--from-source`） |
| --- | --- | --- |
| 本地编译 | 不编译。启动固件、内核、驱动目标文件、用户态组件和 APFS 工具取自 Release 的预构建包 | 全部组件在本地编译 |
| 仍在本地做 | 从 Apple 下载系统文件，链接内核集合，组装系统盘，扫描生成信任缓存，打包启动载荷和安装包 | 同左 |
| 需要 | 见[构建用的电脑](#构建用的电脑) | 另需 Docker、Xcode SDK 和 KDK，见[源码构建](#源码构建) |
| 输出目录空间 | 35 GiB | 75 GiB，另加 Docker 所在文件系统 8 GiB |

只有 `bundle` 目标接受 `--prebuilt` 和 `--from-source`；其他目标都从源码构建。

## 电脑路线的准备

电脑路线和平板上的安装器用同一份流程代码：电脑上的 `tools/build` 组装安装包，`tools/install` 经 USB 串口驱动平板上临时启动的 `installer.img`，写入相同的系统分区，但不会把安装环境 `EFI/erhai-installer/` 写进 ESP，也不会在启动菜单里加上“安装与更新”（见[从电脑升级](#从电脑升级)）。它还能做平板安装做不到的事：预置额外文件、安装从源码构建的版本。

### 构建用的电脑

| 项目 | 要求 |
| --- | --- |
| 系统 | x86_64 Linux。`/dev/kvm` 存在，当前用户能读写（在 `kvm` 组里） |
| Python | 3.12 或更新 |
| 程序 | Ubuntu 24.04 上运行 `sudo apt install git tar cpio dpkg zstd file busybox-static qemu-system-x86 mtools python3-cryptography liblzfse1`。构建开始前的检查会列出缺少的每一项 |
| 空间 | `--output` 所在的文件系统有 35 GiB 可用空间，并支持稀疏文件（ext4、XFS、Btrfs 都可以）。在同一个输出目录里再次构建需要约 25 GiB |
| 网络 | 首次构建从 Apple 的服务器下载约 13 GiB 的系统文件，从本仓的 GitHub Release 下载预构建包 |

预构建模式不需要 Docker、Xcode、KDK，也不需要 Apple 账号。

### 安装用的电脑

| 项目 | 要求 |
| --- | --- |
| 系统 | Linux 或 macOS。可以和构建用的电脑是同一台 |
| Python | 3.11 或更新 |
| 程序 | `fastboot`（Android platform-tools；Ubuntu 上运行 `sudo apt install fastboot adb`） |
| 文件 | 与构建时相同版本的源码，以及构建出的安装包目录 |
| 连接 | 一根 USB-C 数据线 |

Linux 电脑先装一次 udev 规则（在源码目录里运行）。它让当前用户能打开安装环境的 USB 串口，并让 ModemManager 不去碰这个串口。没装或是旧版时，安装器在启动平板之前就会停下并给出这两条命令。macOS 电脑不需要这一步。

```sh
sudo install -m 644 tools/installer/70-onepluspad-2pro-macos-installer.rules /etc/udev/rules.d/
sudo udevadm control --reload
```

### 取得源码

```sh
mkdir -p ~/erhai-macos
cd ~/erhai-macos
git clone --branch main https://github.com/yzddmr6/onepluspad-2pro-macos.git
cd onepluspad-2pro-macos
cat VERSION
```

`main` 分支只在发布时更新，内容就是最新的 [Release](https://github.com/yzddmr6/onepluspad-2pro-macos/releases)，`cat VERSION` 显示的版本号应与 Release 页面最上面的版本相同。`dev` 是开发中的代码，和 Release 的预构建包对不上，不能用来安装。下载 Release 附带的源码压缩包解压后使用也可以。

后面所有命令都在源码目录里运行。本页的例子把下载缓存、构建输出和安装备份都放在 `~/erhai-macos` 下、源码目录之外：

| 目录 | 用途 |
| --- | --- |
| `~/erhai-macos/onepluspad-2pro-macos` | 源码 |
| `~/erhai-macos/inputs` | `--inputs`：下载缓存和构建产物缓存，以后的构建继续用 |
| `~/erhai-macos/build` | `--output`：构建输出，安装包在其中的 `bundle-<布局>` |
| `~/erhai-macos/install-1` | `--work`：第一次安装的备份，长期保留；以后每次安装换一个新目录 |

## 构建安装包

先选布局（`--layout`）。安装器默认把 Android 的 `userdata` 缩到 16 GiB；含 Linux 的布局把剩下的空间在 Linux 和 macOS 之间对半分。

| `--layout` | 装的系统 | 512 GB 机型 | 256 GB 机型 |
| --- | --- | --- | --- |
| `macos` | 只有 macOS（`userdata` 留 16 GiB 占位） | macOS 约 443 GiB | macOS 约 201 GiB |
| `android-macos` | 原厂 Android 和 macOS | Android 16 GiB，macOS 约 443 GiB | Android 16 GiB，macOS 约 201 GiB |
| `linux-macos` | Ubuntu 和 macOS | Linux 系统 60 GiB、数据约 162 GiB，macOS 约 221 GiB | Linux 系统 60 GiB、数据约 41 GiB，macOS 约 100 GiB |
| `android-linux-macos` | 原厂 Android、Ubuntu 和 macOS | Android 16 GiB，Linux 同上一行，macOS 约 221 GiB | Android 16 GiB，Linux 同上一行，macOS 约 100 GiB |

macOS 一栏是系统盘的大小；另有 1 GiB 的 `macos_esp` 和 8 MiB 的 `macos_nvram`。含 Linux 的布局只建好空的 Linux 分区，Ubuntu 要另外准备，见[装入 Ubuntu](#含-linux-的布局装入-ubuntu)。

**语言与地区**：装好的系统默认简体中文、中国时区，Wi‑Fi 按中国（CN）的规定工作，这些都在构建时决定。在别的国家使用，或要换掉默认账户，构建前写一个 recipe，用 `--recipe` 传入，格式见[构建说明](#自定义账户与文件)。

先加 `--dry-run` 只做检查、列出将执行的步骤：

```sh
tools/build bundle --prebuilt auto --layout macos \
  --inputs ~/erhai-macos/inputs --output ~/erhai-macos/build --dry-run
```

检查通过后去掉 `--dry-run` 构建：

```sh
tools/build bundle --prebuilt auto --layout macos \
  --inputs ~/erhai-macos/inputs --output ~/erhai-macos/build
```

| 参数 | 说明 |
| --- | --- |
| `--prebuilt auto` | 从与 `VERSION` 同号的 Release 下载预构建包。不加这个参数就是完整源码构建，检查会报缺少 SDK、KDK 和 Docker |
| `--layout` | 上表四种之一。安装时要用同一个布局 |
| `--model` | 平板型号：`opd2413`（默认，一加平板 2 Pro）、`opd2409`（OPPO Pad 4 Pro）、`opd2415`（OnePlus Pad 3）。各型号原厂分区表里 `super` 的大小不同，macOS 分区的大小也就不同，OnePlus Pad 3 还用自己的 Wi‑Fi 板级数据，所以安装包只适用于构建时的型号 |
| `--disk-gib 256` | **256 GB 机型必须加。** 不加时按 512 GB 构建，安装器会拒绝这个安装包。256 GB 机型的实际扇区数不都一样，构建前先[读出扇区数](#容量与分区) |
| `--android-gib N`、`--linux-gib N` | 可选，自定 Android `userdata`（至少 16）和 Linux 总大小（大于 60，其中系统固定 60，全新安装建议至少 68）的 GiB 数。用了的话，安装时要传同样的值 |
| `--inputs` | 可以是新建的空目录。下载的预构建包放在其中的 `prebuilt/v<版本>/`，构建产物缓存放在 `products/` |
| `--output` | 必须在源码目录之外。最好和 `--inputs` 在同一个文件系统上，否则系统盘的缓存会再复制一份到 `--inputs` |
| `--recipe` | 可选，设定账户、语言和区域（区域决定 Wi‑Fi 国家码），见上面的“语言与地区” |

构建的第一步检查主机程序、KVM、磁盘空间和输入，有问题时一次列出，什么都不构建：

```text
Preflight found 2 problem(s); nothing was built:
  - host: liblzfse not found (... Debian/Ubuntu package liblzfse1)
  - disk: /home has 20 GiB free; this build needs about 35 GiB
```

按[出错信息](#构建时)处理后重新运行。之后每一步打印一行 `==>`，成功时最后几行是：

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

`Desktop` 一步最长：下载 Apple 的系统文件（打印进度）、解密，再在一个临时的 Linux 虚拟机里组装系统盘。出错时终端最后是 Python 的错误信息，往上找最后一行 `==>` 就知道是哪一步。用同一个输出目录重新运行同一条命令，已完成的产物会复用，没下载完的文件接着下载。

安装包在 `~/erhai-macos/build/bundle-<布局>`，约 22 GiB。里面有 Apple 的文件和这次构建的账户数据，只在自己的电脑上用，不要上传或分发。

`bundle` 依次运行：检查 → 取得预构建包（只在预构建模式）→ XNU 内核 → RAM 安装环境 → 桌面（内核集合、图形、系统盘、`BOOT.BIN`）→ Stage 0 → 打包。每一步打印一行 `==>`，最后打印 `Bundle: <路径>` 和一条预览安装的命令。安装包输出在 `--output` 下的 `bundle-<布局>`。

第一步之前，`bundle` 一次检查完主机程序和库、`/dev/kvm`、输出目录的剩余空间、当前模式需要的输入（源码构建还检查 Docker 和它所在文件系统的空间），有问题就全部列出后退出，什么都不构建。检查项的完整清单在 [`tools/build-support/preflight.py`](../tools/build-support/preflight.py)。

在跑过 `desktop` 的输出目录上再构建时，内核、驱动、固件、图形和系统盘按各自的输入核对后复用，系统盘大小和布局不符时重建；RAM 安装环境、启动镜像和安装包每次重新生成。构建产物还按内容哈希缓存在 `--inputs` 下的 `products/`，各输出目录共用，每类保留最近两份；`--inputs` 和 `--output` 在同一个文件系统上时，系统盘用硬链接缓存，不另占空间。

| 参数 | 说明 |
| --- | --- |
| `--layout` | 必填。`macos`、`android-macos`、`linux-macos` 或 `android-linux-macos`，决定系统盘大小和安装包里的启动文件 |
| `--disk-gib`、`--disk-sectors`、`--android-gib`、`--linux-gib` | 目标平板的容量和分区大小，见[容量与分区](#容量与分区) |
| `--prebuilt auto\|目录\|URL`、`--from-source` | 构建方式，见[预构建包](#预构建包) |
| `--recipe` | 账户设置和额外文件，见[自定义账户与文件](#自定义账户与文件) |
| `--update-only` | 只打包 `tools/install update` 用到的文件，输出 `update-<布局>`，不含系统盘和整盘 ESP |
| `--esp-files` | 一个目录，按相对路径放进每台平板都相同的 ESP 文件。传感器校准包和身份文件由安装器按平板生成，不要放在这里，否则所有平板都会用同一台的校准 |
| `--cryptex-in-system` | 把 OS cryptex 铺进 System 卷，而不是放进 Preboot；会改动 Apple 的 System 卷，默认不用 |
| `--development` | 开发构建，见[开发构建](#开发构建)。不能和 `--prebuilt` 同用 |
| `--dry-run` | 做完检查后只列出将执行的命令，以及系统盘会复用还是重建 |

安装包可能很大，含有 Apple 文件和本次构建的账户数据，留在本地。

### 容量与分区

系统盘的大小由布局和目标平板的分区算出，所以构建时要知道平板的容量：

- `--model`：`opd2413`（默认，OnePlus Pad 2 Pro）、`opd2409`（OPPO Pad 4 Pro）或 `opd2415`（OnePlus Pad 3）。型号决定 macOS 分区的大小和型号专用的原厂文件，安装器从平板的分区表认出型号，和安装包不符时拒绝；
- `--disk-gib 256` 或 `512`（默认 512）选标准容量，分别是 60817408 和 124196864 个扇区（4096 字节一扇区）；平板的扇区数与此不同时，用 `--disk-sectors` 给出，它优先于 `--disk-gib`。有的 256 GB 平板是 61716480 个扇区。从 Release 下载 `installer.img`，平板[进入 fastboot](INSTALL.md#进入-fastboot) 后运行 `python3 tools/install inspect --serial SERIAL --installer-image installer.img`（只读），输出里的 `Disk: N sectors` 就是扇区数；
- `--android-gib`：Android `userdata` 的大小，至少 16，默认 16；
- `--linux-gib`：Linux 两个分区的总大小，大于 60，其中 `linux_rootfs` 固定 60，全新安装建议至少 68；升级已装的系统时传平板上两个 Linux 分区的实际总大小（例如旧版本的 64 + 1 GiB 传 65）；默认把 `userdata` 之后的空间在 Linux 和 macOS 之间对半分（相差不超过 8 MiB）。

安装器从平板读取实际容量，不接受 `--disk-gib` 和 `--disk-sectors`；用了 `--android-gib`、`--linux-gib` 的，安装时要传同样的值。各布局的分区大小见[构建安装包](#构建安装包)。装好以后要扩大 macOS，用平板上的安装器，macOS 的数据保留，见[给 macOS 更多空间](INSTALL.md#给-macos-更多空间)；扩大以后再构建安装包，`--android-gib`、`--linux-gib` 传现在的大小。

`macos` 分区里放的是系统盘的“存储”：一个头块、一张每页一位的位图，再是各页（格式见[架构](ARCHITECTURE.md#系统盘)）。设系统盘 `N = ceil(系统盘字节数 / 4096)` 页，`macos` 分区至少要 `4096 × (1 + ceil(N / 32768) + N)` 字节；构建按分区大小取能放下的最大系统盘，向下取整到 MiB。512 GB 时，`macos` 和 `android-macos` 的系统盘是 453578 MiB，`linux-macos` 和 `android-linux-macos` 是 226273 MiB。不连平板也可以查：

```sh
python3 tools/installer-pack --print-disk-size-mib --layout linux-macos
```

### 自定义账户与文件

`--recipe /path/to/recipe.toml` 指定一个 TOML 文件，`bundle`、`desktop` 和 `volumes` 都接受。**只要给了 recipe，默认的账户设置就整个不用了**：recipe 的 `[settings]` 里没写的项不会从默认值补上，只写 `[[file]]` 会得到一个没有账户、要走设置助理的系统。

默认设置相当于：

```toml
[settings]
user = "erhai"
password = "yzddmr6"
auto_login = true
skip_setup = true
```

| `[settings]` 的键 | 含义 |
| --- | --- |
| `user`、`password` | 本地管理员账户的短名（小写字母开头，只含小写字母、数字和下划线）和密码，UID 501 |
| `auto_login` | 开机自动登录这个账户 |
| `reduce_transparency`、`reduce_motion` | 打开账户的“降低透明度”和“减弱动态效果”（辅助功能 > 显示）；默认和 macOS 一样不开 |
| `skip_setup` | 跳过设置助理；有 `user` 时默认为是 |
| `language`、`locale` | 系统语言和区域，默认 `zh-Hans` 和 `zh_CN`；`language = "en"` 时区域默认 `en_US`，其他语言要同时写 `locale` |
| `time_zone` | 时区，例如 `Europe/Berlin`；区域是 `CN` 时默认 `Asia/Shanghai`，否则不设 |

**Wi‑Fi 国家码跟着 `locale` 走**：构建时取 `locale` 的地区部分作为 Wi‑Fi 的监管国家码（默认 `CN`），写进启动参数 `sm8750-wifi-country`。装好后在系统设置里改地区不影响它。在别的国家使用时，在 recipe 里写对应的 `locale`。

每个 `[[file]]` 把一个本地文件放进系统盘或项目映像：

| 键 | 含义 |
| --- | --- |
| `source` | 本地文件，相对路径从 recipe 所在目录算 |
| `path` | 放到哪里，不带开头的 `/` |
| `volume` | `Data`（系统盘的数据卷，一般用这个）或 `Project`（只读的项目映像，路径要在[项目映像](ARCHITECTURE.md#项目映像)的目录里） |
| `mode` | 权限，例如 `0o755`；不写时取源文件的权限 |
| `uid`、`gid` | 属主，默认 0 |

一个英文、德国时区的例子：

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

recipe 和构建输出里有密码等账户数据，留在自己的电脑上。

### 预构建包

`--prebuilt` 的值：

- `auto`：从 `https://github.com/yzddmr6/onepluspad-2pro-macos/releases/download/v<VERSION>/` 下载，`<VERSION>` 是源码根目录 `VERSION` 的内容。设置环境变量 `ERHAI_PREBUILT_URL` 可以换成别的地址（例如镜像站），文件名不变；
- 一个 URL：从这个地址下载同样的文件；
- 一个本地目录：直接使用其中的文件。

预构建包由七个文件组成，都是 Release 的附件：

| 文件 | 内容 |
| --- | --- |
| `erhai-prebuilt-boot.tar.zst` | Stage 0、板级 UEFI、UniXNU 启动菜单、`Ext4Dxe.efi` 和启动镜像要用的设备树 |
| `erhai-prebuilt-userland.tar.zst` | 图形驱动、命令行工具、Wi‑Fi 服务、自动旋转和虚拟机工具等用户态组件（不含原厂固件） |
| `erhai-prebuilt-kernel.tar.zst` | 自编的 XNU 内核和本项目各驱动未链接的目标文件 |
| `erhai-prebuilt-host-tools.tar.zst` | 静态链接的 APFS 工具和 APFS 内核模块，供组装系统盘的辅助虚拟机使用 |
| `prebuilt-manifest.json` | 版本、构建容器和每个组件的版本标识，以及桌面升级要用的 macOS 版本和内核集合的下载位置 |
| `installer.img` | 安装环境，单独的附件：平板上安装时用 `fastboot boot` 启动它，电脑路线也用它启动平板。它内嵌上面四个归档和清单的 SHA-256 清单 |
| `PREBUILT-SHA256SUMS` | 上面六个文件的 SHA-256 |

GitHub 访问慢时，可以手动下载这七个文件放进一个目录，用 `--prebuilt /path/to/dir`。`auto` 和 URL 下载的文件缓存在 `--inputs` 下的 `prebuilt/v<版本>/`，再次构建不重新下载。

使用前的核对：

1. `PREBUILT-SHA256SUMS` 必须正好列出另外六个文件，每个文件的 SHA-256 都要一致；
2. 合规检查：归档里不能有 Apple 的文件、链接后的内核集合、`BOOT.BIN`、系统盘、原厂固件、开发调试程序或设备校准文件，内核里不能有 Apple 编译器运行库的痕迹；
3. `prebuilt-manifest.json` 的版本必须等于本地的 `VERSION`，构建容器和每个组件的版本标识必须等于从本地源码算出的值。任何一项不同就报 `Prebuilt release does not match this repository checkout` 并停止。

这些核对能发现文件损坏、下错版本和源码被改过，但不能证明文件是谁做的：校验和与归档来自同一个 Release，没有单独的签名。信任预构建包，就是信任这个仓库的 Release。不想信任时用源码构建。

平板上的安装器不重算版本标识：它按 `installer.img` 里内嵌的清单（安装环境里的 `/opt/erhai/prebuilt.sha256`）核对下载的四个归档，所以一个安装镜像只认它那一版的预构建包。

Apple 的文件始终在用户自己的设备上处理：系统文件从 Apple 的服务器下载并核对锁文件里的 SHA-256；内核集合的链接、系统盘的组装、信任缓存的生成在平板上（或电脑路线的电脑上）完成。

维护者在完成源码构建的输出目录上生成预构建包：

```sh
tools/build prebuilt --inputs /path/to/inputs --output /path/to/build --dist /path/to/dist
```

它补齐缺少的产物，先写出四个归档、清单和 `PREBUILT-SHA256SUMS`，再用 `tools/installer-build --prebuilt-sums` 把这份清单编进 `installer.img`，把 `installer.img` 追加进 `PREBUILT-SHA256SUMS`，最后运行同一个合规检查。单独构建安装环境时也可以传这个参数：

```sh
python3 tools/installer-build --inputs /path/to/inputs --output /path/to/ram-installer \
  --prebuilt-sums /path/to/dist/PREBUILT-SHA256SUMS
```

不传 `--prebuilt-sums` 时安装环境里没有这份清单，只能由电脑路线驱动，不能在平板上安装。

### 在平板上试装未发布的版本

发布用的 `installer.img` 从 GitHub Release 的 `v<VERSION>/` 取本版的附件（它自己和四个预构建归档）。要在平板上试装还没发布的版本，编一个测试用的安装镜像，让它从主机取这些附件：

1. 在源码构建的输出目录上生成预构建包（见上一节）：

   ```sh
   tools/build prebuilt --inputs /path/to/inputs --output /path/to/build --dist /path/to/serve/v$(cat VERSION)
   ```

2. 用同一份源码编测试镜像，`--release-base` 给平板能访问到的地址（不含 `v<VERSION>`），并用它替换输出目录里的 `installer.img`：

   ```sh
   python3 tools/installer-build --inputs /path/to/inputs --output /path/to/test-installer \
     --prebuilt-sums /path/to/serve/v$(cat VERSION)/PREBUILT-SHA256SUMS --release-base http://192.168.1.10:8000
   cp /path/to/test-installer/installer.img /path/to/serve/v$(cat VERSION)/installer.img
   ```

3. 在主机上用任意 HTTP 服务提供 `/path/to/serve`，例如 `python3 -m http.server 8000 --directory /path/to/serve`，平板连的 Wi‑Fi 要能访问到它；
4. `fastboot boot` 这个测试镜像，按[在平板上安装](INSTALL.md#在平板上安装)操作。

安装环境从 `<URL>/v<VERSION>/` 下载预构建归档（按内嵌的清单核对）和写到 ESP 上的安装环境（`installer.img`，核对它就是正在运行的这一个）。Apple 的文件照常从 Apple 下载。发布用的镜像不加 `--release-base`。

## 从电脑安装

平板停在 bootloader fastboot，连上电脑。

### 先预览

```sh
python3 tools/install --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --layout macos --work ~/erhai-macos/install-1
```

预览不写盘。安装器用 `fastboot boot` 临时启动一个只读的 RAM 安装环境，经 USB 串口核对型号、项目号、序列号和分区表，检查启动固件能否从这台平板的设备树算出内存表，然后打印：

- `Model: …`，认出的型号和项目号；
- 现在的分区表；
- `Proposed layout (all Android, Linux and macOS user data will be lost):` 和安装后的分区表；
- 一串 `PLAN` 行，是执行时会做的每一步；
- `Read-only plan. Add --erase-android to execute this destructive installation.`；
- `Returned to fastboot without issuing storage write commands.`，平板回到 fastboot。

`--work` 用一个新的空目录，放在源码目录之外；执行时安装器把备份存在这里。

**原厂 Android 启动分区从哪来**：安装器要保存一份原厂 Android 的 `boot_a`、`init_boot_a`、`vendor_boot_a`，恢复 Android 和含 Android 的布局都要用。预览里应有下面一种 `PLAN` 行：

| `PLAN` 行 | 来源 |
| --- | --- |
| `retain current stock triplet` | 平板是原厂分区表，直接用现在的三个分区 |
| `installer-device android-archive` | 平板已装 Ubuntu（有 `linux_rootfs`），取 Ubuntu 切换器存的原厂分区 |
| `copy original host Android triplet` | 用 `--android-backup` 指定的文件 |

平板上已经装过本项目时，一律加 `--android-backup`，指向上次安装时 `--work` 里的 `backup/android/`，例如 `--android-backup ~/erhai-macos/install-1/backup/android`。没有 Linux 的布局不加就会被拒；含 Linux 的布局不加时会去 Linux 分区里找 Ubuntu 切换器存的原厂分区，找不到要到执行时的备份一步才失败。这些文件必须是这台平板原厂的完整分区镜像，改过的 boot 不能当原厂备份。装过本项目之后又重新装过 Android 的（完整包写过 A 槽的启动分区），不要加，安装器直接备份平板上现在的。

上次安装的 `--work` 已经丢失时，可以从与平板上 Android 同一版本的完整更新包里提取 `boot.img`、`init_boot.img`、`vendor_boot.img`，改名为 `boot_a.img`、`init_boot_a.img`、`vendor_boot_a.img` 放进一个目录，作为 `--android-backup`；安装器会核对每个文件的大小和分区相同。

### 再执行

确认预览无误后加 `--erase-android` 执行。**这会清空 Android、Linux 和 macOS 的用户数据。**

```sh
python3 tools/install --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --layout macos --work ~/erhai-macos/install-1 --erase-android
```

如果预览时加了 `--android-backup`、`--android-gib` 或 `--linux-gib`，执行时也要加上。需要装好后第一次开机直接进某个系统时，可以加 `--next-boot macos|linux|android`（只能是这个布局里有的系统），只生效一次，不改菜单默认项。

### 安装过程中会发生什么

1. **校验安装包**：先对安装包里的文件算 SHA-256，这一步没有输出。
2. **核对平板**：读 fastboot 变量，启动 RAM 安装环境，核对平板，读取传感器校准。
3. **备份**：把分区表和 A 槽的三个启动分区下载到 `--work/backup/`，原厂 Android 启动分区放进 `backup/android/`。
4. **保护 `boot_a`**：把 RAM 安装环境写进 `boot_a` 并读回核对。从这里开始，任何复位都只会进入只读的 RAM 安装环境，不会在改过的分区上启动旧系统。
5. **改分区表并写盘**：擦除 `userdata` 和 `metadata`，写入 `macos_esp`、`macos_nvram` 和 `macos`；系统盘最后单独写头块。写 `macos` 的 `fastboot flash` 在结束前没有输出，单条命令最长 30 分钟。
6. **写本机文件**：把这台平板的身份和传感器校准包写进 ESP。
7. **试启动**：用 `fastboot boot` 临时启动新的启动镜像。平板进入 macOS 一次，最长 180 秒后自动复位回到 RAM 安装环境；电脑最多等 300 秒，这期间没有输出。
8. **写入 `boot_a`**：确认默认系统能正常启动后才写入 `boot_a`，整分区读回核对，然后打印 `Installation written and boot_a verified by temporary boot + full readback. Keep the host backup.`，平板重启进入默认系统。

这期间平板会自己重启几次。不要拔线、不要按键、不要中断命令；如果中断了，见[安装中途停下](#安装中途停下)。

终端输出每行开头的含义：

| 开头 | 含义 |
| --- | --- |
| `PLAN` | 预览中列出的、执行时会做的操作 |
| `SERIAL` | 在平板的 RAM 安装环境里执行的命令 |
| `HOST` | 在电脑上执行的 `fastboot` 命令，下一行是它的输出 |
| `WARNING` | 不影响继续的问题 |
| `NEXT` | 接下来需要你做的事 |

出错时最后是 Python 的错误信息，有用的是最后一行，例如 `ValueError: …`，按[出错信息](#电脑路线的出错信息)查。

### 会写哪些分区

| 分区 | 全新安装时 |
| --- | --- |
| `userdata`、`metadata` | 擦除。`userdata` 缩到 16 GiB 或 `--android-gib` 指定的大小 |
| `userdata` 之后的空间 | 重新划分：含 Linux 时建 `linux_rootfs`（60 GiB）和 `linux_data`；然后是 `macos_esp`（1 GiB）、`macos_nvram`（8 MiB）和 `macos` |
| `boot_a` | 先放 RAM 安装环境，试启动通过后写入最终的启动镜像，整分区读回核对，再[标记为“启动成功”](INSTALL.md#会写哪些分区) |
| `init_boot_a`、`vendor_boot_a` | 不写。含 Android 的布局要求它们是原厂内容，否则拒绝安装 |
| 原厂引导程序和固件（xbl、abl、tz、hyp、aop、devcfg、uefi）、Android 系统分区、B 槽、vbmeta、persist 和校准分区、dtbo、recovery、misc | 不写 |

### 装好以后

- **开机**：`macos` 布局直接进 macOS；多系统布局显示启动菜单，5 秒后进 macOS。电脑安装不会加上“安装与更新”，需要时见[在平板上更新](INSTALL.md#在平板上更新)。
- **账户**：自动登录 `erhai`，密码 `yzddmr6`，是管理员。请在“终端”里运行 `passwd` 改掉密码。
- **核对版本**：在“终端”里运行 `sw_vers`，`ProductVersion` 应为 `27.3.1`，`BuildVersion` 应为 `26C91`；运行 `ioreg -p IODeviceTree -n chosen -r -l | grep system-firmware-version`，显示本项目的版本号和 12 位提交号。
- **传感器**：安装时打印过 `WARNING No sensor pack was built` 的，自动亮度和自动旋转是关的。用同一个安装包运行一次[升级](#用-update-升级)会补上，警告里给出了这条命令。
- **备份**：保留整个 `--work` 目录和这个安装包。恢复 Android、续跑安装都要用它们。
- **含 Linux 的布局**：Linux 分区是空的，按[装入 Ubuntu](#含-linux-的布局装入-ubuntu)处理。

### 含 Linux 的布局：装入 Ubuntu

安装器建好 `linux_rootfs`（60 GiB）和 `linux_data` 两个空分区，本项目不提供 Ubuntu 镜像；原来的 Ubuntu 和数据不会保留。安装结束时，安装器打印装入 Ubuntu 的 `NEXT` 步骤：

1. 准备这台平板的 Ubuntu 根文件系统镜像和数据分区镜像，来自[一加平板 2 Pro 的 Ubuntu 项目](https://github.com/yzddmr6/onepluspad-2pro-mainline)。根文件系统里要有那个项目的切换器为 Ubuntu 存的启动文件（`/var/lib/erhai/switch/ubuntu/`）。
2. 在电脑上挂载根文件系统镜像，把本仓的启动切换组件装进去，它会生成启动菜单启动 Ubuntu 要用的 `/boot/erhai/`。`boot-switch` 要在平板上运行，所以用 arm64 交叉编译器编（Ubuntu 包 `gcc-aarch64-linux-gnu`）：

   ```sh
   sudo env DESTDIR=/mnt/rootfs CC=aarch64-linux-gnu-gcc tools/boot-switch/linux/install
   ```

3. 卸载镜像，平板在 fastboot 时按打印的命令擦除并刷入两个分区，例如：

   ```sh
   fastboot -s SERIAL erase linux_rootfs
   fastboot -s SERIAL -S 256M flash linux_rootfs /path/to/linux_rootfs.img
   fastboot -s SERIAL erase linux_data
   fastboot -s SERIAL -S 256M flash linux_data /path/to/linux_data.img
   ```

整个过程不写 `boot_a`。

## 从电脑升级

用发布版安装的平板不需要这一节：从 1.3.0 起可以直接在 macOS 桌面上升级，见[在平板上更新](INSTALL.md#在平板上更新)。不过从电脑安装或用 `tools/install update` 升级都不会写 `EFI/erhai-installer/`，启动菜单里也不会加上“安装与更新”；想要这项入口，要先对新版本的 `installer.img` 运行一次 `fastboot boot`，选“更新到 N”（不要选重装）。这里讲用自己构建的安装包升级。

每次升级都先做这三步：

1. 保留旧的安装包。在同一个输出目录里构建会替换同名的 `bundle-<布局>`，而回退和续跑都要用旧的：

   ```sh
   mv ~/erhai-macos/build/bundle-macos ~/erhai-macos/bundle-macos-old
   ```

2. 更新源码：

   ```sh
   git fetch origin main
   git checkout --detach origin/main
   cat VERSION
   ```

3. 按[构建安装包](#构建安装包)构建新版本，布局、容量参数和 recipe 与已装的一致。

然后按新版本的更新记录选择[用 update 升级](#用-update-升级)或[只重装 macOS](#只重装-macos)。

### 用 update 升级

`update` 保留你的文件和设置：它从不写存放它们的 Data 卷，也不改分区布局、不动 Android 和 Linux。它换启动组件：ESP 上的 `BOOT.BIN`、`VERSION`、`UniXNU.efi`（含 Linux 时还有 `Ext4Dxe.efi`）和平板更新要用的系统扫描结果，必要时还有 `boot_a`。新版本带来另一个 macOS（或另一种组装方式）时，它还换掉 `macos` 分区上的系统：与 Data 卷同在一个 APFS 容器里的 System 卷和 Preboot 卷。旧版本装的 iBoot 系统容器缺 iSCPreboot 卷，每次开机多等 30 秒，它也补上。它读已装的系统盘来判断：布局不同的系统盘（大小不同，或者 System、Preboot 卷不在这一版更换的位置）会被拒绝，什么都不写，这时要[只重装 macOS](#只重装-macos)。

换系统要用带系统盘的安装包 `bundle-<布局>`，容器里要有新系统那么大的空闲空间（约 20 GiB），主机上要有安装包里 `disk.sparse` 那么大的空间。`tools/build bundle` 加 `--update-only` 输出的 `update-<布局>` 不含系统盘，只能更新同一个系统的启动组件，并补上 iBoot 系统容器缺的卷。平板进 fastboot，先预览：

```sh
python3 tools/install update --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --work ~/erhai-macos/update
```

预览打印 `Installed VERSION: …`、`Candidate VERSION: …`、`Project image: … -> …`、一行 `System: …`（换系统时是 `System: 旧 -> 新: the System and Preboot volumes are replaced …` 和要写多少，不换时写明不写 System 和 Preboot 卷），以及 `boot_a: unchanged` 或 `boot_a: re-hook required`，最后是 `Read-only update plan. Add --execute to apply updates; the Android partitions and the Data volume are untouched.`。再执行：

```sh
python3 tools/install update --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --work ~/erhai-macos/update --execute
```

| 内容 | 升级时 |
| --- | --- |
| System 卷和 Preboot 卷 | 系统变了时换掉：新系统先写进空闲空间，它的元数据和存储位图读回核对，最后一步才切换过去；在这一步之前中断，旧系统还在，照常启动 |
| ESP 上的 `BOOT.BIN`、`UniXNU.efi` | 旧的先改名为 `BOOT.PREV.BIN`、`UniXNU.prev.efi`，新的再换上来；换了系统时改为删掉 `BOOT.PREV.BIN`（它配的是旧系统）；旧的 `BOOT.BIN` 上次启动没到桌面、又有 `BOOT.PREV.BIN` 时，它不留，`BOOT.PREV.BIN` 不动 |
| ESP 上的 `VERSION`、`Ext4Dxe.efi`、`EFI/DARWIN/scan/`（系统扫描结果） | 换成新的 |
| `boot_a` | 与新安装包相同时不动；不同时先试启动新的启动镜像，确认能进系统后再写入并整分区读回核对，失败时恢复原来的 `boot_a` 和 ESP 文件。两种情况都[标记为“启动成功”](INSTALL.md#会写哪些分区) |
| 菜单配置 `EFI/UniXNU/unixnu.toml`、本机身份、传感器校准包 | 保留；没有传感器校准包时补上。不写 `EFI/erhai-installer/`，也不加“安装与更新”菜单项 |
| Data 卷（你的文件和设置）、NVRAM、Android、Linux、分区布局 | `update` 不动。新系统第一次启动时，Data 卷跟上系统自带的 Data 模板：系统完整性保护留给 Apple 安装程序的路径（如 `/Library/Apple`）换成模板里的，其他地方只补 Data 卷还没有的条目，已有的一律不改 |

被替换的 ESP 文件先备份到 `--work/update-backup/<时间>/`，同一个 `--work` 可以反复用于升级。完成时打印例如 `ESP boot components updated. boot_a and the Data volume were not written.`，平板重启进入新版本。中途断了，再运行一次同样的命令。新的 ESP 文件在切换系统之前就以 `.NEW` 放在旧文件旁边；切换之后断的，下一次 `update` 找到它们，只需改名。在换 `boot_a` 的途中断的，`boot_a` 里是安装环境或只写了一半的镜像，它从同一个 `--work` 的备份取回原来的 `boot_a`，接着做完。换了 `--work` 就会拒绝，并打印怎样把备份刷回去。

`--reinstall-system` 即使系统与安装包相同也换掉 System 卷和 Preboot 卷，保留 Data 卷，用于修复。

项目自己的组件（图形驱动、Wi‑Fi 和蓝牙服务、相机应用、命令行工具、外设固件）都在 `BOOT.BIN` 里，所以 `update` 会一起更新它们，见[架构](ARCHITECTURE.md#项目映像)。

**含 Linux 的布局**：从 1.2.0 或更早的版本升级后，Ubuntu 里的 `boot-switch` 要再更新一次，以前更新过的也一样：旧的每次进 Ubuntu 都会清掉 macOS 的失败计数，新版本起不来、中间又进过 Ubuntu 时，就不会自动改用上一版。0.14.0 之前的不认识存在 `macos_nvram` 分区的计数，Ubuntu 连续开两次后还会停在启动菜单。在平板的 Ubuntu 里取得同一版本的源码，执行 `sudo apt install gcc python3`，再在源码目录执行 `sudo tools/boot-switch/linux/install`。

**回退**：新版本连续两次启动失败时，启动固件自动改用上一个版本 `BOOT.PREV.BIN`，下次开机再试一次新版本，还是起不来就一直用上一个版本，直到再次更新。从 1.2.0 或更早的版本第一次升级后不会一直用它：那个旧版本会清掉失败计数，每次开机都先试两次新版本；以后的升级就如上所说。这次升级换了系统时没有上一个版本。要回到旧版本，用它的安装包和同版本的 `tools/install` 再运行一次 `update`：保留 Data 卷，旧版本的 macOS 不同时连 macOS 一起换回去。新 macOS 的应用升级过的数据（如照片、邮件的资料库）在旧版本里可能打不开。

### 只重装 macOS

`update` 不能用时，可以只重装 macOS：保留 Android 和 Linux 连同数据，macOS 上的文件和设置清空。在安装命令上加 `--keep-android-linux`，`--layout` 与已装的一致，先预览：

```sh
python3 tools/install --serial SERIAL --bundle ~/erhai-macos/build/bundle-android-linux-macos \
  --layout android-linux-macos --work ~/erhai-macos/install-2 --keep-android-linux \
  --android-backup ~/erhai-macos/install-1/backup/android
```

预览应显示 `Proposed layout (Android and Linux are kept; macOS user data will be lost):`、`PLAN GPT unchanged`，并且没有 `erase userdata`、`erase metadata`。确认后加 `--execute` 执行（不用 `--erase-android`）：

```sh
python3 tools/install --serial SERIAL --bundle ~/erhai-macos/build/bundle-android-linux-macos \
  --layout android-linux-macos --work ~/erhai-macos/install-2 --keep-android-linux \
  --android-backup ~/erhai-macos/install-1/backup/android --execute
```

| 内容 | 只重装 macOS 时 |
| --- | --- |
| 分区布局 | 不改 |
| Android 和 Linux 的数据（`userdata`、`metadata`、`linux_*`） | 保留 |
| macOS 的系统盘、ESP、NVRAM | 和全新安装一样重写，**macOS 上的文件和设置都会清空** |
| 本机身份和菜单配置 `EFI/UniXNU/unixnu.toml` | 先从 ESP 读出，重写 ESP 后写回 |
| `boot_a` | 已是新安装包的启动镜像时不动，否则和 `update` 一样先试启动再写入。两种情况都[标记为“启动成功”](INSTALL.md#会写哪些分区) |

条件：

- 平板已装 macOS，并且按安装包算出的各分区和平板上的完全一致。当初用过 `--android-gib` 或 `--linux-gib` 的，构建和安装都传同样的值；后来给 macOS 扩过空间的，传现在的大小；
- `--layout` 里有没有 Android 要和已装的一致，这条命令不增删系统；
- 加 `--android-backup`，见[先预览](#先预览)；
- `--work` 用一个新目录。

中途停下时，用同一个安装包和同一个 `--work` 运行 `resume`，同样用 `--execute`，见[安装中途停下](#安装中途停下)。

## 从电脑恢复

几乎所有恢复都要用安装时存在电脑上的备份。先看平板停在哪，再按对应的一节做。

### 备份放在哪

| `--work` 里的位置 | 内容 | 用途 |
| --- | --- | --- |
| `backup/gpt.bin`、`backup/table.txt`、`backup/backup.json` | 安装前的分区表和它的记录 | 恢复 Android 时还原分区表 |
| `backup/current/` | 安装前 A 槽的 `boot_a.img`、`init_boot_a.img`、`vendor_boot_a.img` | 分区表还没改时回到原来的系统 |
| `backup/android/` | 原厂 Android 的这三个启动分区 | 恢复 Android；以后在没有 Linux 的布局上重装时作 `--android-backup` |
| `backup/bootloader/` | 这台平板自己的 `abl_a`、`abl_b`、`engineering_cdt_a`、`engineering_cdt_b` | 只留存，安装器不写这几个分区 |
| `install-state.json` | 安装做到了哪一步 | 安装中断后 `resume` |
| `identity/IDENTITY.BIN` | 安装时为这台平板生成的身份 | 记录 |
| `update-backup/<时间>/` | 每次升级前的 ESP 文件；换过 `boot_a` 的，还有原来的 `boot_a.img` 和它的记录 `backup.json` | 升级中断后接着做；升级后出问题时回退 |

请保留每次安装和升级的整个 `--work` 目录，以及对应的安装包（恢复时要用其中的 `installer.img`）。这些备份只有分区表和启动分区，不含你的文件。B 槽不是回退方案。

### 平板开不了机

新版本连续启动失败时，启动固件先改用上一版的 `BOOT.PREV.BIN`；仍然失败时停在启动菜单，提示 `failed twice in a row; automatic boot paused`。这时可以在菜单里选别的系统或 `Fastboot`；进不了菜单时长按电源键强制重启，[进入 fastboot](INSTALL.md#进入-fastboot)，然后：

- 先看平板现在的状态（只读，不写盘）：

  ```sh
  python3 tools/install inspect --serial SERIAL --installer-image ~/erhai-macos/build/bundle-macos/installer.img
  ```

  它启动 RAM 安装环境，打印当前分区表，检查内存表，然后回到 fastboot。
- 刚升级完出的问题：用旧版本的安装包和同版本的 `tools/install` 再运行一次 `update`。
- 回到原厂 Android：见[恢复 Android](#从电脑恢复-android)，会清空数据。
- 重新安装：按[安装](#从电脑安装)重来，用新的 `--work`，会清空数据。

### 安装中途停下

安装器出错就停下，不重试写盘。看最后的输出判断进行到了哪一步；不确定时先运行上一节的 `inspect`。

| 进行到哪一步 | 平板停在哪 | 怎么回来 |
| --- | --- | --- |
| 预览，或执行时还没开始写 | RAM 安装环境；900 秒内电脑没有新命令就自动回到 fastboot | 什么都没改。等它回到 fastboot 后，`fastboot -s SERIAL reboot` 回到原来的系统 |
| `boot_a` 已换成 RAM 安装环境，分区表还没改 | 每次重启都进 RAM 安装环境，之后回到 fastboot | 刷回备份的 `boot_a`（命令见下） |
| 分区表已改好，擦除或刷写没做完 | 同上 | 用同一个安装包和 `--work` 运行 `resume`（命令见下） |
| 试启动没有通过 | 同上，`boot_a` 仍是 RAM 安装环境 | 运行一次 `resume`；再失败就[恢复 Android](#从电脑恢复-android)并提 Issue |
| 分区表没写完整 | 同上 | `resume` 会拒绝。不要再写任何分区，保留整个 `--work`，提 Issue 并附上安装器的完整输出 |

分区表还没改时，刷回备份的 `boot_a`：

```sh
fastboot -s SERIAL flash boot_a ~/erhai-macos/install-1/backup/current/boot_a.img
fastboot -s SERIAL reboot
```

分区表已改好时，用同一个安装包和同一个 `--work` 续跑。先不加 `--erase-android` 预览，确认后加上执行；只重装 macOS 的安装用 `--execute`。安装器出错时打印的 `resume` 命令可以直接用。

```sh
python3 tools/install resume --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --work ~/erhai-macos/install-1
```

```sh
python3 tools/install resume --serial SERIAL --bundle ~/erhai-macos/build/bundle-macos \
  --work ~/erhai-macos/install-1 --erase-android
```

`resume` 要求平板上的分区表与保存的计划完全相同，只做还没记录完成的步骤。它只用于还没投入使用的新安装，不能用来续跑已经日常使用的系统。

**不要自己擦除 `boot_a`**：这台平板的 ABL 在 `boot_a` 没有 AVB 尾部时拒绝 `fastboot boot`（`Load Error`），安装就没法继续。
### 从电脑恢复 Android

把平板恢复成安装前的分区表和原厂 Android。**会擦除 `userdata` 和 `metadata`。** 平板在 fastboot 时，先预览恢复计划：

```sh
python3 tools/install restore-android --serial SERIAL \
  --installer-image ~/erhai-macos/build/bundle-macos/installer.img \
  --backup ~/erhai-macos/install-1/backup
```

确认后加 `--erase-android` 执行：

```sh
python3 tools/install restore-android --serial SERIAL \
  --installer-image ~/erhai-macos/build/bundle-macos/installer.img \
  --backup ~/erhai-macos/install-1/backup --erase-android
```

`--backup` 用第一次安装时的 `--work/backup`，它记录的是本项目改动之前的分区表；以后各次的备份里已经有 macOS 分区，用它们会还原成原厂分区表。安装器核对备份属于这台平板和这块磁盘，刷回原厂的三个启动分区，还原分区表，擦除 `userdata` 和 `metadata`，然后启动 Android（在 B 槽的不刷启动分区，最后切到 B 槽），打印 `Original Android boot and GPT restored. Complete Android setup again.`。已擦掉的 Android 文件和之前的 Linux、macOS 都找不回来。Bootloader 保持解锁。

## 电脑路线的出错信息

下表按工具打印的信息开头查找。安装器出错时终端最后是 Python 的错误信息，看最后一行；构建检查的问题以 `  - ` 开头逐条列出。没有列出的信息，保留完整输出提 Issue，见[怎么取日志](FAQ.md#怎么取日志)。

安装器启动 RAM 安装环境之后出错时（预览也一样），平板留在 RAM 安装环境，900 秒内没有新命令就自动回到 fastboot。在那之前再运行安装器会停在 `HOST fastboot … getvar is-userspace`，120 秒后报 `TimeoutExpired`；可以等它回到 fastboot，或长按电源键强制重启后再[进入 fastboot](INSTALL.md#进入-fastboot)。

### 构建时

| 信息 | 含义 | 怎么办 |
| --- | --- | --- |
| `host: x86_64 Linux is required` | 不是 x86_64 Linux | 换一台 x86_64 Linux 电脑 |
| `host: Python 3.12 or newer is required` | Python 太旧 | 装 Python 3.12，用它运行：`python3.12 tools/build bundle …` |
| `host: … not found (…; Debian/Ubuntu package …)` | 缺少程序 | 装括号里写的包 |
| `host: tar is not GNU tar`、`host: a statically linked busybox is needed` | 缺 GNU tar 或静态 busybox | 装 `tar`、`busybox-static` |
| `host: liblzfse not found` | 缺 liblzfse | 装 `liblzfse1` |
| `host: Python package cryptography not found` | 缺 Python cryptography | 装 `python3-cryptography` |
| `host: /dev/kvm is missing or not readable and writable by this user` | KVM 不可用 | 在 BIOS 里打开虚拟化（Intel VT-x 或 AMD-V），运行 `sudo usermod -aG kvm $USER`，重新登录 |
| `input: … missing from …`、`host: docker not found`、`the Docker daemon is not usable` | 这是源码构建才要的 SDK、KDK 和 Docker | 多半是漏了 `--prebuilt auto`；确实要源码构建见[源码构建](#源码构建) |
| `disk: … has N GiB free; this build needs about M GiB` | 输出目录空间不够 | 腾出空间，或把 `--output` 换到空间足够的盘 |
| `project: pins/kernel-build.lock.toml [container] image must end in …` | 源码被改过，和锁文件不一致 | 用未修改的发布版源码 |
| `Build outside the source repository to keep Apple and stock files local` | `--output` 在源码目录里 | 换到源码目录之外 |
| `argument --disk-gib: invalid choice` | 只支持 256 和 512 | 非标准容量用 `--disk-sectors`，见[容量与分区](#容量与分区) |
| `Prebuilt release does not match this repository checkout` | 源码不是 Release 对应的版本 | 按[取得源码](#取得源码)用 `main` 分支；改过源码就用完整源码构建 |
| `Failed to download …`、`SHA-256 mismatch downloading …`、`… is missing …` | 预构建包下载失败或不完整 | 检查网络和代理后重新运行；也可以手动下载，见[构建说明](#预构建包) |
| `Prebuilt directory not found` | `--prebuilt` 给的本地目录不存在 | 改正路径 |
| `Prebuilt compliance gate failed` | 预构建包的内容不符合要求 | 不要使用这份文件，提 Issue |
| `…: the download keeps failing (…); run again to resume`、`…: incomplete download; run again to resume` | 从 Apple 下载中断 | 重新运行同一条命令，会接着下载 |
| `cannot download the decryption key of Apple's system image from …` | 连不上 Apple 的密钥服务器，已自动重试约 4 分钟；下载好的系统镜像保留 | 确认网络能访问信息里的服务器，或设置代理，再运行同一条命令；已有密钥文件时按[复用 Apple 加密镜像](#复用-apple-加密镜像)放好 |
| `…: not enough free space in … for N MiB` | 下载或解密的空间不够 | 腾出空间后重新运行 |
| `…: no local header at …: the IPSW no longer has the pinned layout` | Apple 服务器上的文件变了 | 提 Issue；可以按[构建说明](#输入)把文件放进 `--inputs` |
| `set language and locale`、`desktop options require a user`、`invalid local account name`、`supply a nonempty account password` | `--recipe` 的 `[settings]` 写得不对 | 按[构建说明](#自定义账户与文件)改 |

### 安装器启动平板之前

| 信息 | 含义 | 怎么办 |
| --- | --- | --- |
| `argument action: invalid choice`、`unrecognized arguments` | 命令里有安装器不认识的参数 | 容量参数 `--disk-gib`、`--disk-sectors` 只在构建时用，安装器从平板读实际容量 |
| `--execute applies to update and install --keep-android-linux; …`、`update erases nothing and executes with --execute`、`--keep-android-linux applies to install, …` | 执行参数用错了 | 全新安装、`resume`、`restore-android` 用 `--erase-android`；`update` 和只重装 macOS 用 `--execute` |
| `--android-gib and --linux-gib apply to install`、`--linux-gib requires a Linux layout` | 容量参数用错了地方 | 只在安装（不含 `update`）时给，`--linux-gib` 只用于含 Linux 的布局 |
| `--next-boot … is not in layout …` | 这个布局里没有该系统 | 换一个布局里有的系统 |
| `Only active slot A is supported` | 活动槽是 B | 没装过本项目的，按[平板](INSTALL.md#平板)里的办法回到 A 槽；已经装好的，运行 `fastboot --set-active=a` |
| `Use bootloader fastboot, not fastbootd` | 平板在 fastbootd | `fastboot -s SERIAL reboot bootloader`，再按[进入 fastboot](INSTALL.md#进入-fastboot)核对 |
| `Unlock the tablet before installation` | Bootloader 没解锁 | 先解锁 |
| `TimeoutExpired`（停在 `HOST fastboot … getvar`） | 平板不在 fastboot，或序列号写错 | 核对 `fastboot devices` |
| `… digest differs`、`… file size differs`、`Missing …` | 安装包损坏或不完整 | 重新构建，或重新复制安装包目录 |
| `Unknown bundle format`、`Expected installer bundle format 2` | 安装包和源码不是同一个版本 | 用同一份源码重新构建 |
| `An update bundle requires update without --installer-image` | 用 `--update-only` 的安装包做了安装 | 构建不带 `--update-only` 的完整安装包 |
| `This user cannot open the installer USB serial port`、`ModemManager is running …` | 没装 udev 规则，或是旧版 | 按提示装[udev 规则](#安装用的电脑)后重试 |

### 安装器核对平板和安装包时

| 信息 | 含义 | 怎么办 |
| --- | --- | --- |
| `Installer USB serial did not appear` | 120 秒内没有出现安装环境的 USB 串口 | 换数据线或 USB 口，确认 udev 规则已装；仍不行用 `--port` 指定（Linux `/dev/ttyACM0`，macOS `/dev/cu.usbmodem…`） |
| `Multiple serial devices; select one with --port` | 电脑上有多个可能的串口 | 用 `--port` 指定 |
| `Wrong tablet model`、`Wrong board project ID`、`Serial port belongs to a different tablet` | 不是受支持的机型，或 `--serial` 不是这台平板 | 核对型号和 `fastboot devices` 的序列号 |
| `The GPT matches no supported model: super ends at sector N …` | 分区表里 `super` 的结束位置不是任何受支持型号的原厂值，认不出型号 | 什么都没写。带完整输出提 Issue |
| `Project ID … is not one of the …'s` | 分区表认出的型号和项目号对不上 | 什么都没写。带完整输出提 Issue |
| `This bundle is for the …; build one for this tablet with --model …` | 安装包是为别的型号构建的 | 按提示加 `--model` 重新构建 |
| `The boot firmware cannot build a memory map from this tablet's device tree` | 启动固件无法处理这台平板的设备树 | 什么都没写。提 Issue |
| `This changes the partition table, which holds partitions the installer does not know: …` | 你自己建过分区。更新和只重装 macOS 不改分区表，照常可用，那些分区不动；全新安装、改分区大小、恢复 Android 要重写分区表 | 先备份并删掉列出的分区，再重试 |
| `Only supported UFS disk geometries …`、`Protected partition N differs …`、`Unrecognized partition layout`、`Overlapping or out-of-order partitions` 等分区表检查 | 分区表被别的工具改过，安装器不认识 | 停止操作，不要自己改分区表，带完整输出提 Issue |
| `Bundle was built for a different layout` | `--layout` 和构建时不同 | 用构建时的布局 |
| `This bundle is for a N-byte macos partition; the plan gives M` | 安装包是按别的容量或分区大小构建的 | 按这台平板重新构建：加提示里的 `--disk-sectors`，用过 `--android-gib`、`--linux-gib` 的传同样的值 |
| `android-gib must be at least 16 GiB`、`linux-gib must be more than the 60 GiB of linux_rootfs`、`The macos partition needs at least 64 GiB`、`No room for …`、`The system disk store needs …` | 分区大小不合规 | 调整 `--android-gib`、`--linux-gib`，并用同样的值重新构建 |
| `boot_a holds the Android kernel, and layout … would drop it`、`boot_a has no Android kernel, and layout … would add it` | 只重装 macOS 时布局和已装的不一致 | 用已装的布局；要增删 Android 就全新安装 |
| `The ESP has no EFI/DARWIN/IDENTITY.BIN`、`The ESP holds an unreadable …` | 上一次安装在写入身份前停下了 | 用那次的安装包和 `--work` 运行 `resume`；在平板上装的，启动 `installer.img` 接着装 |
| `Keeping Android and Linux needs partition N …` | 按这个安装包，只重装 macOS 会移动分区 | 传当初安装的 `--android-gib`、`--linux-gib`，并用同样的值重新构建；不要改成全新安装，除非你接受清空全部数据 |

### 写盘过程中

| 信息 | 含义 | 怎么办 |
| --- | --- | --- |
| `Backup already exists; choose a new --work directory and retain the old backup` | 这个 `--work` 用过了 | 换一个新目录，旧目录留着 |
| `Reinstallation needs the original --android-backup triplet` | 平板上没有原厂 Android 启动分区可取 | 加 `--android-backup`，指向上次安装的 `--work/backup/android`，见[先预览](#先预览) |
| `Supply a full original boot_a.img in --android-backup`（或 `init_boot_a`、`vendor_boot_a`） | `--android-backup` 目录里缺文件，或大小和分区不符 | 用完整分区大小的原厂镜像 |
| `boot_a holds the RAM installer that an earlier installation put there before it stopped` | 上次安装中途停下，`boot_a` 不是原厂的 | 按提示用上次的 `--android-backup`，或先刷回上次的 `backup/current/boot_a.img` |
| `Current boot is Linux; supply --android-backup`、`Current boot already carries Stage 0; supply --android-backup` | `boot_a` 不是原厂 Android | 加 `--android-backup` |
| `RuntimeError`，紧跟在 `SERIAL installer-device android-archive` 之后 | Linux 分区里没有 Ubuntu 切换器存的原厂 Android 启动分区 | 换一个新的 `--work`，加 `--android-backup` |
| `Android is in slot B …`、`Android has not finished a system update …` | 装完后 Android 会起不来 | 没有写入任何内容。见[常见问题](FAQ.md#安装器说-android-在-b-槽或者系统更新没有完成) |
| `Live init_boot_a, vendor_boot_a differ from stock Android` | 含 Android 的布局要求这两个分区是原厂的 | 先恢复原厂 Android |
| `… transfer mismatch`、`… readback mismatch`、`Incomplete … backup` | USB 传输核对失败 | 换数据线或 USB 口。分区表没改时重新运行（换新的 `--work`），改了就 `resume` |
| `Fastboot has stale geometry for …` | fastboot 还在用旧的分区大小 | `fastboot -s SERIAL reboot bootloader` 后运行 `resume` |
| `Trial boot did not return to the RAM installer within 300 s` | 试启动后没有回到安装环境，`boot_a` 没写 | 长按电源键强制重启，进 fastboot，运行错误信息里给出的 `resume` 命令 |
| `Temporary boot of hooked boot_a did not clear the boot guard counters; boot_a was not written` | 试启动没有进到桌面，`boot_a` 没写 | 运行一次 `resume`；再失败就恢复 Android 并提 Issue |
| `boot_a readback differed from the written image` | 写入 `boot_a` 后读回不一致，安装环境已放回 `boot_a` | 按 `NEXT` 行运行 `resume` |
| `GPT verification failed`、`Written GPT differs from plan`、`Active slot changed` | 分区表或活动槽和预期不符 | 停止操作，保留 `--work`，带完整输出提 Issue |
| `Resume requires the original tablet and bundle`、`Live GPT differs from saved plan` | `resume` 用错了安装包、`--work` 或平板 | 用原来的安装包和 `--work` |
| `This installation erases userdata and metadata; resume it with --erase-android` | 全新安装的续跑用错了参数 | 用 `--erase-android` |
| `subprocess.CalledProcessError: … fastboot …` | 一条 fastboot 命令失败，原因在它上面的输出里 | 检查数据线和 USB 口，然后 `resume` |
| `WARNING No sensor pack was built` | 没读到传感器校准，安装继续 | 装好后用同一个安装包运行一次 `update` |
| `WARNING boot_a is not marked as started successfully: …` | 安装或更新已完成，但没能在分区表里把 `boot_a` 标记为“启动成功”，引导程序只启动 A 槽 7 次 | 照常使用。以后如果停在 fastboot，运行 `fastboot --set-active=a && fastboot reboot` |
| `Do not restart or power off the tablet: …` | `boot_a` 所在磁盘的分区表有一份没能恢复，另一份完整。安装器停下，平板留在安装环境，900 秒后也不会自动回到 fastboot | 不要重启、关机或长按电源键，保持供电，带完整输出提 Issue |

### 升级时

| 信息 | 含义 | 怎么办 |
| --- | --- | --- |
| `the installed system disk has no System and Preboot volume in slots …: install anew`、`the installed system disk has … pages …: install anew` | 已装系统盘的布局与这一版能更换的不同 | [只重装 macOS](#只重装-macos)或全新安装 |
| `The installed system is not this bundle's and an update bundle carries none` | 新版本带来另一个系统，而 `update-<布局>` 不含系统盘 | 改用安装包 `bundle-<布局>` |
| `not enough free space in the container` | Data 卷剩下的空闲空间不够放新系统 | 在 macOS 里腾出空间，或只重装 macOS |
| `macos partition size differs from bundle` | 安装包的容量参数与已装的不同 | 用安装时的 `--disk-gib`、`--android-gib`、`--linux-gib` 重新构建；给 macOS 扩过空间的，后两个传现在的大小 |
| `Linux presence differs from bundle layout` | 布局与已装的不同 | 用已装的布局重新构建 |
| `Missing typed macOS partitions` | 平板上没有可识别的本项目安装 | 全新安装 |
| `boot_a does not carry the unified Stage 0 boot image; reinstall with a full bundle` | 已装的是很早的版本 | 全新安装 |
| `Temporary boot of updated boot_a did not clear the boot guard counters; original boot_a and ESP updates were rolled back` | 新的启动镜像没能进到桌面，已全部还原 | 什么都没变。提 Issue |
| `Trial boot did not return to the RAM installer within 300 s` | 试启动没有回来 | 强制重启进 fastboot，按错误信息刷回备份的 `boot_a`，或重新运行 `update` |
| `Updated boot_a readback mismatch; restored original boot_a and ESP files` | 写入后读回不一致，已还原 | 检查数据线后重新运行 `update` |

### 恢复时

| 信息 | 含义 | 怎么办 |
| --- | --- | --- |
| `Backup belongs to a different tablet or disk` | 备份不是这台平板的 | 换成这台平板的备份 |
| `GPT backup differs from saved record`、`Original Android triplet backup differs` | 备份文件被改动或损坏 | 用完好的备份 |
| `Android was updated after this backup was made …` | 备份之后 Android 做过系统升级，备份里的启动分区和升级后的系统不配套，恢复后 Android 起不来 | 没有写入任何内容，macOS 照常使用。从现在这个版本的完整更新包里取出三个启动镜像，像[先预览](#先预览)里那样放进一个目录，加 `--android-backup` 再运行 |
| `Protected partitions differ from backup` | 原厂分区和备份时不同 | 停止操作，提 Issue |
| `GPT verification failed`、`Written GPT differs from plan` | 还原的分区表没有通过检查 | 停止操作，保留备份，提 Issue |

## 源码构建

### 主机要求

在[构建用的电脑](#构建用的电脑)的要求之外，还需要：

- Docker，当前用户能使用（在 `docker` 组里）。编译器都在构建容器 `erhai-macos-build` 里运行。它是普通的非特权容器，CPU 限额按主机可用核数设置；设置 `ERHAI_PULL_IMAGE=1` 时从 GHCR 拉取锁定的镜像，否则用 `tools/build-support/Dockerfile` 在本地构建；
- 主机工具：Ubuntu 24.04 上运行 `sudo apt install git patch tar xz-utils cpio dpkg zstd file busybox-static qemu-system-x86 mtools python3-cryptography liblzfse1 docker.io`；
- 空间：输出目录 75 GiB，Docker 所在的文件系统 8 GiB，`--inputs` 里的 SDK 和 KDK 另算。

并行度默认是主机可用的 CPU 核数，用环境变量 `ERHAI_BUILD_JOBS` 可以改。

### 输入

随仓提供的原厂固件在 `firmware/vendor/erhai/`：C.34 的 UEFI 配置、四个 Adreno 固件、六个 WCN7860 文件、NT36536 触控固件和 Iris VPU 视频固件。构建直接读取并核对它们。原厂分区、成员路径和 SHA-256 见[固件清单](../pins/vendor-firmware.lock.toml)。另有一些固件不打包，由驱动在平板上从原厂分区读取：ADSP 固件来自 `modem_a`（读不到时用 `modem_b`），蓝牙固件来自 `bluetooth_a`；传感器校准由安装器从 `persist` 读取后为每台平板生成。

其余输入放在 `--inputs` 指定的目录，缺少的固定依赖由构建按需下载。版本、URL、文件名和 SHA-256 见 `pins/kernel-build.lock.toml`、`pins/apple.lock.toml` 和 `pins/firmware.lock.toml`；Metal 驱动 TurnipMetal 见 `pins/turnipmetal.lock.toml`，它用的 Mesa 和 LLVM 由它自己的 `pins/` 固定。

| `--inputs` 里的路径 | 来源和用途 |
| --- | --- |
| `iPhoneOS26.5.sdk/` | 源码构建需要。Xcode 26.5 的 iPhoneOS SDK，供 XNU 使用。用 `tools/apple-sdk` 从 `.xip` 取出（见[下文](#在-linux-上取得-apple-sdk)） |
| `MacOSX26.1.sdk/` | 源码构建需要。Xcode 26.1 的 macOS SDK，供内核扩展和桌面程序使用。用 `tools/apple-sdk` 取出；从 Mac 复制时复制 SDK 目录的内容并保留其中的符号链接 |
| `Kernel_Debug_Kit_26.5.2_build_25F84.dmg` | 源码构建需要。Apple Developer Downloads 的同版 KDK（需要登录），`.dmg` 原样放在这里；构建直接读取它并核对 SHA-256 |
| `apple/<构建号>/<文件名>` | 可选，从锁文件指定的 IPSW 提取的成员。内核集合用 `26C91/kernelcache.release.mac17j`。Apple 的下载地址失效时，在这里放 26C91 的三个系统镜像（明文名见锁文件）、静态信任缓存和 System、App 信任缓存 |
| `ubuntu-pad2pro-v1.0.2-setup-boot.img` | 可选，锁定的一加 Ubuntu 发布版 setup boot 镜像。安装环境用其中的 Linux 内核、设备树和固件，启动镜像用其中的设备树；都核对 SHA-256 |

SDK 只按锁文件里 `settings_sha256` 核对 `SDKSettings.json`，不核对整个 SDK。

离线构建时，把其余锁定文件按 `filename` 放进输入目录；TurnipMetal 用的三个 LLVM 源码包按下载地址里的文件名放：`llvm-21.1.8.src.tar.xz`、`cmake-21.1.8.src.tar.xz` 和 `third-party-21.1.8.src.tar.xz`。可选的 Git 缓存放在 `git/` 下，名称为 `builder`、`xnu`、`refer-libdispatch`、`refer-libplatform`、`refer-AvailabilityVersions`、`ArmCpu`、`ArmDTPlatform`、`TurnipMetal`、`mesa`、`krunkit`、`libkrun` 和 `edk2`；`git/uefi/` 是 UEFI 源码及按固件锁文件路径检出的子模块。辅助虚拟机的三个 Ubuntu 包（`pins/image-tools.lock.toml` 的 `guest.debs`）和 APFS 工具源码（`apfsprogs-1bd1c1c2.tar.gz`、`linux-apfs-rw-03187127.tar.gz`）也可以按原名放进输入目录。krunkit 和 libkrun 的 crate 由 Cargo 取到输出目录的 `krunkit/cargo/`；离线时从取过的输出目录拷这个目录过来。

### 在 Linux 上取得 Apple SDK

从 Apple Developer Downloads 下载 Xcode 26.5 和 Xcode 26.1 的 `.xip`（链接见 `pins/kernel-build.lock.toml`，需要登录），用一条命令取出：

```sh
tools/apple-sdk --inputs /path/to/inputs Xcode_26.5_Apple_silicon.xip Xcode_26.1_Apple_silicon.xip
```

工具并行解压 `.xip` 里的 pbzx 流，直接读取其中的 cpio 归档，只留下 `iPhoneOS*.sdk` 和 `MacOSX*.sdk`，`SDKSettings.json` 的 SHA-256 与锁文件一致才放进输入目录；版本不对的 SDK 报告后丢弃，已就位的跳过。之后不再需要 Xcode 归档。Command Line Tools 的 `.pkg` 是同样的结构，也能这样读取。

### 复用 Apple 加密镜像

把锁文件指定的 `.dmg.aea` 放在 `inputs/apple/<构建号>/`。已有对应的 Apple FCS PEM 时，放进 `inputs/apple/<构建号>/keys/<完整 .aea 文件名>.fcs.pem`。构建核对密文和密钥摘要，在输出目录解密；没有本地密钥时从 Apple 获取。已解密的镜像也可以按锁文件的明文名放在同一目录。[Apple 成员及摘要](../pins/apple.lock.toml)

### 复原随仓的原厂固件

常规构建不需要这一步。下面的命令在单独的输入目录里，从平板的 Ubuntu 复原随仓的 C.34 UEFI 配置和四个 Adreno 固件，供比对或维护：

```sh
python3 tools/stock-inputs.py --ssh user@tablet --inputs /path/to/inputs
```

平板上要有 Python 3、`lsblk` 和 SSH 访问，压缩的固件用平板上的 `zstd` 解包。SSH 账户要能读取活动的 UEFI 分区；直接读取权限不够时，工具尝试 `sudo -n cat`，必要时用只读的 `sudo -n blkid -p` 查询分区属性；输出都留在构建主机上。工具从内核命令行、bootconfig 和设备树核对活动槽，引导器省略槽号时按两个 boot 分区的 GPT 活动位和不可启动位识别，再从对应的 `uefi_a` 或 `uefi_b` 提取 `SecParti.cfg`。GPU 固件从 `/usr/lib/firmware/qcom` 读取，包括 `sm8750/erhai` 下这个型号签名的 ZAP；通用 Linux 固件即使同名，内容也可能和 C.34 不同。

## 开发者目标

`tools/build <目标> --inputs /path/to/inputs --output /path/to/build`。`bundle` 依次调用下面的目标；单独修改或排查其中一步时可以手动运行。

| 目标 | 产物 |
| --- | --- |
| `kernel` | 打过补丁的 arm64e XNU：`builder/out/k27/kernel.macho` |
| `kernel-update` | 只追加了实现改动的 XNU 补丁时，快进派生树并增量编译改到的内核对象 |
| `collection` | 内核集合 `kernelcollection.bin`（加 `--persistent-data` 时为 `kernelcollection-persistent.bin`） |
| `firmware` | 带 DarwinBoot 的板级 UEFI `erhai.fd`；加 `--esp` 时为从 ESP 启动菜单的 `erhai-esp.fd`，另有 `UniXNU.efi` 和 `Ext4Dxe.efi` |
| `stage0` | `stage0.bin` |
| `boot` | 启动镜像；不带系统盘时是诊断内核启动 |
| `volumes` | 系统盘和项目映像 |
| `desktop` | 完整桌面：图形、工具、系统盘、内核集合和启动载荷 |
| `graphics` | Metal 驱动 `graphics/TurnipMetal.bundle`、GPU 固件加载程序和探针 |
| `utilities`、`wifi`、`rotate`、`krunkit`、`torch`、`virt`、`dp`、`camera` | 单独的用户态组件或驱动组，用于调试 |
| `prebuilt` | 预构建包，见[预构建包](#预构建包) |

更换工具链、内核头文件或 recipe 时，用新的输出目录。

### 完整桌面

```sh
tools/build desktop --inputs /path/to/inputs --output /path/to/build --esp --persistent-data \
  --reset-after 0 --layout linux-macos
```

`desktop` 必须加 `--persistent-data` 和 `--esp`：系统盘从 `macos` 分区上的存储读写，`BOOT.BIN` 和本机身份从 ESP 读取；`--reset-after 0` 关闭定时复位、打开启动守卫，安装包里的系统就这样构建（不加时默认 300 秒后复位，用于试验）。`--layout` 按布局算出系统盘大小，也可以不给布局而用 `--disk-size-mib`（默认 102400）。

产物：

- `BOOT.BIN`：内核集合、Apple 设备树、系统盘的空种子、项目映像和信任缓存；
- `boot-esp-persistent.img`：从 ESP 加载 `BOOT.BIN` 的启动镜像（BootShim、板级 UEFI 和设备树）；
- `desktop/volumes/disk.img`：系统盘，以“存储”的形式写进 `macos` 分区；
- `desktop/volumes/scratch-disk.img`：同样大小的空种子，只说明系统盘的大小，内容都在存储里；
- `desktop/volumes/scratch-project.img`：项目映像。

桌面构建先完成 bundle 元数据、签名和 recipe 文件，再组装系统盘，最后只读扫描系统盘的 System、Preboot、Data 卷和项目映像里的所有 Mach-O，生成信任缓存。打包时逐项核对启动载荷里的信任缓存，缺项会列出路径并让构建失败；任何没有签名的 arm64 用户程序都会让构建失败。`inventory.json` 保存扫描清单；`non-user-executable.json` 单列没有用户态 CodeDirectory 的 GPU 着色器、内核和未被选中的 x86 切片。系统盘装好后如果另行替换了程序，要按替换后的内容重新生成信任缓存。

### 内核、固件和启动镜像

```sh
tools/build boot --inputs /path/to/inputs --output /path/to/build
```

它构建 XNU，链接 ArmCpu、ArmDTPlatform，编译原生驱动，经 `tools/build-support/kc/` 的链接器生成内核集合，再编入带 DarwinBoot 的板级 UEFI，产物 `boot.img` 是临时启动用的 Android v2 镜像。打包已有的桌面时加 `--esp --persistent-data --data-seed /path/to/scratch-disk.img --project-image /path/to/scratch-project.img --trust-cache /path/to/graphics.trustcache --root-image /path/to/disk.img`，这几样必须互相匹配；`desktop` 会自动生成匹配的一套。这时产物是 `BOOT.BIN` 和 `boot-esp-persistent.img`，启动方法见[临时启动一个构建](#临时启动一个构建)。

启动参数的默认值写在 [`tools/build`](../tools/build) 里。命令行超过 896 字节时，`tools/boot-build-kc.py` 把放不下的参数写进 Apple 设备树的 `/chosen/erhai-boot-args`，由 XNU 合并进 4096 字节的参数缓冲区。

### 临时启动一个构建

在已装好的平板上试一个构建、不改 ESP：把 `BOOT.BIN` 和启动它的 `UniXNU.efi` 一起放进只供 `fastboot boot` 用的镜像（不封装 AVB，最大 240 MiB）。这次启动只从 ESP 读本机身份和菜单，复位后平板回到已装的系统。

```sh
python3 tools/boot-hook.py --no-android --stage0 /path/to/build/stage0.bin \
  --uefi /path/to/build/boot-esp-persistent.img \
  --bundle /path/to/build/BOOT.BIN --boot-manager /path/to/build/UniXNU.efi -o /path/to/ram.img
```

```sh
fastboot -s SERIAL boot /path/to/ram.img
```

### APFS 系统卷

```sh
tools/build volumes --inputs /path/to/inputs --output /path/to/build --layout linux-macos
```

主机不能直接写 APFS，所以卷内的文件在一次性的 Linux 辅助虚拟机里写：构建从锁定的 Ubuntu 快照取辅助虚拟机的内核和头文件（三个包，约 31.5 MiB），在构建容器里编译 APFS 模块（预构建模式直接用预构建包里的模块），用 QEMU/KVM 启动它。容器布局、扩容、加卷和入组由 `image/system_disk.py` 直接改映像文件；卷内写文件只经过 `image/apfs_vm.py` 的 `volume_job`。

产物：`volumes/disk.img`（系统盘）、`volumes/disk.json`（两个容器的位置和各卷）、`volumes/scratch-disk.img`（空种子）、`volumes/scratch-project.img`（项目映像）和 `volumes/apple.trustcache`（Apple 的信任缓存）。

### 图形用户态

```sh
tools/build graphics --inputs /path/to/inputs --output /path/to/build
```

它取得 `pins/turnipmetal.lock.toml` 固定的 [TurnipMetal](https://github.com/yzddmr6/TurnipMetal)，放在输出目录的 `turnipmetal/source`，用它自己的 `tools/build` 编出 `TurnipMetal.bundle`，再编译固件加载程序和探针。TurnipMetal 怎么构建、改了哪里要重做什么，见它的[构建文档](https://github.com/yzddmr6/TurnipMetal/blob/main/docs/BUILDING.md)；容器、SDK、下载缓存和编译缓存与本仓共用。

同时改 TurnipMetal 时，用本地检出代替固定的提交，没有提交的改动也算在内：

```sh
tools/build graphics --turnipmetal /path/to/TurnipMetal --inputs /path/to/inputs --output /path/to/build
```

`--turnipmetal` 可以用于每个目标：内核的 GPU 扩展和显示驱动也从那里取源码。改好以后先在 TurnipMetal 提交，再改固定的提交。

`graphics`、`utilities` 和 `rotate` 都在构建容器里用 `ld64` 和 `apple-libtapi` 链接 arm64e Mach-O，用 `rcodesign` 签名。`utilities` 里的 [ErhaiStatus](https://github.com/yzddmr6/ErhaiStatus) 不在这里编译：取 `pins/erhaistatus.lock.toml` 钉住的发布包，用 `rcodesign` 加上辅助功能权限重签。

`krunkit` 构建[虚拟机工具](../userland/virt/README.md)：取 `pins/krunkit.lock.toml` 钉住的源码和 Rust 工具链、两份 `Cargo.lock` 列出的 crate（首次共下载约 210 MB），打上 `userland/virt/patches/` 的补丁，在构建容器里离线编译 UEFI 固件、`libkrun` 和 `krunkit`。

### 内核源码

```sh
python3 tools/xnu-tree sync /path/to/xnu
```

内核锁文件确定 Apple 的提交，补丁按主题命名，顺序只看 `series`。已有 XNU 检出时加 `--reference /path/to/xnu-git` 复用。在生成的树里修改并提交后，运行 `python3 tools/xnu-tree export /path/to/xnu`，导出补丁并更新 `series`。请在同一检出中操作：`sync` 把补丁名记入 `refs/notes/xnu-tree`，Git 在 `git commit --amend` 和 `git rebase` 时会复制这些备注。导出时沿用原名，不重写差异未变的补丁。只有没有备注的新增本地提交才按标题命名。补丁序列在建树之后变过时，`export` 会停下；这时另建一棵树，把自己的提交移过去。只追加实现改动时，运行 `tools/build kernel-update` 增量编译，再运行 `boot` 或 `desktop` 重新链接内核集合。

### 分步打包

RAM 安装环境：

```sh
python3 tools/installer-build --inputs /path/to/inputs --output /path/to/ram-installer
```

输出 `installer.img`、`build.json`、`initramfs.list`，以及 ESP 上“安装与更新”要用的 `esp/`（`Image`、`initramfs.img`、`erhai.dtb`、`cmdline`）。它用锁定的一加 Ubuntu 发布版（`pins/kernel-build.lock.toml` 的 `[linux_boot]`）setup 镜像里的 Linux 内核、设备树和固件；`socinfo` 和 `apfs.ko` 在构建容器里按同一提交的内核源码、用内核自己的工具链（`pins/installer.lock.toml` 的 `[[kernel_tool]]`）编译，配置与内核自带的配置不一致时构建停止；`apfs.ko` 另打 `boot/installer/patches/` 的兼容补丁。用户态是 `pins/installer.lock.toml` 锁定的 Ubuntu arm64 包（BusyBox、分区和文件系统工具、Wi‑Fi、Python 3.12），加上触控界面（`boot/installer/ui/`，输入见 `pins/installer-ui.lock.toml`）、静态链接的 APFS 工具和安装器要用的本仓源码。需要 Docker。`--session-seconds` 调整空闲退出的时间（默认 900 秒），`--prebuilt-sums` 和 `--release-base` 见[预构建包](#预构建包)和[在平板上试装未发布的版本](#在平板上试装未发布的版本)。

安装包：

```sh
python3 tools/installer-pack \
  --installer-image /path/to/ram-installer/installer.img \
  --disk /path/to/build/desktop/volumes/disk.img --payload /path/to/build/BOOT.BIN \
  --stage0 /path/to/build/stage0.bin --uefi-esp /path/to/build/boot-esp-persistent.img \
  --esp-files /path/to/esp-files \
  --layout linux-macos --version "$(cat VERSION)" --output /path/to/bundle
```

`--esp-files` 要包含 `EFI/UniXNU/UniXNU.efi`（含 Linux 的布局还有 `Ext4Dxe.efi`）。`disk.img` 的大小和 `BOOT.BIN` 里空种子的大小都必须等于这个布局的系统盘大小，打包器逐项核对；容量参数和 `tools/build` 相同。安装包里有：

- `disk.sparse`：覆盖整个 `macos` 分区的 Android sparse 镜像，头块清零，含位图和每个有数据的页；
- `disk-header.sparse`：只写头块，安装器最后刷它；
- `esp.fat`：1 GiB 的 FAT ESP，安装时按实际位置修正后转成 sparse；
- `BOOT.BIN`、`VERSION`、`stage0.bin`、`uefi-esp.img`、`UniXNU.efi`、`unixnu.toml`（含 Linux 时还有 `Ext4Dxe.efi`）、`installer.img`；
- `disk.json`、`root-inventory.json`、`apple.trustcache`、`recipe.toml`：这套系统的扫描结果和配方里的地区，写到 ESP 的 `EFI/DARWIN/scan/`，平板上的“更新”据此重新生成 `BOOT.BIN`；
- `install.json`：格式版本 2，记录每个文件的大小和 SHA-256。

`VERSION` 记录版本、macOS 版本和构建号、系统盘大小和系统的程序标识（`root_code_sha256`，每个 macOS 构建一个，不算 Data 卷里的程序）。`update` 拿它和已装的系统盘本身与安装包比较，判断要不要换系统。这个标识也固定在 `pins/kernel-build.lock.toml` 的 `[macos_system]`，平板上的“更新”靠它认系统；换 macOS 时两者一起改，构建桌面时会核对，不符就停下并打印新的值。

### 通过 USB NCM 向平板传文件

默认启动参数 `sm8750-usb-net=1` 打开 USB 网卡：平板一侧的 MAC 是 `02:50:49:41:4e:02`，电脑一侧是 `02:50:49:41:4e:03`。在 Linux 电脑上给这个接口加一个临时的 IPv6 链路本地地址，并在上面提供文件：

```sh
ncm=$(ip -o link | awk '/link\/ether 02:50:49:41:4e:03 / {gsub(/:$/, "", $2); print $2; exit}')
test -n "$ncm" || exit 1
managed=$(LC_ALL=C nmcli -g GENERAL.NM-MANAGED device show "$ncm" 2>/dev/null) || managed=no
if [ "$managed" = yes ]; then sudo nmcli device set "$ncm" managed no || exit 1; fi
sudo ip link set "$ncm" up && sudo ip -6 addr add fe80::1/64 dev "$ncm" nodad || exit 1
python3 -m http.server 8765 --bind "fe80::1%$ncm" --directory /path/to/files
```

macOS 会自动配置链路本地地址。在平板上按 MAC 找到接口并下载：

```sh
ncm=$(/sbin/ifconfig -a | awk '/^[^[:space:]]/ {n=$1; sub(/:$/, "", n)} /ether 02:50:49:41:4e:02/ {print n; exit}')
test -n "$ncm" || exit 1
/usr/bin/curl --noproxy '*' --interface "$ncm" -fS "http://[fe80::1%25${ncm}]:8765/file.tar" -o /private/tmp/file.tar
```

传完后在 Linux 电脑上按 Ctrl-C 停止服务，在同一个终端里删掉临时地址，并恢复 NetworkManager 原来的管理状态：

```sh
sudo ip -6 addr del fe80::1/64 dev "$ncm"
if [ "$managed" = yes ]; then sudo nmcli device set "$ncm" managed yes; fi
```

### 开发构建

`--development` 只能用于源码构建的 `boot`、`desktop` 和 `bundle`。它额外打开无认证的 USB root shell 和远程 HID、触控、键盘注入，并打入 `erhai-bt-probe`，只用于调试测试机；日常使用的平板不要打开，边界见[安全说明](../SECURITY.md)。

开发构建的 `boot` 和 `desktop` 还接受 `--boot-arg NAME[=VALUE]`（可重复），追加一个内核启动参数，或替换同名的默认值。例如 `--boot-arg sm8750-video-vt=0` 让视频回到软件解码。

### 为别的板构建

`--board-dir <目录>` 按这个目录描述的板构建，默认是 `boards/erhai`。目录可以在别的仓里：

| 文件 | 内容 |
| --- | --- |
| `board.toml`、`gop.toml`、一个 `.dts` | 板级参数、启动画面的缓冲区和设备树 |
| `modules.toml` | 内核集合链接哪些驱动、按什么顺序；板自己的驱动、原厂固件和输入锁文件在哪个目录 |
| `status-profile.json5` | 菜单栏程序的设备描述 |
| `uefi.patch` | 可选，打在 `firmware/erhai/uefi-erhai.patch` 之后 |

板上没有的硬件，在 `board.toml` 里整节不写，在 `modules.toml` 里不列它的驱动：键盘盖（`[keyboard]`）、手写笔（`[stylus.charger]`）、电荷泵（`[power.pump]`）、合盖的霍尔传感器（`[sleep]` 的 `hall_gpio`）、USB-C 口上的显示器（`[display.external]`，它能用的两个混合器）、启动菜单能启动的触控芯片 NT36536（`[touch]`，不写时启动菜单只用按键）。没有给出的 PMIC SDAM 字节既不读也不写。

`[boot]` 的 `device_tree` 指定不含 Android 的启动镜像给引导程序哪份设备树（Android v2 头）。不写这一项，镜像用 v4 头，不带设备树，引导程序用闪存里的那份。`arguments` 列出这块板的桌面内核启动参数，替换同名的默认值，没有同名的就追加。

`[display.panel]` 写明 DSI 链路数（`links`，1 或 2）和面板怎么收画面（`mode`）：`video` 面板由显示控制器不停扫描；`command` 面板自己存着上一帧，有新画面才发给它。命令模式的面板还要写明用来识别它的 DCS 寄存器（`identity`）、切到每一档刷新率的命令（`switch`），以及亮度的命令、范围和尼特数（`[display.panel.brightness]`）；这时亮度由显示驱动提供，不需要板自己的背光驱动。例子见 `drivers/soc/display/tests/command-panel/board.toml`。

`[power.cell]` 给出充电监管用的电池参数，电压按单节算，`series` 是串联的节数。有电荷泵的板写 `[power.pump]`，充电曲线和 `BatteryLimit.h` 放在板自己驱动目录的 `charge` 里；没有电荷泵的板在 `[power.wired]` 里按充电器、电池电压和温区给出电池电流。充电固件自己做 SUPERVOOC 快充的板再加 `[power.adsp_pump]`，写明什么时候可以开始。例子见 `drivers/soc/power/tests/wired/board.toml`。

还没有 ESP 的设备，用不带 `--esp` 的 `tools/build boot`，内核集合跟在 UEFI 后面，不带系统盘；再用 `tools/boot-hook.py --no-android --ram` 在前面加上 Stage 0，得到只供 `fastboot boot` 用的镜像。这种镜像的 Stage 0 可以用 `tools/build stage0 --reboot-to-bootloader` 构建：它一开始就把 PMIC 的重启原因写成 bootloader，之后任何复位都停在 fastboot。装进 `boot_a` 的不要带这个选项。

`tools/build bundle` 默认构建平板的安装环境。板有自己的安装环境时，用 `--installer-image <文件>` 给出：一份 AVB 封装、填满 `boot_a` 的启动镜像，镜像头和运行时的内核命令行里都有 `erhai.installer=1`，`fastboot boot` 之后在 USB 串口上运行 `boot/installer/server`，并带有 `boot/installer/device`、`boot/installer/reboot-bootloader.S` 和运行 `tools/installer/` 下 `slots.py`、`boot_slot.py`、`isc_volumes.py` 所需的 Python、`mkapfs` 和 `unshare`；仓库源码在 `/opt/erhai/src`，`mkapfs` 在 `/opt/erhai/bin`。

板自己的驱动放在 `modules.toml` 的 `drivers` 目录下，每组一个子目录和一个 `compile.py`。背光、触屏和键盘驱动以 `drivers/common/include/Sm8750BoardServices.h` 里的服务名注册，共用的驱动和工具按这些名字找它们。触控芯片的驱动共用 `drivers/common/touch`：引脚上的 SPI 总线、HID 触摸屏和睡眠唤醒的状态机；用到它的组在 `uses` 里写上这个目录。

### 版本标识

项目版本只从源码根目录的 `VERSION` 读取，提交号在构建时读取 Git HEAD；从没有 `.git` 的源码压缩包构建也可以。XNU、内核集合、相机应用和系统盘共用这个来源，在平板上怎么查看见[怎么看版本](FAQ.md#怎么看版本)。

各驱动 JSON 描述文件的 `copyright` 字段是必填的，构建据此写 bundle 的版权；相机使用 `APP_CONFIG` 中的同名字段。纯原创组件写空字符串，构建追加项目版权；缺字段或不是字符串时构建失败。

## 检查

`tools/pr-check` 是改动的唯一门槛：贡献者、CI 和发版运行同一条命令（见[贡献指南](../CONTRIBUTING.md#提交与审查)）。它运行的主机测试另需 `tests/host-tests.toml` 开头列出的工具（`sudo apt install gdisk mtools llvm libssl-dev libfdt-dev gcc-aarch64-linux-gnu g++-aarch64-linux-gnu qemu-user`）；`pins/` 中锁定的输入由它自行取得。

`gpu-*` 和 `display` 测试要用固定的 TurnipMetal 提交。它自己的测试在它的仓库里运行（`tools/test`），见它的[测试文档](https://github.com/yzddmr6/TurnipMetal/blob/main/docs/TESTING.md)。`TURNIPMETAL_DIR=/path/to/TurnipMetal` 让这里的测试改用本地检出。

离线回归不触碰设备：

```sh
python3 tests/installer/test_install.py --logs /path/to/private-test-logs -v
python3 tests/installer/test_transport.py -v
```

第一条还可用 `--recorded-gpt /path/to/private-gpt-capture.txt` 输入同机 `sgdisk --print`、`--info` 和 `lsblk` 读数；源码夹具仅保留通用几何，真实设备 GUID 留在本地日志。
