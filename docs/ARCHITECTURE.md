<!-- SPDX-License-Identifier: BSD-2-Clause-Patent -->
# 架构

[English](ARCHITECTURE.en.md)

本页讲原理：平板怎样从原厂引导程序走到 macOS 桌面，平板上的安装和电脑上的构建为什么这样做，以及代码放在哪里。操作步骤见[安装、升级与恢复](INSTALL.md)和[构建](BUILD.md)。

```text
电脑（任意系统，Google platform-tools）
└─▶ fastboot boot installer.img（只运行一次）
                       │
                       ▼
安装环境（installer.img，在平板的内存里运行）
│  输入：Apple 服务器上 macOS 27.3.1（26C91）恢复镜像的成员；Release 的预构建包
└─▶ 在 macos 分区上就地组装系统盘，写 ESP，最后写 boot_a；含 Linux 的布局只建 Linux 分区
                       │
                       ▼
一加平板 2 Pro
│  原厂引导程序 XBL → ABL（已解锁，不修改）；原厂 Gunyah 虚拟化层留在 EL2
│
└─▶ boot_a：Stage 0
     ├─▶ 原厂 Android 内核（含 Android 的布局：充电、recovery，或选了 Android）
     └─▶ 板级 UEFI → macos_esp 上的 UniXNU 启动菜单
          ├─▶ Ubuntu：Ext4Dxe 从 linux_rootfs 读 /boot/erhai
          └─▶ macOS：DarwinLoader 读 EFI/DARWIN/BOOT.BIN，算出内存表，交出 Apple 设备树
               └─▶ XNU（EL1，4 KiB 页）+ 保留的 Apple 内核扩展 + 本项目驱动
                    └─▶ macOS 桌面（系统盘在 macos 分区上）
```

## 启动链

Mac 上，iBoot 负责把内核、设备树、内存信息和信任缓存交给 XNU。这台平板上没有 iBoot，原厂引导程序也不能改，所以启动链分成几段，每段只做它那一层必须做的事。

### Stage 0

原厂 ABL 只会从 `boot_a` 启动一个 Android 启动镜像。Stage 0 是一小段放在这个镜像里的代码，ABL 把它当作内核启动，它再决定往哪里走：

- 含 Android 的布局：安装器用 `tools/boot-hook.py --android` 把 Stage 0 和板级 UEFI 挂在原厂 Android v4 内核上，原厂内核原样保留在后面。设备树里的启动模式是充电或 recovery 时，Stage 0 直接跳回原厂内核；
- 不含 Android 的布局：`tools/boot-hook.py --no-android` 生成只有 Stage 0 和板级 UEFI 的镜像，充电画面由启动菜单打开；
- 其他情况下，Stage 0 读 PMIC SDAM2 里跨复位保留的一次性启动请求，读音量键，把结果写进一块保留内存交给 UEFI，然后启动板级 UEFI。选了 Android 的请求由 Stage 0 跳回原厂内核。

镜像按 `boot_a` 的大小封上 AVB 尾部。这台平板的 ABL 在 `boot_a` 没有 AVB 尾部时拒绝 `fastboot boot`，所以 `boot_a` 不能擦空。Stage 0 的板级地址都由 `tools/boot-hook.py` 从 `boards/erhai/board.toml` 填进它的参数块，代码里不写死。

### 板级 UEFI 和启动菜单

板级 UEFI 给后面的启动菜单和 DarwinLoader 一个标准的环境：读 UFS、读写 FAT、显示、按键。它按 GPT 类型和名字找到 `macos_esp`，启动其中的 `EFI/UniXNU/UniXNU.efi`，失败时改用上一版的 `UniXNU.prev.efi`。

UniXNU 是触控和按键都能用的中英双语启动菜单。触控芯片没有闪存，菜单一边等按键一边给它下载固件，每次不超过约 20 ms，按键一直有反应；启动步骤和系统驱动是同一份（`drivers/board/erhai/touch/Nt36536Protocol.h`），失败时按键照常可用。它读 `EFI/UniXNU/unixnu.toml` 里的系统、默认项和倒计时：

- macOS：交给 DarwinLoader，载荷是 `EFI/DARWIN/BOOT.BIN`；
- Ubuntu：用 `Ext4Dxe.efi` 从 `linux_rootfs` 读 `/boot/erhai/` 里的内核、initrd、设备树和命令行，把 ABL 实时设备树里的校准数据和内存信息移植过去，按 EFI stub 启动；这四个文件读不全时，菜单不列出 Ubuntu，自动启动也不选它；
- Android：写一次性请求后复位，由 Stage 0 进原厂内核。

系统里的 `boot-switch next` 也是写这个一次性请求，所以日常切换不写 `boot_a`。请求里还有一个“更新”：用户在系统里确认过更新，菜单不等待，直接启动[安装环境](#安装环境)，并在内核参数里加上 `erhai.update`，安装环境据此接着做完。

### DarwinLoader

DarwinLoader 做 iBoot 在 Mac 上做的事：

1. 从 ESP 读 `BOOT.BIN`（内核集合、Apple 设备树、系统盘的空种子、项目映像和信任缓存）；
2. 按 ABL 交来的实时设备树算出内存表，见[开机时生成内存表](#开机时生成内存表)；
3. 从 ESP 读本机身份 `EFI/DARWIN/IDENTITY.BIN`（安装时随机生成的 ECID、序列号、MLB、Wi‑Fi 地址），填进 Apple 设备树和 NVRAM；
4. 把启动参数、设备树和内存信息交给 EL1 的 XNU。

Apple 设备树的主体在构建时由 `boot/adt/` 从板级参数生成，随 `BOOT.BIN` 发布；DarwinLoader 只填开机时才知道的部分。

### XNU

原厂的 Gunyah 虚拟化层占着 EL2，替换不了，XNU 只能跑在 EL1。Apple 发布的内核用 16 KiB 页，而 SM8750 的 CPU 硬件不支持 16 KiB 页粒度（`ID_AA64MMFR0_EL1` 的 `TGran16` 为 0），所以内核是从 Apple 公开的 XNU 源码自编的 4 KiB 页 arm64e 内核，补丁在 `kernel/patches/`。64 位进程看到的仍是 16 KiB 页，每页由内核的 4 页组成，和 Mac 一样，原版的 macOS 程序照常运行。

### 启动守卫与回退

安装包里的系统用 `--reset-after 0` 构建，打开启动守卫：

- 开机时内核让 Gunyah 看门狗一直上膛，180 秒内没有启动 WindowServer 就复位，回到 Stage 0；
- 登录界面或桌面出来 30 秒后，`org.erhai.boot-healthy` 运行 `boot-switch clear-attempts`，清零尝试计数，所以刚到桌面就崩溃的版本也算没起来；Ubuntu 到了登录界面也运行它，但和点名要下一次启动哪个系统、从菜单进 fastboot 一样，只清掉让菜单暂停的计数，不清 `BOOT.BIN` 的；
- UniXNU 和 DarwinLoader 按计数回退：`BOOT.BIN` 连续两次没到桌面，就改用 `BOOT.PREV.BIN`（上一个版本）。起不来，和中途没电、被强按关机，固件分不出来，所以用过一次 `BOOT.PREV.BIN` 之后，下一次开机再试一次 `BOOT.BIN`：到了桌面就照常用它；又没到，就回到 `BOOT.PREV.BIN`，它到了桌面以后每次开机直接用它，直到更新换掉坏的 `BOOT.BIN`。`BOOT.BIN` 上次启动没到桌面、又有 `BOOT.PREV.BIN` 时，更新不留它；这次更新撤回时，放回去的 `BOOT.BIN` 仍算失败过。没有 `BOOT.PREV.BIN` 或它读不出来时，再试 `BOOT.BIN`。这些都记在一个数 `boot_bin` 里，见 `boot/guard/boot_guard.h`。macOS 连续四次（没有 `BOOT.PREV.BIN` 时两次）没到桌面，就暂停它的自动启动，菜单改选“安装与更新”，见[安装环境](#安装环境)。

尝试计数存在 `macos_nvram` 分区开头的两个 4 KiB 槽里，每个槽一条带序号和 CRC32 的记录，两个槽轮流写，写盘用强制写入（FUA）；读的时候取有效且序号较新的一条，两条都无效就当作全零。所以断电最多丢掉最后一次更新。板级 UEFI、macOS 的驱动和 Ubuntu 的 `boot-switch` 都按 GPT 类型和名字认出这个分区，只写这一个分区。PMIC SDAM2 只放丢了也没有害处的东西：一次性启动请求丢了只是按默认项开机，其余是诊断字节。

电脑路线的试启动也用这套计数：新的启动镜像只有在计数被清零（默认系统确实到了桌面）后才写进 `boot_a`。

## 开机时生成内存表

8 GB、12 GB 和 16 GB 机型的内存大小和保留区域不同，这些信息都在 ABL 交给内核的实时设备树里。板级 UEFI 的早期阶段和 DarwinLoader 每次开机用同一套规则（`boot/darwin/ErhaiMemoryFdt.c`）解析这棵设备树，生成 UEFI 的内存映射和 Apple 设备树 `/chosen` 里的内存属性。崩溃日志区取三种内存都有的地址，启动 Linux 时写进它的设备树。所以同一个安装包适用于三种内存，构建时不需要连接平板。

`tools/erhai-memory.py` 实现同一套规则。安装器写盘之前，按这套规则对平板的 `/sys/firmware/fdt` 算一遍（电脑路线先从安装环境下载它），算不出来就拒绝安装，什么都不写。

## 内核集合

macOS 的内核和内核扩展装在一个内核集合（kernel collection）里。这里的内核集合以 Apple 26C91 的 `kernelcache.release.mac17j` 为底本：

- 保留 APFS、AMFI、sandbox、IOHIDFamily、IOUSBHostFamily 等闭源的 Apple 内核扩展，留在原来的位置，清单在 `kernel/config/desktop-kc-keep.txt`；代码只改一处：`AppleUSBXHCI` 让传输完成事件走 1、2 号中断器，SM8750 只把 0 号中断器接到中断控制器，构建时把这些中断器号改成 0（`drivers/soc/usb/host/tooling/k27/xhci-abi.py route-ir0`）；声卡、摄像头这类等时传输的完成因此也由 0 号中断器的处理函数交还给应用（`Sm8750XhciHost`）；
- Apple 的内核换成自编的 XNU，底本里的其余部分丢掉；
- 本项目的驱动由 `tools/build-support/kc/` 的链接器在主机上链接进去，模块清单在 `tools/build-support/collection.py` 的 `MODULES`。

链接必须在用户自己的设备上做（平板上的安装器，或电脑路线的电脑）：结果里既有 Apple 的文件，又有 GPL-2.0-only 的驱动和 APSL-2.0 的 XNU 链接在一起，不能分发，见[常见问题](FAQ.md#为什么不提供系统镜像下载)。预构建包只带未链接的目标文件。

## 系统盘

macOS 要一块像 Mac 内置磁盘那样的系统盘。`image/system_disk.py` 这样组装它：

- GPT 里有两个 APFS 容器：iBoot 系统容器（xART、Hardware、iSCPreboot 卷，launchd 的挂载阶段要在单独的容器里找它们，少一个就等 30 秒），和主容器；
- 主容器就是 Apple 恢复镜像里的 OS 映像，原地扩到分区大小，再加上 Data、Preboot、VM 卷，Data 卷和 Apple 的 System 卷组成卷组。System 卷只改了卷组标识，和从恢复镜像还原时一样；
- OS 和 App 两个 cryptex 放进 Preboot 卷的 `Cryptexes/`，System 卷里的 `/System/Cryptexes` 链接指向那里；
- 内核把构建时记下的 System 卷作为根卷挂载。

电脑不能直接写 APFS，卷内的文件由构建在一个一次性的 Linux 辅助虚拟机（QEMU/KVM）里写；容器的布局、扩容和加卷由 `image/system_disk.py` 直接改映像文件。平板上的安装环境本身就是 Linux，加载同一个 APFS 模块，在 `macos` 分区上就地组装，见[就地组装系统盘](#就地组装系统盘)。

系统盘不是原样写进 `macos` 分区，而是写成一个“存储”：

- 块 0 是头块，然后是一张位图，系统盘的每一页（4 KiB）一位，再后面是各页；
- 位图里没置位的页读出来是全零，所以安装只写头块、位图和有数据的页，几百 GiB 的系统盘只写几十 GiB；
- 安装分两次写：第一次写位图和各页，头块清零；第二次只写头块。中途停下的安装没有有效的头块，驱动不会打开它；
- `BOOT.BIN` 里带一个同样大小的空种子，只说明系统盘多大。驱动只接受 GPT 类型为 Apple APFS、名为 `macos` 的分区，空种子只配它自己大小的存储，驱动从不新建或重置存储。

分区：

| 分区 | 类型 | 内容 |
| --- | --- | --- |
| `macos_esp` | EFI System，FAT32，1 GiB | `EFI/DARWIN/BOOT.BIN`、`VERSION`、本机身份、传感器校准包，`EFI/DARWIN/scan/`（信任缓存扫描结果，平板更新用），`EFI/UniXNU/` 下的启动菜单和配置；平板安装时还有 `EFI/erhai-installer/`（安装环境、备份、续跑状态和日志） |
| `macos_nvram` | 本项目自定的固定类型 GUID，8 MiB | 开头 8 KiB 是启动守卫计数，其余预留给 NVRAM；安装时清零 |
| `macos` | Apple APFS 类型，至少 64 GiB | 系统盘的存储 |

写盘的安全边界见[参与贡献：来源、数据与存储](../CONTRIBUTING.md#来源数据与存储)。

## 信任缓存

macOS 的 AMFI 按信任缓存认定哪些程序属于系统。Mac 上，信任缓存经 Apple 签名的启动链交给内核；这里没有那条签名链，启动载荷自带信任缓存，由 DarwinLoader 交给内核：

- `apple.trustcache`：Apple 随恢复镜像发布的静态信任缓存；
- `graphics.trustcache`：构建时只读扫描系统盘的 System、Preboot、Data 卷和项目映像里的全部 Mach-O，按 XNU 的 CodeDirectory 算法生成。

打包时逐项核对启动载荷里的信任缓存覆盖了扫描到的每个程序，缺一项构建就失败；没有签名的 arm64 用户程序也让构建失败。系统盘里的程序换了，信任缓存要跟着重新生成。

## 项目映像

本项目自己的组件（驱动的用户态部分、图形插件、Wi‑Fi 和蓝牙服务、相机应用、命令行工具、外设固件、开机脚本）打成一个只读的项目映像，放在 `BOOT.BIN` 里。开机时它只读地叠在本项目专属的目录上，例如 `/opt/erhai`、`/Library/Application Support/onepluspad-2pro-macos` 和几个固件目录，清单是 `tools/build-support/desktop.py` 的 `PROJECT_MOUNTS`。`/usr/local/bin`、“应用程序”等共用目录照常可写，里面只放指向 `/opt/erhai` 的链接，每次开机核对一遍。

这样做的原因：macOS 版本不变的更新只换启动组件，最多再给 iBoot 系统容器补上缺的卷，不写 System 卷和 Data 卷；组件都在 `BOOT.BIN` 里，换 `BOOT.BIN` 就把它们连同对应的信任缓存一起换了，系统盘上的用户数据不受影响。

## 图形

应用经系统的 Metal.framework 画图，它需要的设备驱动是 [TurnipMetal](https://github.com/yzddmr6/TurnipMetal)，在自己的仓库里：Metal 的规则、Mesa Turnip 后端、着色器编译器，以及内核里管内存、先后和时间线的核心。结构和设计见它的[架构](https://github.com/yzddmr6/TurnipMetal/blob/main/docs/ARCHITECTURE.md)。构建按 `pins/turnipmetal.lock.toml` 取得它，本仓只有这台平板的部分：

| 部分 | 位置 | 负责 |
| --- | --- | --- |
| 硬件驱动 | `drivers/soc/gpu/Sm8750Gpu/adreno830/` | Adreno 830 的上电、固件、调频、SMMU 和命令环，对内核核心实现 `GpuHardware.h` 里的接口 |
| 板级 | `drivers/soc/gpu/Sm8750Gpu/board/` | IOKit 服务、从设备树和原厂分区取得的输入、睡眠与散热 |
| 用户态 | `userland/firmware-loader/`、`userland/metal-probe/` | 开机时交给内核 GPU 固件；检查系统是否在用这个驱动 |

内核核心和硬件驱动编成一个内核扩展。显示驱动从 TurnipMetal 取 `SurfacePixels.h`，它写明一块表面的像素在内存里怎样排列。

创建管线时，Metal.framework 先查系统的着色器缓存，没有命中才让编译服务运行编译器，结果存回缓存。

一帧这样走：

1. 应用编码时，驱动直接录下 GPU 命令，只在后面的读写和前面冲突的地方加屏障；
2. 提交时附上用到的 IOSurface 和读写方式，内核据此让读的任务排在写的后面，不同进程之间也一样；
3. GPU 做完后，内核把进度写进各进程只读映射的共享页，等待的线程看到就自己收尾，没有线程在等时由队列的后台线程收尾；
4. WindowServer 用同样的方式合成整屏画面，显示驱动等 GPU 写完这个画面再把它送上屏幕。

GPU 有四条环。WindowServer 的任务走第一条，总在其他任务之前。另外三条各放一个程序的任务，程序之间按各自用掉的 GPU 时间轮流：刚才没有任务的程序一来就能用，被它打断的任务之后从停下的地方继续。同一个程序的任务不会互相打断。计算可以在两个工作组之间让出 GPU，绘制要等整个任务结束。五秒内没有让出的任务判为卡死。桌面一直有活时，其他程序每 100 毫秒得到 2 毫秒。

内存什么时候能收回只由内核判断：进程释放时 GPU 还在用的，等用完再收回。

## 预构建包

构建里能分发的部分和不能分发的部分在这里分开：凡是只用本项目源码和公开工具链就能做出来的（启动固件、XNU 内核、驱动的未链接目标文件、用户态组件、APFS 工具），在 Release 里作为预构建包提供；凡是要用到 Apple 文件或要把 Apple 的内核扩展和 GPL 代码链接起来的（内核集合、系统盘、信任缓存、`BOOT.BIN`、安装包），始终在用户自己的平板或电脑上做。安装环境 `installer.img` 也是预构建的，它内嵌本版其余预构建包的 SHA-256 清单。

预构建包里每个组件都带一个版本标识，是从对应的源码算出来的。电脑路线使用前，构建从本地源码重新算一遍，必须逐项一致；所以预构建包等于同一份源码在本地编出来的结果，版本、源码对不上就拒绝。平板上的安装器按内嵌的清单核对。文件清单、校验方式和信任前提见[构建：预构建包](BUILD.md#预构建包)。

## 构建与安装

构建和安装是同一份流程代码，有两种后端：

| | 平板后端（用户路线） | 主机后端（电脑路线，给开发者） |
| --- | --- | --- |
| 在哪里跑 | 平板上的安装环境，`tools/installer/erhai-setup` 驱动触控界面 | 电脑上的 `tools/build` 和 `tools/install` |
| 执行命令 | 本机直接执行（`transport.LocalSerial`） | 经 USB ACM 串口发给安装环境（`transport.Serial`） |
| 写分区 | 本机写块设备，复用同一个 sparse 写入器（`LocalFastboot`） | `fastboot flash` |
| 写 APFS 卷 | 本机加载 `apfs.ko`、挂 loop 设备（`apfs_vm.Local`） | 一次性的辅助虚拟机（`apfs_vm.Tools`） |
| 系统盘 | 在 `macos` 分区上就地组装 | 组装成映像文件，打成 sparse 安装包 |

两种后端走 `tools/installer/main.py` 的同一套检查、分区计划和写盘步骤，组装走 `tools/build` 和 `image/` 的同一套步骤（平板入口是 `tools/build-support/tablet.py`）。平板只装 Release 的预构建包，不做源码构建；预置额外文件和源码构建只在主机后端提供。

### 就地组装系统盘

平板上没有放得下整块系统盘映像的地方，所以直接在 `macos` 分区上组装。分区里是系统盘的“存储”（头块、位图、各页，见[系统盘](#系统盘)），安装器把头块和位图之后的页区映射成 loop 设备，在上面跑和主机相同的组装步骤：

1. 先把头块写成零，中途停下的存储不会被驱动打开；
2. **工作区** [0, W)（W = 40 GiB，分区小的时候是给下载区留足 24 GiB 之后剩下的；26C91 加默认账户的数据止于约 22.2 GiB）先清零：先用 `fallocate` 打洞（内核保证读回为零），设备不支持时用 `BLKZEROOUT` 写零；主容器只扩到 W 以内；
3. **临时下载区**放在分区尾部 [W, 末尾) 的一个临时 ext4 上（至少 24 GiB）。Apple 的 OS 映像下载后直接解密写到主容器在系统盘上的位置，不落中间文件；
4. 组装完删掉下载区，把容器扩到整个分区并补写分区表尾，记下这一步写过的页；
5. `apfsck` 检查两个容器；
6. **位图**等于 [0, W) 加上第 4 步记下的页，先写位图，最后写头块。

没置位的页读出来是零，和主机路线里映像文件的空洞一样，所以驱动读到的系统盘和主机组装的一致。安装器把信任缓存扫描结果存到 ESP 的 `EFI/DARWIN/scan/`，以后在平板上更新而 macOS 版本不变时，用它重新生成 `BOOT.BIN`，只下载内核集合的那一个 Apple 文件和预构建包。

### 扩大 macOS 的分区

把 macOS 前面的空间让给它时（`image/store_move.py`），新分区从让出的空间开头开始、和旧分区重叠，但新的一份完整写在旧的一份之前，两者不相交；要写的每一块在动手之前就已算出，逐段核对，相交就拒绝。空间来自 Ubuntu 时，先用 `resize2fs` 缩小 `/home` 的文件系统。写的内容依次是 `macos_esp`、`macos_nvram` 的副本，系统盘在用的各页，扩大后的主容器元数据，盘内分区表，存储的位图和头块。`BOOT.BIN` 里空种子的大小、`VERSION` 和 `scan/disk.json` 里的磁盘大小在 ESP 的副本上改。写完从盘上读回比对：新存储能打开，主容器的空闲块计数和位图一致，在用的块正好是旧系统的那些（内部池换到新位置）。都对才写分区表。这里不用 `apfsck`：macOS 27 写的一些记录它不认识。

分区表由 `tools/installer/gpt_write.py` 写：表的内容由 `sgdisk` 算好，先写盘尾的一份并落盘，再写盘首的一份，任何时刻都有一份完整。安装和恢复用同一条路径；有分区正在使用时拒绝写。

### 更换 macOS

更新到另一个 macOS 版本时，换掉 System 卷和 Preboot 卷，容器里的其他卷都留着，Data 卷在内。两条路线跑同一段代码（`image/system_disk.py` 的 `SystemUpdate`、`tools/installer/main.py` 的 `write_system`），真正生效的写入只有一次：

1. 新卷占用的块在已装的容器里都是空闲的；空闲以空间管理器为准，它的空闲计数和位图必须对得上，否则什么都不写；
2. 先写各页，再写存储里标记它们的位图块；元数据页和位图块读回核对；
3. 新的 `UniXNU.efi`、`BOOT.BIN`、`VERSION` 和扫描结果这时已经以 `.NEW` 放在 ESP 上，平板路线要换的 `boot_a` 也已经写好；
4. 检查点超级块提交新卷，同时释放旧卷的块；再写它在 0 号块的副本；
5. ESP 文件改名，扫描结果里的 `disk.json` 最后。更新时发现磁盘上的 System 卷就是待改名的 `disk.json` 里那一个，就从这一步接着做。

电脑路线的新系统盘来自安装包。平板在容器自己的空闲空间里组装它：两段各 24 GiB，一段放一块同样大小的系统盘，一段放下载的文件，都取最靠后的空闲段；复制各卷之前先放开下载区，替换时避开另一段。容器的检查点没有变，也就是 macOS 没有再运行过时，下载的文件留给下一次用。

### 安装环境

`installer.img` 是 Release 的单独附件，不含 Apple 文件，一段放进 96 MiB 的 `boot_a`（`fastboot boot` 也按 `boot_a` 的大小封装）。由 `tools/installer-build` 生成：

- 内核、设备树和固件取自锁定的一加 Ubuntu 发布版 setup 镜像，显示、触控和 Wi‑Fi 驱动编在内核里；`socinfo` 和 `apfs.ko` 按同一提交的内核源码编译；
- 用户态是锁定的 Ubuntu arm64 包：BusyBox、分区和文件系统工具、GNU tar、wpa_supplicant、CA 证书、Python 3.12 和 cryptography、liblzfse；
- 触控界面 `erhai-installer-ui`（LVGL，自带屏幕键盘，配色和字体与启动菜单相同）、静态链接的 `mkapfs`、`apfsck`、`macho-inventory`；
- 安装器要用的本仓源码，放在 `/opt/erhai/src`，路径和仓库相同；本版预构建包的 SHA-256 清单（`/opt/erhai/prebuilt.sha256`）。

后端 `erhai-setup` 和界面之间一行一个 JSON：界面里有全部中英文字，后端只发编号和数字。`erhai-net` 连 Wi‑Fi，国家码取所选地区。

ESP 上放一份同样的安装环境（`EFI/erhai-installer/<版本>-<initramfs 的 SHA-256 前 8 位>/` 下的 `Image`、`initramfs.img`、`erhai.dtb`、`cmdline`，来自本版的 `installer.img`，由 `erhai-self-image` 逐段核对它就是正在运行的这一个后写出），启动菜单有一项“安装与更新”启动它。启动守卫暂停 macOS 时，菜单默认改选这一项，空闲后自动启动；这一项本身不计数、不暂停。

不含 Android 时，这份环境还是关机充电的画面。平板因为插上充电器而开机、又没有按音量键时，启动菜单直接启动这一项，在内核命令行上加 `erhai.charging`。充电由 ADSP 上的固件完成，它要由操作系统加载，所以这个画面不在 UEFI 里。画面显示电量，60 秒没有触摸就关掉背光；按电源键重启进入默认系统，拔掉充电器 10 秒后关机。

平板上的安装、更新和“检查新版本”用同一个函数换这份环境：先看 ESP 放不放得下，把新的一份整套写进它自己的目录并读回核对，再用一次改名换掉 `EFI/UniXNU/unixnu.toml`，让“安装与更新”指向新目录，最后删掉旧目录。在哪一步断电，这一项指的都是完整的一份。“检查新版本”从 GitHub 的发布列表里找比正在运行的更新的一版，`installer.img` 按那一版的 `PREBUILT-SHA256SUMS` 核对，再由 `erhai-self-image --any` 检查格式后解出；它只写 ESP，并记下一次性启动请求 `update`。换 macOS 的启动文件和系统，由新版本的环境自己做。

一次性启动请求 `update` 的意思是“用户刚刚确认过更新”：菜单直接启动这份环境，在内核命令行上加 `erhai.update`。环境不记进度，每次都从三样东西算出下一步：已装的版本、自己的版本、macOS 数据卷上 `/private/var/db/erhai-update/` 里的更新包（新版本的 `installer.img`，以及不换 macOS 的更新要用的几个文件）。

| 情况 | 做什么 |
| --- | --- |
| 更新包比已装的版本新，它带的环境又不是正在运行的这一份 | 把包里的环境换到 ESP 上，再请求一次 `update`，重启 |
| 已装的版本比正在运行的环境旧 | 直接更新，不再确认。包里有的文件直接用，只有缺的才下载；要下载又没有网络时，先显示 Wi‑Fi 屏 |
| 其他情况，包括安装停在半路 | 显示欢迎屏 |

[用着上一版的 `BOOT.BIN`](#启动守卫与回退) 时，已装的版本就是起不来的那一个，更新包是同一个版本也算更新。比正在运行的环境还旧的更新包不用，这时不会自己把起不来的版本再装一次。

请求用掉就清除，所以中途失败或断电后，平板照常启动默认系统；再确认一次，仍按这张表接着做。更新包从只读挂载的数据卷复制进内存，随即卸载。从 `private` 到更新包的每一级目录和每个文件都必须属于 root、别人不能写、不是符号链接，否则当作没有更新包；`installer.img` 和清单按包里的 `PREBUILT-SHA256SUMS` 核对，其余文件按正在运行的环境自带的摘要核对。

更新包由 macOS 上的 `erhai-update`（`userland/update/`）以 root 下载，状态栏面板里的“更新”运行的也是它。文件照 `prebuilt-manifest.json` 取：新版本的 macOS 与正在运行的相同时，下载预构建包和 `installer.img`，再从 Apple 的服务器取内核集合那一段；不同时只取 `installer.img`，其余由新环境下载。摘要总是取自 GitHub 本身，镜像只用来下载文件，名单与安装器的是同一份，构建时写进脚本；用户允许过镜像，更新包里就有 `relays` 这个空文件，安装环境下载缺的文件时也用镜像。

`installer.img` 在 ESP 备好之后、下载系统文件之前就取好，ESP 上已有这一份时不再下载。组装完系统盘，下载区就并入了系统盘，这之后的步骤只读写本机的盘，断网不会让 13 GiB 白下。它和预构建包先写到 `.part` 文件，连接断开时自动重试并从断开处接着下，重试用尽后留下的部分给下一次用。

## 安装器的安全设计

安装器假定任何一步都可能中断，所以每一步之后平板都停在一个能回来的状态。下面先讲平板上的安装器，最后是电脑路线不同的地方。

**安装环境**：用 `fastboot boot` 临时启动，或从 ESP 上的“安装与更新”启动，都在内存里运行。启动后先把磁盘设为只读，只有用户在确认屏按住开始后才打开写；默认不挂载任何文件系统。界面 900 秒没有操作就正常重启；Gunyah 看门狗一直在喂，内核卡死也会复位。

**写之前核对**：活动槽、解锁状态、型号、项目号、序列号；前 14 个原厂分区和 `userdata` 起点与已知布局完全一致；设备树能算出内存表；含 Android 又要擦 `userdata` 的，Android 完整地在 A 槽，见下；电量不低于 30% 或接着充电器。下载的预构建包按安装环境内嵌的清单核对 SHA-256，Apple 的文件按锁文件核对，Ubuntu 按锁定版本的 SHA-256 核对。

**Android 在哪个槽**：活动槽答不了，`fastboot --set-active` 只改活动槽。`tools/installer/slots.py` 看内容：两个槽的系统共用 `super` 的空间，后写的才完整；每个槽的 vbmeta 记着各分区哈希树的根，树的顶层块在分区里，根对得上就是完整的。`misc` 里 Android 自己记的更新状态说明有没有更新停在快照里。结果有四种：`a`、`b`、更新没完成、判断不了（活动槽的 vbmeta 没有描述系统分区或关了校验，或者两个槽都完整而 vbmeta 不同，按 A 槽处理）。

**先备份，备份在 ESP 上**：分区表一改，就把改之前的分区表和 A 槽的三个启动分区备份到 ESP 的 `EFI/erhai-installer/backup/`，按平板上算出的 SHA-256 核对。`backup.json` 最后写，没有它的目录不算备份。原厂 Android 的启动分区依次取自平板现在的（`boot_a` 没有被 Linux 或 Stage 0 改过，`vendor_boot_a` 是 A 槽 vbmeta 描述的那份）、已有的 ESP 备份、Ubuntu 切换器的存档。以后的安装保留第一份备份，重新装过 Android 时才换。

**备份和启动菜单不断档**：再次安装时 ESP 的位置没变，就不格式化，只删掉 `EFI/erhai-installer/` 和 `EFI/UniXNU/` 以外的文件；备份、安装环境和启动菜单一直在，中途断电后从菜单的“安装与更新”接着装。位置要变，或者原厂镜像只在 Ubuntu 切换器的存档里时，新分区表会带走这唯一一份，所以改分区表之前先把 A 槽的三个启动分区恢复成原厂内容：只写现在不是原厂内容的分区，`boot_a` 最后写；装过 macOS 的平板上，在那之前启动菜单还在。新 ESP 上还没有备份时断电，三个原厂镜像都在各自的分区里，下次从那里备份。`init_boot_a` 和 `vendor_boot_a` 只有 Ubuntu 会换掉，所以只在它换过、又不保留它的安装里才写。

**写 ESP 上的文件**：安装和更新都是先写成 `.NEW`，从盘上读回核对，再改名换掉旧的。安装时启动菜单在它要启动的文件之后写，新版本没有的旧文件最后删；重装 macOS 写到一半断电，启动菜单和安装环境还能用。

**不再先写安装环境、不再试启动**：安装时，新的 `boot_a` 在最后一步才写，写完整分区读回核对。在那之前复位，平板启动 `boot_a` 里原来的内容，再运行一次 `fastboot boot installer.img`，或在还有启动菜单时选“安装与更新”，就能接着装。

**AVB 属性继承**：最终的 `boot_a` 封装时，`os_version` 和 `security_patch` 取自写之前的 `boot_a`（`tools/boot-hook.py` 的 `seal_boot_version`）。ABL 是否接受启动镜像只看这些字段，所以不用再试启动一次。剩下的失败有三种：ABL 拒绝、Stage 0 本身坏了、写 `boot_a` 时断电。处理办法相同：进 fastboot，再运行同一条 `fastboot boot`。写了一半的 `boot_a` 不能用来继承属性，这时布局从 ESP 上的记录读出，属性取自 ESP 备份里的原厂 `boot_a`；ESP 上没有这份备份时安装器拒绝写，要改走电脑路线并加 `--android-backup`。

**标记 A 槽**：两条路线的安装和更新，最后都在 `boot_a` 所在磁盘的 GPT 里把它标记为“启动成功”，这次没有写 `boot_a` 也一样；没有这个标记，ABL 只启动 A 槽 7 次，之后停在 fastboot。只改 `boot_a` 这一项的 8 个 A/B 属性位和两处 CRC（`tools/installer/boot_slot.py`）。动手前核对两份分区表完整且一致、`boot_a` 的位置和内核看到的相同、A 槽是活动槽，并把要改的扇区存进 ESP 的 `EFI/erhai-installer/backup/lun4-gpt/`；两份一前一后写，前一份读回无误才写后一份。核对不通过就不写，安装照样算完成，并提示怎样处理。

**写系统盘**：就地组装，存储的头块最后写，见[就地组装系统盘](#就地组装系统盘)。

**可以续跑**：做完的每一步记在 ESP 的 `EFI/erhai-installer/state.json`，日志同步到 `install.log`。重新启动安装环境后，欢迎屏把中断的操作放在第一项。分区表和保存的计划一致、布局没有改选时，只做没做完的步骤，否则从头计划；改选了地区，或上次、这次填了自己的账户，会重新组装系统盘。装完时删掉状态文件，启动守卫的计数清零；更新成功时也一样：更新要先读到完整的系统盘和本机身份，读不到就在写盘前停下，所以更新成功后，之前没装完的那次就不用再接着做了。

**更新**：ESP 上的文件先全部写成 `.NEW` 并读回核对。要换 `boot_a` 时接着写它：同样继承 AVB 属性、写入后读回，失败就还原原来的 `boot_a`，这时别的都还没有变。然后文件依次改名：`UniXNU.efi`、`Ext4Dxe.efi`、`BOOT.BIN`，最后是 `VERSION`；旧的 `BOOT.BIN` 和 `UniXNU.efi` 留作 `.PREV`。macOS 不变时，中途复位留下的是前面新、后面旧，照样能启动，和固件退回上一版的文件时一样；`VERSION` 还是旧版本，所以会再次提供更新。换 macOS 版本时，新系统在文件改名之前写到磁盘上，见[更换 macOS](#更换-macos)。

**恢复 Android**：先刷回原厂的三个启动分区，再还原分区表、擦除 `userdata` 和 `metadata`。备份在 ESP 上，还原分区表会覆盖 ESP，所以顺序是这样：刷完启动分区、还原分区表之前复位，ESP 还在，可以再来一次。电脑路线是同一个顺序。备份里的 `vendor_boot` 要和 A 槽 vbmeta 描述的一致，否则不写。前 14 个分区的类型和属性随 Android 更新变化，保持现在的样子。Android 在 B 槽时不写启动分区，平板停在 fastboot，由用户运行 `fastboot --set-active=b`：它改每个 A/B 分区的属性和 UFS 的启动 LUN，安装器只改 `boot_a` 一项。

**电脑路线**：安装环境经 USB ACM 串口执行电脑发来的命令，电脑 900 秒没有发来命令就回到 fastboot。它不写 `EFI/erhai-installer/`，也不在 `EFI/UniXNU/unixnu.toml` 里加“安装与更新”（`tools/installer-pack` 和 `tools/installer/main.py` 都不调用 `set_installer`）。备份下载到电脑的 `--work`；改分区表之前先把安装环境写进 `boot_a`，之后任何复位都进入只读的安装环境；写 `boot_a` 之前用 `fastboot boot` 试启动最终的启动镜像，读 `macos_nvram` 里的启动守卫计数确认默认系统到了桌面才写；续跑状态在 `--work/install-state.json`。

## 仓库布局与改动位置

| 层 / 改动类型 | 位置 | 边界与说明 |
| --- | --- | --- |
| 板级 UEFI 与启动菜单 | `firmware/` | 板级 UEFI 补丁与 `UniXNU.efi` 启动菜单；原厂 XBL、TZ、Gunyah、ABL 不改 |
| 引导与设备树 | `boot/` | Stage 0、DarwinLoader、Apple 设备树生成、启动菜单配置和安装环境（`boot/installer/`，触控界面在 `ui/`） |
| 板级参数 | `boards/<板>/` | `board.toml` 是固定地址、GPIO、总线、电压、时序等板级事实的唯一出处，不写成共用代码里的常量；`modules.toml` 列出这块板链接的驱动。构建代码只从 `tools/board.py` 取板的路径和参数；别的仓里的板见[为别的板构建](BUILD.md#为别的板构建) |
| XNU 内核（EL1，4 KiB 页） | `kernel/patches/<xnu 版本>/` | 每个改动一个按主题命名的补丁，顺序只看 `series` |
| 芯片通用驱动与共用设施 | `drivers/soc/`、`drivers/common/` | `drivers/soc/` 只依赖 SM8750 芯片；跨驱动共用的基础设施在 `drivers/common/` |
| 板级器件驱动 | `drivers/board/<板>/` | 只在这块板子上出现的器件驱动 |
| macOS 用户态与系统盘 | `userland/`、`image/` | 用户态工具、Metal 驱动、系统盘组装和项目映像 |
| 外部输入与主机工具 | `pins/`、`tools/` | 外部输入在 `pins/` 写明 URL、版本与 SHA-256；构建、安装与检查工具在 `tools/` |

驱动都是仓内直接维护的源码。从上游整树导入的目录在树根用 `ORIGIN.toml` 写明来源提交，可以用 `tools/upstream-diff` 对比上游的变化；TurnipMetal 不收进仓库，构建时按 `pins/` 取得。硬件地址、时序与上电顺序以本机型的主线 Linux 驱动和设备树为参照。

## 各子系统的实现

| 子系统 | 参照 | 实现 | 代码所在 |
| --- | --- | --- | --- |
| CPU、内存与温度 | macOS: XNU、`IOPlatformExpert`；Linux: `scmi-cpufreq`、`tsens-v2`、`qcom-spmi-adc5-gen3` | 八个 CPU 核心启用；可用内存按开机时算出的内存表，16 GB 机型约 15.2 GiB（见[开机时生成内存表](#开机时生成内存表)）；Sm8750Thermal 读取硬件温度并按负载调频，保留温度保护 | `kernel/`、`boot/darwin/`、`drivers/soc/thermal/` |
| 系统根卷 | macOS: `IOBlockStorageDevice`；Linux: `ufs-qcom` | 从内部 UFS 读取 macOS 系统 | `drivers/soc/ufs/`、`drivers/common/ramblock/` |
| 显示与图形 | macOS: Metal；Linux: `drm/msm`、Turnip | Adreno 830 GPU 渲染，见[图形](#图形)；原生四路混合 DPU 零拷贝翻转（全屏应用直接交来的 10 位画面 BGR10A2、BGR10_XR 也在内，DPU 不认识的格式由 CPU 合成；比屏幕小或长宽比不同的，由各管道的缩放器放大到它的位置，四周是黑的）、`DMA4+DMA5` 硬件光标平面、中性色彩矩阵（PCC），原彩和夜览的矩阵在各管道的 UCSC 里按线性光计算；面板刷新率在系统设置里选 120、144、90 或 60 Hz，默认 120（实测约 119.876 Hz；`userland/panel-rate` 让新的显示器组合从 120 或原来的刷新率开始，用笔时换到 120）；画面静止时面板降到 30 Hz | `drivers/soc/gpu/`、`drivers/soc/display/`、`userland/panel-rate/` |
| 应用 | macOS: XNU、AppKit | arm64 命令行程序与 AppKit 图形应用，包括 ad-hoc 签名应用 | `kernel/`、`image/` |
| 触屏 | macOS: `IOHIDDevice`；Linux: `nt36536` | 控制器初始化、固件通信、原生多点触控 HID 输入；屏幕键盘 `ErhaiTouchKeyboard`，按键经虚拟 HID 键盘送入：桌面上它是面板型输入法，手指点在文本框里时升起，文本没了就收起。手指的位置读自触摸屏的 HID 设备；点完后几次看文本框在不在手指下，文本框由辅助功能说明，应用不说明时（Electron）看光标是不是到了手指处；登录窗口和锁屏上一直升着，窗口在锁屏之上的空间里；桌面上盖着键盘盖，或外接键盘上按过键，就只由菜单栏图标升起，登录窗口和锁屏上有实体键盘时先收起，手指碰一下屏幕升起；横屏时长按收起键，在整条和左右两半之间切换；按指针键变成触控板，指针和按键经虚拟 HID 鼠标送入，滚动按像素发送事件。方式由 `erhai-osk` 决定；键盘没在 5 秒内起来或显示出来，就改用系统的辅助功能键盘 | `drivers/common/touch/`、`drivers/board/erhai/touch/`、`drivers/soc/qup/`、`userland/osk/` |
| 主动笔 | macOS: `IOHIDEventService`；Linux: `nt36536` | 以数位板事件上报位置、压感、倾斜、橡皮擦和侧键；扫描类型；`ErhaiPen` 在登录后经蓝牙连接并激活笔；触控芯片在 144 Hz 时收不到笔，笔拿在手里时面板保持 120 Hz；笔尖碰到屏幕时不显示指针 | `drivers/board/erhai/touch/`、`userland/stylus/` |
| 键盘盖 | macOS: `IOHIDDevice`；Linux: `oneplus-pogo-keyboard`、`hid-magicmouse` | 键盘、媒体键、Caps 状态同步、睡眠停机；每次控制会话打开盖子 MCU 的触控板开关；独立 HID 子设备以 MT2 USB 格式发送五槽绝对触点和机械点击，经 AppleMultitouchTrackpadHIDEventDriver 和 AppleMultitouchDevice 交给 WindowServer 识别手势；`erhai-cover` 在吸附时经蓝牙找到键盘盖，由系统询问是否配对，之后 macOS 自己连接，再次吸附时不用扫描；吸附时把盖子报告的电量登记成配件电源；取下后驱动改收蓝牙的报告 | `drivers/board/erhai/keyboard/`、`drivers/soc/qup/`、`userland/cover/` |
| Wi‑Fi | macOS: CoreWLAN；Linux: `ath12k` | Sm8750Wifi、WCN7860 固件、supplicant、桌面开关和 CoreWLAN 入网程序；5 GHz 开放、WPA2、WPA3 和企业（802.1X）网络，经系统接口关联，DHCP、DNS 与 HTTPS 访问 | `drivers/soc/wifi/`、`userland/wifi-services/` |
| 蓝牙 | macOS: `IOBluetooth`；Linux: `hci_qca` | WCN7860 固件从原厂 `bluetooth_a` 分区加载，经内核 POSIX H4 串口兼容垫片接入原版 `BlueTool` 与 `bluetoothd`（经典蓝牙与 BLE 发现、配对、A2DP 音频传输，以及包括 AirPods 在内的耳机麦克风）；睡眠时芯片不断电，连接保持；芯片报告出错，或发来不成格式的数据，就整个重新上电并由 `bluetoothd` 重新打开 | `drivers/soc/bluetooth/`、`userland/bt-probe/` |
| 声音 | macOS: CoreAudio；Linux: `qdsp6`、`aw88261`、`wcd939x` | 系统原生音频输出、六路 AW88261 功放；ADSP 固件从原厂 `modem_a` 分区只读加载；WCD9390 双麦 48 kHz 双声道录音；提供 `AOP Audio-1` 设备的 HAL 插件，经麦克风的只读分流[监听“嘿 Siri”](VOICE-TRIGGER.md)（默认关闭） | `drivers/soc/adsp/`、`drivers/soc/audio/`、`drivers/soc/audio-output/`、`drivers/soc/audio-input/`、`userland/aop-audio-plugin/` |
| 电池与充电 | macOS: `IOPMPowerSource`；Linux: `qcom_battmgr`、`sc8547a`、`bq27xxx_battery`（欧版 OPD2415 的 bq27z561 电量计） | 系统电量、电源接入与净充放电状态；按来源选择充电通路：原装 SUPERVOOC 与 PPS 经两颗 SC8547A 电荷泵直充，标准 PD 与 QC 固定 9 V，失败时回到 5 V 并退避重试；电芯监督：判满与再充、按温度调整充电电压与电流、过压停充；系统设置的充电上限经 `ErhaiPower` 内的 AppleSMC 端点（只服务 `CHLS` 键）生效：到上限停充、由电源供电（SUPERVOOC 充电器经电荷泵供电，电流跟随负载），低于上限 5% 后恢复；状态栏的“直供电”（`erhai-charge-hold`）让它停在当时的电量，拔下充电器即撤销；充电期间保持唤醒 | `drivers/soc/power/`、`drivers/board/erhai/pump/`、`drivers/soc/adsp/` |
| 背光 | Linux: `ktz8866` | 系统亮度调节、两颗 KTZ8868 双背光同步与显示熄屏/唤醒 | `drivers/board/erhai/backlight/` |
| 传感器（自动亮度、原彩与自动旋屏） | macOS: `IOHIDEventService` | 环境光传感器作为原生 HID 事件服务交给 CoreBrightness 自动调节亮度，并附上光的颜色供“原彩”使用；加速度计驱动四方向自动旋转与触控坐标同步映射；两个 CPU 簇、GPU 和电池的温度以及电池的电流、电压以 HID 传感器服务发布，供读取硬件的 app 使用 | `drivers/soc/sensors/`、`drivers/soc/adsp/`、`drivers/common/hid/` |
| 低电量模式 | macOS: 低电量模式；Linux: 同机 Ubuntu 的 power-saver 档 | 系统设置里打开低电量模式后，Sm8750Policy 切到省电档：Sm8750Thermal 把两个 CPU 簇限到约 2.4 GHz（超大核按频点取约 2.25 GHz），Sm8750Gpu 把 GPU 限到 607 MHz，这是在一次 120 Hz 刷新内画完整个桌面的最低一档 | `drivers/common/policy/`、`drivers/soc/thermal/`、`drivers/soc/gpu/` |
| 内存带宽 | Linux: `drivers/interconnect/qcom`、`dpu_core_perf.c`、`ufs-qcom.c`、`icc-bwmon.c`；原厂设备树的 `qcom,memlat` | 谁用内存谁报需要多少：显示按刷新率，存储在有命令执行时按链路的速度，两个 CPU 簇按各自的频率。Sm8750Gpu 把平均值相加、峰值取最大，作为对内存控制器的一票；显示和存储的需要变多立刻升，CPU 的要持续 8 ms 才算数，变少等 64 ms 再降。GPU 的带宽由它的 GMU 自己投。`sysctl machdep.sm8750_bandwidth` 显示各方的需要和当前的票 | `drivers/common/include/Sm8750Bandwidth.h`、`drivers/soc/gpu/`、`drivers/soc/thermal/`、`drivers/soc/display/`、`drivers/soc/ufs/` |
| 睡眠与唤醒 | macOS: `IOPMrootDomain`；Linux: `pm8941-pwrkey` | `s2idle` 系统深度睡眠（核心电源域断电）。唤醒来源：电源键、打开键盘盖、盖子打开时按键盘盖上的键（为此键盘盖保持供电，与原厂系统相同；键盘盖报告自己的电量不算按键）、USB-C 口的供电变化、用户预约的时间；系统自己安排的后台维护不唤醒。合盖睡不睡由 macOS 按 Mac 的规则决定，驱动只报告盖子和供电。唤醒后 Wi‑Fi 自动重连 | `kernel/`、`drivers/soc/input/`、`drivers/soc/power/` |
| USB-C | macOS: `IOUSBHostFamily`；Linux: `ucsi_glink`、`dwc3`、`phy-qcom-qmp-combo` | 一个线程管整个口：Type-C UCSI 角色感知、SBU 切换、组合 PHY 在 USB 3 与显示之间的分配、xHCI 主机控制器借还切换；默认含 CDC-NCM 网络与内核日志，USB 调试 shell、输入注入与 `erhai-bt-probe` 仅 `--development` 启用，见[安全说明](../SECURITY.md) | `drivers/soc/usb/`、`drivers/soc/power/`、`userland/usb-shell/` |
| 视频编解码 | macOS: VideoToolbox；Linux: `qcom/iris` | Iris VPU 3.5 驱动默认接入 VideoToolbox，支持 H.264、HEVC（8/10 位）、VP9、AV1 硬件解码与 H.264、HEVC（8/10 位）硬件编码；Chrome 158 及更早版本由软件解码 | `drivers/soc/video/`, `userland/video-service/` |
| 外接显示器 | Linux: `drm/msm/dp`、`phy-qcom-qmp-combo` | Sm8750Dp 跟随插拔、训练链路并送出画面；Sm8750Dpu 用板子 `[display.external]` 的混合器直接扫描 WindowServer 的画面（8 位、10 位和 BGR10_XR），不复制，指针走单独的管线；这些混合器的管线不能缩放，也不认识 WindowServer 的其他格式（半精度浮点、BGRA10_XR、B5G6R5），尺寸和模式不同的画面和这几种格式的画面，由 Sm8750Gpu 的 2D 引擎先按模式的尺寸画一遍；镜像虚拟显示器时（例如隔空播放），WindowServer 把复制画面交给苹果的缩放单元，这里由 Sm8750Gpu 以同名的服务接下，同样用 2D 引擎画；NativeGopDisplay 是第二个显示接口，按显示器的 EDID 提供链路能传送的模式：不压缩最高 5K 60 Hz 和 1440p 144 Hz，更高的带宽用显示流压缩（DSC）和前向纠错，例如 4K 120 Hz；驱动默认用不压缩、不超过显示器自身尺寸、刷新率不低于 50 Hz 的最大模式，显示器自身尺寸的 60 Hz 只有压缩才能传送时用压缩的这一档；宽度不到 3840 的显示器，原生模式按两倍尺寸再列一次，macOS 由此给出同尺寸的 HiDPI 桌面，硬件仍运行原生模式。EDID 声明能放声音的显示器在连接期间是一个独立的声音输出，48 kHz 双声道 24 位：由 ADSP 向 DisplayPort 控制器送数据，音量在显示器上调 | `drivers/soc/dp/`、`drivers/soc/display/`、`drivers/soc/audio/` |
| 相机 | macOS: CoreMediaIO、AVFoundation；Linux: `qcom/camss`、`sc1300cs`、`sc820cs` | 前后摄以 CoreMediaIO 扩展（`ErhaiCameraExtension`）注册为系统摄像头（默认 `Front Camera`，另提供 `Back Camera`，同一时刻单路取流，另一路繁忙时立即报错），任何应用可用，30 fps，画面按重力转正，抗 50/60 Hz 频闪，后摄自动对焦；`ErhaiCamera.app` / `erhai-camera`（要用 `sudo` 运行）前后摄 PNG 抓帧；不含双摄并发 | `drivers/soc/camera/`、`userland/camera/`、`userland/camera-extension/` |
| 手电筒 | Linux: `leds-qcom-flash` | 后置闪光灯的两组 LED 各以额定的 500 mA 常亮（维护者的平板上第二组读出开路，只有第一组发光），开灯时按模块温度降额；状态栏面板和 `erhai-torch` 控制，root 和控制台用户可用 | `drivers/soc/torch/`、`userland/torch/` |

## 名字

一加平板 2 Pro 的代号是 `erhai`。SM8750 / Adreno 830 芯片通用的代码用 `Sm8750` / `sm8750-`（或 `Adreno830`）前缀，这台平板专属的模块和工具用 `Erhai` / `erhai-` 前缀，新增的一律照此命名。macOS 原版组件按名字匹配或查询的类名、服务名（如 `AppleSmartBattery`）按它的期待保持；本项目自己的类名、服务名和启动参数在预览期不承诺稳定，改名在发布说明中写明。
