<div align="center">

<img src="docs/assets/glass-logo.png" alt="Glass — Aurora Silicon Windows Logo" width="112" />

# Glass

**Open-source Windows 11 ARM64 drivers, `AicHal`, Borealis GPU stack, and bring-up tooling for Apple Silicon Macs** — part of the [Aurora Silicon](https://github.com/aurora-silicon) project.

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Branch: unified-windows](https://img.shields.io/badge/branch-unified--windows-2ea44f.svg)](https://github.com/aurora-silicon/Glass/tree/unified-windows)
[![Platform: Windows 11 ARM64](https://img.shields.io/badge/Windows%2011-ARM64-0078D6.svg)](#hardware-support)
[![macOS Firmware: 27.2](https://img.shields.io/badge/macOS%20firmware-27.2-555555.svg)](#external-firmware)
[![PRs Welcome](https://img.shields.io/badge/PRs-welcome-brightgreen.svg)](#contributing)

[Stack](#stack) · [Highlights](#highlights--benchmarks) · [Hardware Support](#hardware-support) · [Subsystem & Driver Matrix](docs/driver-unification.md) · [Architecture](#architecture) · [External Firmware](#external-firmware) · [Build & Test](#build-and-test) · [Contributing](#contributing)

</div>

> [!WARNING]
> Glass is experimental research software targeting the **macOS 27.2** firmware
> baseline. It requires Windows Test Signing (`bcdedit /set testsigning on`) and
> can crash Windows, corrupt data, or leave a test machine needing recovery.
> Always use disposable installations and verified backups.

---

## Stack

Active Windows-on-Apple-Silicon development across Aurora Silicon lives on the
**`unified-windows`** branch. Legacy per-board branches (`j813-windows`,
`j516c-windows`, `j804-windows`) have been merged and retired; `aura`'s `main`,
`mesa`'s `aurora-wip`, and `speakerguardd`'s `main` track the Linux stack.

| Repository | Branch | Role |
| :--- | :--- | :--- |
| [`aurora-silicon/Glass`](https://github.com/aurora-silicon/Glass/tree/unified-windows) *(this repo)* | **`unified-windows`** | Windows 11 ARM64 kernel drivers, `AicHal`, Borealis GPU KMD/UMD, companion apps, and host test suites |
| [`aurora-silicon/aura`](https://github.com/aurora-silicon/aura/tree/unified-windows) | **`unified-windows`** | EL2 bootloader and Windows hypervisor (`FEAT_NV2`, M1 `SW-vEL2`, vGIC / GICv2m, hardware handoff, USB proxy) |
| [`aurora-silicon/mu`](https://github.com/aurora-silicon/mu/tree/unified-windows) | **`unified-windows`** | Project Mu UEFI firmware, AuroraBios setup/NVRAM/USB boot, AuroraCSM (x86/x86_64 CSM), and per-Mac ACPI tables |
| [`aurora-silicon/mesa`](https://github.com/aurora-silicon/mesa/tree/unified-windows) | **`unified-windows`** | Borealis user-mode GPU drivers: Vulkan 1.4 (`vulkan_asahi.dll`), ARM64X D3D12 (`AuroraD3D12.dll`), D3D11, and OpenGL |
| [`aurora-silicon/speakerguardd`](https://github.com/aurora-silicon/speakerguardd/tree/unified-windows) | **`unified-windows`** | Speaker protection & voicing engine (`sgv2-core`, `aurora-speaker-tuning`, Windows Audio APO `sgv2_apo.dll`, and `speakerguardd.exe` lease supervisor) |
| [`aurora-silicon/aurora-installer`](https://github.com/aurora-silicon/aurora-installer) | **`main`** | Extracts per-machine macOS vendor firmware (`ESP:\vendorfw\`) for Windows and Linux |

```sh
git clone -b unified-windows https://github.com/aurora-silicon/Glass.git
git clone -b unified-windows https://github.com/aurora-silicon/aura.git
git clone -b unified-windows https://github.com/aurora-silicon/mu.git
git clone -b unified-windows https://github.com/aurora-silicon/mesa.git
git clone -b unified-windows https://github.com/aurora-silicon/speakerguardd.git
git clone -b main            https://github.com/aurora-silicon/aurora-installer.git
```

---

## Highlights & Benchmarks

- **Borealis GPU Stack:** Unified WDDM driver (`AppleAgxWddm`) + Mesa ARM64X D3D12, D3D11, and Vulkan 1.4 — hardware DWM, AppContainer/UWP apps, **120 Hz ProMotion HDR**, and Mesh Shaders + Ray Query on M3 Max.
- **Hyper-V & WSL2:** Nested virtualization on M3/M5/M6 (`FEAT_NV2`) and **M1 (`SW-vEL2`)** with emulated GICv3 / GICv2m PCIe MSI and a persistent AuroraBios toggle.
- **AuroraBios & AuroraCSM:** Native HiDPI UEFI setup with ESP NVRAM, USB/PXE boot, and an x86/x86_64 BIOS & UEFI CSM powered by an AArch64 hardware-TSO JIT.
- **Haptic Force Touch & `AuroraControl`:** Native Windows 11 Haptic Precision Touchpad, Taptic Engine Force Touch, palm rejection, and a companion control panel for trackpad, backlight, fans, thermals, DVFS, and 80% charge limit.
- **Daily-Driver I/O:** Async NVMe, Wi-Fi 6/7 (up to **400+ Mbps**) & Bluetooth, **40 Gbps USB4/TBIP Ethernet** & Thunderbolt eGPU ReBAR, FaceTime camera, audio, Neural Engine, ADT-capped DVFS, and hardware TSO.
- **MIT-Licensed & Host-Testable:** All Glass drivers are MIT-licensed, with **43 portable C11 host test suites** (`tools/driver test all`) runnable on Linux or macOS without a Mac or WDK.

### Geekbench 7 (Windows 11 ARM64)

| Mac Model | Board / SoC | CPU (SC / MC) | GPU (Vulkan) |
| :--- | :--- | :--- | :--- |
| **MacBook Pro 16" (M3 Max, 16C / G15C)** | `j516c` / `T6031` | **2,348 / 22,349** (`90.5%` of macOS, `9.52×` scaling) — [result](https://browser.geekbench.com/v7/cpu/1038053) | **72,860** — [result](https://browser.geekbench.com/v7/gpu/475434) |
| **MacBook Air 13" (M5, 10C / G17G)** | `j813` / `T8142` | **2,958 / 11,907** — [result](https://browser.geekbench.com/v7/cpu/1038891) | **33,231** — [result](https://browser.geekbench.com/v7/gpu/475641) |

---

## Hardware Support

| Mac Model | Board | SoC / GPU | Status | Working Highlights |
| :--- | :--- | :--- | :--- | :--- |
| **MacBook Air 13" / 15" (M5)** | `j813` / `j815` | `T8142` / G17G | Primary | Native D3D12/D3D11/Vulkan GPU, Hyper-V/WSL2, NVMe, Force Touch, N1 Wi-Fi 6/7 & BT, USB4/eGPU, Camera, NPU, Sensors, DVFS |
| **MacBook Pro 16" (M3 Max)** | `j516c` | `T6031` / G15C | Primary | 120 Hz ProMotion HDR GPU (Mesh/Ray Query), Hyper-V/WSL2, NVMe, Force Touch, 350–400+ Mbps Wi-Fi & BT, 40 Gbps USB4Net/eGPU, Dual Fans, DVFS & TSO |
| **MacBook Pro 14" (M6)** | `j804` | `T8152` / G18G | Carrier desktop | 120 Hz VRR/HDR10 GPU, Hyper-V/WSL2, carrier AHCI, Force Touch, N1 Wi-Fi/BT, Camera, Audio, AOP Sensors, Touch ID, CPPC v3 DVFS ([`targets/j804/`](targets/j804/windows/README.md)) |
| **MacBook Air 13" (M1)** | `j313` | `T8103` / G13G | Active bring-up | Windows 11 desktop, native AIC1 + `SW-vEL2` Hyper-V/WSL2, NVMe, SPI3 keyboard/trackpad, BCM4378 Wi-Fi, USB-C xHCI, Audio (`AppleMcaAudio` + `speakerguardd`), SMC/Battery, DVFS & TSO |
| **MacBook Pro 14" (M3 Pro)** | `j514s` | `T6030` / G15S | Working desktop | GOP framebuffer, `AicHal`, NVMe, MTP input, USB-C host, Broadcom Wi-Fi/BT, SMC/Battery/Sensors, DVFS & TSO ([`targets/j514s/`](targets/j514s/README.md)) |
| **MacBook Pro 16" (M1 Pro)** | `j316s` | `T6000` / G13S | Driver bring-up | `AicHal`, `AppleNvme`, `AppleCpuFreqPep`, and 120 Hz ProMotion `AppleAgxWddm`/`AppleDisplay` merged in Glass; companion `aura`/`mu`/`mesa` PRs WIP |
| **MacBook Pro 14" (M5 Pro)** | `j714s` | `T6050` | Bring-up profile | WinPE / bring-up profile ([`targets/j714s/`](targets/j714s/windows/README.md)) |
| **MacBook Pro 14" (M2 Pro)** | `j414s` | `T6020` / G14S | Reference | Reference bring-up profile ([`targets/j414s/`](targets/j414s/)) |

> [!NOTE]
> Sibling Macs on the same SoC (such as M5 Pro/Max variants, M3 Max 14"
> `j514c`/`j514m`, or M3 Pro 16" `j516s`) share silicon foundations but are
> untested unless listed above. M4 and A18 Pro Macs are not yet supported.
>
> **Detailed Subsystem Status & Driver Unification Matrix:** See
> **[`docs/driver-unification.md`](docs/driver-unification.md)** for the
> single-source-of-truth matrix covering every subsystem, active driver binary,
> bring-up mechanism (ACPI / PCIe / CSRT / HVC / carrier), and remaining
> unification gaps across all supported Macs.

---

## Architecture

Apple Silicon Macs do not expose standard PC/SBSA ACPI, PCIe, or GPU interfaces.
Glass sits at the Windows 11 ARM64 OS boundary alongside `aura`, `mu`, `mesa`, and `speakerguardd`:

```mermaid
flowchart TB
    iboot["Apple iBoot (1TR custom boot object)"]
    aura["aura — EL2 Hypervisor (FEAT_NV2 / M1 SW-vEL2, vGIC, Hardware Handoff)"]
    mu["mu — Project Mu UEFI, AuroraBios, AuroraCSM, Per-Mac ACPI / CSRT"]
    win["Windows 11 ARM64 Kernel & User Mode"]

    subgraph glass["Glass (MIT)"]
        hal["AicHal · AppleCpuFreqPep · AppleTso"]
        gfx["Borealis KMD — AppleAgxWddm (Unified Render + DCP Display)"]
        io["AppleNvme · AppleMtpHid · AppleIsp · AppleAne · AppleAvd / AppleAve"]
        net["Wireless (Centauri* / Bcm*) · SMC / AOP · USB-C / USB4 / USB4Net · SDHost"]
        um["Borealis UMD (umd/) · Companion Apps (AuroraControl, AuroraFanControl)"]
    end

    mesa["mesa — Borealis UMDs (ARM64X D3D12, D3D11, Vulkan 1.4, OpenGL)"]
    sgv2["speakerguardd — Speaker Protection Supervisor & Windows APO (sgv2-core)"]

    iboot --> aura --> mu --> win
    win --- hal
    win --- gfx
    win --- io
    win --- net
    win --- um
    gfx <--> mesa
    io <--> sgv2
```

---

## External Firmware

No proprietary Apple firmware, calibration blobs, or Microsoft WDK binaries are
distributed in this repository. During installation,
[`aurora-installer`](https://github.com/aurora-silicon/aurora-installer) extracts
per-machine firmware onto `ESP:\vendorfw\`. On Windows 11, run
[`tools/stage-aurora-vendorfw.ps1`](tools/stage-aurora-vendorfw.ps1) as
Administrator to verify SHA-256 digests and stage into
`C:\Windows\System32\drivers\aurora-firmware\`:

```powershell
powershell -ExecutionPolicy Bypass -File tools\stage-aurora-vendorfw.ps1
```

| Driver | Staged Firmware / Calibration Path |
| :--- | :--- |
| `AppleIsp` | `aurora-firmware\apple\isp_2224_01XX.dat` (`j813`/`j804`) · `isp_1921_01XX.dat` (`j516c`) |
| `AppleAopSensors` | `aurora-firmware\apple\aop-als-cal.bin` · `j804-aop-als-cal.bin` |
| `AppleCentauriBus` | `aurora-firmware\apple\centauri\<board>-ftab.bin` *(pass `-ProvisionCentauriHash`)* |
| `AppleMesaBio` | `aurora-firmware\apple\mesacal-j804.bin` · `msrk-j804.bin` |
| `AppleBcmWifi` / `AppleBcmBluetooth` | `C:\NTASI\wireless\manifest.json` *(or `FirmwarePackagePath` registry value)* |
| `AppleMtpHid` | User-extracted `tpmtfw.bin` *(via device `FirmwarePath`)* |
| `AppleMcaAudio` / `speakerguardd` | `aurora-firmware\apple\audio-tuning\` *(per-Mac tuning bundle compiled at runtime by `speakerguardd`)* |

See [`LICENSES.md`](LICENSES.md) for the full firmware and provenance policy.

---

## Build and Test

### Prerequisites

- **Host tests (Linux or macOS):** `cc` / `clang` (with ASan/UBSan), `python3` (`>= 3.10`), and `git`.
- **ARM64 driver cross-build (macOS):** Homebrew `llvm` (`clang-cl`, `lld-link`), `zsh`, `osslsigncode`, and Microsoft **WDK + Windows SDK `10.0.26100.6584`** extracted locally.
- **Optional companion apps:** `.NET 10 SDK` for `apps/AuroraFanControl`.

### Portable Host Tests (No Mac or WDK Required)

```sh
# Kernel safety lint (HVCI / NX-pool & legacy-API bans)
python3 tests/check-kernel-safety.py

# All 43 portable C11 driver host test suites (ASan/UBSan)
tools/driver list
tools/driver test all

# Individual driver gates
drivers/AppleAgxWddm/tests/run-host-tests.sh
```

### Cross-Build ARM64 Drivers on macOS

```sh
WDK_ROOT=/path/to/wdk-arm64-26100.6584/package/c \
SDK_ROOT=/path/to/windows-sdk-cpp-26100.6584/package/c \
SDK_LIB_ROOT=/path/to/windows-sdk-cpp-arm64-26100.6584/package/c \
OUT_DIR=/path/to/out \
  drivers/AppleAgxWddm/build-macos.sh
```

On the target Windows 11 ARM64 installation, enable Test Signing
(`bcdedit /set testsigning on`), trust your test certificate in
`LocalMachine\Root` and `LocalMachine\TrustedPublisher`, and install packages
with `pnputil /add-driver <driver>.inf /install`.

---

## Repository Layout

| Path | Purpose |
| :--- | :--- |
| [`drivers/`](drivers/) | 61 Windows ARM64 kernel drivers, `AicHal`, and portable C11 hardware cores |
| [`common/`](common/) | Shared cross-driver portable libraries (including `common/adt/` Device Tree walker) |
| [`include/`](include/) | Shared IOCTL and cross-driver ABI headers |
| [`umd/`](umd/) | Borealis D3D11 UMD (`AuroraD3D11Triton`) and UMD build scripts |
| [`gpu/`](gpu/) | Borealis GPU build overlays (`honeykrisp`, `dxvk`, `vkd3d`, `vulkan-loader`) and test probes |
| [`apps/`](apps/) | Companion Windows apps (`AuroraControl`, `AuroraFanControl`, `AuroraFurMarkVK`) |
| [`auroradbg/`](auroradbg/) | `abg` build, boot, recovery, and guest-control CLI/service |
| [`targets/`](targets/) | Per-machine manifests and profiles (`j414s`, `j514s`, `j714s`, `j804`) |
| [`integration/`](integration/) | Host/hardware integration and differential test harnesses |
| [`tests/`](tests/) | Repo-wide host contracts, platform test runner, and `check-kernel-safety.py` |
| [`tools/`](tools/) | Unified driver CLI (`tools/driver`), signing, packaging, and firmware staging |
| [`docs/`](docs/) | Architecture notes, subsystem guides, and [`driver-unification.md`](docs/driver-unification.md) |
| [`LICENSES/`](LICENSES/) | Full license texts (`MIT.txt`, `GPL-2.0-only.txt`, `Apache-2.0.txt`) |

---

## Contributing

Pull requests are welcome — target **`unified-windows`** on `Glass` (and on
`aura`, `mu`, `mesa`, and `speakerguardd` for cross-repo changes).

| Area | Entry Points | Current Focus |
| :--- | :--- | :--- |
| **Driver Unification** | [`docs/driver-unification.md`](docs/driver-unification.md) | Retiring carrier/board-specific paths (`j804` NVMe/AIC/GPU/MTP, AOP brokering, USB4 parity) |
| **Audio** | [`drivers/AppleMcaAudio/`](drivers/AppleMcaAudio/), [`drivers/AppleAopAudio/`](drivers/AppleAopAudio/), [`speakerguardd`](https://github.com/aurora-silicon/speakerguardd/tree/unified-windows) | `speakerguardd` v2 Windows APO & kernel lease interlock on `j313` (`#85`+), `j813` (`#57`), `j414s`, and `j516c` |
| **USB-C / USB4 & DP Alt-Mode** | [`drivers/AppleTypeC/`](drivers/AppleTypeC/), [`drivers/AppleUsb4/`](drivers/AppleUsb4/), [`drivers/AppleUsb4Net/`](drivers/AppleUsb4Net/) | Hot-plug hardening, DP Alt-Mode, and bringing `AppleTypeC`/`AppleUsb4` to `j804`/`j313`/`j514s` |
| **Hardware Video (MFT / DXVA)** | [`drivers/AppleAvd/`](drivers/AppleAvd/), [`drivers/AppleAve/`](drivers/AppleAve/) | Media Foundation & DXVA decode/encode integration |
| **Modern Standby (Sleep)** | `AppleCpuFreqPep`, `AuroraPlatformPower`, `aura` / `mu` | S0ix power transitions across EL2, ACPI, and KMDs (`#91` / `mu#60`) |
| **Portable Core Host Tests** | `drivers/*/tests/run-host-tests.sh`, `tests/` | **No Mac or WDK required** — runs on any Linux or macOS host |

### PR Checklist

1. Follow [`CONTRIBUTING.md`](CONTRIBUTING.md) and include `SPDX-License-Identifier: MIT` on new files (no proprietary binaries, macOS symbols, personal paths, or leaked code).
2. Run `python3 tests/check-kernel-safety.py` and `tools/driver test all` (or the affected driver's `tests/run-host-tests.sh`).
3. Include **`Tested:`** and **`Risk: two-way`** (or **`Risk: one-way`**) lines in the PR description.

---

## Security, Licensing & Legal

- **Security:** Report kernel-driver or firmware-parsing vulnerabilities privately via GitHub Security Advisories — see [`SECURITY.md`](SECURITY.md).
- **Licensing:** Glass drivers and original contributions are licensed under the **MIT License** (select files are dual-licensed `GPL-2.0-only OR MIT` or `BSD-2-Clause-Patent OR MIT`, usable under MIT; `auroradbg/native/vdm` is Apache-2.0). See [`LICENSE`](LICENSE) and [`LICENSES.md`](LICENSES.md).
- **Provenance:** Only cleanroom implementations, Asahi/Aurora Linux sources, upstream `aura`/Mu/Mesa work, public Arm/ACPI/UEFI/WDK specifications, and project-owned hardware traces are accepted.
- **Trademarks:** Glass and Borealis Drivers (Aurora Silicon) are independent experimental software, not affiliated with or endorsed by Apple Inc., Microsoft Corporation, Asahi Linux, or NT-for-ASi. Apple, Mac, MacBook Air, MacBook Pro, Apple Silicon, ProMotion, and FaceTime are trademarks of Apple Inc. Windows, Direct3D, and DirectX are trademarks of Microsoft Corporation.

Thanks to Asahi Linux, NT-for-ASi, Aura, Project Mu, TianoCore, Mesa, and all contributors.
