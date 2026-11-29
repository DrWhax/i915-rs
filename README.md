# i915-rs

`i915-rs` is a Rust GPU, display, and media driver stack for Intel Gen12 integrated graphics (Tiger Lake and Alder Lake-N) on Linux x86_64.

It replaces both the Linux `i915` kernel GPU driver and the Intel `iHD` userspace VA-API driver for supported hardware.

## Components

The repository contains three main parts:

| Component | Path | Role |
|---|---|---|
| Kernel driver (`i915_rs.ko`) | `kernel/i915_rs/` | Pure-Rust Linux 7.3+ PCI/DRM driver. Drives `RCS0` (render), `VCS0` (video decode/encode), and `VECS0` (video processing). Registers with DRM name `i915` so Mesa `iris` (OpenGL 4.6) and Mesa `ANV` (Vulkan 1.4) work unchanged. |
| Kernel binding patches | `kernel/tree/`, `kernel/install.sh` | Adds Linux 7.3+ Rust-for-Linux wrappers for DRM KMS, syncobj, dma-fence, huge pages, telemetry sysfs, MM shrinker, and PCI sleep. |
| Userspace media & VA-API driver | `src/`, `va/` | Rust hardware video decode, encode, and VEBOX/SFC processing library (`i915-rs`) and VA-API shared library (`i915_rs_drv_video.so`). Works on both `i915_rs.ko` and the upstream Linux `i915` kernel driver. |

### Note on C Code

- `kernel/i915_rs/` contains zero C files.
- `kernel/tree/rust/helpers/` adds two small C helper files (`drm_kms.c` and `drm_syncobj.c`) that expose Linux C inline functions and macros (DRM atomic helpers, syncobj, shrinker, sysfs) to Rust bindings. `kernel/install.sh` also adds a one-line match in `sound/hda/core/i915.c` so `snd-hda-core` binds display audio to `i915_rs`.
- `src/` enforces `#![deny(unsafe_code)]` everywhere except `src/sys.rs` (DRM ioctls) and `src/native/raw.rs` (experimental userspace hardware backend).

---

## Hardware Support: Tiger Lake vs Alder Lake

**Important:** This project supports **Tiger Lake** and **Alder Lake-N only**. It does **not** support Alder Lake-P, Alder Lake-S, Raptor Lake, Meteor Lake, or Intel Arc discrete GPUs.

| Area | Tiger Lake (Gen12 LP) | Alder Lake-N (N95/N97/N100/N200/N305) |
|---|---|---|
| PCI IDs in `PCI_TABLE` | `0x9a40`, `0x9a49`, `0x9a59`, `0x9a60`, `0x9a68`, `0x9a70`, `0x9a78`, `0x9ac0`, `0x9ac9`, `0x9ad9`, `0x9af8` | `0x46d0`, `0x46d1`, `0x46d2` |
| Bare-metal hardware tested | **Yes** — `0x9a49` (Core i5-1135G7, Fujitsu Lifebook U7311). The other 10 Tiger Lake IDs are in `PCI_TABLE` but untested on hardware. | **Yes (earlier headless bring-up)** — Alder Lake-N N97 (`0x46d*`) for headless decode/encode/render. Not re-tested after recent Tiger Lake kernel additions. |
| Render / 3D / Vulkan (`RCS0`) | **Supported & verified** (Mesa `iris` OpenGL 4.6 / ES 3.2, Mesa `ANV` Vulkan 1.4, Wayland `niri`, WebGL2) | **Supported (headless)** (same `RCS0` execlists path; `MOCS` uses `0x37` for unused entries) |
| Video decode (`VCS0`) | **Supported & verified** (H.264, HEVC 8/10-bit, VP9 8/10-bit, AV1 8/10-bit, VP8, MPEG-2, JPEG) | **Supported** (same Gen12 MFX/HCP/AVP media engine) |
| Video encode (`VCS0` VDENC / MFX) | **Supported & verified** (H.264, HEVC 8/10-bit, VP9 Profile 0, JPEG Baseline) | **Supported** (same Gen12 VDENC/MFX engine; HuC BRC requires firmware) |
| Video processing (`VECS0` VEBOX/SFC) | **Supported & verified** (scaling, CSC, denoise, deinterlace, sharpen, procamp) | **Supported** (same Gen12 VEBOX/SFC engine) |
| KMS display output | **Supported** (4-pipe atomic KMS — see breakdown below) | **Not supported** (headless only; `driver.rs` disables KMS when `(device_id & 0xff00) != 0x9a00`) |
| Display audio & backlight | **Supported & verified** (`I915_COMPONENT_AUDIO` + PCH PWM backlight) | **Not supported** (headless only) |
| DMC firmware & DC5/DC6 | **Supported & verified** (`i915/tgl_dmc_ver2_12.bin`, fallback `2_08`) | **Not supported** (headless only) |
| GuC / HuC firmware | **Supported & verified** (`i915/adlp_guc_70.bin` + `i915/tgl_huc.bin`) | **Supported** (`i915/adlp_guc_70.bin` + `i915/tgl_huc.bin`) |
| GPU telemetry, preemption, shrinker | **Supported & verified** (`fdinfo`, sysfs, ELSP preemption, `MADV_DONTNEED` shrinker) | **Supported in code** (shared engine/GEM paths; not recently re-tested on ADL-N hardware) |

---

## Feature Matrix and Verification Status

This section separates features that are **verified on bare-metal Tiger Lake (`0x9a49`)** from features that are **written in code but untested on physical hardware**.

### Kernel Driver (`i915_rs.ko`)

**Verified on bare metal (Tiger Lake `0x9a49`, Linux `7.3.6`, Secure Boot ON):**
- Engines: `RCS0`, `VCS0`, `VECS0` in execlists mode with dual-port ELSP submission and per-client 48-bit PPGTT (2 MiB huge pages).
- Preemption: Mid-batch ELSP Port 0 priority preemption (`I915_PARAM_HAS_SCHEDULER = 0x7`) with per-GGTT-slot HWSP completion markers.
- Firmware: GuC `70.49.4` boot to authenticate HuC `7.9.3` (optional; driver runs without HuC if firmware is absent) and DMC `v2.12` upload (`i915/tgl_dmc_ver2_12.bin`).
- Power management: Dynamic RPS frequency scaling with waitboost, RC6 idle residency (~99.7% at 100 MHz), dynamic PG2–PG5 / AUX / DDI / TC-cold power well gating, DC6 enable during DPMS-off and S0ix suspend, and S0ix `pm_test=devices` suspend/resume.
- Telemetry: `/proc/<pid>/fdinfo/<fd>` (`drm-total-memory`, `drm-shared-memory`, `drm-engine-{render,video,video-enhance}`) and `/sys/class/drm/card0/` sysfs (`gt_{cur,act,min,max,boost,RP0,RP1,RPn}_freq_mhz`, `rc6_residency_ms`, `gt_busy_{render,video,enhance}_ns`).
- Memory reclaim: Kernel MM shrinker purging idle, unpinned, non-exported `MADV_DONTNEED` GEM buffers.
- Display outputs (verified):
  - `eDP-1` (Pipe A, 1920x1080@60, boot mode inherit, PCH PWM backlight, FBC).
  - `DP-1` over USB-C TC1 (Pipe C, 3840x2160@60, FIA handshake, Dekel PHY, dynamic CDCLK 307.2 MHz, HPD).
  - Simultaneous `eDP-1` + `DP-1` desktop on Wayland (`niri`), Plymouth LUKS, SDDM, and `sof-hda-dsp` audio component binding.
- Display capabilities (API verified): `DRM_CAP_ASYNC_PAGE_FLIP`, `DRM_CAP_ATOMIC_ASYNC_PAGE_FLIP`, `IN_FORMATS` and `IN_FORMATS_ASYNC` blobs, and 2-plane `I915_FORMAT_MOD_Y_TILED_GEN12_RC_CCS` `ADDFB2` creation and validation.

**Implemented in code, not verified on physical hardware:**
- `HDMI-A-1` (Pipe B, PCH GMBUS EDID, Combo PHY WRPLL).
- `DP-2` over USB-C TC2 (Pipe D).
- VDSC (Display Stream Compression), Thunderbolt (TBT) tunnel PLL, HDR10 InfoFrames, VRR, and eDP PSR1 (PSR1 stays disabled by default; test panel reports no PSR1 support).
- Hardware overlay plane (`Plane 2` + linked planar `Plane 6` for `NV12`/`P010`/`YUYV` with Pipe Scaler 1).
- Live visual compositor scanout of `RC_CCS` buffers and live tearing async flips (`niri` currently scans out `Y_TILED` on `eDP-1`).

### Userspace Media & VA-API Driver (`i915_rs_drv_video.so`)

All profiles below are verified on Tiger Lake (`0x9a49`) via `ffmpeg`, `mpv`, and Brave/Chromium on Wayland:

- **Hardware decode (`VAEntrypointVLD`):**
  - H.264 (Constrained Baseline, Main, High) — bit-exact vs software FFmpeg.
  - HEVC (Main 8-bit, Main 10 `P010`) — bit-exact.
  - VP9 (Profile 0 8-bit, Profile 2 10-bit `P010`) — bit-exact.
  - AV1 (Profile 0, 8-bit and 10-bit `P010`) — bit-exact.
  - VP8 — bit-exact.
  - MPEG-2 (Simple, Main) and JPEG Baseline.
- **Hardware encode:**
  - H.264 High (`VAEntrypointEncSliceLP`, VDENC): CQP, plus CBR/VBR with HuC bitrate control.
  - HEVC Main and Main 10 (`VAEntrypointEncSliceLP`, VDENC): CQP and HuC CBR/VBR, with B-frame support.
  - VP9 Profile 0 (`VAEntrypointEncSliceLP`, VDENC): CQP and CBR/VBR (requires authenticated HuC firmware for `VP9_PROB_UPDATE` in all modes).
  - JPEG Baseline (`VAEntrypointEncPicture`, MFX).
- **Video post-processing (`VAEntrypointVideoProc`, VEBOX + SFC):**
  - Scaling and color space conversion (BT.601, BT.709, BT.2020; `NV12` or `P010` input to `BGRA`, `NV12`, or `P010` output).
  - Filters: noise reduction (`denoise_vaapi`), sharpening (`sharpness_vaapi`), color balance (`procamp_vaapi`), and deinterlacing (`deinterlace_vaapi`, bob and motion-adaptive).
- **Zero-copy sharing:** `vaExportSurfaceHandle` DMA-BUF export for Wayland `mpv` (OpenGL and Vulkan) and Chromium/Brave.

---

## What Is Not Supported

- **DisplayPort MST:** Multi-monitor USB-C MST hubs and DP daisy-chaining are not implemented.
- **Blitter engine (`BCS0`) and `userptr`:** Not implemented. Mesa `iris`, Mesa `ANV`, and `i915-rs` VA-API do not require them on Tiger Lake.
- **Intel `oneVPL` (`*_qsv`) and Intel NEO / Level Zero:** Not supported. Use VA-API (`*_vaapi`) for Quick Sync hardware media, and Mesa `Rusticl` (over Mesa `iris`) for OpenCL.
- **AV1 hardware encode:** Not present in Gen12 Tiger Lake or Alder Lake-N silicon.
- **EU-shader (non-VDENC) encode and protected content (PXP):** Not supported.
- **Other Intel GPU generations:** Gen9/Gen11, Alder Lake-P/S, Raptor Lake, Meteor Lake, and Arc (Alchemist/Battlemage) are not supported.

---

## Requirements

- **Kernel:** Linux `7.3` or newer built with `CONFIG_RUST=y`, `CONFIG_DRM=y`, `CONFIG_PCI=y`, `CONFIG_MMU=y`, `CONFIG_X86_64=y`.
- **Firmware (optional, in `/lib/firmware/i915/` and initramfs for early KMS):**
  - `adlp_guc_70.bin` and `tgl_huc.bin` (required for VP9 encode and for HuC CBR/VBR bitrate control in H.264/HEVC encode).
  - `tgl_dmc_ver2_12.bin` (required only for Tiger Lake DC5/DC6 display power states).
- **Userspace:** Rust toolchain (`cargo`), `libva` (for the VA-API driver).

---

## Building and Installing

### 1. Kernel Driver (`i915_rs.ko`)

Patch a Linux 7.3+ source tree and build `i915_rs.ko` in-tree (do **not** use out-of-tree `M=`):

```sh
./kernel/install.sh /path/to/linux-7.3.x
make -C /path/to/linux-7.3.x menuconfig   # enable CONFIG_DRM_I915_RS=m
make -C /path/to/linux-7.3.x -j$(nproc) bzImage modules
```

Blacklist the C drivers on the kernel command line so `i915_rs` binds the GPU:

```text
module_blacklist=i915,xe
```

If you boot with early KMS in an initramfs, include `i915_rs` in `MODULES` and add `/lib/firmware/i915/{adlp_guc_70,tgl_huc,tgl_dmc_ver2_12}.bin*` to `FILES`. See `tools/rebuild-uki.sh` for an example Secure Boot UKI workflow.

### 2. VA-API Driver (`i915_rs_drv_video.so`)

```sh
cargo build --release --manifest-path va/Cargo.toml
sudo install -Dm755 target/release/libi915_rs_drv_video.so /usr/lib/dri/i915_rs_drv_video.so
```

Select the driver with `LIBVA_DRIVER_NAME`:

```sh
LIBVA_DRIVER_NAME=i915_rs vainfo
```

To enable it across a Wayland desktop session, put `LIBVA_DRIVER_NAME=i915_rs` in `~/.config/environment.d/i915-rs.conf`.

---

## License

- Userspace library (`src/`), VA-API driver (`va/`), and kernel driver sources (`kernel/i915_rs/`): **MIT** (`kernel/i915_rs/i915_rs.rs` declares `Dual MIT/GPL` module license; see [LICENSE](LICENSE); default AV1 CDF tables are derived from Intel's MIT-licensed `media-driver`).
- Kernel DRM Rust wrappers (`kernel/tree/rust/kernel/drm/*.rs`): **GPL-2.0 OR MIT**.
- Kernel utility wrappers (`kernel/tree/rust/kernel/{capability,meminfo}.rs`) and C helper shims (`kernel/tree/rust/helpers/*.c`): **GPL-2.0**.
