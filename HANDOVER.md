# Handover: Pure-Rust Intel Gen12 GPU, Display, and Media Stack (`i915-rs`)

As of 2026-11-29 on `main` (local commits; no remote configured).

`linux-handover.md` is the original 2026-11-25 N97/Proxmox bring-up note (historical).

## 1. What exists

A pure-Rust Intel Gen12 (Tiger Lake GT2 & Alder Lake-N) kernel GPU/display/media driver and userspace VA-API stack with zero C GPU driver in the display, 3D, decode, or encode path:

| Layer | Where | State |
|---|---|---|
| Kernel driver (pure Rust) | `kernel/i915_rs/` | `RCS0`, `VCS0`, `VECS0` engines; ELSP dual-port submission; GuC 70.49.4 + HuC 7.9.3 authentication; dynamic RPS with waitboost (`GEN6_RP_MEDIA_IS_GFX`) & RC6; 4-pipe atomic KMS (`eDP-1`, `HDMI-A-1`, USB-C `DP-1`/`DP-2`), 12 universal planes (Primary + YUV/RGB Overlay + Cursor), HW backlight, `I915_COMPONENT_AUDIO`, FBC, VRR, HDR, degamma/CTM/gamma LUTs, dynamic CDCLK, VDSC, TBT; registers as DRM driver `i915` for Mesa Iris (`GL 4.6`) & ANV (`Vulkan 1.4`) |
| Kernel tree wrappers | `kernel/tree/`, applied by `kernel/install.sh` | Safe Rust wrappers for atomic KMS, syncobj (binary & timeline), dma-fence, huge pages, meminfo, capability, and PCI sleep on Linux 7.3.6 |
| Userspace decoders | `src/` | H.264, HEVC (Main & Main 10), VP9 (Profile 0), AV1 (8/10-bit), VP8, MPEG-2, JPEG (baseline MFX) |
| Userspace encoders | `src/h264enc/`, `src/hevcenc.rs`, `src/vp9enc.rs` | VDENC (`EncSliceLP`) for H.264 (CQP/CBR/VBR w/ HuC BRC), HEVC (8/10-bit, B-frames, CQP/CBR/VBR), VP9 (Profile 0 w/ HuC) |
| VA-API driver | `va/` → `/usr/lib/dri/i915_rs_drv_video.so` (1.4 MB) | All 7 hardware decoders, 3 hardware VDENC encoders (async pipelined), SFC scaling/CSC, zero-copy `vaExportSurfaceHandle` DMA-BUF, Chromium/Brave AV1/VP9/H.264 + `mpv` OpenGL/Vulkan playback |
| UKI & Secure Boot tooling | `tools/rebuild-uki.sh` | One-command incremental/full build of `7.3.6-safegpu-rust`, stripped + module-signed `.ko.zst`, `ukify` UKI (`/boot/EFI/Linux/i915-rs-7.3.6.efi`), and `sbctl` signing (never touches `cachyos.efi`) |

## 2. Standing rules

- Zero C files in `kernel/i915_rs/`; every `unsafe` block must carry a `// SAFETY:` comment.
- Always sign custom kernels/UKIs with `sbctl sign -s` and modules with `scripts/sign-file` (Secure Boot stays enabled).
- Never touch `/boot/EFI/Linux/cachyos.efi`; always write `/boot/EFI/Linux/i915-rs-7.3.6.efi`.
- Always build `i915_rs.ko` in-tree (`make drivers/gpu/drm/i915_rs/i915_rs.ko`), never `M=`.
- Keep `drm::DriverInfo::name = c"i915"` (Mesa Iris/ANV) and the `"Intel iHD driver"` prefix in `va/src/lib.rs` `VENDOR` (Chromium/Brave VA-API allowlist).
- Always compare encoders apples-to-apples (VDENC `-low_power 1` on `iHD` vs VDENC on `i915_rs`, never VDENC vs EU shaders).

## 3. Target Bare-Metal Hardware

| | |
|---|---|
| Machine | Fujitsu Lifebook U7311 (`192.168.1.82`), Intel Core i5-1135G7 (Tiger Lake-LP GT2 Iris Xe `8086:9a49` rev 01) |
| OS | CachyOS Linux, `systemd-boot`, LUKS2 root (Plymouth PIN), Secure Boot ON (`sbctl`), Wayland (`niri`) |
| Displays tested | `eDP-1` (1920×1080@60) + USB-C TC1 `DP-1` (Dell P3225QE 3840×2160@60) simultaneously |
| SSH | `ssh -i ~/.ssh/id_nopass jurre@192.168.1.82` (remote login shell is `fish`; wrap scripts in `bash -s`) |
| Paths on laptop | `~/dev/safeGPU/repo/`, `~/dev/safeGPU/linux-7.3.6/`, `~/dev/safeGPU/rebuild-uki.sh`, `~/dev/safeGPU/bench/` |
| Extra kernel modules enabled | `CONFIG_BT_HCIVHCI=m` (`/dev/vhci`), `CONFIG_UHID=m` (`/dev/uhid`), `CONFIG_VFIO=m`, `CONFIG_VFIO_IOMMU_TYPE1=m`, `CONFIG_VFIO_PCI=m` |
| Desktop VA-API env | `LIBVA_DRIVER_NAME=i915_rs` in `~/.config/environment.d/i915-rs.conf` |

## 4. Verified Bare-Metal State (`7.3.6-safegpu-rust #18/#19`)

- **Boot & Desktop:** Cold boot → Plymouth LUKS PIN → SDDM → Wayland `niri` with `eDP-1` 1080p + `DP-1` 4K@60, GuC 70.49.4 + HuC 7.9.3 authenticated, `sof-hda-dsp` audio, backlight, zero kernel warnings, zero GPU hangs, zero display FIFO underruns.
- **3D & Vulkan:** Mesa `iris` OpenGL 4.6 + ES 3.2 (Brave WebGL2), Mesa `ANV` Vulkan 1.4.363 (`mpv --vo=gpu-next --gpu-api=vulkan --gpu-context=waylandvk --hwdec=vaapi` on 8-bit NV12 and 10-bit `P010`).
- **Browser & Media Playback:**
  - `mpv` Wayland zero-copy VA-API (`vaapi[nv12]` and `vaapi[p010]`) across H.264, HEVC (8/10-bit), VP9, AV1.
  - Brave `VaapiVideoDecoder` playing simultaneous H.264 + VP9 + AV1 `<video>` streams on Wayland with zero VA errors (including Chromium's `SliceData`-before-`SliceParameter` AV1 buffer ordering, fixed in `91ebb21`).
  - Bit-exact MD5 verified against software FFmpeg on all 240 frames of H.264, HEVC (8-bit & 10-bit `P010`), VP9, and AV1 (8-bit & 10-bit `P010`), plus VP8 (bit-exact), MPEG-2 (71.9 dB), and JPEG (72.6 dB).
- **Suspend/Resume (S0ix `pm_test=devices`):** Suspend downclocks CDCLK to 172.8 MHz (`v=0`); resume re-authenticates GuC/HuC, restores CDCLK 307.2 MHz (`v=1`) + `eDP-1` + `DP-1` in ~113 ms with zero warnings, followed by passing AV1 decode and VP9 HuC encode.
- **Idle Power / RC6:** GPU idles at **100 MHz** with **99.7% RC6 residency** (`1994 ms / 2000 ms`) and reaches Package C8 with dual monitors active.
- **Module Unbind:** `DualPipeKms::shutdown()` calls `drm_client_dev_unregister()` before `device_unbind_cleanup` (`#19`, `14a3293`) to avoid `dma_unmap_sg_attrs(NULL)` oops on `rmmod i915_rs`.

### 1080p Codec Benchmarks on U7311 (240 frames, identical clips in `~/dev/safeGPU/bench/`)

| Workload | Stock `i915` + `iHD` | Stock `i915` + `i915_rs` | **`i915_rs.ko #18` + `i915_rs`** |
|---|---:|---:|---:|
| DEC H.264 (GPU-only / `+hwdownload`) | 593.6 / 477.7 fps | 830.1 / 614.6 fps | **822.6 / 625.6 fps** |
| DEC HEVC (GPU-only / `+hwdownload`) | 1061.1 / 475.9 fps | 1326.7 / 761.2 fps | **1346.2 / 745.2 fps** |
| DEC VP9 (GPU-only / `+hwdownload`) | 1318.4 / 461.6 fps | 1680.1 / 778.4 fps | **1692.6 / 810.1 fps** |
| DEC AV1 (GPU-only / `+hwdownload`) | 832.9 / 460.3 fps | 1192.5 / 640.7 fps | **1175.7 / 653.6 fps** |
| DEC VP8 (GPU-only / `+hwdownload`) | 1084.7 / 564.7 fps | 1553.2 / 1026.3 fps | **1589.3 / 1009.3 fps** |
| DEC MPEG-2 (GPU-only / `+hwdownload`) | 966.8 / 499.9 fps | 1261.6 / 718.8 fps | **1184.0 / 714.4 fps** |
| DEC MJPEG (GPU-only / `+hwdownload`) | 922.7 / 241.3 fps | 1161.6 / 960.3 fps | **1164.6 / 940.6 fps** |
| ENC H.264 VDENC (`-qp 24 -bf 0`, `-low_power 1`) | 298.1 fps | 325.8 fps | **278–314 fps** (PL1/PL2) |
| ENC HEVC VDENC (`-qp 26 -bf 0`, `-low_power 1`) | 359.8 fps | 407.6 fps | **410.9 fps** |
| ENC VP9 VDENC (`-low_power 1`, HuC) | *(HuC off on stock)* | *(HuC off on stock)* | **185.6 fps** |

*Benchmark honesty notes:*
- On short 240-frame GPU-only runs (~200–300 ms), roughly half of the ~1.3–1.4× lead over `iHD` is faster process/library startup (1.4 MB Rust vs 42 MB C++ `iHD`); true steady-state GPU-only lead is ~1.15–1.25× (verified on `i915_rs` via 960f − 240f delta: 1130 fps AV1, 1995 fps VP9).
- On `+hwdownload` (1.3–3.9×), the steady-state win is real: direct SIMD Y-tile → NV12 detile out of mapped GPU BOs.
- Kernel-to-kernel (`i915_rs.ko` vs stock `i915` with the same `i915_rs` VA driver) is within ~1% across decode and HEVC encode.

## 5. Known Notes & Remaining Optional Work

- **`BCS0` / `DRM_I915_QUERY_MEMORY_REGIONS`:** Reverted in `99be735` because the combined `372d0ba` commit caused plain `Xorg` to stall in post-batch `PIPE_CONTROL` on `AUX_CCS_E` surfaces (while `INTEL_DEBUG=noccs` worked). Neither Mesa `iris`, Vulkan `ANV`, nor `i915-rs` VA-API needs `BCS0` on Tiger Lake. With `#19`'s `rmmod` fix, `BCS0` and `DRM_I915_QUERY_MEMORY_REGIONS` can be bisected cleanly if `iHD` compatibility on `i915_rs.ko` is ever desired.
- **Hardware watchdog coverage:** `RING_WATCHDOG_CONTROL = 1` now runs *after* the post-batch `PIPE_CONTROL` flush (`99be735`), preventing silent `drm_atomic_helper_wait_for_fences` deadlocks.
- **Display DMC / Package C9–C10:** `DC_STATE_EN` is intentionally kept off (no DMC firmware loaded), so dual-monitor idle stops at Package C8 while GPU RC6 hits 99.7%.
- **Chromium Wayland WebCodecs NV12 GMB:** Our `VaapiVideoEncodeAccelerator` H.264 High VBR path initializes cleanly to `kEncoding` in Brave, but Chromium's Wayland Ozone `gbm_pixmap_wayland.cc` currently rejects NV12 `Scanout|Texturing|CpuRead` GBM allocation upstream.
