# Handover: Pure-Rust Intel Gen12 GPU, Display, and Media Stack (`i915-rs`)

As of 2026-11-29 on `main` (local commits; no remote configured).

`linux-handover.md` is the original 2026-11-25 N97/Proxmox bring-up note (historical).

## 1. What exists

A pure-Rust Intel Gen12 (Tiger Lake GT2 & Alder Lake-N) kernel GPU/display/media driver and userspace VA-API stack with zero C GPU driver in the display, 3D, decode, or encode path:

| Layer | Where | State |
|---|---|---|
| Kernel driver (pure Rust) | `kernel/i915_rs/` | `RCS0`, `VCS0`, `VECS0` engines; ELSP dual-port submission + mid-batch priority preemption (`I915_SCHEDULER_CAP_PREEMPTION`, per-slot HWSP seqnos); GuC 70.49.4 + HuC 7.9.3 auth; DMC v2.12 (`tgl_dmc_ver2_12.bin`) + DC5/DC6 + dynamic PG2–PG5/AUX/DDI/TC-cold gating; dynamic RPS (`gt_*_freq_mhz` sysfs + waitboost) & RC6; DRM `fdinfo` (`drm-engine-*` + memory stats); `MADV_DONTNEED` MM shrinker; 4-pipe atomic KMS (`eDP-1`, `HDMI-A-1`, USB-C `DP-1`/`DP-2`), 12 universal planes, `DRM_MODE_PAGE_FLIP_ASYNC` (`IN_FORMATS_ASYNC`), Gen12 `RC_CCS` scanout, HW backlight, `I915_COMPONENT_AUDIO`, FBC, VRR, HDR, degamma/CTM/gamma LUTs, dynamic CDCLK, VDSC, TBT; registers as DRM driver `i915` for Mesa Iris (`GL 4.6`) & ANV (`Vulkan 1.4`) |
| Kernel tree wrappers | `kernel/tree/`, applied by `kernel/install.sh` | Safe Rust wrappers for atomic KMS (incl. `IN_FORMATS_ASYNC` & 2-plane Gen12 `RC_CCS` `fb_create`), `fdinfo`/sysfs telemetry, MM shrinker + non-blocking shmem purge, syncobj (binary & timeline), dma-fence, huge pages, meminfo, capability, and PCI sleep on Linux 7.3.6 |
| Userspace decoders | `src/` | H.264, HEVC (Main & Main 10), VP9 (Profile 0 8-bit & Profile 2 10-bit `P010`), AV1 (8/10-bit), VP8, MPEG-2, JPEG (baseline MFX) |
| Userspace encoders & VPP | `src/h264enc/`, `src/hevcenc.rs`, `src/vp9enc.rs`, `src/legacy.rs`, `src/sfc.rs` | VDENC (`EncSliceLP`) for H.264 (CQP/CBR/VBR w/ HuC BRC), HEVC (8/10-bit, B-frames, CQP/CBR/VBR), VP9 (Profile 0 w/ HuC); MFX Baseline JPEG encode (`VAEntrypointEncPicture`); VEBOX/SFC scaling, BT.601/709/2020 CSC, denoise, deinterlace (bob & motion-adaptive), sharpen, and procamp |
| VA-API driver | `va/` → `/usr/lib/dri/i915_rs_drv_video.so` (1.4 MB) | All 7 hardware decoders (incl. 10-bit VP9 P2), 4 hardware encoders (H.264/HEVC/VP9 VDENC + JPEG Baseline), VEBOX/SFC VPP filters, zero-copy `vaExportSurfaceHandle` DMA-BUF, Chromium/Brave AV1/VP9/H.264 + `mpv` OpenGL/Vulkan playback |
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
| Machine | Fujitsu Lifebook U7311 (`192.168.1.101` eth / `192.168.1.82` wifi), Intel Core i5-1135G7 (Tiger Lake-LP GT2 Iris Xe `8086:9a49` rev 01) |
| OS | CachyOS Linux, `systemd-boot`, LUKS2 root (Plymouth PIN), Secure Boot ON (`sbctl`), Wayland (`niri`) |
| Displays tested | `eDP-1` (1920×1080@60) + USB-C TC1 `DP-1` (Dell P3225QE 3840×2160@60) simultaneously |
| SSH | `ssh -i ~/.ssh/id_nopass jurre@192.168.1.101` (remote login shell is `fish`; wrap scripts in `bash -s`) |
| Paths on laptop | `~/dev/safeGPU/repo/`, `~/dev/safeGPU/linux-7.3.6/`, `~/dev/safeGPU/rebuild-uki.sh`, `~/dev/safeGPU/bench/` |
| Extra kernel modules enabled | `CONFIG_BT_HCIVHCI=m` (`/dev/vhci`), `CONFIG_UHID=m` (`/dev/uhid`), `CONFIG_VFIO=m`, `CONFIG_VFIO_IOMMU_TYPE1=m`, `CONFIG_VFIO_PCI=m` |
| Desktop VA-API env | `LIBVA_DRIVER_NAME=i915_rs` in `~/.config/environment.d/i915-rs.conf` |

## 4. Verified Bare-Metal State (`7.3.6-safegpu-rust #21`)

- **Boot & Desktop:** Cold boot → Plymouth LUKS PIN → SDDM → Wayland `niri` (`eDP-1` 1080p + `DP-1` 4K@60), GuC 70.49.4 + HuC 7.9.3 authenticated, **DMC v2.12 loaded**, `sof-hda-dsp` audio, backlight, VFIO Wi-Fi (`wlan-rs0`) + VHCI Bluetooth running concurrently, zero kernel warnings, zero GPU hangs, zero display FIFO underruns.
- **3D & Vulkan:** Mesa `iris` OpenGL 4.6 + ES 3.2 (Brave WebGL2), Mesa `ANV` Vulkan 1.4.363 (`mpv --vo=gpu-next --gpu-api=vulkan --gpu-context=waylandvk --hwdec=vaapi` on 8-bit NV12 and 10-bit `P010`).
- **GPU Telemetry:** `/sys/class/drm/card0/gt_{cur,act,min,max,boost,RP0,RP1,RPn}_freq_mhz`, `rc6_residency_ms`, `gt_busy_{render,video,enhance}_ns` (verified `gt_max_freq_mhz` live write/restore `1300 → 900 → 1300 MHz`), and `/proc/<pid>/fdinfo/<fd>` reporting `drm-total-memory`, `drm-shared-memory`, and `drm-engine-{render,video,video-enhance}` on live Wayland clients (`niri`).
- **Mid-batch ELSP Preemption:** `I915_PARAM_HAS_SCHEDULER = 0x7` (`ENABLED | PRIORITY | PREEMPTION`); verified live high-priority RCS0 batch completes in **3.43 ms** while preempting a 22.49 ms low-priority queue (16.88 ms ahead) with zero hangs/resets.
- **Memory Pressure Shrinker (`MADV_DONTNEED`):** Verified live on both CPU-only (8/8 purged) and GPU-submitted BOs under `drop_caches=2` (`madvise(WILLNEED)` reports `retained=0`; subsequent `mmap_offset` and `execbuffer2` cleanly reject purged BOs with `EINVAL`; `WILLNEED` BOs remain untouched; zero `drm_WARN_ON`).
- **Async Page Flips & Gen12 `RC_CCS` Scanout:** `DRM_CAP_ASYNC_PAGE_FLIP = 1`, `DRM_CAP_ATOMIC_ASYNC_PAGE_FLIP = 1`, `IN_FORMATS` and `IN_FORMATS_ASYNC` expose `I915_FORMAT_MOD_Y_TILED_GEN12_RC_CCS` (`0x100000000000006`) alongside Y/X/Linear; verified 2-plane `RC_CCS` `ADDFB2` creation and invalid-aux-pitch rejection (`EINVAL`).
- **Media Decode, Encode & VPP:**
  - `mpv` Wayland zero-copy VA-API (`vaapi[nv12]` and `vaapi[p010]`) + Brave `VaapiVideoDecoder` simultaneous H.264 + VP9 + AV1 `<video>` playback.
  - Bit-exact MD5 verified against software FFmpeg on H.264, HEVC (8/10-bit), **VP9 (Profile 0 8-bit & Profile 2 10-bit `P010`)**, AV1 (8/10-bit), and VP8; MPEG-2 (71.9 dB), JPEG decode (72.6 dB).
  - **JPEG Baseline HW encode:** `mjpeg_vaapi` verified at **49.89 dB** direct Y-PSNR (`MSE=0.67`) and **802.0 fps** (1080p).
  - **VEBOX/SFC VPP filters:** `denoise_vaapi`, `sharpness_vaapi`, `procamp_vaapi`, and `deinterlace_vaapi` (`bob` frame/field & `motion_adaptive`) all verified live.
- **Suspend/Resume & Power:** S0ix suspend disables pipes, downclocks CDCLK to 172.8 MHz (`v=0`), gates PG2–PG5/AUX/DDI/TC-cold, and arms `DC_STATE_EN_UPTO_DC6`; resume reloads DMC v2.12, re-authenticates GuC/HuC, and restores CDCLK 307.2 MHz + active displays. GPU idles at **100 MHz** with **99.7% RC6 residency** and Package C8 on active desktop.
- **Module Unbind:** `DualPipeKms::shutdown()` calls `drm_client_dev_unregister()` before `device_unbind_cleanup` (`14a3293`).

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
- **Display DMC / DC5–DC6:** `tgl_dmc_ver2_12.bin` is bundled in `safegpu-mkinitcpio.conf` and loaded during display init; `DC_STATE_EN_UPTO_DC6` arms during DPMS-off / S0ix suspend (or PSR-active), while active non-PSR scanout keeps `DC_STATE_EN = 0` and dynamically gates PG2–PG5/AUX/DDI/TC-cold.
- **DP MST & OpenCL:** DP MST skipped (no USB-C MST dock / dual USB-C monitors on hand); OpenCL is handled via Mesa `Rusticl` over Mesa `iris` without needing `BCS0` / `userptr` / Intel NEO.
- **Chromium Wayland WebCodecs NV12 GMB:** Our `VaapiVideoEncodeAccelerator` H.264 High VBR path initializes cleanly to `kEncoding` in Brave, but Chromium's Wayland Ozone `gbm_pixmap_wayland.cc` currently rejects NV12 `Scanout|Texturing|CpuRead` GBM allocation upstream.
