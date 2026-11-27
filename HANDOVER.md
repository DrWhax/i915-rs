# Handover: Rust GPU driver stack for the Intel N97 (Alder Lake-N)

As of 2026-11-27, commit `6d6dfec` on `main`. Nothing is pushed; all work is local commits.

`linux-handover.md` is the original handover from 2026-11-25 (hardware, Proxmox host, how the
project started). It is out of date on everything below but still right about the machines.

## 1. What exists

A stack for the N97's iGPU (8086:46d1) with no C GPU driver in the decode, render or encode path:

| Layer | Where | State |
|---|---|---|
| Kernel driver (Rust, out of tree) | `kernel/i915_vdec/` | Render, video and enhancement engines; registers as DRM driver `i915` so Mesa's iris/anv run on it |
| Kernel tree patch | `kernel/tree/`, applied by `kernel/install.sh` | Rust wrappers the driver needs that Linux 7.3.6 lacks |
| Userspace decoders | `src/` | H.264, AV1, VP9, HEVC (Main, Main 10) |
| Userspace encoders | `src/h264enc/`, `src/hevcenc.rs` | H.264 and HEVC, constant quantiser |
| VA-API driver | `va/` | Decode for all four codecs, encode for H.264 High and HEVC Main, video processing |
| Sandboxed decode binary | `src/bin/vdec.rs` | Takes H.264, HEVC, AV1 (IVF/OBU), VP9 (IVF) on stdin |

There is no display support: nothing reaches a monitor without the C i915 driver. That is the
largest missing piece (section 7).

## 2. Standing rules from the user

- No C in the new driver. `unsafe` only where the kernel's Rust API demands it, each use justified in a comment.
- Commit after each working step. Work only in VM 104; never touch the Proxmox host except through the power-only API token.
- Stop and report if the kernel's Rust support lacks something essential that cannot be written as a safe wrapper in a reasonable amount of code. Do not fall back to C.
- Keep going without waiting for a go-ahead. The VM may be rebooted at any time.
- Never create websites, claude.ai artifacts or Docs without asking. Write documents as local Markdown.
- The user dislikes a lecturing tone.

## 3. The dev VM and how to get in

Everything is built and tested on one VM, which has the N97's iGPU passed through whole.

| | |
|---|---|
| VM | Proxmox VM 104 on node `pve`, hostname `rust`, Debian trixie with KDE |
| Address | `192.168.1.100` |
| Login | user `jurre`, key `~/.ssh/id_nopass` on the Mac, passwordless `sudo` |
| Machine | q35 with a virtual IOMMU, 2 virtual CPUs (no AVX, no SHA extensions), about 8 GiB of RAM |
| GPU | `0000:01:00.0` (8086:46d1), alone in its IOMMU group; a `bochs` virtual display is card 0 |
| Kernels | stock Debian 6.12 (GRUB's saved default) and the self-built `7.3.6-rust` in `~/kernel/linux-7.3.6` |
| Proxmox host | `192.168.1.9`; reachable only through a power-only API token |

```sh
ssh -i ~/.ssh/id_nopass -o IdentitiesOnly=yes jurre@192.168.1.100
```

For long commands add `-o ServerAliveInterval=30`.

**Booting the right kernel.** The Rust driver needs the `7.3.6-rust` kernel, through the GRUB
entry `rust-pt`. It is not the default, so after any plain reboot or reset:

```sh
sudo grub-reboot rust-pt && sudo systemctl reboot     # then wait about 80 s
uname -rv                                             # 7.3.6-rust #13
sudo ~/i915-vdec/tools/kernel-setup.sh 0000:01:00.0   # bind the Rust driver
```

**If the VM stops answering** (a hang, or a real suspend that never wakes), reset it through
Proxmox. The token is in `~/.config/rust-intel-i915/pve.env` on the Mac (`PVE_HOST`, `PVE_VMID`,
`PVE_TOKEN`); it can stop, start and reset the VM and nothing else. Do not log in to the host.

```sh
set -a; . ~/.config/rust-intel-i915/pve.env; set +a
curl -sk -X POST -H "Authorization: PVEAPIToken=$PVE_TOKEN" \
  "https://$PVE_HOST:8006/api2/json/nodes/pve/qemu/$PVE_VMID/status/reset"
```

After a reset it comes up on the stock kernel with the C i915 driver; boot `rust-pt` as above.

**On the VM**

| Path | What |
|---|---|
| `~/i915-vdec` | The synced source tree and its `target/` |
| `~/kernel/linux-7.3.6` | The kernel tree the driver and the tree patch are built in |
| `~/modinst.sh` | Installs the freshly built module and rebinds; prints the render node |
| `~/glmark.sh`, `~/vkshot.sh NAME ENV=..` | glmark2 and vkcube under a headless Weston (screenshots in `/tmp`) |
| `~/clips`, `~/conformance`, `~/av1vec`, `~/vp9vec`, `~/hevcvec`, `~/hevc10` | Test and benchmark streams |
| `~/enc`, `~/vp9`, `~/hevc` | Scratch from the capture work (inputs, reference streams) |
| `~/players/fastiplayer` | The video player used for the playback CPU measurements |

The reference Intel stack (C i915, iHD, Mesa) is installed too, which is what the comparisons and
captures run against: `sudo tools/kernel-setup.sh 0000:01:00.0 --release` hands the GPU to i915.

## 4. How to work on it

Source lives on the Mac in this directory. Build and test happen on the VM.

```sh
# Sync and build (the crate is Linux-only; macOS diagnostics are noise)
rsync -az --exclude target --exclude .git --exclude captures \
  -e "ssh -i ~/.ssh/id_nopass -o IdentitiesOnly=yes" ./ jurre@192.168.1.100:i915-vdec/
ssh -i ~/.ssh/id_nopass -o IdentitiesOnly=yes jurre@192.168.1.100
cd ~/i915-vdec && ~/.cargo/bin/cargo build --release --all-targets --features replay
~/.cargo/bin/cargo build --release -p i915-vdec-va
```

`captures/` is excluded from the rsync; new test clips have to be copied both ways by hand.

### Kernel driver

```sh
export PATH=$HOME/.cargo/bin:$PATH          # without this make picks a rustc that fails on "jump-tables"
cp ~/i915-vdec/kernel/i915_vdec/*.rs ~/kernel/linux-7.3.6/drivers/gpu/drm/i915_vdec/
cd ~/kernel/linux-7.3.6 && make LLVM=1 -j3 M=drivers/gpu/drm/i915_vdec modules
~/modinst.sh                                # installs the module, rebinds, prints the render node
```

A module-only rebuild is enough unless `kernel/tree/`, `kernel/install.sh` or `kernel/i915_vdec_drm.h`
changed. Then: `sh kernel/install.sh ~/kernel/linux-7.3.6`, `make LLVM=1 -j3` (about 2 minutes),
`sudo env PATH=$HOME/.cargo/bin:$PATH make LLVM=1 modules_install install`, `sudo grub-reboot rust-pt`, reboot.
The VM currently runs kernel build #13.

- `sudo tools/kernel-setup.sh 0000:01:00.0` binds the Rust driver; `--release` gives the GPU back to i915; `--node` prints the render node.
- Boot the `rust-pt` GRUB entry (`iommu.passthrough=1`). The plain entry hits a QEMU vIOMMU fault on large or churning mappings that looks like GPU hangs.
- After a rebind the node can be `renderD129`. `sudo systemctl restart sddm` and rebind to get `renderD128` back (some tools only probe that one).
- After a Proxmox reset the VM boots the stock 6.12 kernel; `sudo grub-reboot rust-pt` and reboot again.

### Checks

| What | Command (on the VM, in `~/i915-vdec`, `N` = render node) |
|---|---|
| All tests | `VDEC_DEVICE=$N cargo test --release --features replay --no-fail-fast` (65 pass) |
| H.264 conformance | `VDEC_DEVICE=$N tools/conformance.sh target/release/examples/decode ~/conformance` |
| AV1 vectors | `VDEC_DEVICE=$N tools/av1-vectors.sh target/release/examples/decode ~/av1vec` |
| VP9 vectors | `VDEC_DEVICE=$N tools/vp9-vectors.sh target/release/examples/decode ~/vp9vec` |
| HEVC conformance | `VDEC_DEVICE=$N tools/hevc-conformance.sh target/release/examples/decode ~/hevcvec` |
| Any codec through VA | `tools/va-vectors.sh $N DIR [PATTERN [p010le]]` |
| Encoders through VA | `tools/va-encode-check.sh $N ~/clips/p1080.mp4` |
| Kernel ioctl fuzz | `python3 tools/ioctl-fuzz.py $N SECONDS [SEED]` |
| Hang recovery | `python3 tools/hang.py $N` (fence signals after about 2.1 s) |
| Priorities | `python3 tools/priority.py $N` |
| HEVC parser fuzz | `python3 tools/hevc-fuzz.py target/release/examples/decode 400 STREAMS...` |
| Idle power state | `python3 tools/c6.py $N 3` |
| Benchmarks against i915 | `tools/compare.sh 0000:01:00.0 ~/clips`, `tools/precise.sh 0000:01:00.0 ~/clips` |
| Suspend/resume | `echo devices \| sudo tee /sys/power/pm_test`, then `echo freeze \| sudo tee /sys/power/state` |

Do not test a real suspend in the VM: `rtcwake -m freeze` hangs it even on the stock kernel with
i915, and it then needs a Proxmox reset.

### Learning a command layout

Everything hardware-facing was derived the same way: run the reference driver (iHD) under the C
i915 driver with `tools/ihd-dump` preloaded (`tools/capture.sh` shows how), dump its batches, and
compare word for word with ours. `LIBVA_TRACE=/tmp/vatrace` shows the VA parameters ffmpeg passes.
For the encoders, sweeps over quantiser and size showed which words vary; the scripts used are in
`tools/capture-analysis/` as they were run (rough, with paths of the VM's `~/enc` in them): `an.py`
and `full.py` parse a capture, `sweep.py` and `sweep_hevc.py` run the sweeps, `cmpenc.py` compares
our traced commands with a capture.

## 5. Verified state

All on the Rust kernel driver, last full run on the final commit.

**Decode, our parsers (`examples/decode`, `vdec`), against ffmpeg software decode**

| Codec | Result |
|---|---|
| H.264 | 130 ok, 3 unsupported, 1 failed (unchanged for a long time) |
| AV1 | 130 of 130 |
| VP9 profile 0 | 215 of 215; 11 streams of other profiles refused |
| HEVC Main and Main 10 | 174 of 186; 12 refused (range extensions, two with pictures taller than 8192) |

**Decode through VA with ffmpeg:** H.264 and AV1 clips bit-exact; VP9 187 of 215 (the rest are
frames under 16 pixels, which ffmpeg does not give to hardware); HEVC 8-bit 148 of 149 (the one,
`CONFWIN_A`, matches what iHD gives through ffmpeg); HEVC 10-bit 11 of 11 compared in P010.

**Encode through VA with ffmpeg, against the same run on iHD:** for both H.264 and HEVC, 42 of 49
size and quantiser combinations give identical decoded pictures. The 7 that differ are the one
size that is not whole blocks (418x254), where our edge padding differs.

**Speed (decode with read-back unless noted)**

| | fps |
|---|---|
| H.264 1080p / 4K | 705 / 229 |
| AV1 1080p / 4K | 783 / 198 |
| VP9 1080p / 4K | about 1480 / 342 |
| HEVC 1080p / 4K / 4K 10-bit | 1200 / 314 / 139 |
| H.264 encode 1080p / 4K (standalone) | about 200 / 50 |
| H.264, HEVC encode 1080p through ffmpeg | about 120 / 125 |
| glmark2 score | about 5800 (i915: about 5350) |

Against the C i915 driver on the same VM and userspace, the Rust driver was level or ahead on every
decode and render measurement at the last comparison (commit `292959b`).

## 6. Things that are easy to get wrong

- **Job completion on media engines is a flush with a post-sync store**, not a plain store. With a
  plain store, waiters were told a picture was done before the pipeline had written it; HEVC output
  was wrong in about 5 of 149 streams per run (`81e5b8f`).
- **Stale interrupts must be cleared when interrupts are enabled**, or a rebind can leave the driver
  with none and jobs complete only through 100 ms polling (`292959b`).
- **Fences are per context and engine**, because priorities let an engine finish jobs out of
  submission order. A fence's number carries the job number and the engine (`engine::job_of`).
- **The hard interrupt handler signals fences; the thread does the bookkeeping.** A buffer whose
  close is pending gives way at once to a buffer bound over it, because a client can learn a job is
  done before the bookkeeping has (`98dabdd`).
- **CPU reads of a buffer wait only for the batch that writes it**, not for later batches that read
  it as a reference. Getting this wrong puts decode and read-back back in sequence (`bbeb99e`).
- **VP9:** a frame loop filter level of zero switches the filter off whatever the per-segment levels
  say; `show_existing_frame` does not change what the next frame relates to; the segment map is
  cleared on intra and error-resilient frames.
- **HEVC:** the slice state's collocated field is the picture's place among the eight references,
  not its index in the list; a changed SPS starts a new sequence as ffmpeg takes it.
- **Encoders:** slice headers go in byte-aligned and already escaped, with the skip count covering
  the whole header. For H.264 the start code's first zero byte is inserted separately.
- **The ioctl fuzzer must size its buffers for what it claims** (it once corrupted its own heap).
- **The VM's CPU has no SHA extensions:** piping 4K output through `sha256sum` takes about 14 s per
  300 frames. Use `md5sum` or compare files.

## 7. Open items

In the order I would take them.

1. **Display (modesetting).** The kernel's Rust support has no KMS layer at all, so this starts with
   writing those wrappers in the kernel tree (several hundred lines of unsafe glue). This is the
   "stop and report" case; the user said to do HDMI later. Both HDMI outputs on the box read as
   disconnected, so without a monitor a picture can only be checked by pipe CRC against i915.
2. **Bare-metal bring-up on the Fujitsu.** Needed for a real suspend/resume test and for measuring
   power in watts. Suspend/resume is implemented and passes the device-level test only.
3. **Bitrate control for the encoders.** Needs GuC and HuC loaded, which is not started: it means
   replicating GuC's boot data structure (ADS) exactly. The kernel has `firmware.rs`; firmware files
   are in `/lib/firmware/i915` (`adlp_guc_70.bin`, `tgl_huc.bin`). The user was asked whether to do
   this and has not answered.
4. **Encoder gaps.** No B-frames, one reference, one slice, 8-bit only. HEVC has no standalone
   header writer (VA only) and accepts only ffmpeg's block-size choices. Frame upload copies and
   tiles on the CPU; a tiled write path like the read path's `scatter` would speed it up.
5. **Decoder gaps.** HEVC pictures larger than 8192 and range-extension profiles are refused; VP9
   profiles 1 to 3 are refused (this hardware does not decode them). The HEVC stream decoder has no
   output back-pressure like the H.264 and AV1 ones (`MAX_READY`).
6. **Kernel driver.** No preemption: a higher-priority job passes waiting jobs but not ones already
   in an engine's ring (up to 16). A client with many descriptors can still delay others by hanging
   three batches on each. Some allocations happen under the engine lock. The interrupt thread costs
   2 to 3 ms/s during playback (i915 does the same work in softirq context).

## 8. Where things are

| Path | What |
|---|---|
| `kernel/i915_vdec/engine.rs` | Engines, scheduling, interrupts, power, reset, suspend |
| `kernel/i915_vdec/file.rs` | The i915 ioctl interface |
| `kernel/i915_vdec/vm.rs`, `gem.rs` | Address spaces, buffers, memory budget |
| `src/drm.rs`, `src/batch.rs` | Userspace side: buffers, pool, submission, pipelining |
| `src/decoder.rs`, `src/av1dec.rs`, `src/vp9dec.rs`, `src/hevcstream.rs` | Stream decoders |
| `src/hevcdec.rs` | HEVC hardware layer (stateless; used by the stream decoder and VA) |
| `src/mfx.rs`, `src/avp.rs`, `src/hcp.rs` | Command builders: H.264, AV1, VP9 and HEVC |
| `src/h264enc/`, `src/hevcenc.rs`, `src/hevcenc_tables.rs` | Encoders and their tuning tables |
| `va/src/driver.rs`, `va/src/lib.rs` | VA driver state and C boundary |
| `va/src/{av1,vp9,hevc,enc}.rs` | VA parameter structures, hand-written where the generated bindings lack them |

Test data on the VM: `~/conformance` (H.264), `~/av1vec`, `~/vp9vec`, `~/hevcvec`, `~/hevc10`
(links to the 10-bit HEVC streams), `~/clips` (benchmark clips). The VP9 and HEVC sets come from
`rsync://fate-suite.ffmpeg.org/fate-suite/{vp9-test-vectors,hevc-conformance}/`.

The agent memory directory (`~/.claude/projects/-Users-user-dev-rust-intel-i915/memory/`) holds the
VM access details and the standing preferences.
