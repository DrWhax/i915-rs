# Handover: memory-safe Intel hardware video decode on Linux

As of 2026-11-25.

## 1. Goal

Decode video on Intel's fixed-function media engine. Every component that touches untrusted
data is memory-safe Rust.

- **Untrusted input:** compressed bitstreams (H.264 first, AV1 second).
- **What gets written:** a Rust userspace media driver for one codec on one hardware
  generation. It replaces libva and iHD (`intel-media-driver`) and talks directly to the
  DRM render node.
- **What stays trusted:** the kernel GPU driver (i915 or xe, C), GPU firmware, hardware.
  The kernel sees only buffer handles and command buffers built by safe code, never bitstream syntax.
- **Done for H.264:** the Rust driver decodes the H.264 conformance clips bit-identical to
  iHD and to ffmpeg's software decoder. It runs in a seccomp + Landlock sandbox.

## 2. Hardware

| Machine | Hardware | Role |
|---|---|---|
| N97 mini PC | Alder Lake-N, UHD graphics, Gen12 media, AV1 decode | Proxmox host; dev VM with the whole iGPU passed through |
| Fujitsu U7311 | Tiger Lake (11th gen), Iris Xe / UHD, Gen12 media, AV1 decode | Final target and bare-metal power tests; not inspected yet |
| Fujitsu U729 | Whiskey Lake (8th gen), UHD 620, Gen9.5 media, no AV1 | Not used: Gen9 media differs; GVT-g is unmaintained |

### N97 Proxmox host (checked 2026-11-25)

- Proxmox VE 9.2.11, kernel `7.0.14-14-pve`.
- Plain GRUB, LVM root `/dev/mapper/pve-root`. `proxmox-boot-tool` not in use.
- Kernel command line: `ro quiet`. No `intel_iommu=on`, but the IOMMU is active (12 groups).
- Secure Boot disabled (firmware in setup mode).
- iGPU `00:02.0`, `[8086:46d1]`, driver `i915`, alone in its IOMMU group.
- `sriov_totalvfs` = 7. SR-IOV not enabled.
- No headers, dkms, sysfsutils or SR-IOV module installed.
- No guest uses `/dev/dri` or a `hostpci` device.

| VMID | Name | State |
|---|---|---|
| 100 | windows11 | stopped |
| 101 | debian | stopped |
| 102 | haos-17.0 (Home Assistant) | **running, keep up** |
| 103 | ubuntudesktop | running |
| 104 | openwrt | stopped |
| 105 | sympa | stopped |
| 106 | cleandebiantrixie | stopped: base to clone for the dev VM |

Unknown: RAM, storage type (snapshots possible?), VM 106 disk name and size.

## 3. Decisions

| Decision | Reason |
|---|---|
| Whole-iGPU passthrough to one dev VM | No host change or reboot needed. The guest runs stock drivers and sees the real GPU |
| Not SR-IOV (fallback only) | Needs a community module on host and guest. A VF sits behind GuC firmware with hidden registers, so it differs from the target |
| Not GVT-g | Discontinued by Intel. No maintainer in Linux 7.4; broken since about 6.8 |
| H.264 first, then AV1 | Simplest media command set, most test vectors. AV1 is more valuable but has more per-frame state |
| iHD as the oracle | Open source (MIT). Every frame, and ideally every command buffer, must match |
| Kernel stays C | No Rust Intel GPU driver exists (checked 2026-11). Out of scope |
| i915 uAPI first | Host and default guest bind i915 on Alder Lake-N. xe needs `force_probe` there |
| Same command layout for N97 and U7311 | Both Gen12 media. Keep per-generation layouts anyway |
| Sandbox the decoder | seccomp + Landlock: render node and needed ioctls only |
| Agent access | SSH into dev VM only, plus a Proxmox API token limited to VM 110 power control |

Pace: estimate in nights, not weeks. Budget: H.264 about one week of sessions, AV1 about two
weeks. Main risk: step 7.3 below. A GPU hang gives no hint which of hundreds of fields is wrong.

## 4. Design

```
untrusted bytes
  → Rust parser: NAL units, SPS/PPS, slice headers (hardware entropy-decodes slice data)
  → Rust command builder: typed MFX/VDBOX commands; addresses only from owned buffer objects
  → Rust DRM layer: GEM create/mmap, context, execbuffer2 on video engine, wait
  → kernel i915 (C, trusted) → media engine → NV12 surface
  → compare with iHD / ffmpeg output
```

- **Buffer objects** are typed and sized at creation. A command takes a reference plus an
  offset checked against the size. Never a raw GPU address.
- **Command layouts** are written per generation from Intel's manuals. Check them against
  the commands iHD emits for the same clip.
- **Kernel boundary** is the only `unsafe` code: ioctl structs, mmap. Keep it in one module.

## 5. Next steps

1. **Create the dev VM** on the Proxmox host. Check sizes first: `qm config 106; free -g; pvesm status`.

   ```
   qm clone 106 110 --name gpu-dev --full 1
   qm set 110 --hostpci0 0000:00:02.0 --serial0 socket --memory 4096 --cores 2
   qm resize 110 <disk from qm config> +24G
   qm start 110
   ```

   The host loses the iGPU while VM 110 runs. If VM 110 crashes hard, the iGPU may need a
   host reboot (no function-level reset). That also restarts Home Assistant.

2. **Set up the guest (Debian trixie):**
   - Serial console: add `console=tty0 console=ttyS0,115200` to the GRUB line.
   - Persistent journal: `mkdir -p /var/log/journal && systemctl restart systemd-journald`.
   - Enable `non-free`, then
     `apt install intel-media-va-driver-non-free vainfo ffmpeg intel-gpu-tools build-essential git`.
   - Install Rust with rustup.
   - `vainfo` must list `VAProfileH264High` and `VAProfileAV1Profile0`.

3. **Prove hardware decode is bit-exact in the VM:**

   ```
   ffmpeg -f lavfi -i testsrc2=size=1280x720:rate=30 -frames:v 60 -c:v libx264 -pix_fmt yuv420p clip.h264
   ffmpeg -i clip.h264 -pix_fmt nv12 -f rawvideo sw.yuv
   ffmpeg -hwaccel vaapi -hwaccel_device /dev/dri/renderD128 -hwaccel_output_format vaapi \
          -i clip.h264 -vf hwdownload,format=nv12 -f rawvideo hw.yuv
   sha256sum sw.yuv hw.yuv
   ```

   Repeat with an AV1 clip. If passthrough or VA-API fails, fall back to SR-IOV (section 7).

4. **Agent access:**
   - SSH key login to VM 110.
   - On the host, a power-only API token:

     ```
     pveum role add VMPower -privs "VM.PowerMgmt VM.Audit"
     pveum user add claude@pve
     pveum aclmod /vms/110 -user claude@pve -role VMPower
     pveum user token add claude@pve dev --privsep 0
     ```

     Reset VM:
     `curl -k -X POST -H 'Authorization: PVEAPIToken=claude@pve!dev=<secret>' https://<host>:8006/api2/json/nodes/<node>/qemu/110/status/reset`

5. **Measure power on bare metal** (U7311 preferred). Decode the same clip paced to real time
   (`ffmpeg -re`), in software and via VA-API. Read power with
   `turbostat --quiet --show PkgWatt,GFXWatt --interval 1`. This is the go/no-go for the
   energy claim.

6. **Record iHD's command stream.** Mesa's `intel_dump_gpu` captures every batch a process
   submits (build Mesa with `-Dtools=intel` if needed). Open question: does Mesa's decoder
   (`aubinator`) understand media commands? If not, decode from the manuals, or use iHD's
   debug build to dump command buffers.

7. **Write the Rust driver** in a new repository:
   1. DRM layer: render node, GEM buffers, context, execbuffer2, wait. Test each.
   2. Replay one recorded iHD batch for one intra frame from Rust. Get the right picture.
   3. Generate that batch from parsed headers instead of replaying it. Diff against iHD.
   4. P and B frames, references, then the H.264 conformance vectors.
   5. Sandbox and fuzz the parser.
   6. AV1.

## 6. Open questions and risks

- Does whole-iGPU passthrough of Alder Lake-N to a Linux guest work for media? (First experiment.)
- Can the dev VM storage take snapshots? (LVM-thin yes, plain LVM no.)
- Manual coverage: Tiger Lake register volume is public. The Media Engines volumes found are
  for DG1 and Lakefield, the nearest Gen12 parts. Check whether Alder Lake volumes exist.
- Does any Gen12 decode path need HuC firmware? Not expected for H.264. Unknown for AV1.
- Power benefit: unmeasured.
- Licence of the new Rust project: undecided.
- GPU hangs: the kernel normally resets the video engine. A full lockup needs `qm reset`,
  rarely a host reboot.

## 7. Fallback: SR-IOV (prepared, not run)

If passthrough fails: the community `i915-sriov-dkms` release `2026.11.05` supports kernels
6.18–7.3. Host packages: `build-essential dkms sysfsutils proxmox-headers-$(uname -r)`.
The `.deb` SHA-256 is `7f1f5c199e3c726cbd653983994c700079d87d99444ad6bd33214be32f11e3ed`.

- Host command line: `intel_iommu=on i915.enable_guc=3 i915.max_vfs=2 module_blacklist=xe`.
- `/etc/sysfs.conf`: `devices/pci0000:00/0000:00:02.0/sriov_numvfs = 2`.
- Pin the kernel: `proxmox-boot-tool kernel pin`. Reboot.
- The guest needs the same module.

Recovery: at the GRUB menu add `module_blacklist=i915,xe`. Then restore `/etc/default/grub.bak`
and run `dpkg -P i915-sriov-dkms`.

## 8. References

- Intel graphics manuals:
  [Tiger Lake index](https://www.intel.com/content/www/us/en/docs/graphics-for-linux/developer-reference/1-0/tiger-lake.html),
  [DG1 Media Engines](https://www.x.org/docs/intel/DG1/intel-gfx-prm-osrc-dg1-vol11-mediaengines.pdf),
  [Lakefield Media Engines](https://www.x.org/docs/intel/LKF/intel-gfx-prm-osrc-lkf-vol11-mediaengines.pdf),
  [Kaby Lake Media VDBOX](https://www.x.org/docs/intel/KBL/intel-gfx-prm-osrc-kbl-vol08-media_vdbox.pdf)
- [intel-media-driver (iHD)](https://github.com/intel/media-driver): reference implementation
- [cros-codecs](https://lib.rs/crates/cros-codecs) and [cros-libva](https://docs.rs/crate/cros-libva/latest/source/README.md): Rust parsers and safe libva wrapper
- [Linux xe driver documentation](https://docs.kernel.org/gpu/xe/)
- [i915-sriov-dkms](https://github.com/strongtz/i915-sriov-dkms) and its [Proxmox host guide](https://github.com/strongtz/i915-sriov-dkms/blob/master/docs/install-pve-host.md)
- GVT-g status: [ArchWiki](https://wiki.archlinux.org/title/Intel_GVT-g), [Proxmox forum](https://forum.proxmox.com/threads/status-of-mediated-devices-gvt-g.182937/post-849625)
- Xe SR-IOV status: [LKML report](https://lkml.indiana.edu/hypermail/linux/kernel/2506.3/09825.html)
