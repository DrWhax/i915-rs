// SPDX-License-Identifier: MIT

//! GuC and HuC firmware loading and authentication for Alder Lake-N (Gen12).
//!
//! Engines remain in execlists mode (`GUC_CTL_DISABLE_SCHEDULER`): GuC is
//! booted solely to authenticate HuC so user space can run HuC bitrate control
//! batches on the video engine.

use kernel::{
    device::{
        Bound,
        Device, //
    },
    dma::Coherent,
    firmware::Firmware,
    io::{
        io_read,
        io_write,
        poll::read_poll_timeout,
        Io, //
    },
    pci,
    prelude::*,
    time::Delta, //
};

use crate::{
    engine::Bar0,
    regs::*, //
};

/// Base GGTT address for firmware, ADS, log and CTB objects (well above the
/// 2 MiB WOPCM and well below `GUC_GGTT_TOP` = 0xfee0_0000).
const UC_GGTT_BASE: u32 = 0x8100_0000;
const CHUNK_PAGES: usize = 64; // 256 KiB per coherent DMA allocation

/// CSS header size in bytes (`struct uc_css_header`).
const CSS_HEADER_BYTES: usize = 128;
const RSA_KEY_BYTES: usize = 256;
const RSA_KEY_DWORDS: usize = RSA_KEY_BYTES / 4;

// WOPCM geometry for Gen12 (Alder Lake-N).
const WOPCM_SIZE: u32 = 2 << 20;
const WOPCM_HW_CTX_RESERVED: u32 = 36 << 10;
const WOPCM_HUC_RESERVED: u32 = 16 << 10;
const GUC_WOPCM_RESERVED: u32 = 16 << 10;
const GUC_WOPCM_STACK_RESERVED: u32 = 8 << 10;
const GUC_WOPCM_OFFSET_ALIGN: u32 = 16 << 10;
const GUC_WOPCM_OFFSET_MASK: u32 = 0xffff_c000;
const GUC_WOPCM_OFFSET_VALID: u32 = 1 << 0;
const HUC_LOADING_AGENT_GUC: u32 = 1 << 1;
const GUC_WOPCM_SIZE_MASK: u32 = 0xffff_f000;
const GUC_WOPCM_SIZE_LOCKED: u32 = 1 << 0;

// GuC / HuC MMIO registers.
const GUC_STATUS: usize = 0xc000;
const GUC_WOPCM_SIZE: usize = 0xc050;
const GUC_SHIM_CONTROL: usize = 0xc064;
const SOFT_SCRATCH_BASE: usize = 0xc180;
const UOS_RSA_SCRATCH_BASE: usize = 0xc200;
const DMA_ADDR_0_LOW: usize = 0xc300;
const DMA_ADDR_0_HIGH: usize = 0xc304;
const DMA_ADDR_1_LOW: usize = 0xc308;
const DMA_ADDR_1_HIGH: usize = 0xc30c;
const DMA_COPY_SIZE: usize = 0xc310;
const DMA_CTRL: usize = 0xc314;
const DMA_GUC_WOPCM_OFFSET: usize = 0xc340;
const GEN11_HUC_KERNEL_LOAD_INFO: usize = 0xc1dc;
const GEN9_GT_PM_CONFIG: usize = 0x13816c;
const GEN12_DIST_DBS_POPULATED: usize = 0x0d08;
const GEN11_GUC_HOST_INTERRUPT: usize = 0x1901f0;
const GEN11_SOFT_SCRATCH_BASE: usize = 0x190240;

const DMA_ADDRESS_SPACE_WOPCM: u32 = 7 << 16;
const DMA_START: u32 = 1 << 0;
const DMA_UOS_MOVE: u32 = 1 << 4;
const DMA_HUC_UKERNEL: u32 = 1 << 9;
const HUC_LOAD_SUCCESSFUL: u32 = 1 << 0;
const GRDOM_GUC: u32 = 1 << 3;

// GuC boot status (GUC_STATUS bits 15:8 = UKernel, bits 7:1 = BootROM).
const GS_MIA_IN_RESET: u32 = 1 << 0;
const GS_UKERNEL_READY: u32 = 0xf0;

// GuC boot parameter bits (written to SOFT_SCRATCH(1..)).
const GUC_LOG_VALID: u32 = 1 << 0;
const GUC_LOG_NOTIFY_ON_HALF_FULL: u32 = 1 << 1;
const GUC_LOG_CAPTURE_ALLOC_UNITS: u32 = 1 << 2;
const GUC_LOG_CRASH_SHIFT: u32 = 4;
const GUC_LOG_DEBUG_SHIFT: u32 = 6;
const GUC_LOG_CAPTURE_SHIFT: u32 = 10;
const GUC_WA_PRE_PARSER: u32 = 1 << 14;
const GUC_WA_POLLCS: u32 = 1 << 18;
const GUC_WA_ENABLE_TSC_CHECK_ON_RC6: u32 = 1 << 22;
const GUC_CTL_DISABLE_SCHEDULER: u32 = 1 << 14;
const GUC_LOG_DISABLED: u32 = 1 << 6;

// GuC log buffer sizes (matching i915 defaults: 1 state page + 8K crash + 64K debug + 1M capture).
const LOG_CRASH_PAGES: usize = 2; // 8 KiB -> count = 1
const LOG_DEBUG_PAGES: usize = 16; // 64 KiB -> count = 15
const LOG_CAPTURE_PAGES: usize = 256; // 1 MiB -> count = 0 with ALLOC_UNITS
const LOG_TOTAL_PAGES: usize = 1 + LOG_CRASH_PAGES + LOG_DEBUG_PAGES + LOG_CAPTURE_PAGES;

// GuC CTB layout (4 pages = 16 KiB).
const CTB_TOTAL_PAGES: usize = 4;
const CTB_H2G_DESC_OFF: u32 = 0;
const CTB_G2H_DESC_OFF: u32 = 2048;
const CTB_H2G_BUF_OFF: u32 = 4096;
const CTB_H2G_BUF_SIZE: u32 = 4096;
const CTB_G2H_BUF_OFF: u32 = 8192;
const CTB_G2H_BUF_SIZE: u32 = 8192;

// HXG message header fields.
const HXG_ORIGIN_GUC: u32 = 1 << 31;
const HXG_TYPE_MASK: u32 = 0x7 << 28;
const HXG_TYPE_BUSY: u32 = 3 << 28;
const HXG_TYPE_RETRY: u32 = 5 << 28;
const HXG_TYPE_SUCCESS: u32 = 7 << 28;

// GuC actions & self-config KLVs.
const ACTION_SELF_CFG: u32 = 0x0508;
const ACTION_AUTH_HUC: u32 = 0x4000;
const ACTION_CONTROL_CTB: u32 = 0x4509;
const KLV_H2G_CTB_ADDR: u16 = 0x0902;
const KLV_H2G_CTB_DESC_ADDR: u16 = 0x0903;
const KLV_H2G_CTB_SIZE: u16 = 0x0904;
const KLV_G2H_CTB_ADDR: u16 = 0x0905;
const KLV_G2H_CTB_DESC_ADDR: u16 = 0x0906;
const KLV_G2H_CTB_SIZE: u16 = 0x0907;

// ADS byte offsets (matching `struct __guc_ads_blob` in i915's intel_guc_ads.c).
const ADS_OFF_SCHED_POLICIES: usize = 4100;
const ADS_OFF_GT_SYSINFO: usize = 4104;
const ADS_OFF_GOLDEN_LRCA: usize = 4116;
const ADS_OFF_ENG_STATE_SIZE: usize = 4180;
const ADS_OFF_PRIVATE_DATA: usize = 4244;
const ADS_OFF_CAPTURE_INST: usize = 4252;
const ADS_OFF_CAPTURE_CLASS: usize = 4380;
const ADS_OFF_CAPTURE_GLOBAL: usize = 4508;
const ADS_BLOB_POLICIES: usize = 4572;
const ADS_BLOB_SYSINFO: usize = 4668;
const ADS_NULL_CAPTURE_OFF: usize = 0x6000;
const ADS_GOLDEN_OFF: usize = 0x7000;
// Reserved golden context slots for RCS0 (15 pages), VCS0 (8 pages), VECS0 (8 pages).
const ADS_GOLDEN_PAGES: usize = RENDER_CONTEXT_PAGES + CONTEXT_PAGES + CONTEXT_PAGES;
const ADS_PRIVATE_DATA_OFF: usize = ADS_GOLDEN_OFF + ADS_GOLDEN_PAGES * PAGE;

/// A contiguous GGTT region backed by chunked coherent DMA allocations (each
/// chunk at most 256 KiB so `dma_alloc_coherent` stays well below max order).
struct GgttPages {
    chunks: KVec<Coherent<[u32]>>,
    ggtt: u32,
}

impl GgttPages {
    fn new(dev: &Device<Bound>, pages: usize, ggtt: u32) -> Result<Self> {
        let mut chunks = KVec::new();
        let mut left = pages;
        while left > 0 {
            let take = left.min(CHUNK_PAGES);
            let mem = Coherent::<u32>::zeroed_slice(dev, take * PAGE / 4, GFP_KERNEL)?;
            chunks.push(mem, GFP_KERNEL)?;
            left -= take;
        }
        Ok(Self { chunks, ggtt })
    }

    fn bind(&self, bar: &Bar0<'_>) -> Result {
        let mut page_idx = (self.ggtt >> 12) as usize;
        for chunk in &self.chunks {
            let chunk_pages = chunk.len() / (PAGE / 4);
            let base = chunk.dma_address();
            for p in 0..chunk_pages {
                let pte = (base + (p * PAGE) as u64) | 1;
                bar.try_write64(pte, GGTT_PTES + page_idx * 8)?;
                page_idx += 1;
            }
        }
        Ok(())
    }

    fn write_u32(&self, byte_offset: usize, value: u32) -> Result {
        let word = byte_offset / 4;
        let chunk_words = CHUNK_PAGES * (PAGE / 4);
        let ci = word / chunk_words;
        let wi = word % chunk_words;
        let chunk = self.chunks.get(ci).ok_or(EINVAL)?;
        io_write!(chunk, [try: wi], value);
        Ok(())
    }

    fn write_bytes(&self, byte_offset: usize, data: &[u8]) -> Result {
        let mut off = byte_offset;
        let mut rest = data;
        while rest.len() >= 4 {
            let w = u32::from_le_bytes([rest[0], rest[1], rest[2], rest[3]]);
            self.write_u32(off, w)?;
            off += 4;
            rest = &rest[4..];
        }
        if !rest.is_empty() {
            let mut tail = [0u8; 4];
            tail[..rest.len()].copy_from_slice(rest);
            self.write_u32(off, u32::from_le_bytes(tail))?;
        }
        Ok(())
    }

    fn zero_range(&self, byte_offset: usize, len: usize) -> Result {
        let mut off = byte_offset;
        let end = byte_offset + len;
        while off < end {
            self.write_u32(off, 0)?;
            off += 4;
        }
        Ok(())
    }
}

struct ParsedFw {
    version: (u8, u8, u8),
    upload_size: u32,
    rsa_offset: usize,
    private_data_size: u32,
}

fn parse_css(data: &[u8]) -> Result<ParsedFw> {
    if data.len() < CSS_HEADER_BYTES {
        return Err(EINVAL);
    }
    let u32_at = |off: usize| -> u32 {
        u32::from_le_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
    };
    let header_dw = u32_at(4) as usize;
    let size_dw = u32_at(24) as usize;
    let key_dw = u32_at(28) as usize;
    let mod_dw = u32_at(32) as usize;
    let exp_dw = u32_at(36) as usize;
    let sw = u32_at(64);
    let private_data_size = u32_at(120);

    if key_dw != RSA_KEY_DWORDS || size_dw <= header_dw {
        return Err(EINVAL);
    }
    let ucode_size = (size_dw - header_dw) * 4;
    let upload_size = CSS_HEADER_BYTES + ucode_size;
    let non_rsa_hdr_dw = header_dw.checked_sub(key_dw + mod_dw + exp_dw).ok_or(EINVAL)?;
    let rsa_offset = non_rsa_hdr_dw * 4 + ucode_size;
    if upload_size > data.len() || rsa_offset + RSA_KEY_BYTES > data.len() {
        return Err(EINVAL);
    }
    Ok(ParsedFw {
        version: (((sw >> 16) & 0xff) as u8, ((sw >> 8) & 0xff) as u8, (sw & 0xff) as u8),
        upload_size: upload_size as u32,
        rsa_offset,
        private_data_size,
    })
}

/// Loaded GuC and HuC firmware images and GGTT buffers, kept across suspend/resume.
pub(crate) struct Uc {
    huc_fw: GgttPages,
    huc_rsa: GgttPages,
    huc_upload_size: u32,
    huc_version: (u8, u8, u8),
    guc_fw: GgttPages,
    guc_rsa: [u32; RSA_KEY_DWORDS],
    guc_upload_size: u32,
    guc_version: (u8, u8, u8),
    guc_log: GgttPages,
    guc_ctb: GgttPages,
    guc_ads: GgttPages,
    ads_private_size: usize,
    huc_authenticated: bool,
}

impl Uc {
    /// Requests the Alder Lake-N GuC and HuC firmware blobs and allocates
    /// their GGTT backing pages. Returns `Ok(None)` if firmware files are not
    /// installed so the driver can still run without HuC.
    pub(crate) fn new(pdev: &pci::Device<Bound>) -> Result<Option<Self>> {
        let dev = pdev.as_ref();
        let guc_blob = match Firmware::request_nowarn(c"i915/adlp_guc_70.bin", dev) {
            Ok(fw) => fw,
            Err(_) => {
                dev_info!(pdev, "GuC firmware i915/adlp_guc_70.bin not found; HuC disabled\n");
                return Ok(None);
            }
        };
        let huc_blob = match Firmware::request_nowarn(c"i915/tgl_huc.bin", dev) {
            Ok(fw) => fw,
            Err(_) => {
                dev_info!(pdev, "HuC firmware i915/tgl_huc.bin not found; HuC disabled\n");
                return Ok(None);
            }
        };

        let guc_meta = parse_css(guc_blob.data())?;
        let huc_meta = parse_css(huc_blob.data())?;

        let mut cursor = UC_GGTT_BASE;
        let mut alloc = |pages: usize| -> Result<GgttPages> {
            let ggtt = cursor;
            cursor = cursor.checked_add((pages * PAGE) as u32).ok_or(ENOMEM)?;
            GgttPages::new(dev, pages, ggtt)
        };

        let huc_pages = huc_blob.size().div_ceil(PAGE);
        let huc_fw = alloc(huc_pages)?;
        huc_fw.write_bytes(0, huc_blob.data())?;

        let huc_rsa = alloc(1)?;
        huc_rsa.write_bytes(0, &huc_blob.data()[huc_meta.rsa_offset..huc_meta.rsa_offset + RSA_KEY_BYTES])?;

        let guc_pages = guc_blob.size().div_ceil(PAGE);
        let guc_fw = alloc(guc_pages)?;
        guc_fw.write_bytes(0, guc_blob.data())?;

        let mut guc_rsa = [0u32; RSA_KEY_DWORDS];
        let rsa_bytes = &guc_blob.data()[guc_meta.rsa_offset..guc_meta.rsa_offset + RSA_KEY_BYTES];
        for (i, slot) in guc_rsa.iter_mut().enumerate() {
            let o = i * 4;
            *slot = u32::from_le_bytes([rsa_bytes[o], rsa_bytes[o + 1], rsa_bytes[o + 2], rsa_bytes[o + 3]]);
        }

        let guc_log = alloc(LOG_TOTAL_PAGES)?;
        let guc_ctb = alloc(CTB_TOTAL_PAGES)?;

        let ads_private_size = (guc_meta.private_data_size as usize).next_multiple_of(PAGE);
        let ads_total_pages = (ADS_PRIVATE_DATA_OFF + ads_private_size) / PAGE;
        let guc_ads = alloc(ads_total_pages)?;

        Ok(Some(Self {
            huc_fw,
            huc_rsa,
            huc_upload_size: huc_meta.upload_size,
            huc_version: huc_meta.version,
            guc_fw,
            guc_rsa,
            guc_upload_size: guc_meta.upload_size,
            guc_version: guc_meta.version,
            guc_log,
            guc_ctb,
            guc_ads,
            ads_private_size,
            huc_authenticated: false,
        }))
    }

    pub(crate) fn huc_authenticated(&self) -> bool {
        self.huc_authenticated
    }

    /// Binds all firmware/ADS/CTB pages into the global GTT, configures WOPCM,
    /// loads HuC and GuC, enables CTB and authenticates HuC. Called with GT
    /// forcewake held during `Engine::start()`.
    pub(crate) fn load(&mut self, pdev: &pci::Device<Bound>, bar: &Bar0<'_>) -> Result {
        self.huc_authenticated = false;

        self.huc_fw.bind(bar)?;
        self.huc_rsa.bind(bar)?;
        self.guc_fw.bind(bar)?;
        self.guc_log.bind(bar)?;
        self.guc_ctb.bind(bar)?;
        self.guc_ads.bind(bar)?;
        bar.try_write32(1, GFX_FLSH_CNTL)?;
        let _ = bar.try_read32(GFX_FLSH_CNTL)?;

        self.init_wopcm(pdev, bar)?;
        self.init_ads(bar)?;

        // Reset GuC before loading.
        bar.try_write32(GRDOM_GUC, GDRST)?;
        read_poll_timeout(|| bar.try_read32(GDRST), |v| v & GRDOM_GUC == 0, Delta::from_micros(10), Delta::from_millis(50))?;
        let status = bar.try_read32(GUC_STATUS)?;
        if status & GS_MIA_IN_RESET == 0 {
            dev_warn!(pdev, "GuC MIA not in reset after GRDOM_GUC (status={:#x})\n", status);
        }

        // 1. Upload HuC into WOPCM (must precede GuC).
        self.dma_xfer(bar, self.huc_fw.ggtt, 0, self.huc_upload_size, DMA_HUC_UKERNEL)?;

        // 2. Write GuC boot parameters and RSA signature, then upload & boot GuC.
        self.write_guc_params(pdev, bar)?;
        bar.try_write32(0x8607, GUC_SHIM_CONTROL)?;
        bar.try_write32(1, GEN9_GT_PM_CONFIG)?;
        for (i, &w) in self.guc_rsa.iter().enumerate() {
            bar.try_write32(w, UOS_RSA_SCRATCH_BASE + i * 4)?;
        }
        self.dma_xfer(bar, self.guc_fw.ggtt, 0x2000, self.guc_upload_size, DMA_UOS_MOVE)?;

        // 3. Wait for GuC ukernel to report READY.
        let ready = read_poll_timeout(
            || bar.try_read32(GUC_STATUS),
            |v| ((v >> 8) & 0xff) == GS_UKERNEL_READY,
            Delta::from_millis(1),
            Delta::from_millis(2_000),
        );
        if ready.is_err() {
            let st = bar.try_read32(GUC_STATUS).unwrap_or(0);
            let eip = bar.try_read32(SOFT_SCRATCH_BASE + 13 * 4).unwrap_or(0);
            dev_err!(
                pdev,
                "GuC boot failed: GUC_STATUS={:#x} (bootrom={:#x} ukernel={:#x} auth={:#x}) EIP={:#x}\n",
                st,
                (st >> 1) & 0x7f,
                (st >> 8) & 0xff,
                (st >> 30) & 0x3,
                eip
            );
            return Err(ENXIO);
        }

        // 4. Register CTB buffers via MMIO and enable CTB.
        self.enable_ctb(bar)?;

        // 5. Ask GuC over H2G CTB to authenticate HuC.
        self.auth_huc(bar)?;

        // 6. Wait for hardware to report HuC verified.
        let verified = read_poll_timeout(
            || bar.try_read32(GEN11_HUC_KERNEL_LOAD_INFO),
            |v| v & HUC_LOAD_SUCCESSFUL != 0,
            Delta::from_millis(1),
            Delta::from_millis(1_000),
        );
        if verified.is_err() {
            let hst = bar.try_read32(GEN11_HUC_KERNEL_LOAD_INFO).unwrap_or(0);
            dev_err!(pdev, "HuC authentication timed out: HUC_KERNEL_LOAD_INFO={:#x}\n", hst);
            return Err(ETIMEDOUT);
        }

        self.huc_authenticated = true;
        dev_info!(
            pdev,
            "GuC {}.{}.{} and HuC {}.{}.{} authenticated\n",
            self.guc_version.0,
            self.guc_version.1,
            self.guc_version.2,
            self.huc_version.0,
            self.huc_version.1,
            self.huc_version.2
        );
        Ok(())
    }

    fn init_wopcm(&self, pdev: &pci::Device<Bound>, bar: &Bar0<'_>) -> Result {
        let reg_size = bar.try_read32(GUC_WOPCM_SIZE)?;
        let reg_off = bar.try_read32(DMA_GUC_WOPCM_OFFSET)?;
        if (reg_size & GUC_WOPCM_SIZE_LOCKED) != 0 && (reg_off & GUC_WOPCM_OFFSET_VALID) != 0 {
            let base = reg_off & GUC_WOPCM_OFFSET_MASK;
            let size = reg_size & GUC_WOPCM_SIZE_MASK;
            if base < self.huc_upload_size + WOPCM_HUC_RESERVED
                || size < self.guc_upload_size + GUC_WOPCM_RESERVED + GUC_WOPCM_STACK_RESERVED
                || (reg_off & HUC_LOADING_AGENT_GUC) == 0
            {
                dev_err!(
                    pdev,
                    "locked WOPCM incompatible: offset={:#x} size={:#x}\n",
                    reg_off,
                    reg_size
                );
                return Err(E2BIG);
            }
            return Ok(());
        }

        let base = (self.huc_upload_size + WOPCM_HUC_RESERVED).next_multiple_of(GUC_WOPCM_OFFSET_ALIGN);
        let size = (WOPCM_SIZE - WOPCM_HW_CTX_RESERVED - base) & GUC_WOPCM_SIZE_MASK;
        if size < self.guc_upload_size + GUC_WOPCM_RESERVED + GUC_WOPCM_STACK_RESERVED {
            return Err(E2BIG);
        }

        bar.try_write32(size, GUC_WOPCM_SIZE)?;
        let got_size = bar.try_read32(GUC_WOPCM_SIZE)?;
        if (got_size & (GUC_WOPCM_SIZE_MASK | GUC_WOPCM_SIZE_LOCKED)) != (size | GUC_WOPCM_SIZE_LOCKED) {
            dev_err!(pdev, "failed to lock GUC_WOPCM_SIZE: wrote {:#x}, got {:#x}\n", size, got_size);
            return Err(EIO);
        }

        let off_val = base | HUC_LOADING_AGENT_GUC;
        bar.try_write32(off_val, DMA_GUC_WOPCM_OFFSET)?;
        let got_off = bar.try_read32(DMA_GUC_WOPCM_OFFSET)?;
        if (got_off & (GUC_WOPCM_OFFSET_MASK | HUC_LOADING_AGENT_GUC | GUC_WOPCM_OFFSET_VALID))
            != (off_val | GUC_WOPCM_OFFSET_VALID)
        {
            dev_err!(pdev, "failed to lock DMA_GUC_WOPCM_OFFSET: wrote {:#x}, got {:#x}\n", off_val, got_off);
            return Err(EIO);
        }
        Ok(())
    }

    fn init_ads(&self, bar: &Bar0<'_>) -> Result {
        // Clear header pages and private data (must be zeroed on every GuC boot).
        self.guc_ads.zero_range(0, ADS_NULL_CAPTURE_OFF + PAGE)?;
        self.guc_ads.zero_range(ADS_PRIVATE_DATA_OFF, self.ads_private_size)?;

        let base = self.guc_ads.ggtt;

        // `guc_policies` at ADS_BLOB_POLICIES (offset 4572):
        //   +0..64: submission_queue_depth[16] = 0
        //   +64: dpc_promote_time = 500_000
        //   +68: is_valid = 1
        //   +72: max_num_work_items = 15
        //   +76: global_flags = 0
        self.guc_ads.write_u32(ADS_BLOB_POLICIES + 64, 500_000)?;
        self.guc_ads.write_u32(ADS_BLOB_POLICIES + 68, 1)?;
        self.guc_ads.write_u32(ADS_BLOB_POLICIES + 72, 15)?;

        // `guc_gt_system_info` at ADS_BLOB_SYSINFO (offset 4668):
        //   +0..512: mapping_table[16][32] = 32 (invalid), then [0][0]=0, [1][0]=0, [2][0]=0
        for i in 0..128 {
            self.guc_ads.write_u32(ADS_BLOB_SYSINFO + i * 4, 0x2020_2020)?;
        }
        // Class 0 (RCS0) instance 0, class 1 (VCS0) instance 0, class 2 (VECS0) instance 0.
        for guc_class in 0..3usize {
            self.guc_ads.write_u32(ADS_BLOB_SYSINFO + guc_class * 32, 0x2020_2000)?;
        }
        //   +512..576: engine_enabled_masks[16]
        for guc_class in 0..3usize {
            self.guc_ads.write_u32(ADS_BLOB_SYSINFO + 512 + guc_class * 4, 1)?;
        }
        //   +576..640: generic_gt_sysinfo[16]
        let distdb = bar.try_read32(GEN12_DIST_DBS_POPULATED)?;
        let dbs_per_sqidi = ((distdb >> 16) & 0xff) + 1;
        self.guc_ads.write_u32(ADS_BLOB_SYSINFO + 576, 1)?; // SLICE_ENABLED
        self.guc_ads.write_u32(ADS_BLOB_SYSINFO + 580, 1)?; // VDBOX_SFC_SUPPORT_MASK
        self.guc_ads.write_u32(ADS_BLOB_SYSINFO + 584, dbs_per_sqidi)?;

        // `guc_ads` pointers.
        self.guc_ads.write_u32(ADS_OFF_SCHED_POLICIES, base + ADS_BLOB_POLICIES as u32)?;
        self.guc_ads.write_u32(ADS_OFF_GT_SYSINFO, base + ADS_BLOB_SYSINFO as u32)?;
        self.guc_ads.write_u32(ADS_OFF_PRIVATE_DATA, base + ADS_PRIVATE_DATA_OFF as u32)?;

        // Valid GGTT slots for golden contexts of our three enabled classes.
        let mut golden = base + ADS_GOLDEN_OFF as u32;
        for (guc_class, ctx_pages) in [(0usize, RENDER_CONTEXT_PAGES), (1, CONTEXT_PAGES), (2, CONTEXT_PAGES)] {
            self.guc_ads.write_u32(ADS_OFF_GOLDEN_LRCA + guc_class * 4, golden)?;
            // Engine state follows the 1-page PPHWSP and 1-page LR context.
            self.guc_ads.write_u32(ADS_OFF_ENG_STATE_SIZE + guc_class * 4, ((ctx_pages - 2) * PAGE) as u32)?;
            golden += (ctx_pages * PAGE) as u32;
        }

        // Point every error-capture list to the zeroed null capture header page.
        let null_cap = base + ADS_NULL_CAPTURE_OFF as u32;
        for i in 0..32usize {
            self.guc_ads.write_u32(ADS_OFF_CAPTURE_INST + i * 4, null_cap)?;
            self.guc_ads.write_u32(ADS_OFF_CAPTURE_CLASS + i * 4, null_cap)?;
        }
        for i in 0..2usize {
            self.guc_ads.write_u32(ADS_OFF_CAPTURE_GLOBAL + i * 4, null_cap)?;
        }
        Ok(())
    }

    fn write_guc_params(&self, pdev: &pci::Device<Bound>, bar: &Bar0<'_>) -> Result {
        let log_params = GUC_LOG_VALID
            | GUC_LOG_NOTIFY_ON_HALF_FULL
            | GUC_LOG_CAPTURE_ALLOC_UNITS
            | ((LOG_CRASH_PAGES as u32 - 1) << GUC_LOG_CRASH_SHIFT)
            | ((LOG_DEBUG_PAGES as u32 - 1) << GUC_LOG_DEBUG_SHIFT)
            | (0 << GUC_LOG_CAPTURE_SHIFT)
            | self.guc_log.ggtt;
        let wa = GUC_WA_POLLCS | GUC_WA_PRE_PARSER | GUC_WA_ENABLE_TSC_CHECK_ON_RC6;
        let feature = GUC_CTL_DISABLE_SCHEDULER;
        let debug = GUC_LOG_DISABLED;
        let ads = (self.guc_ads.ggtt >> 12) << 1;
        let devid = ((pdev.device_id() as u32) << 16) | (pdev.revision_id() as u32);

        let params = [log_params, wa, feature, debug, ads, devid];
        bar.try_write32(0, SOFT_SCRATCH_BASE)?;
        for i in 0..15 {
            let val = params.get(i).copied().unwrap_or(0);
            bar.try_write32(val, SOFT_SCRATCH_BASE + (1 + i) * 4)?;
        }
        Ok(())
    }

    fn dma_xfer(&self, bar: &Bar0<'_>, src_ggtt: u32, dst_wopcm: u32, size: u32, flags: u32) -> Result {
        bar.try_write32(src_ggtt, DMA_ADDR_0_LOW)?;
        bar.try_write32(0, DMA_ADDR_0_HIGH)?;
        bar.try_write32(dst_wopcm, DMA_ADDR_1_LOW)?;
        bar.try_write32(DMA_ADDRESS_SPACE_WOPCM, DMA_ADDR_1_HIGH)?;
        bar.try_write32(size, DMA_COPY_SIZE)?;
        bar.try_write32(masked_enable(flags | DMA_START), DMA_CTRL)?;
        let res = read_poll_timeout(
            || bar.try_read32(DMA_CTRL),
            |v| v & DMA_START == 0,
            Delta::from_micros(50),
            Delta::from_millis(100),
        );
        let _ = bar.try_write32(masked_disable(flags), DMA_CTRL);
        res.map(|_| ())
    }

    /// Sends one HXG request over Gen11+ MMIO scratch registers and waits for GuC's reply.
    fn send_mmio(&self, bar: &Bar0<'_>, request: &[u32]) -> Result<u32> {
        for _retry in 0..10 {
            for (i, &w) in request.iter().enumerate() {
                bar.try_write32(w, GEN11_SOFT_SCRATCH_BASE + i * 4)?;
            }
            let _ = bar.try_read32(GEN11_SOFT_SCRATCH_BASE + (request.len() - 1) * 4)?;
            bar.try_write32(1, GEN11_GUC_HOST_INTERRUPT)?;

            let mut header = read_poll_timeout(
                || bar.try_read32(GEN11_SOFT_SCRATCH_BASE),
                |v| v & HXG_ORIGIN_GUC != 0,
                Delta::from_micros(20),
                Delta::from_millis(50),
            )?;

            if (header & HXG_TYPE_MASK) == HXG_TYPE_BUSY {
                header = read_poll_timeout(
                    || bar.try_read32(GEN11_SOFT_SCRATCH_BASE),
                    |v| (v & HXG_ORIGIN_GUC) == 0 || (v & HXG_TYPE_MASK) != HXG_TYPE_BUSY,
                    Delta::from_millis(1),
                    Delta::from_millis(1_000),
                )?;
                if header & HXG_ORIGIN_GUC == 0 {
                    return Err(EPROTO);
                }
            }
            if (header & HXG_TYPE_MASK) == HXG_TYPE_RETRY {
                continue;
            }
            if (header & HXG_TYPE_MASK) != HXG_TYPE_SUCCESS {
                return Err(ENXIO);
            }
            return Ok(header & 0x0fff_ffff);
        }
        Err(ETIMEDOUT)
    }

    fn self_cfg(&self, bar: &Bar0<'_>, key: u16, len: u16, value: u64) -> Result {
        let req = [
            ACTION_SELF_CFG,
            ((key as u32) << 16) | (len as u32),
            value as u32,
            (value >> 32) as u32,
        ];
        let parsed = self.send_mmio(bar, &req[..2 + len as usize])?;
        if parsed != 1 {
            return Err(EPROTO);
        }
        Ok(())
    }

    fn enable_ctb(&self, bar: &Bar0<'_>) -> Result {
        self.guc_ctb.zero_range(0, CTB_TOTAL_PAGES * PAGE)?;
        let base = self.guc_ctb.ggtt as u64;

        // Register G2H (receive) first, then H2G (send), then enable CTB.
        self.self_cfg(bar, KLV_G2H_CTB_DESC_ADDR, 2, base + CTB_G2H_DESC_OFF as u64)?;
        self.self_cfg(bar, KLV_G2H_CTB_ADDR, 2, base + CTB_G2H_BUF_OFF as u64)?;
        self.self_cfg(bar, KLV_G2H_CTB_SIZE, 1, CTB_G2H_BUF_SIZE as u64)?;

        self.self_cfg(bar, KLV_H2G_CTB_DESC_ADDR, 2, base + CTB_H2G_DESC_OFF as u64)?;
        self.self_cfg(bar, KLV_H2G_CTB_ADDR, 2, base + CTB_H2G_BUF_OFF as u64)?;
        self.self_cfg(bar, KLV_H2G_CTB_SIZE, 1, CTB_H2G_BUF_SIZE as u64)?;

        let _ = self.send_mmio(bar, &[ACTION_CONTROL_CTB, 1])?;
        Ok(())
    }

    fn auth_huc(&self, bar: &Bar0<'_>) -> Result {
        // Write one H2G CTB HXG message:
        //   dw0: CTB header (fence = 1, format = HXG (0), num_dwords = 2)
        //   dw1: HXG request header (origin = HOST (0), type = REQUEST (0), action = AUTH_HUC)
        //   dw2: HuC RSA signature GGTT address
        let off = CTB_H2G_BUF_OFF as usize;
        self.guc_ctb.write_u32(off, (1 << 16) | 2)?;
        self.guc_ctb.write_u32(off + 4, ACTION_AUTH_HUC)?;
        self.guc_ctb.write_u32(off + 8, self.huc_rsa.ggtt)?;
        // Advance H2G descriptor tail (word 1 of `guc_ct_buffer_desc`) to 3 dwords.
        self.guc_ctb.write_u32(CTB_H2G_DESC_OFF as usize + 4, 3)?;
        // Posting read + notify GuC.
        let _ = io_read!(self.guc_ctb.chunks[0], [try: 1]);
        bar.try_write32(1, GEN11_GUC_HOST_INTERRUPT)?;
        Ok(())
    }
}
