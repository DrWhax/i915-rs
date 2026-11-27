//! VP9 Profile 0 (8-bit 4:2:0) hardware encoding on Gen12 VDEnc + HCP + HuC.
//!
//! Gen12 VP9 low-power encoding uses Intel HuC firmware `0xd` (`VP9_PROB_UPDATE`)
//! to adapt entropy probabilities and generate the VP9 compressed frame header
//! between Pass 0 (motion search + initial PAK) and Pass 1 (re-PAK with adapted
//! probabilities). In CBR/VBR mode, HuC `0xb` (`VP9_BRC_INIT`) and `0xc`
//! (`VP9_BRC_UPDATE`) adjust the per-frame quantiser and loop-filter parameters
//! to hit the target bitrate.

use crate::batch::Batch;
use crate::brc::{self, BrcParams, RateControl};
use crate::drm::{Bo, Context, Device, Map, Waiter};
use crate::error::{Error, Result};
use crate::surface::{Nv12Layout, TileWrite};
use crate::vp9enc_tables as tables;

const HUC_FW_VP9_BRC_INIT: u32 = 0xb;
const HUC_FW_VP9_BRC_UPDATE: u32 = 0xc;
const HUC_FW_VP9_PROB_UPDATE: u32 = 0xd;
const STREAM_BYTES_REG: u32 = 0x28e0;

const TIMEOUT_NS: i64 = 5_000_000_000;
const MFX_WAIT: u32 = 0x6800_0100;
const ROWSTORE_CACHE: u32 = 1 << 12;
const ATTR_SURFACE: u32 = 0x6;
const ATTR_BUFFER: u32 = 0xa;

pub const MIN_SIZE: u32 = 64;
pub const MAX_SIZE: u32 = 4096;

const fn header(opcode: u32, len: u32) -> u32 {
    opcode | (len - 2)
}

fn zeroed_bo(dev: &Device, size: u64) -> Result<Bo> {
    let bo = dev.create_bo(size.next_multiple_of(4096))?;
    bo.map()?.write(0, &vec![0u8; bo.size() as usize])?;
    Ok(bo)
}

/// One encoded VP9 picture's reconstructed buffers: full-size Y-tiled NV12,
/// 4x and 8x downscaled copies for VDEnc motion search, and temporal MV buffer.
pub struct Reconstruction {
    full: Bo,
    quarter: Bo,
    eighth: Bo,
    motion: Bo,
}

/// Per-frame parameters for stateless VP9 encoding (`submit_surface`).
#[derive(Clone, Debug)]
pub struct FrameSettings {
    pub key_frame: bool,
    /// Base AC quantiser index (`1..=255`).
    pub q_index: u8,
    /// Loop filter level (`0..=63`).
    pub filter_level: u8,
    /// Loop filter sharpness (`0..=7`).
    pub sharpness_level: u8,
    /// DPB refresh bitmask written into interframe headers (`0xff` refreshes all slots).
    pub refresh_frame_flags: u8,
    /// Active reference slot indices (`[last, golden, altref]`, each `0..8`).
    pub ref_frame_idx: [u8; 3],
    /// Reference sign bias flags (`[last, golden, altref]`).
    pub ref_frame_sign_bias: [bool; 3],
}

impl Default for FrameSettings {
    fn default() -> Self {
        Self {
            key_frame: true,
            q_index: 80,
            filter_level: 16,
            sharpness_level: 4,
            refresh_frame_flags: 0xff,
            ref_frame_idx: [0; 3],
            ref_frame_sign_bias: [true, false, false],
        }
    }
}

/// An encoded VP9 frame submitted to the GPU, awaiting completion.
pub struct Pending {
    output: Bo,
    status: Bo,
    // Keep per-frame transient BOs alive until the GPU finishes reading them.
    _keep: Vec<Bo>,
}

impl Pending {
    pub fn waiter(&self) -> Option<Waiter> {
        self.status.waiter()
    }
}

/// Bit-level writer for VP9 uncompressed frame headers (MSB-first).
struct BitWriter {
    bytes: Vec<u8>,
    cur: u8,
    used: u8,
}

impl BitWriter {
    fn new() -> Self {
        Self { bytes: Vec::with_capacity(32), cur: 0, used: 0 }
    }

    fn bits(&self) -> u32 {
        (self.bytes.len() as u32) * 8 + self.used as u32
    }

    fn put_bit(&mut self, bit: bool) {
        self.cur = (self.cur << 1) | (bit as u8);
        self.used += 1;
        if self.used == 8 {
            self.bytes.push(self.cur);
            self.cur = 0;
            self.used = 0;
        }
    }

    fn put_bits(&mut self, val: u32, n: u32) {
        for i in (0..n).rev() {
            self.put_bit((val >> i) & 1 != 0);
        }
    }

    fn finish(mut self) -> Vec<u8> {
        if self.used != 0 {
            self.bytes.push(self.cur << (8 - self.used));
        }
        self.bytes
    }
}

struct HeaderLayout {
    bytes: Vec<u8>,
    lf_off: u32,
    lf_ref_off: u32,
    lf_mode_off: u32,
    q_off: u32,
    tile_off: u32,
    hdr_size_off: u32,
    total_bits: u32,
}

fn tile_cols_bounds(sb64_cols: u32) -> (u32, u32) {
    let mut min_log2 = 0u32;
    while (64u32 << min_log2) < sb64_cols {
        min_log2 += 1;
    }
    let mut max_log2 = 0u32;
    while (sb64_cols >> (max_log2 + 1)) >= 4 {
        max_log2 += 1;
    }
    (min_log2, max_log2)
}

/// Builds the VP9 uncompressed frame header and records exact bit offsets for
/// `HCP_VP9_PIC_STATE` and HuC `0xd`.
fn build_uncompressed_header(width: u32, height: u32, s: &FrameSettings) -> HeaderLayout {
    let mut w = BitWriter::new();
    w.put_bits(2, 2); // frame_marker = 2
    w.put_bit(false); // profile_low_bit = 0
    w.put_bit(false); // profile_high_bit = 0
    w.put_bit(false); // show_existing_frame = 0
    w.put_bit(!s.key_frame); // frame_type (0 = KEY, 1 = INTER)
    w.put_bit(true); // show_frame = 1
    w.put_bit(false); // error_resilient_mode = 0

    if s.key_frame {
        w.put_bits(0x49, 8);
        w.put_bits(0x83, 8);
        w.put_bits(0x42, 8);
        w.put_bits(0, 3); // color_space = UNKNOWN
        w.put_bit(false); // color_range = studio
        w.put_bits(width - 1, 16);
        w.put_bits(height - 1, 16);
        w.put_bit(false); // render_and_frame_size_different = 0
    } else {
        w.put_bits(0, 2); // reset_frame_context = 0
        w.put_bits(s.refresh_frame_flags as u32, 8);
        for i in 0..3 {
            w.put_bits((s.ref_frame_idx[i] & 7) as u32, 3);
            w.put_bit(s.ref_frame_sign_bias[i]);
        }
        // frame_size_with_refs: explicit dimensions (matches iHD)
        w.put_bit(false);
        w.put_bit(false);
        w.put_bit(false);
        w.put_bits(width - 1, 16);
        w.put_bits(height - 1, 16);
        w.put_bit(false); // render_and_frame_size_different = 0
        w.put_bit(false); // allow_high_precision_mv = 0
        w.put_bit(false); // is_filter_switchable = 0
        w.put_bits(1, 2); // raw_interpolation_filter = eight-tap-smooth
    }

    w.put_bit(false); // refresh_frame_context = 0
    w.put_bit(false); // frame_parallel_decoding_mode = 0
    w.put_bits(0, 2); // frame_context_idx = 0

    let lf_off = w.bits();
    w.put_bits((s.filter_level & 0x3f) as u32, 6);
    w.put_bits((s.sharpness_level & 7) as u32, 3);
    w.put_bit(true); // loop_filter_delta_enabled = 1
    w.put_bit(true); // loop_filter_delta_update = 1

    let lf_ref_off = w.bits();
    for _ in 0..4 {
        w.put_bit(true); // update_ref_delta = 1
        w.put_bits(0, 7); // delta = 0 (6-bit mag + 1-bit sign)
    }
    let lf_mode_off = w.bits();
    for _ in 0..2 {
        w.put_bit(true); // update_mode_delta = 1
        w.put_bits(0, 7); // delta = 0
    }

    let q_off = w.bits();
    w.put_bits(s.q_index as u32, 8);
    w.put_bit(false); // delta_q_y_dc_present = 0
    w.put_bit(false); // delta_q_uv_dc_present = 0
    w.put_bit(false); // delta_q_uv_ac_present = 0
    w.put_bit(false); // segmentation_enabled = 0

    let tile_off = w.bits();
    let sb64_cols = width.div_ceil(64);
    let (min_cols, max_cols) = tile_cols_bounds(sb64_cols);
    if min_cols < max_cols {
        w.put_bit(false); // tile_cols_log2 = min_cols (single tile column for <= 4K)
    }
    w.put_bit(false); // tile_rows_log2 = 0

    let hdr_size_off = w.bits();
    w.put_bits(0, 16); // header_size_in_bytes placeholder (filled by HCP)
    let total_bits = w.bits();

    HeaderLayout {
        bytes: w.finish(),
        lf_off,
        lf_ref_off,
        lf_mode_off,
        q_off,
        tile_off,
        hdr_size_off,
        total_bits,
    }
}

/// Builds the 2nd-level batch buffer #2 (`HCP_PAK_INSERT_OBJECT` + `MI_BB_END`).
fn build_hdr_bb(hdr: &HeaderLayout) -> Vec<u8> {
    let payload_dwords = hdr.bytes.len().div_ceil(4);
    let mut words = Vec::with_capacity(2 + payload_dwords + 1);
    words.push(header(0x73a2_0000, (2 + payload_dwords) as u32));
    words.push(0x0000_0804); // LastHeader | 8 bits in last byte
    let mut padded = hdr.bytes.clone();
    padded.resize(payload_dwords * 4, 0);
    for chunk in padded.chunks_exact(4) {
        words.push(u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
    }
    words.push(0x0500_0000); // MI_BATCH_BUFFER_END
    let mut out = vec![0u8; 4096];
    for (i, w) in words.iter().enumerate() {
        out[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
    }
    out
}

/// Builds the 2nd-level batch buffer #1 (`VDENC_CMD1`, `HCP_VP9_PIC_STATE`,
/// `HCP_VP9_SEGMENT_STATE`, `VDENC_CMD2`, `MI_BB_END`).
fn build_pic_bb(
    width: u32,
    height: u32,
    s: &FrameSettings,
    prev_key_frame: bool,
    hdr: &HeaderLayout,
    pass1: bool,
    brc: Option<&BrcParams>,
) -> Vec<u8> {
    let extent = (height - 1) << 16 | (width - 1);
    let cmd1 = if s.key_frame { tables::CMD1_KEY } else { tables::CMD1_INTER };

    let mut pic = if s.key_frame { tables::PIC_STATE_KEY } else { tables::PIC_STATE_INTER };
    pic[1] = extent;
    // Update filter_level (bits 22:17) and sharpness (bits 25:23) to match the uncompressed header.
    pic[2] = (pic[2] & !((0x3f << 17) | (0x7 << 23)))
        | ((s.filter_level as u32 & 0x3f) << 17)
        | ((s.sharpness_level as u32 & 0x7) << 23);
    if !s.key_frame {
        pic[7] = extent;
        // Sign bias bits (7..=9), use_prev_in_find_mv_refs (bit 10), and last_frame_type (bit 13).
        let after_inter = !prev_key_frame;
        pic[2] = (pic[2] & !((7 << 7) | (1 << 10) | (1 << 13)))
            | ((s.ref_frame_sign_bias[0] as u32) << 7)
            | ((s.ref_frame_sign_bias[1] as u32) << 8)
            | ((s.ref_frame_sign_bias[2] as u32) << 9)
            | ((after_inter as u32) << 10)
            | ((after_inter as u32) << 13);
    }
    pic[13] = 0x0200_0000 | ((s.q_index as u32) << 16);
    pic[17] = (hdr.lf_mode_off << 16) | hdr.lf_ref_off;
    pic[18] = (hdr.lf_off << 16) | hdr.q_off;
    pic[19] = if pass1 { 0x0002_0000 } else { 0 };
    pic[32] = hdr.hdr_size_off;

    let mut cmd2 = if s.key_frame { tables::CMD2_KEY } else { tables::CMD2_INTER };
    cmd2[1] = extent;
    if pass1 {
        cmd2[7] = 0x000f_2003;
    }
    let q = s.q_index as u32;
    let q4 = q | (q << 8) | (q << 16) | (q << 24);
    cmd2[24] = q4;
    cmd2[25] = q4;
    cmd2[26] = tables::lambda_dw26(s.q_index, s.key_frame);
    cmd2[27] = q | (q << 8);
    if let Some(bp) = brc {
        cmd2[16] = 0x0f00_0000 | ((bp.max_qp as u32) << 8) | (bp.min_qp as u32);
    }

    let mut out = vec![0u8; 4096];
    let write_words = |buf: &mut [u8], off: usize, ws: &[u32]| {
        for (i, &w) in ws.iter().enumerate() {
            buf[off + i * 4..off + i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
    };
    write_words(&mut out, 0x000, &cmd1);
    write_words(&mut out, 0x07c, &pic);
    write_words(&mut out, 0x124, &tables::SEG_STATE);
    write_words(&mut out, 0x224, &cmd2);
    write_words(&mut out, 0x2f0, &[0x0500_0000]); // MI_BATCH_BUFFER_END
    out
}

/// Builds the 1280-byte HuC `0xd` (`VP9_PROB_UPDATE`) DMEM buffer.
fn build_prob_dmem(
    width: u32,
    height: u32,
    key_frame: bool,
    prev_key_frame: bool,
    hdr: &HeaderLayout,
    pass: u32,
) -> Vec<u8> {
    let mut d = vec![0u8; 1280];
    brc::put_u32(&mut d, 0x000, pass);
    brc::put_u32(&mut d, 0x004, width);
    brc::put_u32(&mut d, 0x008, height);
    brc::put_u32(&mut d, 0x00c, 3);
    brc::put_u32(&mut d, 0x024, 0xffff_ffff);
    brc::put_u32(&mut d, 0x028, 0xffff_ffff);
    let cur_t = if key_frame { 0u32 } else { 1 };
    let prev_t = if key_frame || prev_key_frame { 0u32 } else { 1 };
    brc::put_u32(&mut d, 0x038, 0x0000_ff00 | (cur_t << 16) | (prev_t << 24));
    brc::put_u32(&mut d, 0x03c, cur_t);
    brc::put_u32(&mut d, 0x040, 1);
    brc::put_u32(&mut d, 0x050, cur_t);
    brc::put_u32(&mut d, 0x064, 4);
    brc::put_u32(&mut d, 0x078, 4);
    brc::put_u32(&mut d, 0x08c, 0x0100_0000);
    brc::put_u32(&mut d, 0x090, 0x0000_ff00);
    if !key_frame {
        if prev_key_frame {
            brc::put_u32(&mut d, 0x09c, 1);
            brc::put_u32(&mut d, 0x0a8, 1);
        }
        brc::put_u32(&mut d, 0x0a0, width);
        brc::put_u32(&mut d, 0x0a4, height);
        brc::put_u32(&mut d, 0x0ac, 1);
    }
    brc::put_u32(&mut d, 0x0b0, 1);
    brc::put_u32(&mut d, 0x0b8, 0x224); // offset of VDENC_CMD2 in BB2[0]
    if pass == 1 {
        brc::put_u32(&mut d, 0x0bc, 1);
    }
    brc::put_u32(&mut d, 0x0c0, (hdr.q_off << 16) | hdr.lf_off);
    brc::put_u32(&mut d, 0x0c4, hdr.tile_off);
    brc::put_u32(&mut d, 0x0c8, hdr.total_bits);
    if pass == 1 {
        let pixels = width as u64 * height as u64;
        for (i, &base) in tables::DMEM1_BASE_TABLE.iter().enumerate() {
            let scaled = ((pixels * base as u64) / 2560) as u32;
            brc::put_u32(&mut d, 0x0cc + i * 4, scaled);
        }
    }
    brc::put_u32(&mut d, 0x4cc, 0x02f4_007c); // pic_state offset 0x7c, BB2[0] size 0x2f4
    brc::put_u32(&mut d, 0x4d0, if key_frame { 0x2c00_0000 } else { 0x0c00_0000 });
    if pass == 1 {
        brc::put_u32(&mut d, 0x4d4, 1);
    }
    d
}

/// Builds the 192-byte HuC `0xb` (`VP9_BRC_INIT`) DMEM buffer.
fn build_brc_init_dmem(p: &BrcParams, width: u32, height: u32) -> Vec<u8> {
    let mut d = vec![0u8; 192];
    brc::put_u32(&mut d, 0x004, width * height);
    brc::put_u32(&mut d, 0x008, p.init_fullness);
    brc::put_u32(&mut d, 0x00c, p.buf_size);
    brc::put_u32(&mut d, 0x010, p.target_bitrate);
    brc::put_u32(&mut d, 0x014, p.max_bitrate);
    brc::put_u32(&mut d, 0x01c, p.frame_rate.0);
    brc::put_u32(&mut d, 0x020, p.frame_rate.1);
    let gop_p = p.keyint.saturating_sub(1);
    brc::put_u32(&mut d, 0x034, (gop_p << 16) | 0x0010);
    brc::put_u32(&mut d, 0x038, width << 16);
    brc::put_u32(&mut d, 0x03c, (1u32 << 16) | height);
    brc::put_u32(&mut d, 0x040, (p.min_qp as u32) << 8 | (p.max_qp as u32));
    // Initial Q guess (~115 for 640x480@400kbps, clamped to min/max)
    let pps = width as f64 * height as f64 * (p.frame_rate.0 as f64 / p.frame_rate.1 as f64);
    let ratio = (pps / (p.target_bitrate.max(1) as f64)).max(1.0);
    let init_q = (32.0 * ratio.log2() - 25.0).round().clamp(p.min_qp as f64, p.max_qp as f64) as u32;
    brc::put_u32(&mut d, 0x048, init_q);
    brc::put_u32(&mut d, 0x054, 0x7846_321e);
    brc::put_u32(&mut d, 0x058, 0x7846_321e);
    brc::put_u32(&mut d, 0x05c, 0x735a_321e);
    let dev = brc::dev_thresh(p.buf_size, p.max_bitrate);
    for (i, &w) in dev.iter().enumerate() {
        brc::put_u32(&mut d, 0x060 + i * 4, w);
    }
    brc::put_u32(&mut d, 0x078, if p.is_vbr { 0x0200_97ab } else { 0x0100_97ab });
    d
}

/// Builds the 256-byte HuC `0xc` (`VP9_BRC_UPDATE`) DMEM buffer.
fn build_brc_update_dmem(p: &BrcParams, width: u32, height: u32, key_frame: bool, frame_num: u32, pass: u32) -> Vec<u8> {
    let mut d = vec![0u8; 256];
    let target_bits = if frame_num == 0 || pass > 0 {
        p.target_bitrate
    } else {
        (p.target_bitrate as u64 * p.frame_rate.1 as u64 / p.frame_rate.0.max(1) as u64) as u32
    };
    brc::put_u32(&mut d, 0x000, target_bits);
    brc::put_u32(&mut d, 0x004, frame_num);
    brc::put_u32(&mut d, 0x008, p.max_bitrate.saturating_mul(2));
    brc::put_u32(&mut d, 0x00c, (p.target_bitrate as u64 * 4 / 5) as u32);
    brc::put_u32(&mut d, 0x02c, 0x0032_000a);
    brc::put_u32(&mut d, 0x030, 0x0096_0064);
    brc::put_u32(&mut d, 0x034, (height << 16) | width);
    brc::put_u32(&mut d, 0x038, 0x0224_0000);
    brc::put_u32(&mut d, 0x03c, 0x007c_02f4);
    let flags = if key_frame { 0x0202_2000 | (pass & 1) } else { 0x0002_2000 };
    brc::put_u32(&mut d, 0x04c, flags);
    brc::put_u32(&mut d, 0x050, 0xb478_5028);
    brc::put_u32(&mut d, 0x054, 0x6761_4b28);
    brc::put_u32(&mut d, 0x058, 0x0101_a07d);
    brc::put_u32(&mut d, 0x05c, 0x2801_0203);
    brc::put_u32(&mut d, 0x060, 0x0103_0505);
    brc::put_u32(&mut d, 0x064, 0x00fe_fcfa);
    brc::put_u32(&mut d, 0x068, 0x0406_0402);
    brc::put_u32(&mut d, 0x06c, 0x7850_3c1e);
    brc::put_u32(&mut d, 0x070, 0x00ff_c88c);
    brc::put_u32(&mut d, 0x074, 0x503c_1e04);
    brc::put_u32(&mut d, 0x078, 0xffc8_8c78);
    brc::put_u32(&mut d, 0x07c, 0x2814_0200);
    brc::put_u32(&mut d, 0x080, 0xc8a0_8246);
    brc::put_u32(&mut d, 0x084, 0x0908_00ff);
    brc::put_u32(&mut d, 0x088, 0x040c_0b0a);
    brc::put_u32(&mut d, 0x08c, 0x0706_0605);
    brc::put_u32(&mut d, 0x090, 0x0606_0504);
    brc::put_u32(&mut d, 0x094, 0xfb64_0007 | ((pass & 0xff) << 8));
    brc::put_u32(&mut d, 0x098, 0xfb05_01ff);
    brc::put_u32(&mut d, 0x09c, 0x0005_01fe);
    d
}

struct Vp9Brc {
    params: BrcParams,
    needs_init: bool,
    frame_num: u32,
    history: Bo,
    const_intra: Bo,
    const_inter: Bo,
    scratch4: Bo,
    scratch7: Bo,
}

pub struct Vp9Encoder {
    dev: Device,
    ctx: Context,
    size: (u32, u32),
    layout: Nv12Layout,
    quarter: Nv12Layout,
    eighth: Nv12Layout,
    // HCP row/tile working buffers
    deblock_line: Bo,
    deblock_tile: Bo,
    metadata_line: Bo,
    metadata_tile: Bo,
    segment_id: Bo,
    hvd_tile: Bo,
    streamout: Bo,
    pak_stats: Bo,
    packing: Bo,
    tile_record: Bo,
    // VDEnc working buffers
    vdenc_rowstore: Bo,
    vdenc_stats: Bo,
    records: Bo,
    pak_obj_cmd: Bo,
    cu_records: Bo,
    cu_records2: Bo,
    // HuC 0xd persistent buffers
    prob_default: Bo,
    prob_in: Bo,
    prob_out: Bo,
    pak_counters: Bo,
    prob_delta: Bo,
    comp_hdr: Bo,
    huc_scratch: Bo,
    cond_err: Bo,
    cond_done: Bo,
    // Optional HuC 0xb/0xc BRC state
    brc: Option<Vp9Brc>,
    prev_key_frame: bool,
    // Standalone encoder state
    q_index: u8,
    keyint: u32,
    frame_rate: (u32, u32),
    previous: Option<Reconstruction>,
    since_key: u32,
}

impl Vp9Encoder {
    pub fn new(dev: Device, width: u32, height: u32) -> Result<Self> {
        let ctx = dev.create_context()?;
        Self::with_context(dev, ctx, width, height)
    }

    pub fn with_context(dev: Device, ctx: Context, width: u32, height: u32) -> Result<Self> {
        if !(MIN_SIZE..=MAX_SIZE).contains(&width)
            || !(MIN_SIZE..=MAX_SIZE).contains(&height)
            || !width.is_multiple_of(2)
            || !height.is_multiple_of(2)
        {
            return Err(Error::Unsupported("VP9 encode picture size"));
        }
        if !dev.huc_status() {
            return Err(Error::Unsupported("VP9 hardware encoding requires authenticated HuC firmware"));
        }
        // Reconstruction layout aligns height to 64 (superblock rows) and pitch to 128.
        let rec_h = height.next_multiple_of(64);
        let layout = Nv12Layout {
            width: width.next_multiple_of(8),
            height: rec_h,
            pitch: width.next_multiple_of(128),
            aligned_height: rec_h,
        };
        let q_w = (width / 4).next_multiple_of(16);
        let q_h = (height / 4).next_multiple_of(64);
        let quarter = Nv12Layout { width: q_w, height: q_h, pitch: q_w.next_multiple_of(128), aligned_height: q_h };
        let e_w = (width / 8).next_multiple_of(8);
        let e_h = (height / 8).next_multiple_of(32);
        let eighth = Nv12Layout { width: e_w, height: e_h, pitch: e_w.next_multiple_of(128), aligned_height: e_h };

        let sb_cols = width.div_ceil(64) as u64;
        let sb_rows = height.div_ceil(64) as u64;
        let sbs = sb_cols * sb_rows;

        let prob_default = zeroed_bo(&dev, 4096)?;
        prob_default.map()?.write(0, tables::DEFAULT_PROBS)?;

        Ok(Self {
            deblock_line: zeroed_bo(&dev, (sb_cols * 2048).max(65536))?,
            deblock_tile: zeroed_bo(&dev, (sb_rows * 2048).max(65536))?,
            metadata_line: zeroed_bo(&dev, (sb_cols * 2048).max(65536))?,
            metadata_tile: zeroed_bo(&dev, (sb_rows * 2048).max(65536))?,
            segment_id: zeroed_bo(&dev, (sbs * 64).max(65536))?,
            hvd_tile: zeroed_bo(&dev, (sb_rows * 1024).max(65536))?,
            streamout: zeroed_bo(&dev, (sbs * 1024).max(262144))?,
            pak_stats: zeroed_bo(&dev, (sbs * 1024).max(524288))?,
            packing: zeroed_bo(&dev, (sbs * 512).max(262144))?,
            tile_record: zeroed_bo(&dev, 16384)?,
            vdenc_rowstore: zeroed_bo(&dev, (sb_cols * 4096).max(131072))?,
            vdenc_stats: zeroed_bo(&dev, (sbs * 512).max(131072))?,
            records: zeroed_bo(&dev, (sbs * 4096).max(4 << 20))?,
            pak_obj_cmd: zeroed_bo(&dev, (sbs * 4096).max(1 << 20))?,
            cu_records: zeroed_bo(&dev, (sbs * 1024).max(262144))?,
            cu_records2: zeroed_bo(&dev, (sbs * 1024).max(262144))?,
            prob_default,
            prob_in: zeroed_bo(&dev, 16384)?,
            prob_out: zeroed_bo(&dev, 16384)?,
            pak_counters: zeroed_bo(&dev, 196608)?,
            prob_delta: zeroed_bo(&dev, 65536)?,
            comp_hdr: zeroed_bo(&dev, 65536)?,
            huc_scratch: zeroed_bo(&dev, 1 << 20)?,
            cond_err: zeroed_bo(&dev, 4096)?,
            cond_done: zeroed_bo(&dev, 4096)?,
            dev,
            ctx,
            size: (width, height),
            layout,
            quarter,
            eighth,
            brc: None,
            prev_key_frame: true,
            q_index: 80,
            keyint: 30,
            frame_rate: (30, 1),
            previous: None,
            since_key: 0,
        })
    }

    pub fn size(&self) -> (u32, u32) {
        self.size
    }

    /// Configures CQP or HuC CBR/VBR bitrate control.
    pub fn set_rate_control(&mut self, rc: RateControl, frame_rate: (u32, u32), keyint: u32) -> Result<()> {
        let params = rc.resolve_vp9(frame_rate, keyint)?;
        if let RateControl::Cqp(q) = rc {
            self.q_index = q as u8;
        }
        self.frame_rate = frame_rate;
        self.keyint = keyint;
        let Some(params) = params else {
            self.brc = None;
            return Ok(());
        };
        if self.brc.as_ref().is_some_and(|b| b.params == params) {
            return Ok(());
        }
        let const_intra = zeroed_bo(&self.dev, 4096)?;
        const_intra.map()?.write(0, &tables::brc_const_data(true))?;
        let const_inter = zeroed_bo(&self.dev, 4096)?;
        const_inter.map()?.write(0, &tables::brc_const_data(false))?;
        self.brc = Some(Vp9Brc {
            params,
            needs_init: true,
            frame_num: 0,
            history: zeroed_bo(&self.dev, 16384)?,
            const_intra,
            const_inter,
            scratch4: zeroed_bo(&self.dev, 16384)?,
            scratch7: zeroed_bo(&self.dev, 16384)?,
        });
        Ok(())
    }

    /// Allocates buffers for one reconstructed VP9 reference frame.
    pub fn reconstruction(&self) -> Result<Reconstruction> {
        let sbs = self.size.0.div_ceil(64) as u64 * self.size.1.div_ceil(64) as u64;
        Ok(Reconstruction {
            full: self.dev.create_bo(self.layout.size())?,
            quarter: self.dev.create_bo(self.quarter.size())?,
            eighth: self.dev.create_bo(self.eighth.size())?,
            motion: zeroed_bo(&self.dev, (sbs * 1024).max(65536))?,
        })
    }

    /// Uploads a plain NV12 picture into a Y-tiled GPU buffer.
    fn upload(&self, nv12: &[u8]) -> Result<(Bo, Nv12Layout)> {
        let (w, h) = self.size;
        let src_layout = Nv12Layout::new(w.next_multiple_of(8), h.next_multiple_of(8));
        let bo = self.dev.create_bo(src_layout.size())?;
        let mut map = bo.map()?;
        let ok = src_layout.tile_nv12(w, h, nv12, |op| match op {
            TileWrite::Gather(band, src) => map.gather(band, src),
            TileWrite::Raw(off, bytes) => map.write(off, bytes),
        })?;
        drop(map);
        if !ok {
            return Err(Error::Invalid("VP9 source picture size"));
        }
        Ok((bo, src_layout))
    }

    /// Standalone convenience API: encodes one NV12 frame and returns raw VP9 frame bytes.
    pub fn encode(&mut self, nv12: &[u8]) -> Result<Vec<u8>> {
        let pending = self.submit(nv12)?;
        self.finish(pending)
    }

    /// Standalone async submit for one NV12 frame.
    pub fn submit(&mut self, nv12: &[u8]) -> Result<Pending> {
        let (src, src_layout) = self.upload(nv12)?;
        let key_frame = self.since_key == 0 || self.previous.is_none();
        let settings = FrameSettings {
            key_frame,
            q_index: self.q_index,
            filter_level: 16,
            sharpness_level: 4,
            refresh_frame_flags: 0xff,
            ref_frame_idx: [0; 3],
            ref_frame_sign_bias: [true, false, false],
        };
        let current = self.reconstruction()?;
        let prev = self.previous.take();
        let refs: [Option<&Reconstruction>; 3] = if key_frame {
            [None, None, None]
        } else {
            let r = prev.as_ref();
            [r, r, r]
        };
        let res = self.submit_surface(&src, &src_layout, &settings, &current, refs);
        match res {
            Ok(mut pending) => {
                // Keep uploaded source BO alive until GPU completes.
                pending._keep.push(src);
                self.previous = Some(current);
                self.since_key += 1;
                if self.since_key >= self.keyint {
                    self.since_key = 0;
                }
                Ok(pending)
            }
            Err(e) => {
                self.previous = prev;
                Err(e)
            }
        }
    }

    /// Waits for `pending` and returns the encoded VP9 frame bytes.
    pub fn finish(&self, pending: Pending) -> Result<Vec<u8>> {
        self.finish_with(pending, |map, count| {
            let mut out = vec![0u8; count];
            map.read(0, &mut out)?;
            Ok(out)
        })
    }

    /// Waits for `pending` and passes the mapped GPU output buffer and byte count to `read`.
    pub fn finish_with<T>(&self, pending: Pending, read: impl FnOnce(&Map, usize) -> Result<T>) -> Result<T> {
        if !pending.status.wait(TIMEOUT_NS)? {
            self.dev.stop_reuse();
            return Err(Error::Io(std::io::Error::new(std::io::ErrorKind::TimedOut, "VP9 encode timed out")));
        }
        self.ctx.check()?;
        let mut status = [0u8; 4];
        pending.status.map()?.read(0, &mut status)?;
        let count = u32::from_le_bytes(status) as usize;
        if count == 0 || count > pending.output.size() as usize {
            return Err(Error::Invalid("VP9 encoder wrote invalid byte count"));
        }
        let map = pending.output.map()?;
        read(&map, count)
    }

    /// Queues one VP9 frame directly from a Y-tiled NV12 GPU buffer `source`,
    /// writing the reconstruction to `current` and predicting from `[last, golden, altref]`.
    pub fn submit_surface(
        &mut self,
        source: &Bo,
        source_layout: &Nv12Layout,
        settings: &FrameSettings,
        current: &Reconstruction,
        refs: [Option<&Reconstruction>; 3],
    ) -> Result<Pending> {
        let (width, height) = self.size;
        if source_layout.pitch < width || source_layout.aligned_height < height || source.size() < source_layout.size() {
            return Err(Error::Invalid("VP9 source surface too small"));
        }
        let key = settings.key_frame;
        if !key && refs[0].is_none() {
            return Err(Error::Invalid("VP9 interframe without LAST reference"));
        }
        let hdr = build_uncompressed_header(width, height, settings);
        let brc_params = self.brc.as_ref().map(|b| b.params);

        let output_size = (2 * self.layout.size()).max(1 << 20);
        let output = self.dev.create_bo(output_size)?;
        let status = zeroed_bo(&self.dev, 4096)?;

        let pic_bb_in_p0 = zeroed_bo(&self.dev, 4096)?;
        pic_bb_in_p0
            .map()?
            .write(0, &build_pic_bb(width, height, settings, self.prev_key_frame, &hdr, false, brc_params.as_ref()))?;
        let pic_bb_in_p1 = zeroed_bo(&self.dev, 4096)?;
        pic_bb_in_p1
            .map()?
            .write(0, &build_pic_bb(width, height, settings, self.prev_key_frame, &hdr, true, brc_params.as_ref()))?;
        let pic_bb_out = zeroed_bo(&self.dev, 4096)?;

        let hdr_bb_in = zeroed_bo(&self.dev, 4096)?;
        hdr_bb_in.map()?.write(0, &build_hdr_bb(&hdr))?;
        let hdr_bb_out = zeroed_bo(&self.dev, 4096)?;

        let prob_dmem0 = zeroed_bo(&self.dev, 4096)?;
        prob_dmem0
            .map()?
            .write(0, &build_prob_dmem(width, height, key, self.prev_key_frame, &hdr, 0))?;
        let prob_dmem1 = zeroed_bo(&self.dev, 4096)?;
        prob_dmem1
            .map()?
            .write(0, &build_prob_dmem(width, height, key, self.prev_key_frame, &hdr, 1))?;

        let brc_bos = if let Some(brc) = &self.brc {
            let init_dmem = if brc.needs_init {
                let bo = zeroed_bo(&self.dev, 4096)?;
                bo.map()?.write(0, &build_brc_init_dmem(&brc.params, width, height))?;
                Some(bo)
            } else {
                None
            };
            let upd_dmem0 = zeroed_bo(&self.dev, 4096)?;
            upd_dmem0
                .map()?
                .write(0, &build_brc_update_dmem(&brc.params, width, height, key, brc.frame_num, 0))?;
            let upd_dmem1 = zeroed_bo(&self.dev, 4096)?;
            upd_dmem1
                .map()?
                .write(0, &build_brc_update_dmem(&brc.params, width, height, key, brc.frame_num, 1))?;
            Some((init_dmem, upd_dmem0, upd_dmem1))
        } else {
            None
        };

        fn put<'a>(b: &mut Batch<'a>, w: &mut [u32], at: usize, bo: &'a Bo, write: bool, attr: Option<u32>) -> Result<()> {
            let [lo, hi] = b.addr(bo, 0, write)?;
            (w[at], w[at + 1]) = (lo, hi);
            if let Some(attr) = attr {
                w[at + 2] = attr;
            }
            Ok(())
        }

        let mut b = Batch::new();
        b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]); // MI_FLUSH_DW

        // Optional HuC BRC Init (0xb) + BRC Update (0xc) before Prob Update (0xd).
        let use_brc = self.brc.is_some();
        if let (Some(brc), Some((init_dmem, upd_dmem0, _))) = (&self.brc, &brc_bos) {
            if let Some(init_dmem) = init_dmem {
                brc::emit_huc(&mut b, HUC_FW_VP9_BRC_INIT, init_dmem, 192, &[(0, &brc.history, true)])?;
            }
            let const_bo = if key { &brc.const_intra } else { &brc.const_inter };
            brc::emit_huc(
                &mut b,
                HUC_FW_VP9_BRC_UPDATE,
                upd_dmem0,
                256,
                &[
                    (0, &brc.history, true),
                    (1, &self.vdenc_stats, false),
                    (2, &self.pak_stats, false),
                    (3, &pic_bb_in_p0, false),
                    (4, &brc.scratch4, true),
                    (5, const_bo, false),
                    (6, &pic_bb_out, true),
                    (7, &brc.scratch7, true),
                ],
            )?;
        }

        struct PassCtx<'a> {
            enc: &'a Vp9Encoder,
            width: u32,
            height: u32,
            key: bool,
            use_brc: bool,
            s: Nv12Layout,
            source: &'a Bo,
            current: &'a Reconstruction,
            ref0: Option<&'a Reconstruction>,
            ref1: Option<&'a Reconstruction>,
            ref2: Option<&'a Reconstruction>,
            pic_bb_out: &'a Bo,
            hdr_bb_in: &'a Bo,
            hdr_bb_out: &'a Bo,
            output: &'a Bo,
            status: &'a Bo,
        }

        fn emit_prob<'a>(c: &PassCtx<'a>, b: &mut Batch<'a>, dmem: &'a Bo, bb_in: &'a Bo) -> Result<()> {
            b.emit(&[0x0e80_0000, 0x0300_0300]); // MI_FORCE_WAKEUP (HCP + MFX)
            brc::emit_huc(
                b,
                HUC_FW_VP9_PROB_UPDATE,
                dmem,
                1280,
                &[
                    (0, &c.enc.prob_in, true),
                    (1, &c.enc.pak_counters, true),
                    (2, &c.enc.prob_out, true),
                    (3, &c.enc.prob_delta, true),
                    (4, c.hdr_bb_out, true),
                    (5, &c.enc.comp_hdr, true),
                    (6, c.pic_bb_out, true),
                    (7, bb_in, false),
                    (8, c.hdr_bb_in, false),
                    (9, &c.enc.prob_default, false),
                    (10, c.output, true),
                    (11, &c.enc.huc_scratch, true),
                ],
            )
        }

        fn emit_pass<'a>(c: &PassCtx<'a>, b: &mut Batch<'a>, pass1: bool) -> Result<()> {
            let (width, height, key, use_brc) = (c.width, c.height, c.key, c.use_brc);
            let (l, q, e, s) = (c.enc.layout, c.enc.quarter, c.enc.eighth, c.s);
            let sb_cols = width.div_ceil(64);
            let sb_rows = height.div_ceil(64);
            let dims = |w: u32, h: u32| (h - 1) << 18 | (w - 1) << 4;
            let pitch_bits = |p: u32| (p - 1) << 3 | 3;

            b.emit(&[header(0x708b_0000, 2), 2]);
            b.emit(&[header(0x738a_0000, 3), 1, 0]);
            let hcp_mode = if use_brc { 0x0000_1425 } else { 0x0000_0421 };
            b.emit(&[MFX_WAIT, header(0x7380_0000, 7), hcp_mode, 0, 0, 0, 0, 0, MFX_WAIT, 0x6800_0000]);

            // HCP_SURFACE_STATE: 0=rec, 1=src, 2/3/4=refs (for inter)
            b.emit(&[header(0x7381_0000, 5), (l.pitch - 1), 0x2000_0000 | l.aligned_height, l.aligned_height << 16, 0]);
            b.emit(&[header(0x7381_0000, 5), 1 << 28 | (s.pitch - 1), 0x2000_0000 | s.aligned_height, s.aligned_height << 16, 0]);
            if !key {
                for id in 2..=4u32 {
                    b.emit(&[header(0x7381_0000, 5), id << 28 | (l.pitch - 1), 0x2000_0000 | l.aligned_height, l.aligned_height << 16, 0]);
                }
            }

            // HCP_PIPE_BUF_ADDR_STATE (121 dwords)
            let mut w = [0u32; 121];
            w[0] = header(0x7382_0000, 121);
            put(b, &mut w, 1, &c.current.full, true, Some(ATTR_SURFACE))?;
            (w[4], w[6]) = (0x6000, ROWSTORE_CACHE);
            put(b, &mut w, 7, &c.enc.deblock_line, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 10, &c.enc.deblock_tile, true, Some(ATTR_BUFFER))?;
            (w[13], w[15]) = (0x1000, ROWSTORE_CACHE);
            put(b, &mut w, 16, &c.enc.metadata_line, true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 19, &c.enc.metadata_tile, true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 31, &c.current.motion, true, Some(ATTR_SURFACE))?;
            if let (Some(r0), Some(r1), Some(r2)) = (c.ref0, c.ref1, c.ref2) {
                if !key {
                    put(b, &mut w, 37, &r0.full, false, None)?;
                    put(b, &mut w, 39, &r1.full, false, None)?;
                    put(b, &mut w, 41, &r2.full, false, None)?;
                    put(b, &mut w, 66, &r0.motion, false, None)?;
                }
            }
            w[53] = ATTR_BUFFER;
            put(b, &mut w, 54, c.source, false, Some(ATTR_SURFACE))?;
            put(b, &mut w, 57, &c.enc.streamout, true, Some(ATTR_SURFACE))?;
            w[82] = ATTR_SURFACE;
            let prob_bo = if pass1 { &c.enc.prob_out } else { &c.enc.prob_in };
            put(b, &mut w, 83, prob_bo, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 86, &c.enc.segment_id, true, Some(ATTR_BUFFER))?;
            w[91] = ROWSTORE_CACHE;
            put(b, &mut w, 92, &c.enc.hvd_tile, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 98, &c.enc.pak_stats, true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 101, &c.enc.packing, true, Some(ATTR_BUFFER))?;
            b.emit(&w);

            // HCP_IND_OBJ_BASE_ADDR_STATE (29 dwords)
            let mut w = [0u32; 29];
            w[0] = header(0x7383_0000, 29);
            put(b, &mut w, 9, c.output, true, Some(ATTR_BUFFER))?;
            let [blo, bhi] = b.bound(c.output, c.output.size() - 4096)?;
            (w[12], w[13]) = (blo, bhi);
            put(b, &mut w, 14, &c.enc.comp_hdr, false, Some(ATTR_BUFFER))?;
            put(b, &mut w, 17, &c.enc.pak_counters, true, Some(0x4))?;
            put(b, &mut w, 20, &c.enc.prob_delta, false, Some(ATTR_BUFFER))?;
            put(b, &mut w, 23, &c.enc.tile_record, true, Some(ATTR_BUFFER))?;
            b.emit(&w);

            // VDENC_PIPE_MODE_SELECT (Pass 0 = 0x0122_80e1 ME+PAK; Pass 1 = 0x0122_80a1 re-PAK)
            b.emit(&[header(0x708b_0000, 3), 0, 0]);
            let vdenc_mode = if pass1 { 0x0122_80a1 } else { 0x0122_80e1 };
            b.emit(&[header(0x7080_0000, 6), vdenc_mode, 0x002b_030a, 0x0400_0301, 0, 0]);
            b.emit(&[header(0x7081_0000, 6), 0, dims(width, height), 0x2070_0000 | pitch_bits(s.pitch), s.aligned_height, s.aligned_height]);
            let ref_h = if key { l.aligned_height } else { height };
            b.emit(&[header(0x7082_0000, 6), 0, dims(width, ref_h), 0x2000_0000 | pitch_bits(l.pitch), l.aligned_height, l.aligned_height]);
            b.emit(&[
                header(0x7083_0000, 10),
                0,
                dims(e.width, e.aligned_height),
                0x2000_0000 | pitch_bits(e.pitch),
                e.aligned_height,
                e.aligned_height,
                dims(q.width, q.aligned_height),
                0x2000_0000 | pitch_bits(q.pitch),
                q.aligned_height,
                q.aligned_height,
            ]);

            // VDENC_PIPE_BUF_ADDR_STATE (71 dwords)
            let mut w = [0u32; 71];
            w[0] = header(0x7084_0000, 71);
            put(b, &mut w, 10, c.source, false, Some(ATTR_SURFACE))?;
            put(b, &mut w, 13, &c.enc.vdenc_rowstore, true, Some(ATTR_SURFACE))?;
            (w[16], w[18]) = (0x18000, ROWSTORE_CACHE);
            if let Some(r0) = c.ref0 {
                if !key {
                    put(b, &mut w, 1, &r0.eighth, false, Some(ATTR_BUFFER))?;
                    put(b, &mut w, 19, &r0.motion, false, Some(ATTR_BUFFER))?;
                    put(b, &mut w, 22, &r0.full, false, Some(ATTR_BUFFER))?;
                    put(b, &mut w, 37, &r0.quarter, false, Some(ATTR_BUFFER))?;
                }
            }
            put(b, &mut w, 34, &c.enc.vdenc_stats, true, Some(ATTR_SURFACE))?;
            put(b, &mut w, 46, &c.enc.records, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 49, &c.current.eighth, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 52, &c.current.quarter, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 55, &c.enc.pak_obj_cmd, true, None)?;
            put(b, &mut w, 58, &c.enc.pak_obj_cmd, true, None)?;
            w[61] = 0xc0;
            put(b, &mut w, 62, &c.enc.cu_records, true, Some(ATTR_BUFFER))?;
            put(b, &mut w, 65, &c.enc.cu_records2, true, None)?;
            b.emit(&w);

            // Call HuC-patched 2nd-level batches: BB2[0] (CMD1/PIC/SEG/CMD2) and BB2[1] (PAK_INSERT_OBJECT)
            brc::emit_bb_start_2nd(b, c.pic_bb_out, 0)?;
            brc::emit_bb_start_2nd(b, c.hdr_bb_out, 0)?;

            // HCP_TILE_CODING (20 dwords)
            let mut tile = [0u32; 20];
            tile[0] = header(0x7395_0000, 20);
            tile[1] = 0x0001_0001;
            tile[2] = 0xc000_0000;
            tile[3] = ((width.div_ceil(8) - 1) << 16) | (height.div_ceil(8) - 1);
            b.emit(&tile);

            // VDENC_WEIGHTSOFFSETS_STATE + VDENC_WALKER_STATE
            b.emit(&[header(0x7088_0000, 3), 0x0001_0001, 0x0001_0001]);
            let mut walker = [0u32; 27];
            walker[0] = header(0x7087_0000, 27);
            walker[1] = 0x1000_0000;
            walker[2] = (sb_cols << 16) | sb_rows;
            walker[5] = ((height - 1) << 16) | (width - 1);
            (walker[6], walker[7], walker[8], walker[9]) = (1, 1, 1, 1);
            walker[14] = 0x3f40_0000;
            walker[16] = 0x003f_3f3f;
            b.emit(&walker);

            // Flush VDEnc -> HCP -> Memory
            b.emit(&[header(0x7780_0000, 2), 0x0003_001a]);
            b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
            b.emit(&[header(0x738a_0000, 3), 0, 4]);
            b.emit(&[header(0x7780_0000, 2), 0x0001_0019]);
            b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]);
            // Store bitstream byte count (`0x28e0` = HCP_VP9_BITSTREAM_BYTECOUNT_FRAME).
            brc::emit_store_reg(b, STREAM_BYTES_REG, c.status, 0)?;
            if let Some(brc) = &c.enc.brc {
                brc::emit_copy_dw(b, c.status, 0, &brc.scratch7, 0)?;
            }
            Ok(())
        }

        let ref0 = refs[0];
        let ref1 = refs[1].or(ref0);
        let ref2 = refs[2].or(ref0);
        let pctx = PassCtx {
            enc: self,
            width,
            height,
            key,
            use_brc,
            s: *source_layout,
            source,
            current,
            ref0,
            ref1,
            ref2,
            pic_bb_out: &pic_bb_out,
            hdr_bb_in: &hdr_bb_in,
            hdr_bb_out: &hdr_bb_out,
            output: &output,
            status: &status,
        };

        // Pass 0: HuC 0xd (pass=0) -> VDEnc+HCP Pass 0.
        let p0_bb_in = if use_brc { &pic_bb_out } else { &pic_bb_in_p0 };
        emit_prob(&pctx, &mut b, &prob_dmem0, p0_bb_in)?;
        emit_pass(&pctx, &mut b, false)?;

        // Copy Pass 0 byte count into Pass 1 HuC 0xd DMEM (+0xb4), then run BRC Update (pass 1)
        // if BRC is active, followed by HuC 0xd (pass 1).
        brc::emit_copy_dw(&mut b, &status, 0, &prob_dmem1, 0xb4)?;
        b.emit(&[0x26 << 23 | 2, 0, 0, 0]); // MI_FLUSH_DW
        if let (Some(brc), Some((_, _, upd_dmem1))) = (&self.brc, &brc_bos) {
            let const_bo = if key { &brc.const_intra } else { &brc.const_inter };
            brc::emit_huc(
                &mut b,
                HUC_FW_VP9_BRC_UPDATE,
                upd_dmem1,
                256,
                &[
                    (0, &brc.history, true),
                    (1, &self.vdenc_stats, false),
                    (2, &self.pak_stats, false),
                    (3, &pic_bb_in_p1, false),
                    (4, &brc.scratch4, true),
                    (5, const_bo, false),
                    (6, &pic_bb_out, true),
                    (7, &brc.scratch7, true),
                ],
            )?;
        }
        let p1_bb_in = if use_brc { &pic_bb_out } else { &pic_bb_in_p1 };
        emit_prob(&pctx, &mut b, &prob_dmem1, p1_bb_in)?;

        // Check HUC_STATUS2 (`0x2000`): if bit 31 is NOT set (no re-PAK needed), end batch early.
        // Matches iHD: MI_COND_BB_END with inverted error bit (0x0400_0000) and done bit (0x8000_0000).
        brc::emit_store_imm(&mut b, &self.cond_done, 4, 0x8000_0000)?;
        brc::emit_store_reg(&mut b, 0x2000, &self.cond_done, 0)?;
        brc::emit_store_imm(&mut b, &self.cond_err, 4, 0x0400_0000)?;
        brc::emit_store_reg(&mut b, 0x2000, &self.cond_err, 0)?;
        let [elo, ehi] = b.addr(&self.cond_err, 0, false)?;
        b.emit(&[0x1b28_4002, 0, elo, ehi]);
        brc::emit_cond_bb_end(&mut b, &self.cond_done, 0)?;

        // Pass 1: re-PAK with adapted probabilities (`prob_out`) and updated compressed header.
        emit_pass(&pctx, &mut b, true)?;
        b.emit(&[0x26 << 23 | 2, 0, 0, 0]);

        b.submit(&self.dev, &self.ctx)?;
        if let Some(brc) = &mut self.brc {
            brc.needs_init = false;
            brc.frame_num = brc.frame_num.wrapping_add(1);
        }
        self.prev_key_frame = key;

        let mut keep = vec![pic_bb_in_p0, pic_bb_in_p1, pic_bb_out, hdr_bb_in, hdr_bb_out, prob_dmem0, prob_dmem1];
        if let Some((init_dmem, upd_dmem0, upd_dmem1)) = brc_bos {
            if let Some(bo) = init_dmem {
                keep.push(bo);
            }
            keep.push(upd_dmem0);
            keep.push(upd_dmem1);
        }
        Ok(Pending { output, status, _keep: keep })
    }
}
