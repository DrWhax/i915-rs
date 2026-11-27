//! Hardware bitrate control (CBR / VBR) via Intel Gen12 HuC firmware.
//!
//! Shared rate-control configuration, HuC command builders, and HRD parameter
//! helpers used by both the H.264 and HEVC VDEnc encoders.

use crate::batch::Batch;
use crate::drm::Bo;
use crate::error::{Error, Result};

#[path = "brc_tables.rs"]
pub(crate) mod tables;

const MFX_WAIT: u32 = 0x6800_0100;

const fn header(opcode: u32, len: u32) -> u32 {
    opcode | (len - 2)
}

/// Bitrate control mode for the hardware video encoders.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RateControl {
    /// Constant quantiser (1..=51), no HuC firmware needed.
    Cqp(u32),
    /// Constant bitrate via HuC firmware.
    Cbr {
        /// Target (and maximum) bitrate in bits per second.
        bitrate: u32,
        /// HRD buffer size in bits (`0` defaults to `bitrate`, i.e., 1 s).
        buf_size: u32,
        /// Initial HRD buffer fullness in bits (`0` defaults to 3/4 of `buf_size`).
        init_fullness: u32,
        /// Minimum allowed quantiser (`0` defaults to 10).
        min_qp: u8,
        /// Maximum allowed quantiser (`0` defaults to 51).
        max_qp: u8,
    },
    /// Variable bitrate via HuC firmware.
    Vbr {
        /// Average target bitrate in bits per second.
        bitrate: u32,
        /// Peak bitrate in bits per second (must be `>= bitrate`).
        max_bitrate: u32,
        /// HRD buffer size in bits (`0` defaults to `max_bitrate`, i.e., 1 s).
        buf_size: u32,
        /// Initial HRD buffer fullness in bits (`0` defaults to 3/4 of `buf_size`).
        init_fullness: u32,
        /// Minimum allowed quantiser (`0` defaults to 10).
        min_qp: u8,
        /// Maximum allowed quantiser (`0` defaults to 51).
        max_qp: u8,
    },
}

/// Resolved, validated HuC BRC parameters (CBR or VBR).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BrcParams {
    pub is_vbr: bool,
    pub target_bitrate: u32,
    pub max_bitrate: u32,
    pub buf_size: u32,
    pub init_fullness: u32,
    pub min_qp: u8,
    pub max_qp: u8,
    pub frame_rate: (u32, u32),
    pub keyint: u32,
}

impl RateControl {
    /// Constant bitrate with default 1-second HRD buffer and full QP range.
    pub fn cbr(bitrate: u32) -> Self {
        Self::Cbr { bitrate, buf_size: 0, init_fullness: 0, min_qp: 0, max_qp: 0 }
    }

    /// Variable bitrate with default 1-second HRD buffer and full QP range.
    pub fn vbr(bitrate: u32, max_bitrate: u32) -> Self {
        Self::Vbr { bitrate, max_bitrate, buf_size: 0, init_fullness: 0, min_qp: 0, max_qp: 0 }
    }

    pub(crate) fn resolve(self, frame_rate: (u32, u32), keyint: u32) -> Result<Option<BrcParams>> {
        if frame_rate.0 == 0 || frame_rate.1 == 0 || keyint == 0 {
            return Err(Error::Invalid("invalid frame rate or keyint"));
        }
        let (is_vbr, bitrate, max_bitrate, buf_size, init_fullness, min_qp, max_qp) = match self {
            Self::Cqp(qp) => {
                if !(1..=51).contains(&qp) {
                    return Err(Error::Invalid("quantiser out of range"));
                }
                return Ok(None);
            }
            Self::Cbr { bitrate, buf_size, init_fullness, min_qp, max_qp } => {
                (false, bitrate, bitrate, buf_size, init_fullness, min_qp, max_qp)
            }
            Self::Vbr { bitrate, max_bitrate, buf_size, init_fullness, min_qp, max_qp } => {
                (true, bitrate, max_bitrate.max(bitrate), buf_size, init_fullness, min_qp, max_qp)
            }
        };
        if bitrate < 10_000 || max_bitrate < bitrate {
            return Err(Error::Invalid("bitrate out of range"));
        }
        let buf_size = if buf_size == 0 { max_bitrate } else { buf_size };
        let init_fullness = if init_fullness == 0 {
            (buf_size as u64 * 3 / 4) as u32
        } else {
            init_fullness.min(buf_size)
        };
        let min_qp = if min_qp == 0 { 10 } else { min_qp.clamp(1, 51) };
        let max_qp = if max_qp == 0 { 51 } else { max_qp.clamp(min_qp, 51) };
        Ok(Some(BrcParams {
            is_vbr,
            target_bitrate: bitrate,
            max_bitrate,
            buf_size,
            init_fullness,
            min_qp,
            max_qp,
            frame_rate,
            keyint,
        }))
    }

    /// Like [`RateControl::resolve`], using VP9's `1..=255` quantiser range.
    pub(crate) fn resolve_vp9(self, frame_rate: (u32, u32), keyint: u32) -> Result<Option<BrcParams>> {
        if frame_rate.0 == 0 || frame_rate.1 == 0 || keyint == 0 {
            return Err(Error::Invalid("invalid frame rate or keyint"));
        }
        let (is_vbr, bitrate, max_bitrate, buf_size, init_fullness, min_qp, max_qp) = match self {
            Self::Cqp(qp) => {
                if !(1..=255).contains(&qp) {
                    return Err(Error::Invalid("VP9 quantiser out of range"));
                }
                return Ok(None);
            }
            Self::Cbr { bitrate, buf_size, init_fullness, min_qp, max_qp } => {
                (false, bitrate, bitrate, buf_size, init_fullness, min_qp, max_qp)
            }
            Self::Vbr { bitrate, max_bitrate, buf_size, init_fullness, min_qp, max_qp } => {
                (true, bitrate, max_bitrate.max(bitrate), buf_size, init_fullness, min_qp, max_qp)
            }
        };
        if bitrate < 10_000 || max_bitrate < bitrate {
            return Err(Error::Invalid("bitrate out of range"));
        }
        let buf_size = if buf_size == 0 { max_bitrate } else { buf_size };
        let init_fullness = if init_fullness == 0 {
            (buf_size as u64 * 3 / 4) as u32
        } else {
            init_fullness.min(buf_size)
        };
        let min_qp = if min_qp == 0 { 1 } else { min_qp };
        let max_qp = if max_qp == 0 { 255 } else { max_qp.max(min_qp) };
        Ok(Some(BrcParams {
            is_vbr,
            target_bitrate: bitrate,
            max_bitrate,
            buf_size,
            init_fullness,
            min_qp,
            max_qp,
            frame_rate,
            keyint,
        }))
    }
}

/// HRD buffer deviation thresholds (24 signed bytes: FP neg/pos, PB0 neg/pos,
/// VBR neg/pos), matching Gen12 iHD tables for standard (>= 0.75 s) and tight
/// (< 0.75 s) HRD buffers.
pub(crate) fn dev_thresh(buf_size: u32, max_bitrate: u32) -> [u32; 6] {
    if (buf_size as u64) * 4 >= (max_bitrate as u64) * 3 {
        [0xf1e9_dfd3, 0x2d23_170f, 0xf1e7_ddd3, 0x5a4b_3228, 0xf6ef_e2d8, 0x2d21_140a]
    } else {
        [0xfcf6_ebd8, 0x2818_0a04, 0xfcf4_e8d8, 0x5138_1910, 0xfefb_eee0, 0x2815_0802]
    }
}

/// Initial frame-0 QP guess for H.264 HuC BRC Init (`InitQPIP`), clamped to
/// `[min_qp, max_qp]`.
pub(crate) fn initial_qp(width: u32, height: u32, fps: (u32, u32), bitrate: u32, min_qp: u8, max_qp: u8) -> u32 {
    let pixels_per_sec = width as f64 * height as f64 * (fps.0 as f64 / fps.1 as f64);
    let ratio = (pixels_per_sec / (bitrate.max(1) as f64)).max(1.0);
    let qp = (10.0 * ratio.log2() - 9.0).round() as i32;
    qp.clamp(min_qp as i32, max_qp as i32) as u32
}

/// Writes little-endian `u32` at `byte_off` in `buf`.
pub(crate) fn put_u32(buf: &mut [u8], byte_off: usize, val: u32) {
    buf[byte_off..byte_off + 4].copy_from_slice(&val.to_le_bytes());
}

/// Emits one HuC firmware dispatch: IMEM_STATE, PIPE_MODE_SELECT, DMEM_STATE,
/// VIRTUAL_ADDR_STATE, HUC_START, VD_PIPELINE_FLUSH (HuC), MI_FLUSH_DW.
pub(crate) fn emit_huc<'a>(
    b: &mut Batch<'a>,
    fw_desc: u32,
    dmem: &'a Bo,
    dmem_len: u32,
    surfaces: &[(usize, &'a Bo, bool)],
) -> Result<()> {
    b.emit(&[header(0x7581_0000, 5), 0, 0, 0, fw_desc]);
    b.emit(&[MFX_WAIT, MFX_WAIT]);
    b.emit(&[header(0x7580_0000, 3), 0, 0]);
    b.emit(&[MFX_WAIT]);

    let [dlo, dhi] = b.addr(dmem, 0, false)?;
    b.emit(&[header(0x7582_0000, 6), dlo, dhi, 0x6, 0x2000, dmem_len]);

    let mut va = [0u32; 49];
    va[0] = header(0x7584_0000, 49);
    for &(slot, bo, write) in surfaces {
        debug_assert!(slot < 16);
        let [lo, hi] = b.addr(bo, 0, write)?;
        let at = 1 + slot * 3;
        (va[at], va[at + 1], va[at + 2]) = (lo, hi, 0x4);
    }
    b.emit(&va);

    b.emit(&[header(0x75a1_0000, 2), 1]);
    b.emit(&[header(0x7780_0000, 2), 0x1_0001]); // VD_PIPELINE_FLUSH (HuC)
    b.emit(&[0x26 << 23 | 0x80 | 2, 0, 0, 0]); // MI_FLUSH_DW
    Ok(())
}

/// Emits `MI_COPY_MEM_MEM` (4 bytes from `src+src_off` to `dst+dst_off`).
/// Hardware operand order is destination first (`DW1..2`), source second (`DW3..4`).
pub(crate) fn emit_copy_dw<'a>(b: &mut Batch<'a>, src: &'a Bo, src_off: u64, dst: &'a Bo, dst_off: u64) -> Result<()> {
    let [dlo, dhi] = b.addr(dst, dst_off, true)?;
    let [slo, shi] = b.addr(src, src_off, false)?;
    b.emit(&[0x2e << 23 | 3, dlo, dhi, slo, shi]);
    Ok(())
}

/// Emits `MI_STORE_DATA_IMM` (writes 32-bit `val` to `dst+off`).
pub(crate) fn emit_store_imm<'a>(b: &mut Batch<'a>, dst: &'a Bo, off: u64, val: u32) -> Result<()> {
    let [lo, hi] = b.addr(dst, off, true)?;
    b.emit(&[0x20 << 23 | 2, lo, hi, val]);
    Ok(())
}

/// Emits `MI_STORE_REGISTER_MEM` (relative to the VCS engine MMIO base).
pub(crate) fn emit_store_reg<'a>(b: &mut Batch<'a>, reg: u32, dst: &'a Bo, off: u64) -> Result<()> {
    let [lo, hi] = b.addr(dst, off, true)?;
    b.emit(&[0x24 << 23 | 1 << 19 | 2, reg, lo, hi]);
    Ok(())
}

/// Emits `MI_CONDITIONAL_BATCH_BUFFER_END` with masked compare: ends the batch
/// immediately if `(*(u32*)(cond+0) & *(u32*)(cond+4)) > val`.
pub(crate) fn emit_cond_bb_end<'a>(b: &mut Batch<'a>, cond: &'a Bo, val: u32) -> Result<()> {
    let [lo, hi] = b.addr(cond, 0, false)?;
    b.emit(&[0x1b28_0002, val, lo, hi]);
    Ok(())
}

/// Emits `MI_BATCH_BUFFER_START` into a 2nd-level PPGTT batch at `bo+off`.
pub(crate) fn emit_bb_start_2nd<'a>(b: &mut Batch<'a>, bo: &'a Bo, off: u64) -> Result<()> {
    let [lo, hi] = b.addr(bo, off, false)?;
    b.emit(&[0x18c0_0101, lo, hi]);
    Ok(())
}
