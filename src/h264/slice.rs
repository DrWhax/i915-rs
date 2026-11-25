//! Slice headers.

use super::bits::BitReader;
use super::params::{Pps, Sps};
use crate::error::{Error, Result};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SliceType {
    P,
    B,
    I,
}

/// Whether a coded picture is a whole frame or a single field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Structure {
    Frame,
    Top,
    Bottom,
}

impl Structure {
    pub fn is_field(self) -> bool {
        self != Structure::Frame
    }
    /// Bit 0 for the top field, bit 1 for the bottom field.
    pub fn mask(self) -> u8 {
        match self {
            Structure::Frame => 3,
            Structure::Top => 1,
            Structure::Bottom => 2,
        }
    }
    pub fn opposite(self) -> Structure {
        match self {
            Structure::Frame => Structure::Frame,
            Structure::Top => Structure::Bottom,
            Structure::Bottom => Structure::Top,
        }
    }
}

/// One entry of ref_pic_list_modification().
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RefMod {
    SubtractPicNum(u32),
    AddPicNum(u32),
    LongTermPicNum(u32),
}

/// One memory management control operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mmco {
    ForgetShort { difference_of_pic_nums_minus1: u32 },
    ForgetLong { long_term_pic_num: u32 },
    ShortToLong { difference_of_pic_nums_minus1: u32, long_term_frame_idx: u32 },
    MaxLongTermFrameIdx { plus1: u32 },
    ForgetAll,
    CurrentToLong { long_term_frame_idx: u32 },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Weight {
    pub luma: Option<(i8, i8)>,
    pub chroma: Option<[(i8, i8); 2]>,
}

#[derive(Clone, Debug, Default)]
pub struct PredWeightTable {
    pub luma_log2_denom: u8,
    pub chroma_log2_denom: u8,
    pub weights: [Vec<Weight>; 2],
}

#[derive(Clone, Debug)]
pub enum RefPicMarking {
    Idr { no_output_of_prior_pics: bool, long_term_reference: bool },
    SlidingWindow,
    Adaptive(Vec<Mmco>),
}

#[derive(Clone, Debug)]
pub struct SliceHeader {
    pub nal_ref_idc: u8,
    pub idr: bool,
    pub structure: Structure,
    /// True for a frame picture coded with macroblock-adaptive frame/field.
    pub mbaff: bool,
    /// Address of the first macroblock (already doubled for MBAFF).
    pub first_mb: u32,
    pub slice_type: SliceType,
    pub pps_id: u8,
    pub frame_num: u32,
    pub idr_pic_id: u32,
    pub pic_order_cnt_lsb: u32,
    pub delta_pic_order_cnt_bottom: i32,
    pub delta_pic_order_cnt: [i32; 2],
    pub direct_spatial_mv_pred: bool,
    /// Active reference counts for list 0 and list 1 (0 when unused).
    pub num_ref_idx_active: [u8; 2],
    pub ref_mods: [Vec<RefMod>; 2],
    pub pred_weights: Option<PredWeightTable>,
    /// `None` for non-reference pictures.
    pub marking: Option<RefPicMarking>,
    pub cabac_init_idc: u8,
    pub qp: u8,
    pub disable_deblocking_filter_idc: u8,
    pub alpha_c0_offset_div2: i8,
    pub beta_offset_div2: i8,
    /// Where slice data starts in the NAL unit (header byte included): byte
    /// offset, not counting emulation prevention bytes, and bit offset within
    /// that byte. This is the form the hardware expects.
    pub data_offset: (usize, u8),
}

impl SliceHeader {
    /// Parses the header of a slice NAL unit (`nal` includes the header byte).
    /// `params` looks up the PPS and its SPS by PPS id.
    pub fn parse<'p>(nal: &[u8], params: impl FnOnce(u8) -> Option<(&'p Sps, &'p Pps)>) -> Result<Self> {
        let header = *nal.first().ok_or(Error::Truncated)?;
        let nal_ref_idc = (header >> 5) & 3;
        let idr = header & 0x1f == 5;
        let mut r = BitReader::new(&nal[1..]);

        let first_mb = r.ue()?;
        let slice_type = match r.ue_max(9, "slice_type")? % 5 {
            0 => SliceType::P,
            1 => SliceType::B,
            2 => SliceType::I,
            _ => return Err(Error::Unsupported("SP/SI slices")),
        };
        let pps_id = r.ue_max(255, "pic_parameter_set_id")? as u8;
        let (sps, pps) = params(pps_id).ok_or(Error::Invalid("slice refers to a missing parameter set"))?;
        if idr && (slice_type != SliceType::I || nal_ref_idc == 0) {
            return Err(Error::Invalid("IDR slice must be an I reference slice"));
        }

        let frame_num = r.bits(sps.log2_max_frame_num as u32)?;
        let mut structure = Structure::Frame;
        if !sps.frame_mbs_only && r.flag()? {
            structure = if r.flag()? { Structure::Bottom } else { Structure::Top };
        }
        let field = structure.is_field();
        let mbaff = sps.mbaff && !field;
        let first_mb = first_mb.checked_mul(1 + mbaff as u32).ok_or(Error::Invalid("first_mb_in_slice"))?;
        if first_mb >= sps.width_mbs * sps.height_mbs() / (1 + field as u32) {
            return Err(Error::Invalid("first_mb_in_slice"));
        }
        let idr_pic_id = if idr { r.ue_max(65535, "idr_pic_id")? } else { 0 };

        let mut pic_order_cnt_lsb = 0;
        let mut delta_pic_order_cnt_bottom = 0;
        let mut delta_pic_order_cnt = [0; 2];
        if sps.poc_type == 0 {
            pic_order_cnt_lsb = r.bits(sps.log2_max_poc_lsb as u32)?;
            if pps.bottom_field_pic_order_present && !field {
                delta_pic_order_cnt_bottom = r.se()?;
            }
        } else if sps.poc_type == 1 && !sps.delta_pic_order_always_zero {
            delta_pic_order_cnt[0] = r.se()?;
            if pps.bottom_field_pic_order_present && !field {
                delta_pic_order_cnt[1] = r.se()?;
            }
        }
        if pps.redundant_pic_cnt_present && r.ue_max(127, "redundant_pic_cnt")? != 0 {
            // A redundant copy of a slice we already have: skipped.
            return Err(Error::Invalid("redundant slice"));
        }

        let direct_spatial_mv_pred = slice_type == SliceType::B && r.flag()?;
        let mut num_ref_idx_active = [0u8; 2];
        let lists = match slice_type {
            SliceType::I => 0,
            SliceType::P => 1,
            SliceType::B => 2,
        };
        if lists > 0 {
            num_ref_idx_active[..lists].copy_from_slice(&pps.num_ref_idx_default[..lists]);
            if r.flag()? {
                for n in &mut num_ref_idx_active[..lists] {
                    *n = 1 + r.ue_max(31, "num_ref_idx_active_minus1")? as u8;
                }
            }
            // Frames allow at most 16 references per list, fields 32.
            if num_ref_idx_active.iter().any(|&n| n > if field { 32 } else { 16 }) {
                return Err(Error::Invalid("num_ref_idx_active_minus1"));
            }
        }

        let mut ref_mods = [Vec::new(), Vec::new()];
        for (list, mods) in ref_mods.iter_mut().enumerate().take(lists) {
            if !r.flag()? {
                continue;
            }
            loop {
                let m = match r.ue_max(3, "modification_of_pic_nums_idc")? {
                    0 => RefMod::SubtractPicNum(1 + r.ue_max((1 << 17) - 1, "abs_diff_pic_num_minus1")?),
                    1 => RefMod::AddPicNum(1 + r.ue_max((1 << 17) - 1, "abs_diff_pic_num_minus1")?),
                    2 => RefMod::LongTermPicNum(r.ue_max(32, "long_term_pic_num")?),
                    _ => break,
                };
                if mods.len() > num_ref_idx_active[list] as usize {
                    return Err(Error::Invalid("too many reference list modifications"));
                }
                mods.push(m);
            }
        }

        let explicit_weights = match slice_type {
            SliceType::P => pps.weighted_pred,
            SliceType::B => pps.weighted_bipred_idc == 1,
            SliceType::I => false,
        };
        let pred_weights = if explicit_weights {
            let mut t = PredWeightTable {
                luma_log2_denom: r.ue_max(7, "luma_log2_weight_denom")? as u8,
                chroma_log2_denom: r.ue_max(7, "chroma_log2_weight_denom")? as u8,
                ..Default::default()
            };
            for list in 0..lists {
                for _ in 0..num_ref_idx_active[list] {
                    let mut w = Weight::default();
                    let pair = |r: &mut BitReader| -> Result<(i8, i8)> {
                        Ok((r.se_range(-128, 127, "weight")? as i8, r.se_range(-128, 127, "offset")? as i8))
                    };
                    if r.flag()? {
                        w.luma = Some(pair(&mut r)?);
                    }
                    if r.flag()? {
                        w.chroma = Some([pair(&mut r)?, pair(&mut r)?]);
                    }
                    t.weights[list].push(w);
                }
            }
            Some(t)
        } else {
            None
        };

        let marking = if nal_ref_idc == 0 {
            None
        } else if idr {
            Some(RefPicMarking::Idr { no_output_of_prior_pics: r.flag()?, long_term_reference: r.flag()? })
        } else if r.flag()? {
            let mut ops = Vec::new();
            loop {
                let op = match r.ue_max(6, "memory_management_control_operation")? {
                    0 => break,
                    1 => Mmco::ForgetShort { difference_of_pic_nums_minus1: r.ue_max(1 << 17, "difference_of_pic_nums_minus1")? },
                    2 => Mmco::ForgetLong { long_term_pic_num: r.ue_max(32, "long_term_pic_num")? },
                    3 => Mmco::ShortToLong {
                        difference_of_pic_nums_minus1: r.ue_max(1 << 17, "difference_of_pic_nums_minus1")?,
                        long_term_frame_idx: r.ue_max(15, "long_term_frame_idx")?,
                    },
                    4 => Mmco::MaxLongTermFrameIdx { plus1: r.ue_max(16, "max_long_term_frame_idx_plus1")? },
                    5 => Mmco::ForgetAll,
                    _ => Mmco::CurrentToLong { long_term_frame_idx: r.ue_max(15, "long_term_frame_idx")? },
                };
                if ops.len() >= 66 {
                    return Err(Error::Invalid("too many memory management operations"));
                }
                ops.push(op);
            }
            Some(RefPicMarking::Adaptive(ops))
        } else {
            Some(RefPicMarking::SlidingWindow)
        };

        let cabac_init_idc =
            if pps.cabac && slice_type != SliceType::I { r.ue_max(2, "cabac_init_idc")? as u8 } else { 0 };
        let qp = pps.pic_init_qp as i32 + r.se_range(-51, 51, "slice_qp_delta")?;
        if !(0..=51).contains(&qp) {
            return Err(Error::Invalid("slice QP out of range"));
        }

        let (mut disable_deblocking_filter_idc, mut alpha_c0_offset_div2, mut beta_offset_div2) = (0, 0, 0);
        if pps.deblocking_filter_control_present {
            disable_deblocking_filter_idc = r.ue_max(2, "disable_deblocking_filter_idc")? as u8;
            if disable_deblocking_filter_idc != 1 {
                alpha_c0_offset_div2 = r.se_range(-6, 6, "slice_alpha_c0_offset_div2")? as i8;
                beta_offset_div2 = r.se_range(-6, 6, "slice_beta_offset_div2")? as i8;
            }
        }

        if pps.cabac {
            while r.position().1 != 0 {
                if !r.flag()? {
                    return Err(Error::Invalid("cabac_alignment_one_bit"));
                }
            }
        }
        let (byte, bit) = r.position();
        if byte + 1 >= nal.len() {
            return Err(Error::Truncated);
        }

        Ok(SliceHeader {
            nal_ref_idc,
            idr,
            structure,
            mbaff,
            first_mb,
            slice_type,
            pps_id,
            frame_num,
            idr_pic_id,
            pic_order_cnt_lsb,
            delta_pic_order_cnt_bottom,
            delta_pic_order_cnt,
            direct_spatial_mv_pred,
            num_ref_idx_active,
            ref_mods,
            pred_weights,
            marking,
            cabac_init_idc,
            qp: qp as u8,
            disable_deblocking_filter_idc,
            alpha_c0_offset_div2,
            beta_offset_div2,
            data_offset: (r.unescaped_position().0 + 1, bit),
        })
    }

    /// True if `self` starts a new picture after a slice with header `prev`
    /// (H.264 7.4.1.2.4).
    pub fn starts_new_picture(&self, prev: &SliceHeader) -> bool {
        self.frame_num != prev.frame_num
            || self.structure != prev.structure
            || self.pps_id != prev.pps_id
            || (self.nal_ref_idc == 0) != (prev.nal_ref_idc == 0)
            || self.idr != prev.idr
            || self.idr_pic_id != prev.idr_pic_id
            || self.pic_order_cnt_lsb != prev.pic_order_cnt_lsb
            || self.delta_pic_order_cnt_bottom != prev.delta_pic_order_cnt_bottom
            || self.delta_pic_order_cnt != prev.delta_pic_order_cnt
    }
}
