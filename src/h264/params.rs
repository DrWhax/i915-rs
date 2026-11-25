//! Sequence and picture parameter sets.

use super::bits::BitReader;
use crate::error::{Error, Result};

/// Scaling lists in the order they are coded (zig-zag scan).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScalingLists {
    /// Intra Y, Cb, Cr, then inter Y, Cb, Cr.
    pub l4: [[u8; 16]; 6],
    /// Intra Y, inter Y.
    pub l8: [[u8; 64]; 2],
}

impl ScalingLists {
    pub const FLAT: Self = Self { l4: [[16; 16]; 6], l8: [[16; 64]; 2] };
}

const DEFAULT_4X4_INTRA: [u8; 16] = [6, 13, 13, 20, 20, 20, 28, 28, 28, 28, 32, 32, 32, 37, 37, 42];
const DEFAULT_4X4_INTER: [u8; 16] = [10, 14, 14, 20, 20, 20, 24, 24, 24, 24, 27, 27, 27, 30, 30, 34];
const DEFAULT_8X8_INTRA: [u8; 64] = [
    6, 10, 10, 13, 11, 13, 16, 16, 16, 16, 18, 18, 18, 18, 18, 23, 23, 23, 23, 23, 23, 25, 25, 25, 25, 25, 25, 25, 27,
    27, 27, 27, 27, 27, 27, 27, 29, 29, 29, 29, 29, 29, 29, 31, 31, 31, 31, 31, 31, 33, 33, 33, 33, 33, 36, 36, 36,
    36, 38, 38, 38, 40, 40, 42,
];
const DEFAULT_8X8_INTER: [u8; 64] = [
    9, 13, 13, 15, 13, 15, 17, 17, 17, 17, 19, 19, 19, 19, 19, 21, 21, 21, 21, 21, 21, 22, 22, 22, 22, 22, 22, 22, 24,
    24, 24, 24, 24, 24, 24, 24, 25, 25, 25, 25, 25, 25, 25, 27, 27, 27, 27, 27, 27, 28, 28, 28, 28, 28, 30, 30, 30,
    30, 32, 32, 32, 33, 33, 35,
];

/// Parses one scaling list. `Ok(None)` means "use the default list".
fn scaling_list<const N: usize>(r: &mut BitReader) -> Result<Option<[u8; N]>> {
    let mut list = [0u8; N];
    let (mut last, mut next) = (8i32, 8i32);
    for (j, out) in list.iter_mut().enumerate() {
        if next != 0 {
            let delta = r.se_range(-128, 127, "delta_scale")?;
            next = (last + delta + 256) % 256;
            if j == 0 && next == 0 {
                return Ok(None);
            }
        }
        *out = if next == 0 { last as u8 } else { next as u8 };
        last = *out as i32;
    }
    Ok(Some(list))
}

/// Parses the scaling lists of an SPS or PPS (4:2:0, so six 4x4 lists and, if
/// `with_8x8`, two 8x8 lists). `fallback` supplies lists 0, 3, 6 and 7 when
/// they are absent: the defaults (rule A) or the SPS lists (rule B).
fn scaling_lists(r: &mut BitReader, with_8x8: bool, fallback: &ScalingLists) -> Result<ScalingLists> {
    let mut s = ScalingLists::FLAT;
    for i in 0..6 {
        let parsed = if r.flag()? { Some(scaling_list::<16>(r)?) } else { None };
        s.l4[i] = match parsed {
            Some(Some(list)) => list,
            Some(None) => if i < 3 { DEFAULT_4X4_INTRA } else { DEFAULT_4X4_INTER },
            None if i == 0 || i == 3 => fallback.l4[i],
            None => s.l4[i - 1],
        };
    }
    for i in 0..2 {
        let parsed = if with_8x8 && r.flag()? { Some(scaling_list::<64>(r)?) } else { None };
        s.l8[i] = match parsed {
            Some(Some(list)) => list,
            Some(None) => if i == 0 { DEFAULT_8X8_INTRA } else { DEFAULT_8X8_INTER },
            None => fallback.l8[i],
        };
    }
    Ok(s)
}

const DEFAULTS: ScalingLists = ScalingLists {
    l4: [DEFAULT_4X4_INTRA, DEFAULT_4X4_INTRA, DEFAULT_4X4_INTRA, DEFAULT_4X4_INTER, DEFAULT_4X4_INTER, DEFAULT_4X4_INTER],
    l8: [DEFAULT_8X8_INTRA, DEFAULT_8X8_INTER],
};

#[derive(Clone, Debug)]
pub struct Sps {
    pub id: u8,
    pub profile_idc: u8,
    pub level_idc: u8,
    pub chroma_format_idc: u8,
    pub log2_max_frame_num: u8,
    pub poc_type: u8,
    pub log2_max_poc_lsb: u8,
    pub delta_pic_order_always_zero: bool,
    pub offset_for_non_ref_pic: i32,
    pub offset_for_top_to_bottom_field: i32,
    pub offsets_for_ref_frame: Vec<i32>,
    pub max_num_ref_frames: u8,
    pub gaps_in_frame_num_allowed: bool,
    pub width_mbs: u32,
    pub height_map_units: u32,
    pub frame_mbs_only: bool,
    pub mbaff: bool,
    pub direct_8x8_inference: bool,
    /// Left, right, top, bottom cropping in luma samples.
    pub crop: [u32; 4],
    /// `None` means flat scaling.
    pub scaling: Option<ScalingLists>,
    /// max_num_reorder_frames from the VUI, if the stream states it: the most
    /// frames that can precede a frame in decoding order yet follow it in output.
    pub max_num_reorder_frames: Option<u8>,
}

/// Reads vui_parameters() far enough to find max_num_reorder_frames.
fn vui_reorder_frames(r: &mut BitReader) -> Result<Option<u8>> {
    fn hrd(r: &mut BitReader) -> Result<()> {
        let count = 1 + r.ue_max(31, "cpb_cnt_minus1")?;
        r.bits(8)?;
        for _ in 0..count {
            r.ue()?;
            r.ue()?;
            r.flag()?;
        }
        r.bits(20)?;
        Ok(())
    }
    if r.flag()? && r.bits(8)? == 255 {
        r.bits(32)?; // sample aspect ratio
    }
    if r.flag()? {
        r.flag()?; // overscan
    }
    if r.flag()? {
        r.bits(4)?; // video format, full range
        if r.flag()? {
            r.bits(24)?; // colour description
        }
    }
    if r.flag()? {
        r.ue()?;
        r.ue()?; // chroma sample location
    }
    if r.flag()? {
        r.bits(32)?;
        r.bits(32)?;
        r.flag()?; // timing
    }
    let nal_hrd = r.flag()?;
    if nal_hrd {
        hrd(r)?;
    }
    let vcl_hrd = r.flag()?;
    if vcl_hrd {
        hrd(r)?;
    }
    if nal_hrd || vcl_hrd {
        r.flag()?;
    }
    r.flag()?; // pic_struct_present_flag
    if !r.flag()? {
        return Ok(None);
    }
    r.flag()?;
    for _ in 0..4 {
        r.ue()?;
    }
    Ok(Some(r.ue_max(16, "max_num_reorder_frames")? as u8))
}

impl Sps {
    pub fn height_mbs(&self) -> u32 {
        self.height_map_units * if self.frame_mbs_only { 1 } else { 2 }
    }
    /// How many decoded frames may have to be held back before the next one
    /// in output order is certain.
    pub fn reorder_depth(&self) -> usize {
        if self.poc_type == 2 {
            return 0; // output order is decoding order
        }
        if let Some(n) = self.max_num_reorder_frames {
            return n as usize;
        }
        // Otherwise the level's DPB size bounds it (Table A-1, MaxDpbMbs).
        let max_dpb_mbs = match self.level_idc {
            0..=10 => 396,
            11 => 900,
            12 | 13 | 20 => 2376,
            21 => 4752,
            22 | 30 => 8100,
            31 => 18000,
            32 => 20480,
            40 | 41 => 32768,
            42 => 34816,
            50 => 110400,
            51 | 52 => 184320,
            _ => 696320,
        };
        ((max_dpb_mbs / (self.width_mbs * self.height_mbs())) as usize).clamp(1, 16)
    }

    /// Visible size in luma samples.
    pub fn display_size(&self) -> (u32, u32) {
        (self.width_mbs * 16 - self.crop[0] - self.crop[1], self.height_mbs() * 16 - self.crop[2] - self.crop[3])
    }

    /// Parses an SPS NAL unit payload (after the NAL header byte).
    pub fn parse(payload: &[u8]) -> Result<Self> {
        let mut r = BitReader::new(payload);
        let profile_idc = r.bits(8)? as u8;
        r.bits(8)?; // constraint flags
        let level_idc = r.bits(8)? as u8;
        let id = r.ue_max(31, "seq_parameter_set_id")? as u8;

        let mut chroma_format_idc = 1;
        let mut scaling = None;
        if matches!(profile_idc, 100 | 110 | 122 | 244 | 44 | 83 | 86 | 118 | 128 | 138 | 139 | 134 | 135) {
            chroma_format_idc = r.ue_max(3, "chroma_format_idc")? as u8;
            if chroma_format_idc != 1 {
                return Err(Error::Unsupported("chroma format other than 4:2:0"));
            }
            if r.ue_max(6, "bit_depth_luma_minus8")? != 0 || r.ue_max(6, "bit_depth_chroma_minus8")? != 0 {
                return Err(Error::Unsupported("bit depth above 8"));
            }
            if r.flag()? {
                return Err(Error::Unsupported("lossless transform bypass"));
            }
            if r.flag()? {
                scaling = Some(scaling_lists(&mut r, true, &DEFAULTS)?);
            }
        }

        let log2_max_frame_num = 4 + r.ue_max(12, "log2_max_frame_num_minus4")? as u8;
        let poc_type = r.ue_max(2, "pic_order_cnt_type")? as u8;
        let mut log2_max_poc_lsb = 0;
        let mut delta_pic_order_always_zero = false;
        let (mut offset_for_non_ref_pic, mut offset_for_top_to_bottom_field) = (0, 0);
        let mut offsets_for_ref_frame = Vec::new();
        match poc_type {
            0 => log2_max_poc_lsb = 4 + r.ue_max(12, "log2_max_pic_order_cnt_lsb_minus4")? as u8,
            1 => {
                delta_pic_order_always_zero = r.flag()?;
                offset_for_non_ref_pic = r.se()?;
                offset_for_top_to_bottom_field = r.se()?;
                for _ in 0..r.ue_max(255, "num_ref_frames_in_pic_order_cnt_cycle")? {
                    offsets_for_ref_frame.push(r.se()?);
                }
            }
            _ => {}
        }

        let max_num_ref_frames = r.ue_max(16, "max_num_ref_frames")? as u8;
        let gaps_in_frame_num_allowed = r.flag()?;
        // The media engine handles at most 4096x4096.
        let width_mbs = 1 + r.ue_max(255, "pic_width_in_mbs_minus1")?;
        let height_map_units = 1 + r.ue_max(255, "pic_height_in_map_units_minus1")?;
        let frame_mbs_only = r.flag()?;
        let mbaff = !frame_mbs_only && r.flag()?;
        if !frame_mbs_only && height_map_units > 128 {
            return Err(Error::Invalid("picture too tall"));
        }
        let direct_8x8_inference = r.flag()?;
        if !frame_mbs_only && !direct_8x8_inference {
            return Err(Error::Invalid("direct_8x8_inference_flag must be 1 for interlaced"));
        }

        let mut crop = [0u32; 4];
        if r.flag()? {
            let unit_y = if frame_mbs_only { 2 } else { 4 };
            for (c, unit) in crop.iter_mut().zip([2, 2, unit_y, unit_y]) {
                *c = r.ue_max(4096, "frame crop offset")? * unit;
            }
        }
        let height_mbs = height_map_units * if frame_mbs_only { 1 } else { 2 };
        if crop[0] + crop[1] >= width_mbs * 16 || crop[2] + crop[3] >= height_mbs * 16 {
            return Err(Error::Invalid("cropping removes the whole picture"));
        }
        // The VUI only matters for output timing; a damaged one is ignored.
        let max_num_reorder_frames = if r.flag()? { vui_reorder_frames(&mut r).unwrap_or(None) } else { None };

        Ok(Sps {
            id,
            profile_idc,
            level_idc,
            chroma_format_idc,
            log2_max_frame_num,
            poc_type,
            log2_max_poc_lsb,
            delta_pic_order_always_zero,
            offset_for_non_ref_pic,
            offset_for_top_to_bottom_field,
            offsets_for_ref_frame,
            max_num_ref_frames,
            gaps_in_frame_num_allowed,
            width_mbs,
            height_map_units,
            frame_mbs_only,
            mbaff,
            direct_8x8_inference,
            crop,
            scaling,
            max_num_reorder_frames,
        })
    }
}

/// A PPS as coded. Its scaling lists depend on the SPS, which may arrive
/// later, so they are resolved by [`Pps::scaling`] at use.
#[derive(Clone, Debug)]
pub struct Pps {
    pub id: u8,
    pub sps_id: u8,
    pub cabac: bool,
    pub bottom_field_pic_order_present: bool,
    pub num_ref_idx_default: [u8; 2],
    pub weighted_pred: bool,
    pub weighted_bipred_idc: u8,
    pub pic_init_qp: i8,
    pub chroma_qp_index_offset: [i8; 2],
    pub deblocking_filter_control_present: bool,
    pub constrained_intra_pred: bool,
    pub redundant_pic_cnt_present: bool,
    pub transform_8x8: bool,
    /// Raw payload and bit position of the scaling lists, if present.
    scaling_at: Option<(Vec<u8>, usize)>,
}

impl Pps {
    /// A picture parameter set with every field zero or false and no scaling
    /// lists of its own, for callers that get the parameters already parsed
    /// (as a VA-API driver does) and fill in the public fields.
    pub fn blank() -> Self {
        Self {
            id: 0,
            sps_id: 0,
            cabac: false,
            bottom_field_pic_order_present: false,
            num_ref_idx_default: [1, 1],
            weighted_pred: false,
            weighted_bipred_idc: 0,
            pic_init_qp: 26,
            chroma_qp_index_offset: [0, 0],
            deblocking_filter_control_present: false,
            constrained_intra_pred: false,
            redundant_pic_cnt_present: false,
            transform_8x8: false,
            scaling_at: None,
        }
    }

    /// Parses a PPS NAL unit payload (after the NAL header byte).
    pub fn parse(payload: &[u8]) -> Result<Self> {
        let mut r = BitReader::new(payload);
        let id = r.ue_max(255, "pic_parameter_set_id")? as u8;
        let sps_id = r.ue_max(31, "seq_parameter_set_id")? as u8;
        let cabac = r.flag()?;
        let bottom_field_pic_order_present = r.flag()?;
        if r.ue_max(7, "num_slice_groups_minus1")? != 0 {
            return Err(Error::Unsupported("slice groups (FMO)"));
        }
        let l0 = 1 + r.ue_max(31, "num_ref_idx_l0_default_active_minus1")? as u8;
        let l1 = 1 + r.ue_max(31, "num_ref_idx_l1_default_active_minus1")? as u8;
        let weighted_pred = r.flag()?;
        let weighted_bipred_idc = r.bits(2)? as u8;
        if weighted_bipred_idc > 2 {
            return Err(Error::Invalid("weighted_bipred_idc"));
        }
        let pic_init_qp = 26 + r.se_range(-26, 25, "pic_init_qp_minus26")? as i8;
        r.se_range(-26, 25, "pic_init_qs_minus26")?;
        let cb = r.se_range(-12, 12, "chroma_qp_index_offset")? as i8;
        let deblocking_filter_control_present = r.flag()?;
        let constrained_intra_pred = r.flag()?;
        let redundant_pic_cnt_present = r.flag()?;

        let (mut transform_8x8, mut cr, mut scaling_at) = (false, cb, None);
        if r.more_rbsp_data() {
            transform_8x8 = r.flag()?;
            if r.flag()? {
                // Validate now with a stand-in fallback; resolve against the SPS later.
                let (byte, bit) = r.position();
                let consumed = bits_between(payload, byte, bit);
                scaling_lists(&mut r, transform_8x8, &ScalingLists::FLAT)?;
                scaling_at = Some((payload.to_vec(), consumed));
            }
            cr = r.se_range(-12, 12, "second_chroma_qp_index_offset")? as i8;
        }

        Ok(Pps {
            id,
            sps_id,
            cabac,
            bottom_field_pic_order_present,
            num_ref_idx_default: [l0, l1],
            weighted_pred,
            weighted_bipred_idc,
            pic_init_qp,
            chroma_qp_index_offset: [cb, cr],
            deblocking_filter_control_present,
            constrained_intra_pred,
            redundant_pic_cnt_present,
            transform_8x8,
            scaling_at,
        })
    }

    /// The scaling lists in effect for pictures using this PPS with `sps`.
    pub fn scaling(&self, sps: &Sps) -> Result<ScalingLists> {
        match &self.scaling_at {
            None => Ok(sps.scaling.clone().unwrap_or(ScalingLists::FLAT)),
            Some((payload, consumed)) => {
                let mut r = BitReader::new(payload);
                skip(&mut r, *consumed)?;
                scaling_lists(&mut r, self.transform_8x8, sps.scaling.as_ref().unwrap_or(&DEFAULTS))
            }
        }
    }
}

/// Number of RBSP bits a reader has consumed when it stands at raw (byte, bit).
fn bits_between(payload: &[u8], byte: usize, bit: u8) -> usize {
    let mut r = BitReader::new(payload);
    let mut n = 0;
    while r.position() != (byte, bit) && r.flag().is_ok() {
        n += 1;
    }
    n
}

fn skip(r: &mut BitReader, bits: usize) -> Result<()> {
    for _ in 0..bits {
        r.flag()?;
    }
    Ok(())
}
