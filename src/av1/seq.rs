//! AV1 sequence header OBU.

use super::bits::Reader;
use crate::error::{Error, Result};

/// seq_force_screen_content_tools / seq_force_integer_mv value meaning
/// "chosen per frame".
pub const SELECT: u8 = 2;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SequenceHeader {
    pub profile: u8,
    pub still_picture: bool,
    pub reduced_still_picture_header: bool,
    pub decoder_model_info_present: bool,
    pub equal_picture_interval: bool,
    pub buffer_removal_time_length: u8,
    pub frame_presentation_time_length: u8,
    /// Per operating point: (idc, decoder model present).
    pub operating_points: Vec<(u16, bool)>,
    pub frame_width_bits: u8,
    pub frame_height_bits: u8,
    pub max_frame_width: u32,
    pub max_frame_height: u32,
    pub frame_id_numbers_present: bool,
    pub delta_frame_id_length: u8,
    pub frame_id_length: u8,
    pub use_128x128_superblock: bool,
    pub enable_filter_intra: bool,
    pub enable_intra_edge_filter: bool,
    pub enable_interintra_compound: bool,
    pub enable_masked_compound: bool,
    pub enable_warped_motion: bool,
    pub enable_dual_filter: bool,
    pub enable_order_hint: bool,
    pub enable_jnt_comp: bool,
    pub enable_ref_frame_mvs: bool,
    pub seq_force_screen_content_tools: u8,
    pub seq_force_integer_mv: u8,
    pub order_hint_bits: u8,
    pub enable_superres: bool,
    pub enable_cdef: bool,
    pub enable_restoration: bool,
    pub bit_depth: u8,
    pub mono_chrome: bool,
    pub color_range: bool,
    pub subsampling_x: bool,
    pub subsampling_y: bool,
    pub separate_uv_delta_q: bool,
    pub film_grain_params_present: bool,
}

impl SequenceHeader {
    pub fn num_planes(&self) -> usize {
        if self.mono_chrome { 1 } else { 3 }
    }

    /// Parses a sequence header OBU payload.
    pub fn parse(payload: &[u8]) -> Result<Self> {
        let mut r = Reader::new(payload);
        let profile = r.f(3)? as u8;
        if profile > 2 {
            return Err(Error::Invalid("seq_profile"));
        }
        let still_picture = r.flag()?;
        let reduced = r.flag()?;
        if reduced && !still_picture {
            return Err(Error::Invalid("reduced_still_picture_header without still_picture"));
        }

        let mut decoder_model_info_present = false;
        let mut equal_picture_interval = false;
        let mut buffer_delay_length = 0;
        let (mut buffer_removal_time_length, mut frame_presentation_time_length) = (0, 0);
        let mut operating_points = Vec::new();
        if reduced {
            r.f(5)?; // seq_level_idx[0]
            operating_points.push((0, false));
        } else {
            if r.flag()? {
                // timing_info()
                r.f(32)?;
                r.f(32)?;
                equal_picture_interval = r.flag()?;
                if equal_picture_interval {
                    r.uvlc()?;
                }
                decoder_model_info_present = r.flag()?;
                if decoder_model_info_present {
                    buffer_delay_length = r.f(5)? + 1;
                    r.f(32)?;
                    buffer_removal_time_length = r.f(5)? as u8 + 1;
                    frame_presentation_time_length = r.f(5)? as u8 + 1;
                }
            }
            let initial_display_delay_present = r.flag()?;
            for _ in 0..=r.f(5)? {
                let idc = r.f(12)? as u16;
                if r.f(5)? > 7 {
                    r.flag()?; // seq_tier
                }
                let mut model = false;
                if decoder_model_info_present {
                    model = r.flag()?;
                    if model {
                        r.f(buffer_delay_length)?;
                        r.f(buffer_delay_length)?;
                        r.flag()?;
                    }
                }
                if initial_display_delay_present && r.flag()? {
                    r.f(4)?;
                }
                operating_points.push((idc, model));
            }
        }

        let frame_width_bits = r.f(4)? as u8 + 1;
        let frame_height_bits = r.f(4)? as u8 + 1;
        let max_frame_width = r.f(frame_width_bits as u32)? + 1;
        let max_frame_height = r.f(frame_height_bits as u32)? + 1;
        let frame_id_numbers_present = !reduced && r.flag()?;
        let (mut delta_frame_id_length, mut frame_id_length) = (0, 0);
        if frame_id_numbers_present {
            delta_frame_id_length = r.f(4)? as u8 + 2;
            frame_id_length = r.f(3)? as u8 + delta_frame_id_length + 1;
            if frame_id_length > 16 {
                return Err(Error::Invalid("frame id length"));
            }
        }
        let use_128x128_superblock = r.flag()?;
        let enable_filter_intra = r.flag()?;
        let enable_intra_edge_filter = r.flag()?;

        let mut s = SequenceHeader {
            profile,
            still_picture,
            reduced_still_picture_header: reduced,
            decoder_model_info_present,
            equal_picture_interval,
            buffer_removal_time_length,
            frame_presentation_time_length,
            operating_points,
            frame_width_bits,
            frame_height_bits,
            max_frame_width,
            max_frame_height,
            frame_id_numbers_present,
            delta_frame_id_length,
            frame_id_length,
            use_128x128_superblock,
            enable_filter_intra,
            enable_intra_edge_filter,
            enable_interintra_compound: false,
            enable_masked_compound: false,
            enable_warped_motion: false,
            enable_dual_filter: false,
            enable_order_hint: false,
            enable_jnt_comp: false,
            enable_ref_frame_mvs: false,
            seq_force_screen_content_tools: SELECT,
            seq_force_integer_mv: SELECT,
            order_hint_bits: 0,
            enable_superres: false,
            enable_cdef: false,
            enable_restoration: false,
            bit_depth: 8,
            mono_chrome: false,
            color_range: false,
            subsampling_x: true,
            subsampling_y: true,
            separate_uv_delta_q: false,
            film_grain_params_present: false,
        };

        if !reduced {
            s.enable_interintra_compound = r.flag()?;
            s.enable_masked_compound = r.flag()?;
            s.enable_warped_motion = r.flag()?;
            s.enable_dual_filter = r.flag()?;
            s.enable_order_hint = r.flag()?;
            if s.enable_order_hint {
                s.enable_jnt_comp = r.flag()?;
                s.enable_ref_frame_mvs = r.flag()?;
            }
            s.seq_force_screen_content_tools = if r.flag()? { SELECT } else { r.flag()? as u8 };
            s.seq_force_integer_mv = if s.seq_force_screen_content_tools > 0 {
                if r.flag()? { SELECT } else { r.flag()? as u8 }
            } else {
                SELECT
            };
            if s.enable_order_hint {
                s.order_hint_bits = r.f(3)? as u8 + 1;
            }
        }
        s.enable_superres = r.flag()?;
        s.enable_cdef = r.flag()?;
        s.enable_restoration = r.flag()?;

        // color_config()
        let high_bitdepth = r.flag()?;
        s.bit_depth = if profile == 2 && high_bitdepth {
            if r.flag()? { 12 } else { 10 }
        } else if high_bitdepth {
            10
        } else {
            8
        };
        s.mono_chrome = profile != 1 && r.flag()?;
        let (mut primaries, mut transfer, mut matrix) = (2, 2, 2);
        if r.flag()? {
            primaries = r.f(8)?;
            transfer = r.f(8)?;
            matrix = r.f(8)?;
        }
        if s.mono_chrome {
            s.color_range = r.flag()?;
        } else if primaries == 1 && transfer == 13 && matrix == 0 {
            s.color_range = true;
            s.subsampling_x = false;
            s.subsampling_y = false;
        } else {
            s.color_range = r.flag()?;
            match profile {
                0 => {}
                1 => {
                    s.subsampling_x = false;
                    s.subsampling_y = false;
                }
                _ => {
                    if s.bit_depth == 12 {
                        s.subsampling_x = r.flag()?;
                        s.subsampling_y = s.subsampling_x && r.flag()?;
                    } else {
                        s.subsampling_y = false;
                    }
                }
            }
            if s.subsampling_x && s.subsampling_y {
                r.f(2)?; // chroma_sample_position
            }
        }
        if !s.mono_chrome {
            s.separate_uv_delta_q = r.flag()?;
        }
        s.film_grain_params_present = r.flag()?;
        Ok(s)
    }
}
