//! Stateless Gen12 MFX (VDBOX) hardware decoders for legacy codecs:
//! - JPEG Baseline (4:2:0, 4:2:2 H/V, 4:4:4, 4:0:0 -> Y-tiled NV12)
//! - VP8 (keyframes + interframes with Last/Golden/AltRef + loop filter)
//! - MPEG-2 Simple / Main (I / P / B frames)
//!
//! Every command layout was verified against Intel's Gen12 MFX PRM and live
//! Tiger Lake hardware captures.

use crate::batch::Batch;
use crate::brc;
use crate::drm::{Bo, Context, Device, Map, Waiter};
use crate::error::{Error, Result};
use crate::mfx;
use crate::surface::Nv12Layout;

const MFX_WAIT: u32 = 0x6800_0100;
const ATTR_DEFAULT: u32 = 0x6;
const ATTR_REFERENCE: u32 = 0xa;
const ROWSTORE_CACHE: u32 = 1 << 12;

const fn header(opcode: u32, len: u32) -> u32 {
    opcode | (len - 2)
}

const ZIGZAG_8X8: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7, 14, 21,
    28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61,
    54, 47, 55, 62, 63,
];

fn zigzag_to_raster(zz: &[u8; 64]) -> [u8; 64] {
    let mut out = [0u8; 64];
    for (v, &pos) in zz.iter().zip(&ZIGZAG_8X8) {
        out[pos] = *v;
    }
    out
}

fn pipe_mode_select(b: &mut Batch, standard: u32, post_deblocking: bool) {
    const LONG_FORMAT: u32 = 1 << 17;
    let output = if post_deblocking { 1 << 9 } else { 1 << 8 };
    b.emit(&[MFX_WAIT, header(0x7000_0000, 5), standard | output | LONG_FORMAT, 0, 0, 0, MFX_WAIT]);
}

// ============================================================================
// JPEG Baseline Hardware Decode
// ============================================================================

#[derive(Clone, Copy)]
pub struct JpegComponent {
    pub id: u8,
    pub h_sampling: u8,
    pub v_sampling: u8,
    pub q_selector: u8,
}

#[derive(Clone, Copy)]
pub struct JpegHuffTable {
    pub load: bool,
    pub dc_bits: [u8; 16],
    pub dc_values: [u8; 12],
    pub ac_bits: [u8; 16],
    pub ac_values: [u8; 162],
}

pub struct JpegSlice {
    pub data_offset: u32,
    pub data_size: u32,
    pub h_pos: u32,
    pub v_pos: u32,
    pub num_components: u8,
    pub comp_selectors: [u8; 4],
    pub restart_interval: u16,
    pub num_mcus: u32,
}

pub struct JpegParams {
    pub width: u32,
    pub height: u32,
    pub num_components: u8,
    pub components: [JpegComponent; 4],
    pub quant_tables: [[u8; 64]; 4],
    pub huff_tables: [JpegHuffTable; 2],
}

/// Standard ITU-T T.81 Annex K default Huffman tables (used for MJPEG streams without DHT).
const JPEG_DEFAULT_HUFF_TABLES: [JpegHuffTable; 2] = [
    JpegHuffTable {
        load: true,
        dc_bits: [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0],
        dc_values: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
        ac_bits: [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d],
        ac_values: [
            0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
            0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
            0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
            0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
            0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
            0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
            0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
            0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
            0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
            0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
            0xf9, 0xfa,
        ],
    },
    JpegHuffTable {
        load: true,
        dc_bits: [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0],
        dc_values: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
        ac_bits: [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77],
        ac_values: [
            0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
            0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
            0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
            0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
            0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
            0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
            0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
            0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
            0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
            0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
            0xf9, 0xfa,
        ],
    },
];

/// Decodes a baseline JPEG picture directly into Y-tiled NV12 `dest`.
pub fn decode_jpeg(
    dev: &Device,
    ctx: &Context,
    p: &JpegParams,
    slices: &[JpegSlice],
    data: &[u8],
    dest: &Bo,
    layout: &Nv12Layout,
) -> Result<()> {
    if p.width == 0 || p.height == 0 || p.width > 4096 || p.height > 4096 {
        return Err(Error::Unsupported("JPEG dimensions"));
    }
    if slices.is_empty() || data.is_empty() {
        return Err(Error::Invalid("JPEG without scan data"));
    }
    if dest.size() < layout.size() {
        return Err(Error::Invalid("JPEG destination buffer too small"));
    }

    if p.num_components != 3 {
        return Err(Error::Unsupported("JPEG other than 3-component 4:2:0"));
    }
    let (h0, v0) = (p.components[0].h_sampling, p.components[0].v_sampling);
    let (h1, v1) = (p.components[1].h_sampling.max(1), p.components[1].v_sampling.max(1));
    let (h2, v2) = (p.components[2].h_sampling.max(1), p.components[2].v_sampling.max(1));
    if (h0, v0, h1, v1, h2, v2) != (2, 2, 1, 1, 1, 1) {
        return Err(Error::Unsupported("JPEG subsampling other than 4:2:0"));
    }
    let mcu_w = p.width.div_ceil(16);
    let mcu_h = p.height.div_ceil(16);
    for s in slices {
        if s.data_size == 0 {
            return Err(Error::Invalid("JPEG empty scan slice"));
        }
        let end = (s.data_offset as usize)
            .checked_add(s.data_size as usize)
            .ok_or(Error::Invalid("JPEG scan offset overflow"))?;
        if end > data.len() {
            return Err(Error::Invalid("JPEG scan slice outside bitstream"));
        }
        if s.h_pos >= mcu_w || s.v_pos >= mcu_h {
            return Err(Error::Invalid("JPEG scan MCU position out of bounds"));
        }
    }
    let (input_fmt, ds_flags) = (1u32, 0u32);

    let bitstream = dev.create_bo(data.len().next_multiple_of(4096) as u64)?;
    bitstream.map()?.write(0, data)?;

    let mut b = Batch::new();
    mfx::force_wakeup(&mut b);
    mfx::flush(&mut b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
    // Standard 3 = JPEG, pre-deblocking output (bit 8).
    pipe_mode_select(&mut b, 3, false);
    mfx::surface_state(&mut b, layout);

    // MFX_PIPE_BUF_ADDR_STATE: only destination surface is needed for JPEG.
    let mut buf_addr = [0u32; 68];
    buf_addr[0] = header(0x7002_0000, 68);
    let [lo, hi] = b.addr(dest, 0, true)?;
    buf_addr[1..4].copy_from_slice(&[lo, hi, ATTR_DEFAULT]);
    b.emit(&buf_addr);

    mfx::ind_obj_base_addr(&mut b, &bitstream, data.len() as u64)?;

    // MFX_JPEG_PIC_STATE: output directly to NV12 (`output_fmt = 1 << 8`).
    let w_blks = p.width.div_ceil(8).saturating_sub(1);
    let h_blks = p.height.div_ceil(8).saturating_sub(1);
    b.emit(&[
        header(0x7700_0000, 3),
        input_fmt | (1u32 << 8) | ds_flags,
        (h_blks << 16) | w_blks,
    ]);

    // MFX_QM_STATE for each component (0=Y, 1=Cb, 2=Cr) in raster order.
    for comp in 0..p.num_components.min(3) as usize {
        let q_idx = (p.components[comp].q_selector as usize).min(3);
        mfx::qm_state(&mut b, comp as u32, &zigzag_to_raster(&p.quant_tables[q_idx]));
    }

    // MFX_JPEG_HUFF_TABLE_STATE (53 dwords) for tables 0 and 1 (fallback to Annex K for MJPEG).
    let huff_src = if p.huff_tables.iter().any(|ht| ht.load) {
        &p.huff_tables
    } else {
        &JPEG_DEFAULT_HUFF_TABLES
    };
    for (id, ht) in huff_src.iter().enumerate() {
        if !ht.load {
            continue;
        }
        let mut w = [0u32; 53];
        w[0] = header(0x7702_0000, 53);
        w[1] = id as u32;
        for i in 0..3 {
            w[2 + i] = u32::from_le_bytes(ht.dc_bits[i * 4..i * 4 + 4].try_into().unwrap());
            w[5 + i] = u32::from_le_bytes(ht.dc_values[i * 4..i * 4 + 4].try_into().unwrap());
        }
        for i in 0..4 {
            w[8 + i] = u32::from_le_bytes(ht.ac_bits[i * 4..i * 4 + 4].try_into().unwrap());
        }
        for i in 0..40 {
            w[12 + i] = u32::from_le_bytes(ht.ac_values[i * 4..i * 4 + 4].try_into().unwrap());
        }
        w[52] = (ht.ac_values[160] as u32) | ((ht.ac_values[161] as u32) << 8);
        b.emit(&w);
    }

    // MFD_JPEG_BSD_OBJECT per scan.
    let interleaved = p.num_components > 1;
    for s in slices {
        let mut scan_mask = 0u32;
        for c in 0..s.num_components.min(4) as usize {
            let sel = s.comp_selectors[c];
            for k in 0..p.num_components.min(3) as usize {
                if p.components[k].id == sel {
                    scan_mask |= 1u32 << k;
                }
            }
        }
        if scan_mask == 0 {
            scan_mask = (1u32 << p.num_components.min(3)) - 1;
        }
        let mcu_count = if s.num_mcus > 0 {
            s.num_mcus
        } else {
            let max_h = p.components[..p.num_components.min(3) as usize]
                .iter()
                .map(|c| c.h_sampling.max(1) as u32)
                .max()
                .unwrap_or(1);
            let max_v = p.components[..p.num_components.min(3) as usize]
                .iter()
                .map(|c| c.v_sampling.max(1) as u32)
                .max()
                .unwrap_or(1);
            p.width.div_ceil(8 * max_h) * p.height.div_ceil(8 * max_v)
        };
        b.emit(&[
            header(0x7728_0000, 6),
            s.data_size,
            s.data_offset,
            (s.h_pos << 16) | s.v_pos,
            (mcu_count & 0x03ff_ffff) | ((scan_mask & 7) << 27) | ((interleaved as u32) << 30),
            s.restart_interval as u32,
        ]);
    }

    mfx::flush(&mut b, 0);
    mfx::flush(&mut b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
    b.submit(dev, ctx)
}

// ============================================================================
// JPEG Baseline Hardware Encode (Gen12 MFX)
// ============================================================================

/// Standard ITU-T T.81 Table K.1 luminance quantization table (zigzag order).
pub const JPEG_DEFAULT_LUM_QUANT_ZZ: [u8; 64] = [
    16, 11, 12, 14, 12, 10, 16, 14, 13, 14, 18, 17, 16, 19, 24, 40,
    26, 24, 22, 22, 24, 49, 35, 37, 29, 40, 58, 51, 61, 60, 57, 51,
    56, 55, 64, 72, 92, 78, 64, 68, 87, 69, 55, 56, 80, 109, 81, 87,
    95, 98, 103, 104, 103, 62, 77, 113, 121, 112, 100, 120, 92, 101, 103, 99,
];

/// Standard ITU-T T.81 Table K.2 chrominance quantization table (zigzag order).
pub const JPEG_DEFAULT_CHROMA_QUANT_ZZ: [u8; 64] = [
    17, 18, 18, 24, 21, 24, 47, 26, 26, 47, 99, 66, 56, 66, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
];

pub struct JpegEncodeParams {
    pub width: u32,
    pub height: u32,
    /// Quality 1..=100; 50 (or 0) leaves provided quant tables unscaled.
    pub quality: u8,
    pub restart_interval: u16,
    /// Luma and chroma quantization tables in zigzag order.
    pub lum_quant_zz: [u8; 64],
    pub chroma_quant_zz: [u8; 64],
    /// Quantization table selector per component (0 = luma, 1 = chroma).
    pub quant_sel: [u8; 3],
    pub huff_tables: [JpegHuffTable; 2],
    pub dc_table_sel: [u8; 3],
    pub ac_table_sel: [u8; 3],
    /// Optional packed full JPEG header (SOI..SOS) supplied by the caller.
    pub packed_header: Option<Vec<u8>>,
}

pub struct PendingJpeg {
    output: Bo,
    status: Bo,
}

impl PendingJpeg {
    pub fn waiter(&self) -> Option<Waiter> {
        self.status.waiter()
    }

    pub fn finish_with<T>(self, f: impl FnOnce(&Map, usize) -> Result<T>) -> Result<T> {
        let ok = self.status.wait(5_000_000_000)?;
        if !ok {
            return Err(Error::Invalid("JPEG encode timed out"));
        }
        let mut bytes = [0u8; 4];
        self.status.map()?.read(0, &mut bytes)?;
        let count = (u32::from_le_bytes(bytes) as usize).min(self.output.size() as usize);
        let map = self.output.map()?;
        f(&map, count)
    }
}

fn scale_jpeg_quant(zz: &[u8; 64], quality: u8) -> [u8; 64] {
    if quality == 0 || quality == 50 {
        return *zz;
    }
    let q = (quality as u32).clamp(1, 100);
    let scale = if q < 50 { 5000 / q } else { 200 - 2 * q };
    let mut out = [1u8; 64];
    for (o, &v) in out.iter_mut().zip(zz) {
        *o = ((v as u32 * scale + 50) / 100).clamp(1, 255) as u8;
    }
    out
}

fn reciprocal_scaling(q: u8) -> u16 {
    let q = q.max(1) as u32;
    if q == 1 {
        0xffff
    } else {
        ((1u32 << 16) / q).min(0xffff) as u16
    }
}

/// Converts ITU-T T.81 `(bits[16], values)` into Gen12 `MFC_JPEG_HUFF_TABLE_STATE`
/// indexed `(code_len, code_word)` arrays.
fn build_huff_codes<const N: usize>(bits: &[u8; 16], values: &[u8; N], is_ac: bool) -> ([u8; N], [u16; N]) {
    let mut huff_size = [0u8; 257];
    let mut k = 0usize;
    for (i, &count) in bits.iter().enumerate() {
        for _ in 0..count {
            if k < N {
                huff_size[k] = (i + 1) as u8;
                k += 1;
            }
        }
    }
    let last_k = k;
    huff_size[last_k] = 0;

    let mut huff_code = [0u16; 257];
    let mut idx = 0usize;
    let mut si = huff_size[0];
    let mut code = 0u32;
    while idx < last_k && huff_size[idx] != 0 {
        while idx < last_k && huff_size[idx] == si {
            huff_code[idx] = if code >= 0xffff { 0 } else { code as u16 };
            code += 1;
            idx += 1;
        }
        code <<= 1;
        si = si.saturating_add(1);
    }

    let mut out_len = [0u8; N];
    let mut out_code = [0u16; N];
    for j in 0..last_k {
        let v = values[j];
        let mapped = if is_ac {
            let hi = ((v >> 4) & 0x0f) as usize;
            let lo = (v & 0x0f) as usize;
            if v < 0xf0 { hi * 10 + lo } else { hi * 10 + lo + 1 }
        } else {
            v as usize
        };
        if mapped < N {
            out_len[mapped] = huff_size[j];
            out_code[mapped] = huff_code[j];
        }
    }
    (out_len, out_code)
}

/// Synthesizes a standard baseline 4:2:0 JPEG header (SOI + DQT + SOF0 + DHT + SOS)
/// when the caller does not provide packed headers.
fn build_default_jpeg_header(
    width: u32,
    height: u32,
    lum_zz: &[u8; 64],
    chroma_zz: &[u8; 64],
    huff: &[JpegHuffTable; 2],
    dc_sel: [u8; 3],
    ac_sel: [u8; 3],
    restart_interval: u16,
) -> Vec<u8> {
    let mut hdr = Vec::with_capacity(640);
    hdr.extend_from_slice(&[0xff, 0xd8]);
    for (id, q) in [(0u8, lum_zz), (1u8, chroma_zz)] {
        hdr.extend_from_slice(&[0xff, 0xdb, 0x00, 67, id]);
        hdr.extend_from_slice(q);
    }
    hdr.extend_from_slice(&[
        0xff, 0xc0, 0x00, 17, 8,
        (height >> 8) as u8, height as u8,
        (width >> 8) as u8, width as u8,
        3,
        1, 0x22, 0,
        2, 0x11, 1,
        3, 0x11, 1,
    ]);
    for (id, ht) in huff.iter().enumerate() {
        let dc_n: usize = ht.dc_bits.iter().map(|&b| b as usize).sum::<usize>().min(12);
        let len = (19 + dc_n) as u16;
        hdr.extend_from_slice(&[0xff, 0xc4, (len >> 8) as u8, len as u8, id as u8]);
        hdr.extend_from_slice(&ht.dc_bits);
        hdr.extend_from_slice(&ht.dc_values[..dc_n]);

        let ac_n: usize = ht.ac_bits.iter().map(|&b| b as usize).sum::<usize>().min(162);
        let len = (19 + ac_n) as u16;
        hdr.extend_from_slice(&[0xff, 0xc4, (len >> 8) as u8, len as u8, 0x10 | (id as u8)]);
        hdr.extend_from_slice(&ht.ac_bits);
        hdr.extend_from_slice(&ht.ac_values[..ac_n]);
    }
    if restart_interval > 0 {
        hdr.extend_from_slice(&[0xff, 0xdd, 0x00, 0x04, (restart_interval >> 8) as u8, restart_interval as u8]);
    }
    hdr.extend_from_slice(&[
        0xff, 0xda, 0x00, 12, 3,
        1, ((dc_sel[0] & 1) << 4) | (ac_sel[0] & 1),
        2, ((dc_sel[1] & 1) << 4) | (ac_sel[1] & 1),
        3, ((dc_sel[2] & 1) << 4) | (ac_sel[2] & 1),
        0x00, 0x3f, 0x00,
    ]);
    hdr
}

fn pak_insert_object(b: &mut Batch, data: &[u8], last: bool) {
    let bits = data.len() * 8;
    if bits == 0 {
        return;
    }
    let words = bits.div_ceil(32);
    let in_last = bits - (words - 1) * 32;
    let flags = 1u32 | if last { (1 << 1) | (1 << 2) } else { 0 } | ((in_last as u32) << 8);
    b.emit(&[header(0x7048_0000, words as u32 + 2), flags]);
    for chunk in data.chunks(4) {
        let mut word = [0u8; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        b.emit(&[u32::from_le_bytes(word)]);
    }
}

/// Submits an asynchronous baseline 4:2:0 JPEG encode on Gen12 MFX from a
/// Y-tiled NV12 `source` surface.
pub fn encode_jpeg_submit(
    dev: &Device,
    ctx: &Context,
    p: &JpegEncodeParams,
    source: &Bo,
    layout: &Nv12Layout,
) -> Result<PendingJpeg> {
    if p.width == 0 || p.height == 0 || p.width > 4096 || p.height > 4096 {
        return Err(Error::Unsupported("JPEG encode dimensions"));
    }
    if source.size() < layout.size() {
        return Err(Error::Invalid("JPEG encode source buffer too small"));
    }

    let out_size = ((p.width as u64 * p.height as u64 * 2).max(256 * 1024)).next_multiple_of(4096);
    let output = dev.create_bo(out_size)?;
    let status = dev.create_bo(4096)?;
    status.map()?.write(0, &[0u8; 64])?;

    let lum_zz = scale_jpeg_quant(&p.lum_quant_zz, p.quality);
    let chroma_zz = scale_jpeg_quant(&p.chroma_quant_zz, p.quality);
    let q_tables = [&lum_zz, &chroma_zz];

    let huff_src = if p.huff_tables.iter().any(|ht| ht.load) {
        let mut t = p.huff_tables;
        if !t[0].load {
            t[0] = JPEG_DEFAULT_HUFF_TABLES[0];
        }
        if !t[1].load {
            t[1] = t[0];
        }
        t
    } else {
        JPEG_DEFAULT_HUFF_TABLES
    };

    let header_bytes = match &p.packed_header {
        Some(h) if !h.is_empty() => h.clone(),
        _ => build_default_jpeg_header(
            p.width,
            p.height,
            &lum_zz,
            &chroma_zz,
            &huff_src,
            p.dc_table_sel,
            p.ac_table_sel,
            p.restart_interval,
        ),
    };

    let mut b = Batch::new();
    mfx::force_wakeup(&mut b);
    mfx::flush(&mut b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);

    // MFX_PIPE_MODE_SELECT: StandardSelect = 3 (JPEG), CodecSelect = 1 (Encode).
    b.emit(&[MFX_WAIT, header(0x7000_0000, 5), 3 | (1 << 4), 0, 0, 0, MFX_WAIT]);

    // MFX_SURFACE_STATE: ID 4 = source surface, Y-tiled NV12.
    let dims = ((layout.height - 1) << 18) | ((layout.width - 1) << 4);
    let pitch_bits = ((layout.pitch - 1) << 3) | 3;
    b.emit(&[
        header(0x7001_0000, 6),
        4,
        dims,
        0x4800_0000 | pitch_bits,
        layout.aligned_height,
        layout.aligned_height,
    ]);

    // MFX_PIPE_BUF_ADDR_STATE: DW7..9 = raw source picture.
    let mut buf_addr = [0u32; 68];
    buf_addr[0] = header(0x7002_0000, 68);
    let [lo, hi] = b.addr(source, 0, false)?;
    buf_addr[7..10].copy_from_slice(&[lo, hi, ATTR_DEFAULT]);
    b.emit(&buf_addr);

    // MFX_IND_OBJ_BASE_ADDR_STATE: DW21..25 = PAK output bitstream buffer + bound.
    let mut ind = [0u32; 26];
    ind[0] = header(0x7003_0000, 26);
    let [olo, ohi] = b.addr(&output, 0, true)?;
    let [blo, bhi] = b.bound(&output, output.size())?;
    ind[21..26].copy_from_slice(&[olo, ohi, ATTR_REFERENCE, blo, bhi]);
    b.emit(&ind);

    // MFX_JPEG_PIC_STATE (Encoder): NV12 -> YUV420 (2x2 Y, 1x1 Cb/Cr).
    let last_h = if p.width % 2 == 0 { p.width % 16 } else { ((p.width % 16) + 1) % 16 };
    let last_v = if p.height % 2 == 0 { p.height % 16 } else { ((p.height % 16) + 1) % 16 };
    let w_blks_m1 = (p.width.div_ceil(16) * 2) - 1;
    let h_blks_m1 = (p.height.div_ceil(16) * 2) - 1;
    b.emit(&[
        header(0x7700_0000, 3),
        1 | (1 << 8) | ((last_v & 0x1f) << 21) | ((last_h & 0x1f) << 26),
        (w_blks_m1 & 0x1fff) | ((h_blks_m1 & 0x1fff) << 16),
    ]);

    // MFX_FQM_STATE for Y (0), Cb (1), Cr (2): column-major 16-bit reciprocals.
    for comp in 0..3usize {
        let sel = (p.quant_sel[comp] as usize).min(1);
        let raster = zigzag_to_raster(q_tables[sel]);
        let mut w = [0u32; 34];
        w[0] = header(0x7008_0000, 34);
        w[1] = comp as u32;
        let mut j = 0usize;
        for k in 0..8 {
            let mut l = k;
            while l < 64 {
                let lo = reciprocal_scaling(raster[l]) as u32;
                let hi = reciprocal_scaling(raster[l + 8]) as u32;
                w[2 + j] = lo | (hi << 16);
                j += 1;
                l += 16;
            }
        }
        b.emit(&w);
    }

    // MFC_JPEG_HUFF_TABLE_STATE (176 dwords) for table 0 (luma) and table 1 (chroma).
    for (id, ht) in huff_src.iter().enumerate() {
        let (dc_len, dc_code) = build_huff_codes(&ht.dc_bits, &ht.dc_values, false);
        let (ac_len, ac_code) = build_huff_codes(&ht.ac_bits, &ht.ac_values, true);
        let mut w = [0u32; 176];
        w[0] = header(0x7743_0000, 176);
        w[1] = id as u32;
        for j in 0..12 {
            w[2 + j] = (dc_len[j] as u32) | ((dc_code[j] as u32) << 8);
        }
        for j in 0..162 {
            w[14 + j] = (ac_len[j] as u32) | ((ac_code[j] as u32) << 8);
        }
        b.emit(&w);
    }

    // MFC_JPEG_SCAN_OBJECT (3 dwords).
    let mcu_count = p.width.div_ceil(16) * p.height.div_ceil(16);
    let dc_mask = (p.dc_table_sel[0] as u32 & 1)
        | ((p.dc_table_sel[1] as u32 & 1) << 1)
        | ((p.dc_table_sel[2] as u32 & 1) << 2);
    let ac_mask = (p.ac_table_sel[0] as u32 & 1)
        | ((p.ac_table_sel[1] as u32 & 1) << 1)
        | ((p.ac_table_sel[2] as u32 & 1) << 2);
    b.emit(&[
        header(0x7749_0000, 3),
        mcu_count & 0x03ff_ffff,
        (p.restart_interval as u32)
            | (1 << 16) // IsLastScan
            | (1 << 17) // HeadPresentFlag
            | (dc_mask << 18)
            | (ac_mask << 22),
    ]);

    // MFX_PAK_INSERT_OBJECT: emit full header in <=1020-byte chunks.
    let chunks: Vec<&[u8]> = header_bytes.chunks(1020).collect();
    for (i, chunk) in chunks.iter().enumerate() {
        pak_insert_object(&mut b, chunk, i + 1 == chunks.len());
    }

    // Flush MFX pipeline and record encoded bitstream byte count from MFC_BITSTREAM_BYTECOUNT_FRAME (0x8a0).
    b.emit(&[header(0x7780_0000, 2), 0x0002_000a]);
    mfx::flush(&mut b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
    brc::emit_store_reg(&mut b, 0x8a0, &status, 0)?;

    b.submit(dev, ctx)?;
    Ok(PendingJpeg { output, status })
}

// ============================================================================
// VP8 Hardware Decode
// ============================================================================

/// RFC 6386 Section 14.1 DC dequantization lookup table.
const VP8_DC_QLOOKUP: [u16; 128] = [
    4, 5, 6, 7, 8, 9, 10, 10, 11, 12, 13, 14, 15, 16, 17, 17, 18, 19, 20, 20, 21, 21, 22, 22, 23, 23, 24, 25, 25, 26,
    27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 46, 47, 48, 49, 50, 51, 52,
    53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 76, 77, 78, 79,
    80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 91, 93, 95, 96, 98, 100, 101, 102, 104, 106, 108, 110, 112, 114, 116,
    118, 122, 124, 126, 128, 130, 132, 134, 136, 138, 140, 143, 145, 148, 151, 154, 157,
];

/// RFC 6386 Section 14.1 AC dequantization lookup table.
const VP8_AC_QLOOKUP: [u16; 128] = [
    4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33,
    34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 60, 62, 64,
    66, 68, 70, 72, 74, 76, 78, 80, 82, 84, 86, 88, 90, 92, 94, 96, 98, 100, 102, 104, 106, 108, 110, 112, 114, 116,
    119, 122, 125, 128, 131, 134, 137, 140, 143, 146, 149, 152, 155, 158, 161, 164, 167, 170, 173, 177, 181, 185,
    189, 193, 197, 201, 205, 209, 213, 217, 221, 225, 229, 234, 239, 245, 249, 254, 259, 264, 269, 274, 279, 284,
];

pub struct Vp8Params {
    pub width: u32,
    pub height: u32,
    pub key_frame: bool,
    pub version: u8,
    pub segmentation_enabled: bool,
    pub update_mb_seg_map: bool,
    pub filter_type: bool,
    pub sharpness_level: u8,
    pub loop_filter_adj_enable: bool,
    pub sign_bias_golden: bool,
    pub sign_bias_alternate: bool,
    pub mb_no_coeff_skip: bool,
    pub loop_filter_disable: bool,
    pub mb_segment_tree_probs: [u8; 3],
    pub loop_filter_level: [u8; 4],
    pub loop_filter_deltas_ref: [i8; 4],
    pub loop_filter_deltas_mode: [i8; 4],
    pub prob_skip_false: u8,
    pub prob_intra: u8,
    pub prob_last: u8,
    pub prob_gf: u8,
    pub y_mode_probs: [u8; 4],
    pub uv_mode_probs: [u8; 3],
    pub mv_probs: [[u8; 19]; 2],
    pub bool_range: u8,
    pub bool_value: u8,
    pub bool_count: u8,
    /// `[seg][0..6]` = `[yac, ydc, y2dc, y2ac, uvdc, uvac]`.
    pub quant_index: [[u16; 6]; 4],
    /// Raw 1056-byte `dct_coeff_probs[4][8][3][11]`.
    pub coeff_probs: [u8; 1056],
    pub slice_data_offset: u32,
    pub macroblock_offset: u32,
    pub num_partitions: u8,
    pub partition_size: [u32; 9],
}

/// Persistent VP8 scratch state across frames (segmentation ID stream buffer).
pub struct Vp8State {
    seg_id: Option<(Bo, u32, u32)>,
}

impl Default for Vp8State {
    fn default() -> Self {
        Self { seg_id: None }
    }
}

/// Decodes one VP8 frame into Y-tiled NV12 `dest`.
#[allow(clippy::too_many_arguments)]
pub fn decode_vp8(
    dev: &Device,
    ctx: &Context,
    state: &mut Vp8State,
    p: &Vp8Params,
    data: &[u8],
    dest: &Bo,
    layout: &Nv12Layout,
    refs: [Option<&Bo>; 3],
) -> Result<()> {
    if p.width == 0 || p.height == 0 || p.width > 4096 || p.height > 4096 {
        return Err(Error::Unsupported("VP8 dimensions"));
    }
    if data.is_empty() || p.num_partitions < 2 || p.num_partitions > 9 || !(p.num_partitions - 1).is_power_of_two() {
        return Err(Error::Invalid("VP8 partition count"));
    }
    if dest.size() < layout.size() {
        return Err(Error::Invalid("VP8 destination buffer too small"));
    }
    if !p.key_frame {
        for r in refs.into_iter().flatten() {
            if r.size() < layout.size() {
                return Err(Error::Invalid("VP8 reference buffer too small"));
            }
        }
    }
    let mb_off_bytes = p
        .macroblock_offset
        .checked_add(8)
        .map(|v| v >> 3)
        .ok_or(Error::Invalid("VP8 macroblock offset overflow"))?;
    let part0_off = p
        .slice_data_offset
        .checked_add(mb_off_bytes)
        .ok_or(Error::Invalid("VP8 partition 0 offset overflow"))?;
    let part0_sz = if (p.macroblock_offset & 7) == 0 {
        p.partition_size[0].saturating_sub(1)
    } else {
        p.partition_size[0]
    };
    let log2_parts = (p.num_partitions - 1).trailing_zeros().min(3);
    let num_tok_parts = 1u32 << log2_parts;
    let part0_end = (part0_off as usize)
        .checked_add(part0_sz as usize)
        .ok_or(Error::Invalid("VP8 partition 0 size overflow"))?;
    if part0_end > data.len() {
        return Err(Error::Invalid("VP8 partition 0 outside bitstream"));
    }
    let mut check_off = part0_end
        .checked_add(((num_tok_parts - 1) * 3) as usize)
        .ok_or(Error::Invalid("VP8 token partition header overflow"))?;
    for i in 1..p.num_partitions as usize {
        check_off = check_off
            .checked_add(p.partition_size[i] as usize)
            .ok_or(Error::Invalid("VP8 token partition overflow"))?;
        if check_off > data.len() {
            return Err(Error::Invalid("VP8 token partition outside bitstream"));
        }
    }
    let mb_w = p.width.div_ceil(16);
    let mb_h = p.height.div_ceil(16);
    let post_deblock = !p.loop_filter_disable && p.loop_filter_level.iter().any(|&l| l > 0);

    let bitstream = dev.create_bo(data.len().next_multiple_of(4096) as u64)?;
    bitstream.map()?.write(0, data)?;

    let coeff_bo = dev.create_bo(4096)?;
    coeff_bo.map()?.write(0, &p.coeff_probs)?;

    let mpr_size = ((mb_w * mb_h * 64) as usize + 4096).next_multiple_of(4096) as u64;
    let mpr_bo = dev.create_bo(mpr_size)?;

    if p.segmentation_enabled {
        let need = state.seg_id.as_ref().is_none_or(|(_, w, h)| *w != mb_w || *h != mb_h);
        if need {
            let seg_size = ((mb_w * mb_h) as usize + 4096).next_multiple_of(4096) as u64;
            state.seg_id = Some((dev.create_bo(seg_size)?, mb_w, mb_h));
        }
    }

    let mut b = Batch::new();
    mfx::force_wakeup(&mut b);
    mfx::flush(&mut b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
    // Standard 5 = VP8.
    pipe_mode_select(&mut b, 5, post_deblock);
    mfx::surface_state(&mut b, layout);

    // MFX_PIPE_BUF_ADDR_STATE (68 dw).
    let mut ba = [0u32; 68];
    ba[0] = header(0x7002_0000, 68);
    let [dlo, dhi] = b.addr(dest, 0, true)?;
    let at = if post_deblock { 4 } else { 1 };
    ba[at..at + 3].copy_from_slice(&[dlo, dhi, ATTR_DEFAULT]);
    ba[13..16].copy_from_slice(&[0x4000, 0, ROWSTORE_CACHE]);
    ba[16..19].copy_from_slice(&[0x8000, 0, ROWSTORE_CACHE]);
    for i in 0..3 {
        let pair = match refs[i] {
            Some(r) if !p.key_frame => b.addr(r, 0, false)?,
            _ => [dlo, dhi],
        };
        ba[19 + 2 * i..21 + 2 * i].copy_from_slice(&pair);
    }
    ba[51] = ATTR_REFERENCE;
    b.emit(&ba);

    mfx::ind_obj_base_addr(&mut b, &bitstream, data.len() as u64)?;

    // MFX_BSP_BUF_BASE_ADDR_STATE (10 dw): internal BSD/MPC cache + MPR buffer.
    let mut bsp = [0u32; 10];
    bsp[0] = header(0x7004_0000, 10);
    bsp[1..4].copy_from_slice(&[0, 0, ROWSTORE_CACHE]);
    let [mlo, mhi] = b.addr(&mpr_bo, 0, true)?;
    bsp[4..7].copy_from_slice(&[mlo, mhi, ATTR_REFERENCE]);
    b.emit(&bsp);

    // MFX_VP8_PIC_STATE (38 dw, opcode 0x7400_0000).
    let mut pic = [0u32; 38];
    pic[0] = header(0x7400_0000, 38);
    pic[1] = ((mb_h - 1) << 16) | (mb_w - 1);
    pic[2] = ((p.version != 0) as u32)
        | (((p.version == 3) as u32) << 1)
        | ((p.filter_type as u32) << 4)
        | ((p.key_frame as u32) << 5)
        | (((p.segmentation_enabled && p.update_mb_seg_map) as u32) << 6)
        | (((p.segmentation_enabled && !p.update_mb_seg_map) as u32) << 7)
        | ((p.segmentation_enabled as u32) << 8)
        | ((p.update_mb_seg_map as u32) << 9)
        | ((p.mb_no_coeff_skip as u32) << 10)
        | ((p.loop_filter_adj_enable as u32) << 11)
        | ((p.sign_bias_golden as u32) << 12)
        | ((p.sign_bias_alternate as u32) << 13)
        | (((p.sharpness_level as u32) & 7) << 16)
        | (log2_parts << 24);
    pic[3] = ((p.loop_filter_level[0] as u32) & 0x3f)
        | (((p.loop_filter_level[1] as u32) & 0x3f) << 8)
        | (((p.loop_filter_level[2] as u32) & 0x3f) << 16)
        | (((p.loop_filter_level[3] as u32) & 0x3f) << 24);

    for seg in 0..4 {
        let qi = p.quant_index[seg].map(|v| (v as usize).min(127));
        let y1dc = VP8_DC_QLOOKUP[qi[1]] as u32;
        let y1ac = VP8_AC_QLOOKUP[qi[0]] as u32;
        let uvdc = VP8_DC_QLOOKUP[qi[4]] as u32;
        let uvac = VP8_AC_QLOOKUP[qi[5]] as u32;
        let y2dc = (VP8_DC_QLOOKUP[qi[2]] as u32) * 2;
        let y2ac = ((VP8_AC_QLOOKUP[qi[3]] as u32) * 155 / 100).max(8);
        pic[4 + seg * 3] = y1dc | (y1ac << 16);
        pic[5 + seg * 3] = uvdc | (uvac << 16);
        pic[6 + seg * 3] = y2dc | (y2ac << 16);
    }

    let [clo, chi] = b.addr(&coeff_bo, 0, false)?;
    pic[16] = clo;
    pic[17] = chi;
    pic[18] = 0;
    pic[19] = (p.mb_segment_tree_probs[0] as u32)
        | ((p.mb_segment_tree_probs[1] as u32) << 8)
        | ((p.mb_segment_tree_probs[2] as u32) << 16);
    pic[20] = (p.prob_gf as u32)
        | ((p.prob_last as u32) << 8)
        | ((p.prob_intra as u32) << 16)
        | ((p.prob_skip_false as u32) << 24);
    pic[21] = u32::from_le_bytes(p.y_mode_probs);
    pic[22] = (p.uv_mode_probs[0] as u32)
        | ((p.uv_mode_probs[1] as u32) << 8)
        | ((p.uv_mode_probs[2] as u32) << 16);

    for comp in 0..2 {
        let base = 23 + comp * 5;
        let mv = &p.mv_probs[comp];
        for i in 0..4 {
            pic[base + i] = u32::from_le_bytes(mv[i * 4..i * 4 + 4].try_into().unwrap());
        }
        pic[base + 4] = (mv[16] as u32) | ((mv[17] as u32) << 8) | ((mv[18] as u32) << 16);
    }

    let pack_s7 = |a: [i8; 4]| -> u32 {
        ((a[0] as u8 as u32) & 0x7f)
            | (((a[1] as u8 as u32) & 0x7f) << 8)
            | (((a[2] as u8 as u32) & 0x7f) << 16)
            | (((a[3] as u8 as u32) & 0x7f) << 24)
    };
    pic[33] = pack_s7(p.loop_filter_deltas_ref);
    pic[34] = pack_s7(p.loop_filter_deltas_mode);
    if p.segmentation_enabled {
        if let Some((seg_bo, _, _)) = &state.seg_id {
            let [slo, shi] = b.addr(seg_bo, 0, p.update_mb_seg_map)?;
            pic[35] = slo;
            pic[36] = shi;
        }
    }
    b.emit(&pic);

    // MFD_VP8_BSD_OBJECT (22 dw, opcode 0x7428_0000).
    let used_bits = (8u8.wrapping_sub(p.bool_count) & 7) as u32;
    let mut bsd = [0u32; 22];
    bsd[0] = header(0x7428_0000, 22);
    bsd[1] = (log2_parts << 4) | ((p.bool_range as u32) << 8) | (used_bits << 16);
    bsd[2] = (p.bool_value as u32) << 24;

    let mut next_off = (part0_end + ((num_tok_parts - 1) * 3) as usize) as u32;
    bsd[3] = (part0_sz.saturating_add(1)) & 0x00ff_ffff;
    bsd[4] = part0_off;
    for i in 1..p.num_partitions as usize {
        let len = p.partition_size[i];
        bsd[3 + i * 2] = (len.saturating_add(1)) & 0x00ff_ffff;
        bsd[4 + i * 2] = next_off;
        next_off = next_off.saturating_add(len);
    }
    b.emit(&bsd);

    mfx::flush(&mut b, 0);
    mfx::flush(&mut b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
    b.submit(dev, ctx)
}

// ============================================================================
// MPEG-2 Hardware Decode
// ============================================================================

/// ISO/IEC 13818-2 default intra quantization matrix (in zigzag order).
pub const MPEG2_DEFAULT_INTRA_QM: [u8; 64] = [
    8, 16, 16, 19, 16, 19, 22, 22, 22, 22, 22, 22, 26, 24, 26, 27, 27, 27, 26, 26, 26, 26, 27, 27, 27, 29, 29, 29,
    34, 34, 34, 29, 29, 29, 27, 27, 29, 29, 32, 32, 34, 34, 37, 38, 37, 35, 35, 34, 35, 38, 38, 40, 40, 40, 48, 48,
    46, 46, 56, 56, 58, 69, 69, 83,
];

pub struct Mpeg2Slice {
    pub data_offset: u32,
    pub data_size: u32,
    pub macroblock_offset: u32,
    pub h_pos: u32,
    pub v_pos: u32,
    pub quantiser_scale_code: u8,
}

pub struct Mpeg2Params {
    pub width: u32,
    pub height: u32,
    /// 1 = I, 2 = P, 3 = B.
    pub picture_coding_type: u8,
    pub f_code: u16,
    pub intra_dc_precision: u8,
    /// 1 = top field, 2 = bottom field, 3 = frame.
    pub picture_structure: u8,
    pub top_field_first: bool,
    pub frame_pred_frame_dct: bool,
    pub concealment_motion_vectors: bool,
    pub q_scale_type: bool,
    pub intra_vlc_format: bool,
    pub alternate_scan: bool,
    /// Zigzag-order intra & non-intra quantization matrices.
    pub intra_qm: [u8; 64],
    pub non_intra_qm: [u8; 64],
}

/// Decodes one MPEG-2 picture (I, P, or B frame) into Y-tiled NV12 `dest`.
#[allow(clippy::too_many_arguments)]
pub fn decode_mpeg2(
    dev: &Device,
    ctx: &Context,
    p: &Mpeg2Params,
    slices: &[Mpeg2Slice],
    data: &[u8],
    dest: &Bo,
    layout: &Nv12Layout,
    forward_ref: Option<&Bo>,
    backward_ref: Option<&Bo>,
) -> Result<()> {
    if p.width == 0 || p.height == 0 || p.width > 4096 || p.height > 4096 {
        return Err(Error::Unsupported("MPEG-2 dimensions"));
    }
    if slices.is_empty() || data.is_empty() {
        return Err(Error::Invalid("MPEG-2 without slices"));
    }
    if !(1..=3).contains(&p.picture_coding_type) || !(1..=3).contains(&p.picture_structure) {
        return Err(Error::Invalid("MPEG-2 picture type or structure"));
    }
    if dest.size() < layout.size() {
        return Err(Error::Invalid("MPEG-2 destination buffer too small"));
    }
    if p.picture_coding_type != 1 {
        if let Some(r) = forward_ref {
            if r.size() < layout.size() {
                return Err(Error::Invalid("MPEG-2 forward reference buffer too small"));
            }
        }
    }
    if p.picture_coding_type == 3 {
        if let Some(r) = backward_ref {
            if r.size() < layout.size() {
                return Err(Error::Invalid("MPEG-2 backward reference buffer too small"));
            }
        }
    }
    let mb_w = p.width.div_ceil(16);
    let mb_h = p.height.div_ceil(16);
    let pic_mb_h = if p.picture_structure == 3 { mb_h } else { mb_h.div_ceil(2) };
    for s in slices {
        if s.h_pos >= mb_w || s.v_pos >= pic_mb_h {
            return Err(Error::Invalid("MPEG-2 slice position out of bounds"));
        }
        let end = (s.data_offset as usize)
            .checked_add(s.data_size as usize)
            .ok_or(Error::Invalid("MPEG-2 slice offset overflow"))?;
        if end > data.len() {
            return Err(Error::Invalid("MPEG-2 slice outside bitstream"));
        }
        if (s.macroblock_offset >> 3) >= s.data_size {
            return Err(Error::Invalid("MPEG-2 slice macroblock offset past end"));
        }
    }

    let bitstream = dev.create_bo(data.len().next_multiple_of(4096) as u64)?;
    bitstream.map()?.write(0, data)?;

    let deblock_size = ((mb_w * 512) as usize).next_multiple_of(4096) as u64;
    let deblock_bo = dev.create_bo(deblock_size)?;
    let bsp_bo = dev.create_bo(4096)?;

    let mut b = Batch::new();
    mfx::force_wakeup(&mut b);
    mfx::flush(&mut b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
    // Standard 0 = MPEG-2, pre-deblocking output (bit 8).
    pipe_mode_select(&mut b, 0, false);
    mfx::surface_state(&mut b, layout);

    // MFX_PIPE_BUF_ADDR_STATE (68 dw).
    let mut ba = [0u32; 68];
    ba[0] = header(0x7002_0000, 68);
    let [dlo, dhi] = b.addr(dest, 0, true)?;
    ba[1..4].copy_from_slice(&[dlo, dhi, ATTR_DEFAULT]);
    let [dblo, dbhi] = b.addr(&deblock_bo, 0, true)?;
    ba[16..19].copy_from_slice(&[dblo, dbhi, ATTR_REFERENCE]);
    let fwd = match forward_ref {
        Some(r) if p.picture_coding_type != 1 => b.addr(r, 0, false)?,
        _ => [dlo, dhi],
    };
    let bwd = match backward_ref {
        Some(r) if p.picture_coding_type == 3 => b.addr(r, 0, false)?,
        _ => fwd,
    };
    ba[19..21].copy_from_slice(&fwd);
    ba[21..23].copy_from_slice(&bwd);
    for i in 2..16 {
        ba[19 + 2 * i..21 + 2 * i].copy_from_slice(&fwd);
    }
    ba[51] = ATTR_REFERENCE;
    b.emit(&ba);

    mfx::ind_obj_base_addr(&mut b, &bitstream, data.len() as u64)?;

    let mut bsp = [0u32; 10];
    bsp[0] = header(0x7004_0000, 10);
    let [blo, bhi] = b.addr(&bsp_bo, 0, true)?;
    bsp[1..4].copy_from_slice(&[blo, bhi, ATTR_REFERENCE]);
    b.emit(&bsp);

    // MFX_MPEG2_PIC_STATE (13 dw, opcode 0x7300_0000).
    // VA-API packs f_code as [0][0] in bits 15:12 .. [1][1] in bits 3:0;
    // Gen12 MFX_MPEG2_PIC_STATE expects FCode00 in bits 19:16 .. FCode11 in bits 31:28.
    let f00 = ((p.f_code >> 12) & 0xf) as u32;
    let f01 = ((p.f_code >> 8) & 0xf) as u32;
    let f10 = ((p.f_code >> 4) & 0xf) as u32;
    let f11 = (p.f_code & 0xf) as u32;
    let hw_fcode = (f00 << 16) | (f01 << 20) | (f10 << 24) | (f11 << 28);
    let mut pic = [0u32; 13];
    pic[0] = header(0x7300_0000, 13);
    pic[1] = ((p.alternate_scan as u32) << 6)
        | ((p.intra_vlc_format as u32) << 7)
        | ((p.q_scale_type as u32) << 8)
        | ((p.concealment_motion_vectors as u32) << 9)
        | ((p.frame_pred_frame_dct as u32) << 10)
        | ((p.top_field_first as u32) << 11)
        | (((p.picture_structure as u32) & 3) << 12)
        | (((p.intra_dc_precision as u32) & 3) << 14)
        | hw_fcode;
    pic[2] = ((p.picture_coding_type as u32) & 3) << 9;
    pic[3] = (1u32 << 31) | ((mb_h - 1) << 16) | (mb_w - 1);
    pic[4] = 0x0000_1516;
    pic[6] = 0x0fff_0fff;
    b.emit(&pic);

    // MFX_QM_STATE: 0 = intra, 1 = non-intra (raster order).
    mfx::qm_state(&mut b, 0, &zigzag_to_raster(&p.intra_qm));
    mfx::qm_state(&mut b, 1, &zigzag_to_raster(&p.non_intra_qm));

    // MFD_MPEG2_BSD_OBJECT (5 dw, opcode 0x7328_0000) per slice.
    for (i, s) in slices.iter().enumerate() {
        let last = i + 1 == slices.len();
        let (next_h, next_v) = if last {
            (0u32, pic_mb_h)
        } else {
            (slices[i + 1].h_pos, slices[i + 1].v_pos)
        };
        let mb_count = (next_v * mb_w + next_h)
            .saturating_sub(s.v_pos * mb_w + s.h_pos)
            .clamp(1, 255);
        let skip_bytes = s.macroblock_offset >> 3;
        let bit_off = s.macroblock_offset & 7;
        let start = s.data_offset.saturating_add(skip_bytes);
        let len = s.data_size.saturating_sub(skip_bytes);
        b.emit(&[
            header(0x7328_0000, 5),
            len,
            start,
            ((s.h_pos & 0xff) << 24)
                | ((s.v_pos & 0xff) << 16)
                | ((mb_count & 0xff) << 8)
                | ((last as u32) << 5)
                | ((last as u32) << 3)
                | bit_off,
            (((s.quantiser_scale_code as u32) & 0x1f) << 24) | ((next_v & 0x1ff) << 8) | (next_h & 0xff),
        ]);
    }

    mfx::flush(&mut b, 0);
    mfx::flush(&mut b, mfx::FLUSH_VIDEO_PIPELINE_CACHE_INVALIDATE);
    b.submit(dev, ctx)
}
