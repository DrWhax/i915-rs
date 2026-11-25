//! Y-tiled NV12 surfaces, the format the media engine decodes into.

/// Geometry of a decode target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Nv12Layout {
    /// Coded width in luma samples.
    pub width: u32,
    /// Coded height in luma samples.
    pub height: u32,
    /// Bytes per row; a multiple of the 128-byte tile width.
    pub pitch: u32,
    /// Row at which the interleaved chroma plane starts; a multiple of the 32-row tile height.
    pub aligned_height: u32,
}

const TILE_W: u32 = 128;
const TILE_H: u32 = 32;

impl Nv12Layout {
    pub fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            pitch: width.next_multiple_of(TILE_W),
            aligned_height: height.next_multiple_of(TILE_H),
        }
    }

    /// Bytes needed for the whole surface.
    pub fn size(&self) -> u64 {
        let rows = (self.aligned_height + self.aligned_height / 2).next_multiple_of(TILE_H);
        self.pitch as u64 * rows as u64
    }

    /// Extracts the visible rectangle as plain NV12 (luma rows, then
    /// interleaved chroma rows). `crop` is left, right, top, bottom: columns in
    /// bytes, rows in luma rows; left and top must be even. `sample_bytes` is
    /// 1, or 2 for 16-bit samples. An odd width or height keeps the chroma
    /// samples of the last, partial column or row. Returns `None` if
    /// `surface` is too small.
    pub fn read_nv12(&self, surface: &[u8], crop: [u32; 4], sample_bytes: u32) -> Option<Vec<u8>> {
        if (surface.len() as u64) < self.size() {
            return None;
        }
        let [left, right, top, bottom] = crop;
        let (x0, x1) = (left, self.width.checked_sub(right)?);
        let (y0, y1) = (top, self.height.checked_sub(bottom)?);
        if x0 >= x1 || y0 >= y1 {
            return None;
        }
        // A Y tile is 4 KiB: 128 bytes wide, 32 rows, stored as 16-byte-wide columns.
        let px = |x: u32, y: u32| {
            let tile = (y / TILE_H) * (self.pitch / TILE_W) + x / TILE_W;
            let (tx, ty) = (x % TILE_W, y % TILE_H);
            surface[(tile * 4096 + (tx / 16) * 512 + ty * 16 + tx % 16) as usize]
        };
        let mut out = Vec::with_capacity(((x1 - x0) * (y1 - y0) * 3 / 2) as usize);
        for y in y0..y1 {
            out.extend((x0..x1).map(|x| px(x, y)));
        }
        let chroma_x1 = x1.next_multiple_of(2 * sample_bytes).min(self.width);
        for y in y0 / 2..y1.div_ceil(2) {
            out.extend((x0..chroma_x1).map(|x| px(x, self.aligned_height + y)));
        }
        Some(out)
    }
}
