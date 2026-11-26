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
        // A Y tile is 4 KiB: 128 bytes wide, 32 rows, stored as 16-byte-wide
        // columns. So a row is a sequence of 16-byte runs.
        let row = |out: &mut Vec<u8>, y: u32, x0: u32, x1: u32| {
            let mut x = x0;
            while x < x1 {
                let run = (16 - x % 16).min(x1 - x);
                let tile = (y / TILE_H) * (self.pitch / TILE_W) + x / TILE_W;
                let (tx, ty) = (x % TILE_W, y % TILE_H);
                let at = tile as usize * 4096 + ((tx / 16) * 512 + ty * 16 + tx % 16) as usize;
                out.extend_from_slice(&surface[at..at + run as usize]);
                x += run;
            }
        };
        let mut out = Vec::with_capacity((x1 - x0) as usize * (y1 - y0) as usize * 3 / 2 + 64);
        for y in y0..y1 {
            row(&mut out, y, x0, x1);
        }
        let chroma_x1 = x1.next_multiple_of(2 * sample_bytes).min(self.width);
        for y in y0 / 2..y1.div_ceil(2) {
            row(&mut out, self.aligned_height + y, x0, chroma_x1);
        }
        Some(out)
    }
}
