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
        let mut out = Vec::new();
        let read = |at: usize, into: &mut [u8]| -> Result<(), ()> {
            into.copy_from_slice(surface.get(at..at + into.len()).ok_or(())?);
            Ok(())
        };
        let done = self.detile(surface.len() as u64, read, crop, sample_bytes, &mut Detile::default(), &mut out);
        (done == Ok(true)).then_some(out)
    }

    /// Like [`Nv12Layout::read_nv12`], for a surface that is read piece by
    /// piece: `read` fills a slice from a byte offset of the surface (of
    /// `surface_len` bytes). The picture is appended to `out`; `Ok(false)`
    /// if the surface is too small or the cropping leaves nothing.
    ///
    /// The surface is read one row of tiles at a time, in the order it is
    /// stored, into working memory small enough to stay in the CPU's cache,
    /// and untangled there: a Y tile is 4 KiB, 128 bytes wide and 32 rows
    /// high, stored as eight columns of 16 bytes by 32 rows.
    pub fn detile<E>(
        &self,
        surface_len: u64,
        read: impl FnMut(usize, &mut [u8]) -> Result<(), E>,
        crop: [u32; 4],
        sample_bytes: u32,
        work: &mut Detile,
        out: &mut Vec<u8>,
    ) -> Result<bool, E> {
        let [left, right, top, bottom] = crop;
        let width = self.width.saturating_sub(left).saturating_sub(right) as usize;
        let height = self.height.saturating_sub(top).saturating_sub(bottom) as usize;
        out.reserve(width * height * 3 / 2 + 64);
        self.detile_rows(surface_len, read, crop, sample_bytes, work, |row| {
            out.extend_from_slice(row);
            Ok(())
        })
    }

    /// Like [`Nv12Layout::detile`], but without working memory in between:
    /// `scatter` copies each row of tiles straight from the surface to its
    /// place in `out` (see [`Band`]), so every byte is moved once. `out` is
    /// given the picture's size; what it held is overwritten. For cropping
    /// that does not fall on whole tile columns (16 bytes) this does nothing
    /// and returns `None`: use [`Nv12Layout::detile`] then.
    pub fn detile_direct<E>(
        &self,
        surface_len: u64,
        mut scatter: impl FnMut(&Band, &mut [u8]) -> Result<(), E>,
        crop: [u32; 4],
        out: &mut Vec<u8>,
    ) -> Result<Option<bool>, E> {
        if surface_len < self.size() {
            return Ok(Some(false));
        }
        let [left, right, top, bottom] = crop;
        let (Some(x1), Some(y1)) = (self.width.checked_sub(right), self.height.checked_sub(bottom)) else {
            return Ok(Some(false));
        };
        let (x0, y0) = (left, top);
        if x0 >= x1 || y0 >= y1 || x1 > self.pitch {
            return Ok(Some(false));
        }
        let column = Band::COLUMN_W;
        if x0 as usize % column != 0 || x1 as usize % column != 0 {
            return Ok(None);
        }
        let tile_h = TILE_H as usize;
        let tiles_per_row = (self.pitch / TILE_W) as usize;
        let width = (x1 - x0) as usize;
        let planes = [(0, y0, y1), (self.aligned_height, y0 / 2, y1.div_ceil(2))];
        let rows: usize = planes.iter().map(|&(_, y0, y1)| (y1 - y0) as usize).sum();
        // (No clearing first: every byte is written below.)
        out.resize(width * rows, 0);
        let mut at = 0;
        for (first, y0, y1) in planes {
            let (rows0, rows1) = ((first + y0) as usize, (first + y1) as usize);
            for band in rows0 / tile_h..rows1.div_ceil(tile_h) {
                let (r0, r1) = (rows0.max(band * tile_h) - band * tile_h, rows1.min((band + 1) * tile_h) - band * tile_h);
                let place = Band {
                    offset: band * tiles_per_row * 4096 + x0 as usize / column * column * tile_h,
                    columns: width / column,
                    first: r0,
                    rows: r1 - r0,
                    at,
                    stride: width,
                };
                scatter(&place, out)?;
                at += (r1 - r0) * width;
            }
        }
        Ok(Some(true))
    }

    /// Like [`Nv12Layout::detile`], handing the picture out row by row
    /// (the luma rows, then the chroma rows) instead of collecting it.
    pub fn detile_rows<E>(
        &self,
        surface_len: u64,
        mut read: impl FnMut(usize, &mut [u8]) -> Result<(), E>,
        crop: [u32; 4],
        sample_bytes: u32,
        work: &mut Detile,
        mut row: impl FnMut(&[u8]) -> Result<(), E>,
    ) -> Result<bool, E> {
        if surface_len < self.size() {
            return Ok(false);
        }
        let [left, right, top, bottom] = crop;
        let (Some(x1), Some(y1)) = (self.width.checked_sub(right), self.height.checked_sub(bottom)) else {
            return Ok(false);
        };
        let (x0, y0) = (left, top);
        if x0 >= x1 || y0 >= y1 || x1 > self.pitch {
            return Ok(false);
        }
        let tiles_per_row = (self.pitch / TILE_W) as usize;
        let chroma_x1 = x1.next_multiple_of(2 * sample_bytes).min(self.width);
        // Luma, then chroma, which starts at row `aligned_height`.
        for (first, y0, y1, x1) in [(0, y0, y1, x1), (self.aligned_height, y0 / 2, y1.div_ceil(2), chroma_x1)] {
            // The tiles that hold columns x0..x1, and the surface rows wanted.
            let (t0, t1) = ((x0 / TILE_W) as usize, x1.div_ceil(TILE_W) as usize);
            let width = (t1 - t0) * TILE_W as usize;
            let (rows0, rows1) = ((first + y0) as usize, (first + y1) as usize);
            let tile_h = TILE_H as usize;
            work.tiles.resize((t1 - t0) * 4096, 0);
            work.rows.resize(width * tile_h, 0);
            for band in rows0 / tile_h..rows1.div_ceil(tile_h) {
                read((band * tiles_per_row + t0) * 4096, &mut work.tiles)?;
                // The rows of this band that are wanted.
                let (r0, r1) = (rows0.max(band * tile_h) - band * tile_h, rows1.min((band + 1) * tile_h) - band * tile_h);
                for (t, tile) in work.tiles.chunks_exact(4096).enumerate() {
                    for (c, column) in tile.chunks_exact(512).enumerate() {
                        let x = t * TILE_W as usize + c * 16;
                        for (r, run) in column.chunks_exact(16).enumerate().take(r1).skip(r0) {
                            work.rows[r * width + x..r * width + x + 16].copy_from_slice(run);
                        }
                    }
                }
                let (from, to) = (x0 as usize - t0 * TILE_W as usize, x1 as usize - t0 * TILE_W as usize);
                for r in r0..r1 {
                    row(&work.rows[r * width + from..r * width + to])?;
                }
            }
        }
        Ok(true)
    }

    /// Writes a plain NV12 picture (`width` x `height`, even) straight into a
    /// Y-tiled surface, repeating the last column and row to fill `self.width`
    /// x `self.height`. Full 16-byte columns go through [`TileWrite::Gather`]
    /// sequentially into the surface; only partial edge columns and padded
    /// bottom rows use [`TileWrite::Raw`] through a small stack buffer.
    pub fn tile_nv12<E>(
        &self,
        width: u32,
        height: u32,
        nv12: &[u8],
        out: impl FnMut(TileWrite) -> Result<(), E>,
    ) -> Result<bool, E> {
        self.tile_pixels(width, height, 1, nv12, out)
    }

    /// Like [`Nv12Layout::tile_nv12`], for a plain P010 picture (`width` x
    /// `height` luma samples, 2 bytes per sample). `self.width` is in bytes
    /// (`coded_width * 2`).
    pub fn tile_p010<E>(
        &self,
        width: u32,
        height: u32,
        p010: &[u8],
        out: impl FnMut(TileWrite) -> Result<(), E>,
    ) -> Result<bool, E> {
        self.tile_pixels(width, height, 2, p010, out)
    }

    fn tile_pixels<E>(
        &self,
        width: u32,
        height: u32,
        sample_bytes: u32,
        pixels: &[u8],
        out: impl FnMut(TileWrite) -> Result<(), E>,
    ) -> Result<bool, E> {
        let (w, h, sb) = (width as usize, height as usize, sample_bytes as usize);
        if w == 0 || h == 0 || w % 2 != 0 || h % 2 != 0 || width * sample_bytes > self.width || height > self.height {
            return Ok(false);
        }
        if pixels.len() != w * sb * h * 3 / 2 {
            return Ok(false);
        }
        self.tile_pixels_from(
            width,
            height,
            sample_bytes,
            |offset, into| into.copy_from_slice(&pixels[offset..offset + into.len()]),
            &mut Vec::new(),
            Some(pixels),
            out,
        )
    }

    /// Like [`Nv12Layout::tile_nv12`], reading one 32-row band at a time via
    /// `read` into `scratch` (keeping memory hot in L2 cache without copying
    /// the whole frame). When `direct` is `Some(nv12)`, full bands are
    /// gathered straight from `nv12` without touching `scratch`.
    pub fn tile_nv12_from<E>(
        &self,
        width: u32,
        height: u32,
        read: impl FnMut(usize, &mut [u8]),
        scratch: &mut Vec<u8>,
        direct: Option<&[u8]>,
        out: impl FnMut(TileWrite) -> Result<(), E>,
    ) -> Result<bool, E> {
        self.tile_pixels_from(width, height, 1, read, scratch, direct, out)
    }

    /// Like [`Nv12Layout::tile_nv12_from`], for a plain P010 picture (2 bytes
    /// per sample; `self.width` is in bytes).
    pub fn tile_p010_from<E>(
        &self,
        width: u32,
        height: u32,
        read: impl FnMut(usize, &mut [u8]),
        scratch: &mut Vec<u8>,
        direct: Option<&[u8]>,
        out: impl FnMut(TileWrite) -> Result<(), E>,
    ) -> Result<bool, E> {
        self.tile_pixels_from(width, height, 2, read, scratch, direct, out)
    }

    fn tile_pixels_from<E>(
        &self,
        width: u32,
        height: u32,
        sample_bytes: u32,
        mut read: impl FnMut(usize, &mut [u8]),
        scratch: &mut Vec<u8>,
        direct: Option<&[u8]>,
        mut out: impl FnMut(TileWrite) -> Result<(), E>,
    ) -> Result<bool, E> {
        let sb = sample_bytes as usize;
        let (w_samples, h) = (width as usize, height as usize);
        if w_samples == 0 || h == 0 || w_samples % 2 != 0 || h % 2 != 0 || width * sample_bytes > self.width || height > self.height {
            return Ok(false);
        }
        let w = w_samples * sb;
        let tile_h = TILE_H as usize;
        let col_w = Band::COLUMN_W;
        let tiles_per_row = (self.pitch / TILE_W) as usize;
        let coded_w = self.width as usize;
        let full_cols = w / col_w;
        let total_cols = coded_w.div_ceil(col_w);
        let planes = [
            (0usize, self.height as usize, 0usize, h, 0usize),
            (self.aligned_height as usize, (self.height / 2) as usize, w * h, h / 2, 1usize),
        ];
        // Reusable single-row buffer only needed when padding bottom rows.
        let mut last_row = Vec::new();
        for (first_row, total_rows, plane_at, have_rows, chroma) in planes {
            let unit = sb * (1 + chroma);
            for band_idx in 0..total_rows.div_ceil(tile_h) {
                let y0 = band_idx * tile_h;
                let y1 = (y0 + tile_h).min(total_rows);
                let rows = y1 - y0;
                let real_rows = have_rows.saturating_sub(y0).min(rows);
                let band_offset = (first_row / tile_h + band_idx) * tiles_per_row * 4096;

                if real_rows > 0 {
                    let (src, base) = match direct {
                        Some(nv12) => (nv12, plane_at + y0 * w),
                        None => {
                            let need = real_rows * w;
                            if scratch.len() < need {
                                scratch.resize(need, 0);
                            }
                            read(plane_at + y0 * w, &mut scratch[..need]);
                            (&scratch[..need], 0)
                        }
                    };
                    if full_cols > 0 {
                        let place = Band {
                            offset: band_offset,
                            columns: full_cols,
                            first: 0,
                            rows: real_rows,
                            at: base,
                            stride: w,
                        };
                        out(TileWrite::Gather(&place, src))?;
                    }
                    // Partial right column(s) when width is not a multiple of 16 or needs horizontal padding.
                    for c in full_cols..total_cols {
                        let mut col_buf = [0u8; Band::COLUMN_W * Band::COLUMN_ROWS];
                        let x0 = c * col_w;
                        for r in 0..real_rows {
                            let row_slice = &src[base + r * w..base + (r + 1) * w];
                            let dst = &mut col_buf[r * col_w..(r + 1) * col_w];
                            let copy = w.saturating_sub(x0).min(col_w);
                            if copy > 0 {
                                dst[..copy].copy_from_slice(&row_slice[x0..x0 + copy]);
                            }
                            let pad_end = coded_w.saturating_sub(x0).min(col_w);
                            for dx in copy..pad_end {
                                let x = x0 + dx;
                                dst[dx] = row_slice[w - unit + ((x - w) % unit)];
                            }
                        }
                        out(TileWrite::Raw(band_offset + c * col_w * tile_h, &col_buf[..real_rows * col_w]))?;
                    }
                }

                // Bottom rows extended by repeating the last visible row.
                if real_rows < rows {
                    let pad_rows = rows - real_rows;
                    last_row.resize(total_cols * col_w, 0);
                    last_row.fill(0);
                    let last_at = plane_at + (have_rows - 1) * w;
                    match direct {
                        Some(nv12) => last_row[..w].copy_from_slice(&nv12[last_at..last_at + w]),
                        None => read(last_at, &mut last_row[..w]),
                    }
                    for x in w..coded_w {
                        last_row[x] = last_row[x - unit];
                    }
                    for c in 0..total_cols {
                        let mut col_buf = [0u8; Band::COLUMN_W * Band::COLUMN_ROWS];
                        let piece = &last_row[c * col_w..(c + 1) * col_w];
                        for r in 0..pad_rows {
                            col_buf[r * col_w..(r + 1) * col_w].copy_from_slice(piece);
                        }
                        out(TileWrite::Raw(
                            band_offset + c * col_w * tile_h + real_rows * col_w,
                            &col_buf[..pad_rows * col_w],
                        ))?;
                    }
                }
            }
        }
        Ok(true)
    }
}

/// One write into a Y-tiled surface emitted by [`Nv12Layout::tile_nv12`].
pub enum TileWrite<'a> {
    /// Gather full 16-byte columns from rows of `src` directly into the band.
    Gather(&'a Band, &'a [u8]),
    /// Write pre-packed bytes at a byte offset in the surface.
    Raw(usize, &'a [u8]),
}

/// Part of one row of Y tiles, and where its pixels go. The tiles of a row
/// follow one another in the surface, each as eight columns of 16 bytes by
/// 32 rows: so the row of tiles is a sequence of such columns, each 16
/// bytes further right in the picture than the one before.
pub struct Band {
    /// Where the first column wanted starts in the surface.
    pub offset: usize,
    /// How many columns are wanted.
    pub columns: usize,
    /// The first row wanted of the 32, and how many.
    pub first: usize,
    pub rows: usize,
    /// Where in the output the first of those rows starts, and how far
    /// apart rows are there.
    pub at: usize,
    pub stride: usize,
}

impl Band {
    pub const COLUMN_W: usize = 16;
    pub const COLUMN_ROWS: usize = 32;
}

/// Working memory of [`Nv12Layout::detile`], to keep between pictures.
#[derive(Default)]
pub struct Detile {
    /// One row of tiles as stored.
    tiles: Vec<u8>,
    /// The same as rows of pixels.
    rows: Vec<u8>,
}

#[cfg(test)]
mod direct {
    use super::*;

    /// Reading straight into rows gives what reading through working
    /// memory gives, for every cropping it accepts.
    #[test]
    fn direct_detiling_matches() {
        let layout = Nv12Layout::new(400, 150);
        let surface: Vec<u8> = (0..layout.size() as u32).map(|i| (i.wrapping_mul(2654435761) >> 13) as u8).collect();
        let scatter = |band: &Band, out: &mut [u8]| -> Result<(), ()> {
            for c in 0..band.columns {
                for r in 0..band.rows {
                    let from = band.offset + (c * Band::COLUMN_ROWS + band.first + r) * Band::COLUMN_W;
                    let to = band.at + c * Band::COLUMN_W + r * band.stride;
                    out[to..to + Band::COLUMN_W].copy_from_slice(&surface[from..from + Band::COLUMN_W]);
                }
            }
            Ok(())
        };
        let mut accepted = 0;
        for crop in [[0, 0, 0, 0], [16, 0, 0, 0], [0, 16, 2, 0], [32, 48, 34, 7], [0, 0, 0, 149], [128, 144, 64, 20], [2, 0, 0, 0], [0, 6, 0, 0]] {
            let mut out = vec![0xaa; 7];
            let direct = layout.detile_direct(surface.len() as u64, scatter, crop, &mut out).unwrap();
            let aligned = crop[0] % 16 == 0 && (layout.width - crop[1]) % 16 == 0;
            assert_eq!(direct.is_some(), aligned, "{crop:?}");
            if direct.is_some() {
                assert_eq!(direct, Some(true));
                assert!(Some(out) == layout.read_nv12(&surface, crop, 1), "{crop:?}");
                accepted += 1;
            }
        }
        assert_eq!(accepted, 6);
    }

    /// Tiling directly into a surface matches the row-by-row reference for
    /// both aligned and unaligned frame sizes, and round-trips through detiling.
    #[test]
    fn direct_tiling_matches_reference() {
        for (w, h, align) in [(1920u32, 1080u32, 16u32), (1920, 1080, 8), (418, 254, 16), (418, 254, 8), (200, 120, 16), (352, 288, 16)] {
            let layout = Nv12Layout::new(w.next_multiple_of(align), h.next_multiple_of(align));
            let nv12: Vec<u8> = (0..(w * h * 3 / 2)).map(|i| (i.wrapping_mul(2654435761) >> 24) as u8).collect();

            // Reference tiling (the old algorithm).
            let mut expected = vec![0u8; layout.size() as usize];
            let tiles_per_row = (layout.pitch / TILE_W) as usize;
            let mut row = vec![0u8; layout.pitch as usize];
            for (first_row, rows, at, have, chroma) in [
                (0usize, layout.height as usize, 0usize, h as usize, 0usize),
                (layout.aligned_height as usize, layout.height as usize / 2, (w * h) as usize, h as usize / 2, 1usize),
            ] {
                for y in 0..rows {
                    let from = at + y.min(have - 1) * w as usize;
                    row[..w as usize].copy_from_slice(&nv12[from..from + w as usize]);
                    for x in w as usize..layout.width as usize {
                        row[x] = row[x - 1 - chroma];
                    }
                    let surface_row = first_row + y;
                    let band = surface_row / 32 * tiles_per_row * 4096;
                    for (x, chunk) in row[..layout.width as usize].chunks(16).enumerate() {
                        let to = band + x / 8 * 4096 + x % 8 * 512 + surface_row % 32 * 16;
                        expected[to..to + chunk.len()].copy_from_slice(chunk);
                    }
                }
            }

            // Direct tiling via `tile_nv12`.
            let mut actual = vec![0u8; layout.size() as usize];
            let apply = |buf: &mut [u8], op: TileWrite| -> Result<(), ()> {
                match op {
                    TileWrite::Gather(band, src) => {
                        for c in 0..band.columns {
                            for r in 0..band.rows {
                                let from = band.at + c * Band::COLUMN_W + r * band.stride;
                                let to = band.offset + (c * Band::COLUMN_ROWS + band.first + r) * Band::COLUMN_W;
                                buf[to..to + Band::COLUMN_W].copy_from_slice(&src[from..from + Band::COLUMN_W]);
                            }
                        }
                    }
                    TileWrite::Raw(off, bytes) => buf[off..off + bytes.len()].copy_from_slice(bytes),
                }
                Ok(())
            };
            let ok = layout.tile_nv12(w, h, &nv12, |op| apply(&mut actual, op)).unwrap();
            assert!(ok, "{w}x{h} align {align}");
            assert_eq!(actual, expected, "direct {w}x{h} align {align}");

            // Band-buffered tiling via `tile_nv12_from`.
            let mut actual_from = vec![0u8; layout.size() as usize];
            let mut scratch = Vec::new();
            let ok = layout
                .tile_nv12_from(
                    w,
                    h,
                    |off, dst| dst.copy_from_slice(&nv12[off..off + dst.len()]),
                    &mut scratch,
                    None,
                    |op| apply(&mut actual_from, op),
                )
                .unwrap();
            assert!(ok);
            assert_eq!(actual_from, expected, "band-buffered {w}x{h} align {align}");

            // Round-trip visible rectangle through detiling.
            let crop = [0, layout.width - w, 0, layout.height - h];
            assert_eq!(layout.read_nv12(&actual, crop, 1), Some(nv12), "roundtrip {w}x{h}");
        }
    }
}
