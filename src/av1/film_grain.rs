//! AV1 film grain synthesis (specification section 7.18.3), applied to a
//! decoded frame on its way out. Reference frames are never touched.
//! Follows the specification's reference process; checked against dav1d.

use super::frame::FilmGrain;
use super::gaussian::GAUSSIAN_SEQUENCE;

const GRAIN_WIDTH: usize = 82;
const GRAIN_HEIGHT: usize = 73;
const SUB_GRAIN_WIDTH: usize = 44;
const SUB_GRAIN_HEIGHT: usize = 38;
const BLOCK: usize = 32;
const AR_PAD: usize = 3;

type Lut = Vec<[i32; GRAIN_WIDTH]>;

/// The 16-bit shift register of the pseudo-random generator.
fn random(bits: u32, state: &mut u32) -> i32 {
    let r = *state;
    let bit = (r ^ (r >> 1) ^ (r >> 3) ^ (r >> 12)) & 1;
    *state = (r >> 1) | (bit << 15);
    ((*state >> (16 - bits)) & ((1 << bits) - 1)) as i32
}

fn round2(x: i32, shift: u32) -> i32 {
    (x + ((1 << shift) >> 1)) >> shift
}

/// White noise for a grain template of the given size.
fn noise(g: &FilmGrain, bit_depth: u32, mut seed: u32, w: usize, h: usize) -> Lut {
    let shift = 4 - (bit_depth - 8) + g.grain_scale_shift as u32;
    let mut lut = vec![[0i32; GRAIN_WIDTH]; GRAIN_HEIGHT];
    for row in lut.iter_mut().take(h) {
        for v in row.iter_mut().take(w) {
            *v = round2(GAUSSIAN_SEQUENCE[random(11, &mut seed) as usize] as i32, shift);
        }
    }
    lut
}

fn luma_grain(g: &FilmGrain, bit_depth: u32) -> Lut {
    let mut lut = noise(g, bit_depth, g.seed as u32, GRAIN_WIDTH, GRAIN_HEIGHT);
    let limit = 128 << (bit_depth - 8);
    let lag = g.ar_coeff_lag as isize;
    for y in AR_PAD..GRAIN_HEIGHT {
        for x in AR_PAD..GRAIN_WIDTH - AR_PAD {
            let mut sum = 0;
            let mut coeff = g.ar_coeffs_y.iter();
            'taps: for dy in -lag..=0 {
                for dx in -lag..=lag {
                    if dx == 0 && dy == 0 {
                        break 'taps;
                    }
                    let c = *coeff.next().expect("at most 24 taps") as i32;
                    sum += c * lut[(y as isize + dy) as usize][(x as isize + dx) as usize];
                }
            }
            lut[y][x] = (lut[y][x] + round2(sum, g.ar_coeff_shift as u32)).clamp(-limit, limit - 1);
        }
    }
    lut
}

/// Grain template for a 4:2:0 chroma plane (`plane` 0 = Cb, 1 = Cr).
fn chroma_grain(g: &FilmGrain, bit_depth: u32, plane: usize, luma: &Lut) -> Lut {
    let seed = g.seed as u32 ^ if plane == 1 { 0x49d8 } else { 0xb524 };
    let mut lut = noise(g, bit_depth, seed, SUB_GRAIN_WIDTH, SUB_GRAIN_HEIGHT);
    let limit = 128 << (bit_depth - 8);
    let lag = g.ar_coeff_lag as isize;
    for y in AR_PAD..SUB_GRAIN_HEIGHT {
        for x in AR_PAD..SUB_GRAIN_WIDTH - AR_PAD {
            let mut sum = 0;
            let mut coeff = g.ar_coeffs_uv[plane].iter();
            'taps: for dy in -lag..=0 {
                for dx in -lag..=lag {
                    let c = *coeff.next().expect("at most 25 taps") as i32;
                    if dx == 0 && dy == 0 {
                        // The final tap weighs the co-located luma grain.
                        if !g.y_points.is_empty() {
                            let (lx, ly) = (((x - AR_PAD) << 1) + AR_PAD, ((y - AR_PAD) << 1) + AR_PAD);
                            let l = luma[ly][lx] + luma[ly][lx + 1] + luma[ly + 1][lx] + luma[ly + 1][lx + 1];
                            sum += round2(l, 2) * c;
                        }
                        break 'taps;
                    }
                    sum += c * lut[(y as isize + dy) as usize][(x as isize + dx) as usize];
                }
            }
            lut[y][x] = (lut[y][x] + round2(sum, g.ar_coeff_shift as u32)).clamp(-limit, limit - 1);
        }
    }
    lut
}

/// Piecewise-linear scaling function, one entry per sample value.
fn scaling_table(points: &[[u8; 2]], bit_depth: u32) -> Vec<u8> {
    let shift = bit_depth - 8;
    let mut t = vec![0u8; 1 << bit_depth];
    let (Some(first), Some(last)) = (points.first(), points.last()) else { return t };
    t[..(first[0] as usize) << shift].fill(first[1]);
    for pair in points.windows(2) {
        let (bx, by) = (pair[0][0] as i32, pair[0][1] as i32);
        let (dx, dy) = (pair[1][0] as i32 - bx, pair[1][1] as i32 - by);
        if dx <= 0 {
            continue; // the parser guarantees increasing points
        }
        let delta = dy * ((0x10000 + (dx >> 1)) / dx);
        let mut d = 0x8000;
        for x in 0..dx {
            t[((bx + x) as usize) << shift] = (by + (d >> 16)) as u8;
            d += delta;
        }
    }
    t[(last[0] as usize) << shift..].fill(last[1]);

    // Above 8 bits, interpolate between the 8-bit positions.
    if shift > 0 {
        let pad = 1usize << shift;
        for pair in points.windows(2) {
            let (bx, ex) = ((pair[0][0] as usize) << shift, (pair[1][0] as usize) << shift);
            for x in (bx..ex).step_by(pad) {
                let range = t[x + pad] as i32 - t[x] as i32;
                let mut r = (pad >> 1) as i32;
                for n in 1..pad {
                    r += range;
                    t[x + n] = (t[x] as i32 + (r >> shift)) as u8;
                }
            }
        }
    }
    t
}

/// A plane being grained: `sub` is 1 for 4:2:0 chroma, 0 for luma.
struct Plane<'a> {
    samples: &'a mut [u16],
    width: usize,
    height: usize,
    sub: usize,
    lut: &'a Lut,
    scaling: &'a [u8],
    max: i32,
    min: i32,
}

/// Adds grain to one plane, block row by block row. `value_at` gives the
/// sample value that indexes the scaling function for the sample at (x, y).
fn add_grain(g: &FilmGrain, bit_depth: u32, p: Plane, value_at: impl Fn(usize, usize, u16) -> usize) {
    let limit = 128 << (bit_depth - 8);
    let block_w = BLOCK >> p.sub;
    let block_h = BLOCK >> p.sub;
    let overlap = 2 >> p.sub;
    // Blend weights for the overlapped samples: (old, new).
    let weights: &[[i32; 2]] = if p.sub == 1 { &[[23, 22]] } else { &[[27, 17], [17, 27]] };
    let sample = |offsets: &[[i32; 2]; 2], bx: usize, by: usize, x: usize, y: usize| {
        let r = offsets[bx][by];
        let offx = 3 + (2 >> p.sub) * (3 + (r >> 4) as usize);
        let offy = 3 + (2 >> p.sub) * (3 + (r & 0xf) as usize);
        p.lut[offy + y + block_h * by][offx + x + block_w * bx]
    };
    let blend = |old: i32, new: i32, w: [i32; 2]| round2(old * w[0] + new * w[1], 5).clamp(-limit, limit - 1);

    let rows = p.height.div_ceil(block_h);
    for row in 0..rows {
        let y0 = row * block_h;
        let bh = block_h.min(p.height - y0);
        let seeds_in_use = 1 + (g.overlap && row > 0) as usize;
        let mut seeds = [0u32; 2];
        for (i, seed) in seeds.iter_mut().enumerate().take(seeds_in_use) {
            let n = (row - i) as u32;
            *seed = g.seed as u32 ^ (((n * 37 + 178) & 0xff) << 8) ^ ((n * 173 + 105) & 0xff);
        }
        // offsets[0] is this block column, offsets[1] the one to the left;
        // the second index is this block row / the one above.
        let mut offsets = [[0i32; 2]; 2];
        for bx in (0..p.width).step_by(block_w) {
            let bw = block_w.min(p.width - bx);
            if g.overlap && bx > 0 {
                offsets[1] = offsets[0];
            }
            for (i, seed) in seeds.iter_mut().enumerate().take(seeds_in_use) {
                offsets[0][i] = random(8, seed);
            }
            let ystart = if g.overlap && row > 0 { overlap.min(bh) } else { 0 };
            let xstart = if g.overlap && bx > 0 { overlap.min(bw) } else { 0 };
            for y in 0..bh {
                for x in 0..bw {
                    let mut grain = sample(&offsets, 0, 0, x, y);
                    if x < xstart {
                        grain = blend(sample(&offsets, 1, 0, x, y), grain, weights[x]);
                    }
                    if y < ystart {
                        let mut top = sample(&offsets, 0, 1, x, y);
                        if x < xstart {
                            top = blend(sample(&offsets, 1, 1, x, y), top, weights[x]);
                        }
                        grain = blend(top, grain, weights[y]);
                    }
                    let at = (y0 + y) * p.width + bx + x;
                    let src = p.samples[at];
                    let scale = p.scaling[value_at(bx + x, y0 + y, src)] as i32;
                    let noise = round2(scale * grain, g.scaling_shift as u32);
                    p.samples[at] = (src as i32 + noise).clamp(p.min, p.max) as u16;
                }
            }
        }
    }
}

/// Applies film grain to a 4:2:0 frame given as three planes of sample
/// values. Luma is `width` x `height`; chroma planes are half that, rounded up.
pub fn apply(g: &FilmGrain, bit_depth: u8, width: usize, height: usize, y: &mut [u16], u: &mut [u16], v: &mut [u16]) {
    // Nothing to do for arguments that do not describe a picture (callers
    // check, but this function must not be what panics if one does not).
    let chroma = width.div_ceil(2).saturating_mul(height.div_ceil(2));
    let fits = width.checked_mul(height).is_some_and(|luma| luma > 0 && y.len() >= luma) && u.len() >= chroma && v.len() >= chroma;
    if !(8..=12).contains(&bit_depth) || !fits {
        return;
    }
    let bd = bit_depth as u32;
    let full = (1i32 << bd) - 1;
    let (lo, hi_luma, hi_chroma) =
        if g.clip_to_restricted_range { (16 << (bd - 8), 235 << (bd - 8), 240 << (bd - 8)) } else { (0, full, full) };
    let luma_lut = luma_grain(g, bd);
    let luma_scaling = scaling_table(&g.y_points, bd);
    let original_luma = y.to_vec();

    if !g.y_points.is_empty() {
        let plane =
            Plane { samples: y, width, height, sub: 0, lut: &luma_lut, scaling: &luma_scaling, max: hi_luma, min: lo };
        add_grain(g, bd, plane, |_, _, src| src as usize);
    }

    let (cw, ch) = (width.div_ceil(2), height.div_ceil(2));
    for (plane, samples) in [u, v].into_iter().enumerate() {
        if !g.chroma_scaling_from_luma && g.uv_points[plane].is_empty() {
            continue;
        }
        let lut = chroma_grain(g, bd, plane, &luma_lut);
        let own_scaling;
        let scaling = if g.chroma_scaling_from_luma {
            &luma_scaling
        } else {
            own_scaling = scaling_table(&g.uv_points[plane], bd);
            &own_scaling
        };
        let p = Plane { samples, width: cw, height: ch, sub: 1, lut: &lut, scaling, max: hi_chroma, min: lo };
        add_grain(g, bd, p, |x, y, src| {
            // Average of the two luma samples above this chroma sample; past
            // the right edge the last luma sample repeats.
            let row = (y * 2).min(height - 1) * width;
            let a = original_luma[row + (x * 2).min(width - 1)] as i32;
            let b = original_luma[row + (x * 2 + 1).min(width - 1)] as i32;
            let average = (a + b + 1) >> 1;
            if g.chroma_scaling_from_luma {
                average as usize
            } else {
                let combined = average * g.uv_luma_mult[plane] + src as i32 * g.uv_mult[plane];
                ((combined >> 6) + g.uv_offset[plane] * (1 << (bd - 8))).clamp(0, full) as usize
            }
        });
    }
}
