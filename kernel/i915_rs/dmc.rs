// SPDX-License-Identifier: MIT

//! Pure-Rust Intel Gen12 (Tiger Lake) Display Microcontroller (DMC) firmware
//! parser and loader (`i915/tgl_dmc_ver2_12.bin`).
//!
//! Loading the DMC firmware lets Tiger Lake display hardware save and restore
//! display state across DC5 (Pipe A idle / PSR) and DC6 (all pipes off / S0ix)
//! so the SoC can reach deep Package C9/C10 power states.

use kernel::{
    device::{
        Bound,
        Device, //
    },
    firmware::Firmware,
    io::Io,
    pci,
    prelude::*, //
};

use crate::engine::Bar0;

const CSS_HEADER_BYTES: usize = 128;
const PKG_HEADER_BASE_BYTES: usize = 16;
const FW_INFO_BYTES: usize = 12;
const PKG_V1_MAX_ENTRIES: usize = 20;
const PKG_V2_MAX_ENTRIES: usize = 32;

const DMC_HEADER_SIGNATURE: u32 = 0x4040_3e3e;
const DMC_V1_HEADER_BYTES: usize = 128;
const DMC_V1_MAX_MMIO: usize = 8;
const DMC_V1_START_ADDR: u32 = 0x80000;
const DMC_V3_HEADER_BYTES: usize = 256;
const DMC_V3_MAX_MMIO: usize = 20;

const TGL_DMC_MAX_FW_BYTES: usize = 0x6000; // 24 KiB (DISPLAY_VER12_DMC_MAX_FW_SIZE)
const DMC_MMIO_START: u32 = 0x80000;
const DMC_MMIO_END: u32 = 0x8ffff;
const TGL_MAIN_MMIO_START: u32 = 0x8f000;
const TGL_MAIN_MMIO_END: u32 = 0x8ffff;

const DMC_EVT_HTP_0: u32 = 0x8f004;
const DMC_EVT_CTL_0: u32 = 0x8f034;
const DMC_SSP_BASE: usize = 0x8f074;
const DMC_EVENT_HANDLERS_GEN12: u32 = 8;

const DMC_EVT_CTL_ENABLE: u32 = 1 << 31;
const DMC_EVT_CTL_TYPE_EDGE_0_1: u32 = 3 << 16;
const DMC_EVT_CTL_EVENT_ID_MASK: u32 = 0xff << 8;
const DMC_EVENT_FALSE: u32 = 0x01;
const MAINDMC_EVENT_VBLANK_DELAYED_A: u32 = 0x2e;
const MAINDMC_EVENT_VBLANK_A: u32 = 0x32;
const MAINDMC_EVENT_CLK_MSEC: u32 = 0xbf;

const DC_STATE_DEBUG: usize = 0x45520;
const DC_STATE_DEBUG_MASK_CORES: u32 = 1 << 0;
const DC_STATE_DEBUG_MASK_MEMORY_UP: u32 = 1 << 1;

pub(crate) const TGL_DMC_DEBUG_DC5_COUNT: usize = 0x101084;
pub(crate) const TGL_DMC_DEBUG_DC6_COUNT: usize = 0x101088;

fn le_u32(buf: &[u8], off: usize) -> Option<u32> {
    let s = buf.get(off..off + 4)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

fn is_main_evt_ctl(reg: u32) -> bool {
    reg >= DMC_EVT_CTL_0
        && reg < DMC_EVT_CTL_0 + 4 * DMC_EVENT_HANDLERS_GEN12
        && (reg - DMC_EVT_CTL_0) % 4 == 0
}

fn is_main_evt_htp(reg: u32) -> bool {
    reg >= DMC_EVT_HTP_0
        && reg < DMC_EVT_HTP_0 + 4 * DMC_EVENT_HANDLERS_GEN12
        && (reg - DMC_EVT_HTP_0) % 4 == 0
}

fn evt_id(ctl: u32) -> u32 {
    (ctl & DMC_EVT_CTL_EVENT_ID_MASK) >> 8
}

fn evt_ctl_disabled(orig: u32) -> u32 {
    (orig & DMC_EVT_CTL_ENABLE) | DMC_EVT_CTL_TYPE_EDGE_0_1 | (DMC_EVENT_FALSE << 8)
}

/// Maps Tiger Lake-LP PCI revision ID to display stepping characters `(stepping, substepping)`.
fn tgl_stepping(rev_id: u8) -> (u8, u8) {
    match rev_id {
        0 => (b'A', b'0'),
        1 => (b'B', b'0'),
        2 => (b'B', b'1'),
        3 => (b'C', b'0'),
        _ => (b'*', b'*'),
    }
}

/// Parsed Tiger Lake Main DMC firmware ready for initial load and S0ix resume reload.
pub(crate) struct Dmc {
    version: (u16, u16),
    start_mmio: usize,
    payload: KVec<u32>,
    mmio: KVec<(usize, u32)>,
}

impl Dmc {
    /// Requests and parses `i915/tgl_dmc_ver2_12.bin` (with fallback to `2_08`).
    /// Returns `None` without failing probe if firmware is absent or invalid.
    pub(crate) fn load(pdev: &pci::Device<Bound>) -> Option<Self> {
        let dev = pdev.as_ref();
        let fw = Firmware::request_nowarn(c"i915/tgl_dmc_ver2_12.bin", dev)
            .or_else(|_| Firmware::request_nowarn(c"i915/tgl_dmc_ver2_08.bin", dev))
            .ok()?;

        let (step, substep) = tgl_stepping(pdev.revision_id());
        match Self::parse(fw.data(), step, substep) {
            Some(dmc) => Some(dmc),
            None => {
                dev_warn!(dev, "DMC: failed to parse Tiger Lake DMC firmware blob ({} bytes)\n", fw.size());
                None
            }
        }
    }

    pub(crate) fn version(&self) -> (u16, u16) {
        self.version
    }

    fn parse(data: &[u8], step: u8, substep: u8) -> Option<Self> {
        // 1. CSS header (128 bytes).
        if data.len() < CSS_HEADER_BYTES {
            return None;
        }
        let css_hdr_len = (le_u32(data, 4)? as usize).checked_mul(4)?;
        if css_hdr_len != CSS_HEADER_BYTES {
            return None;
        }
        let ver_raw = le_u32(data, 88)?;
        let version = ((ver_raw >> 16) as u16, (ver_raw & 0xffff) as u16);

        // 2. Package header (v1 or v2).
        let pkg_off = CSS_HEADER_BYTES;
        let pkg = data.get(pkg_off..)?;
        if pkg.len() < PKG_HEADER_BASE_BYTES {
            return None;
        }
        let pkg_hdr_len = (pkg[0] as usize).checked_mul(4)?;
        let pkg_ver = pkg[1];
        let max_entries = match pkg_ver {
            1 => PKG_V1_MAX_ENTRIES,
            2 => PKG_V2_MAX_ENTRIES,
            _ => return None,
        };
        let expected_pkg_len = PKG_HEADER_BASE_BYTES + max_entries * FW_INFO_BYTES;
        if pkg_hdr_len != expected_pkg_len || pkg.len() < expected_pkg_len {
            return None;
        }
        let num_entries = (le_u32(pkg, 12)? as usize).min(max_entries);

        // Find the best Main DMC (`dmc_id == 0`) entry matching stepping `(step, substep)`.
        let mut best_rank: u8 = 0; // 3 = exact, 2 = (step, '*'), 1 = ('*', '*')
        let mut best_dw_off: Option<u32> = None;
        for i in 0..num_entries {
            let off = PKG_HEADER_BASE_BYTES + i * FW_INFO_BYTES;
            let dmc_id = pkg[off + 1];
            if pkg_ver >= 2 && dmc_id != 0 {
                continue;
            }
            let e_step = pkg[off + 2];
            let e_sub = pkg[off + 3];
            let fw_dw_off = le_u32(pkg, off + 4)?;
            if fw_dw_off == 0xffff_ffff {
                continue;
            }
            let rank = if e_step == step && e_sub == substep {
                3
            } else if e_step == step && e_sub == b'*' {
                2
            } else if e_step == b'*' && e_sub == b'*' {
                1
            } else {
                0
            };
            if rank > best_rank {
                best_rank = rank;
                best_dw_off = Some(fw_dw_off);
            }
        }
        let dmc_rel_bytes = (best_dw_off? as usize).checked_mul(4)?;
        let dmc_off = pkg_off.checked_add(expected_pkg_len)?.checked_add(dmc_rel_bytes)?;
        let dmc_slice = data.get(dmc_off..)?;

        // 3. DMC header (v1 or v3).
        if dmc_slice.len() < 20 || le_u32(dmc_slice, 0)? != DMC_HEADER_SIGNATURE {
            return None;
        }
        let dmc_hdr_len_raw = dmc_slice[4] as usize;
        let dmc_hdr_ver = dmc_slice[5];
        let fw_size_dw = le_u32(dmc_slice, 12)? as usize;

        let (hdr_bytes, start_mmio, mmio_count, addr_off, data_off, min_mmio, max_mmio) =
            match dmc_hdr_ver {
                1 => {
                    if dmc_hdr_len_raw != DMC_V1_HEADER_BYTES || dmc_slice.len() < DMC_V1_HEADER_BYTES {
                        return None;
                    }
                    let count = le_u32(dmc_slice, 20)? as usize;
                    if count == 0 || count > DMC_V1_MAX_MMIO {
                        return None;
                    }
                    (DMC_V1_HEADER_BYTES, DMC_V1_START_ADDR, count, 24usize, 56usize, DMC_MMIO_START, DMC_MMIO_END)
                }
                3 => {
                    let hdr_bytes = dmc_hdr_len_raw.checked_mul(4)?;
                    if hdr_bytes != DMC_V3_HEADER_BYTES || dmc_slice.len() < DMC_V3_HEADER_BYTES {
                        return None;
                    }
                    let start = le_u32(dmc_slice, 20)?;
                    let count = le_u32(dmc_slice, 92)? as usize;
                    if count == 0 || count > DMC_V3_MAX_MMIO {
                        return None;
                    }
                    (DMC_V3_HEADER_BYTES, start, count, 96usize, 176usize, TGL_MAIN_MMIO_START, TGL_MAIN_MMIO_END)
                }
                _ => return None,
            };

        let payload_bytes = fw_size_dw.checked_mul(4)?;
        if payload_bytes == 0 || payload_bytes > TGL_DMC_MAX_FW_BYTES {
            return None;
        }
        if start_mmio < DMC_MMIO_START
            || start_mmio.checked_add(payload_bytes as u32)? > DMC_MMIO_END + 1
        {
            return None;
        }
        let payload_slice = dmc_slice.get(hdr_bytes..hdr_bytes.checked_add(payload_bytes)?)?;

        let mut mmio = KVec::with_capacity(mmio_count, GFP_KERNEL).ok()?;
        for i in 0..mmio_count {
            let reg = le_u32(dmc_slice, addr_off + i * 4)?;
            let val = le_u32(dmc_slice, data_off + i * 4)?;
            if reg < min_mmio || reg > max_mmio || (reg & 3) != 0 {
                return None;
            }
            mmio.push((reg as usize, val), GFP_KERNEL).ok()?;
        }

        // Apply Linux i915 Tiger Lake Main DMC event handler workarounds:
        // 1) Override undelayed VBLANK_A (0x32) -> delayed VBLANK_DELAYED_A (0x2e)
        // 2) Disable flip-queue (CLK_MSEC = 0xbf) and HRR (VBLANK_DELAYED_A = 0x2e)
        //    handlers on TGL Main DMC (matching `fixup_dmc_evt` / `disable_dmc_evt`).
        for i in 0..mmio.len().saturating_sub(1) {
            let (r_ctl, d_ctl) = (mmio[i].0 as u32, mmio[i].1);
            let r_htp = mmio[i + 1].0 as u32;
            if is_main_evt_ctl(r_ctl)
                && is_main_evt_htp(r_htp)
                && (r_ctl - DMC_EVT_CTL_0) == (r_htp - DMC_EVT_HTP_0)
                && evt_id(d_ctl) == MAINDMC_EVENT_VBLANK_A
            {
                mmio[i].1 = (d_ctl & !DMC_EVT_CTL_EVENT_ID_MASK)
                    | (MAINDMC_EVENT_VBLANK_DELAYED_A << 8);
            }
        }
        for pair in mmio.iter_mut() {
            let reg = pair.0 as u32;
            if is_main_evt_ctl(reg) {
                let id = evt_id(pair.1);
                if id == MAINDMC_EVENT_CLK_MSEC || id == MAINDMC_EVENT_VBLANK_DELAYED_A {
                    pair.1 = evt_ctl_disabled(pair.1);
                }
            }
        }

        let mut payload = KVec::with_capacity(fw_size_dw, GFP_KERNEL).ok()?;
        for i in 0..fw_size_dw {
            payload.push(le_u32(payload_slice, i * 4)?, GFP_KERNEL).ok()?;
        }

        Some(Self {
            version,
            start_mmio: start_mmio as usize,
            payload,
            mmio,
        })
    }

    /// Uploads the Main DMC firmware program and MMIO table into display SRAM
    /// and programs `DC_STATE_DEBUG`. Safe to re-run after S0ix/S3 resume.
    pub(crate) fn upload(&self, bar: &Bar0<'_>, dev: &Device<Bound>) -> bool {
        // Disable all 8 Gen12 Main DMC event handlers before rewriting program RAM.
        for h in 0..DMC_EVENT_HANDLERS_GEN12 {
            let ctl = (DMC_EVT_CTL_0 + 4 * h) as usize;
            let htp = (DMC_EVT_HTP_0 + 4 * h) as usize;
            let _ = bar.try_write32(DMC_EVT_CTL_TYPE_EDGE_0_1 | (DMC_EVENT_FALSE << 8), ctl);
            let _ = bar.try_write32(0, htp);
        }

        for (i, &word) in self.payload.iter().enumerate() {
            let _ = bar.try_write32(word, self.start_mmio + i * 4);
        }

        for &(reg, val) in self.mmio.iter() {
            let _ = bar.try_write32(val, reg);
        }

        // `gen9_set_dc_state_debugmask`: allow DMC to enter DC5/DC6 regardless of
        // core/memory-up debug override bits.
        let dbg = bar.try_read32(DC_STATE_DEBUG).unwrap_or(0);
        let _ = bar.try_write32(
            dbg | DC_STATE_DEBUG_MASK_CORES | DC_STATE_DEBUG_MASK_MEMORY_UP,
            DC_STATE_DEBUG,
        );
        let _ = bar.try_read32(DC_STATE_DEBUG);

        // Verify program word 0 and stack pointer stuck (`assert_dmc_loaded`).
        let first_ok = bar.try_read32(self.start_mmio).unwrap_or(0) == self.payload[0];
        let ssp_ok = bar.try_read32(DMC_SSP_BASE).unwrap_or(0) != 0;
        if !first_ok || !ssp_ok {
            dev_warn!(
                dev,
                "DMC v{}.{}: verification failed (first_ok={} ssp={:#x})\n",
                self.version.0,
                self.version.1,
                first_ok,
                bar.try_read32(DMC_SSP_BASE).unwrap_or(0),
            );
            return false;
        }
        true
    }
}
