//! Reads GPU registers through the native driver's register window.
//! Usage (root, i915 unbound): native_regs SYSFS_DIR OFFSET...

use i915_vdec::native::raw::Mmio;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let mmio = Mmio::open(&args.next().ok_or("usage: native_regs SYSFS_DIR OFFSET...")?)?;
    // Registers read as zero or garbage unless the GT is awake.
    mmio.write32(0xa188, 1 << 16 | 1);
    std::thread::sleep(std::time::Duration::from_millis(5));
    for arg in args {
        let offset = usize::from_str_radix(arg.trim_start_matches("0x"), 16)?;
        println!("{offset:#08x} = {:#010x}", mmio.read32(offset));
    }
    Ok(())
}
