//! Test helper: enters the sandbox, then tries to open a file. The sandbox
//! must kill the process; reaching the end is a failure.

use i915_vdec::drm::Device;

fn main() {
    let dev = Device::open("/dev/dri/renderD128").expect("open render node");
    i915_vdec::sandbox::enter(&dev).expect("enter sandbox");
    let leaked = std::fs::read("/etc/hostname").is_ok();
    eprintln!("sandbox did not stop file access (read succeeded: {leaked})");
    std::process::exit(3);
}
