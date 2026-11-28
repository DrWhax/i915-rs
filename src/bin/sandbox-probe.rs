//! Test helper: enters the sandbox, then tries to open a file. The sandbox
//! must kill the process; reaching the end is a failure.

use i915_rs::drm::Device;

fn main() {
    let dev = Device::open(i915_rs::test_device()).expect("open render node");
    i915_rs::sandbox::enter(&dev).expect("enter sandbox");
    let leaked = std::fs::read("/etc/hostname").is_ok();
    eprintln!("sandbox did not stop file access (read succeeded: {leaked})");
    std::process::exit(3);
}
