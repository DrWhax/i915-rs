//! The sandboxed binary must decode correctly and must die on forbidden system calls.
#![cfg(feature = "sandbox")]

use std::io::Write;
use std::process::{Command, Stdio};

const CAPTURES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/captures");

fn decode_sandboxed(clip: &str, reference: &str, env: &[(&str, &str)]) {
    let mut child = Command::new(env!("CARGO_BIN_EXE_vdec"))
        .args(["--device", &i915_vdec::test_device()])
        .env("VDEC_DEBUG", "1")
        .envs(env.iter().copied())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let stream = std::fs::read(format!("{CAPTURES}/{clip}")).unwrap();
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(&stream));
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap().unwrap();
    assert!(out.status.success(), "vdec failed: {:?} {}", out.status, String::from_utf8_lossy(&out.stderr));
    // Started as root (which the native driver needs unless the device was
    // handed over through VFIO), it has to give root up.
    // SAFETY: geteuid has no preconditions.
    if unsafe { libc::geteuid() } == 0 {
        assert!(String::from_utf8_lossy(&out.stderr).contains("dropped root"), "vdec kept root privileges");
    }
    assert!(out.stdout == std::fs::read(format!("{CAPTURES}/{reference}")).unwrap(), "output differs from software decode");
}

#[test]
fn sandboxed_h264_decode_is_bit_exact() {
    decode_sandboxed("b8/b8.h264", "b8/b8.sw.yuv", &[]);
}

#[test]
fn sandboxed_av1_decode_is_bit_exact() {
    decode_sandboxed("av1p8/av1p8.ivf", "av1p8/av1p8.sw.yuv", &[]);
}

/// Over VFIO the native driver makes its memory reachable for the GPU in
/// steps, each an ioctl; the sandbox has to let exactly that through. With
/// the smallest step, even a small clip needs several.
#[test]
fn sandboxed_decode_can_grow_its_memory() {
    decode_sandboxed("av1p8/av1p8.ivf", "av1p8/av1p8.sw.yuv", &[("VDEC_ARENA_STEP_MB", "2")]);
    decode_sandboxed("b8/b8.h264", "b8/b8.sw.yuv", &[("VDEC_ARENA_STEP_MB", "2")]);
}

/// Inside the sandbox, opening a file must kill the process with SIGSYS.
#[test]
fn sandbox_kills_forbidden_syscalls() {
    use std::os::unix::process::ExitStatusExt;
    let status = Command::new(env!("CARGO_BIN_EXE_sandbox-probe")).status().unwrap();
    assert_eq!(status.signal(), Some(libc::SIGSYS), "probe ended with {status:?}");
}
