//! Hardware tests: need an i915 render node (set RENDER_NODE to override).

use i915_vdec::drm::{Access, Device};

const MI_NOOP: u32 = 0;
const MI_BATCH_BUFFER_END: u32 = 0x0a << 23;
const MI_STORE_DATA_IMM: u32 = (0x20 << 23) | 2;
const SECOND: i64 = 1_000_000_000;

fn device() -> Device {
    Device::open(i915_vdec::test_device()).expect("open the GPU")
}

fn words(w: &[u32]) -> Vec<u8> {
    w.iter().flat_map(|x| x.to_le_bytes()).collect()
}

#[test]
fn identifies_gpu() {
    let dev = device();
    if dev.is_native() {
        return; // the device ID query is a kernel driver service
    }
    let id = dev.chipset_id().unwrap();
    println!("chipset id {id:#06x}");
    assert_ne!(id, 0);
}

#[test]
fn map_roundtrip_and_bounds() {
    let bo = device().create_bo(100).unwrap();
    assert_eq!(bo.size(), 4096);
    let mut map = bo.map().unwrap();
    map.write(4000, b"hello").unwrap();
    let mut out = [0u8; 5];
    map.read(4000, &mut out).unwrap();
    assert_eq!(&out, b"hello");
    assert!(map.write(4093, b"hello").is_err());
    assert!(map.read(usize::MAX, &mut out).is_err());
    assert!(bo.addr(4096).is_err());
}

#[test]
fn noop_batch_on_video_engine() {
    let dev = device();
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    batch.map().unwrap().write(0, &words(&[MI_NOOP, MI_BATCH_BUFFER_END])).unwrap();
    ctx.exec_video(&batch, 8, &[]).unwrap();
    assert!(batch.wait(5 * SECOND).unwrap());
}

/// The video engine writes a value into another buffer, proving that the batch
/// really ran and that our soft-pinned addresses are the ones the GPU uses.
#[test]
fn video_engine_writes_to_buffer() {
    let dev = device();
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    let target = dev.create_bo(8192).unwrap();
    let addr = target.addr(4096 + 16).unwrap();
    let cmds = [MI_STORE_DATA_IMM, addr as u32, (addr >> 32) as u32, 0xc0ffee42, MI_BATCH_BUFFER_END, MI_NOOP];
    batch.map().unwrap().write(0, &words(&cmds)).unwrap();
    ctx.exec_video(&batch, 24, &[Access::Write(&target)]).unwrap();
    assert!(target.wait(5 * SECOND).unwrap());
    let mut out = [0u8; 4];
    target.map().unwrap().read(4096 + 16, &mut out).unwrap();
    assert_eq!(u32::from_le_bytes(out), 0xc0ffee42);
}

#[test]
fn rejects_bad_batch_length() {
    let dev = device();
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    assert!(ctx.exec_video(&batch, 0, &[]).is_err());
    assert!(ctx.exec_video(&batch, 12, &[]).is_err());
    assert!(ctx.exec_video(&batch, 8192, &[]).is_err());
}

/// A batch that jumps to itself never ends. The native driver must notice,
/// reset the engine, report the failure, and then work again.
#[test]
fn native_driver_recovers_from_a_hung_batch() {
    let dev = device();
    if !dev.is_native() {
        return; // through i915, hang recovery is the kernel's business
    }
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    let addr = batch.addr(0).unwrap();
    const MI_BATCH_BUFFER_START: u32 = 0x31 << 23 | 1 << 8 | 1;
    batch.map().unwrap().write(0, &words(&[MI_BATCH_BUFFER_START, addr as u32, (addr >> 32) as u32, MI_NOOP])).unwrap();
    let err = ctx.exec_video(&batch, 16, &[]).expect_err("an endless batch reported success");
    assert_eq!(err.kind(), std::io::ErrorKind::TimedOut, "{err}");

    // The engine is usable again, twice over.
    for value in [0x1234_5678u32, 0x9abc_def0] {
        let target = dev.create_bo(4096).unwrap();
        let at = target.addr(64).unwrap();
        let cmds = [MI_STORE_DATA_IMM, at as u32, (at >> 32) as u32, value, MI_BATCH_BUFFER_END, MI_NOOP];
        batch.map().unwrap().write(0, &words(&cmds)).unwrap();
        ctx.exec_video(&batch, 24, &[Access::Write(&target)]).unwrap();
        let mut out = [0u8; 4];
        target.map().unwrap().read(64, &mut out).unwrap();
        assert_eq!(u32::from_le_bytes(out), value);
    }
}
