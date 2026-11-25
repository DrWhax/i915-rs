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

/// A hostile batch tries every route out of its buffers: writes to the
/// addresses where the driver's own structures sit in the arena, to address
/// zero and far-away addresses, a write through the global GTT, and loads of
/// registers that would redirect the engine. None may have any effect.
#[test]
fn native_driver_confines_a_hostile_batch() {
    use i915_vdec::native::gpu::{GGTT_BASE, VA_BASE};
    let dev = device();
    if !dev.is_native() {
        return; // through i915, confinement is the kernel's business
    }
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(256 << 10).unwrap();
    let witness = dev.create_bo(4096).unwrap();
    witness.map().unwrap().write(0, &[0x5a; 4096]).unwrap();
    dev.native_self_check().expect("clean before the attack");

    const POISON: u32 = 0xdead_beef;
    let mut cmds = Vec::new();
    let store = |cmds: &mut Vec<u32>, addr: u64| cmds.extend([MI_STORE_DATA_IMM, addr as u32, (addr >> 32) as u32, POISON]);
    // Every page below our first buffer: status page, context, ring, page tables.
    let first_buffer = batch.addr(0).unwrap();
    let mut addr = VA_BASE;
    while addr < first_buffer {
        store(&mut cmds, addr);
        store(&mut cmds, addr + 0x100);
        addr += 4096;
    }
    for addr in [0u64, 4096, VA_BASE - 4096, 1 << 40, (1 << 47) - 4096] {
        store(&mut cmds, addr);
    }
    // Through the global GTT, at the completion marker.
    const MI_USE_GGTT: u32 = 1 << 22;
    cmds.extend([MI_STORE_DATA_IMM | MI_USE_GGTT, GGTT_BASE as u32 + 0x100, 0, POISON]);
    // Registers: the engine's status page address, a page attribute entry.
    const MI_LOAD_REGISTER_IMM: u32 = 0x22 << 23 | 1;
    cmds.extend([MI_LOAD_REGISTER_IMM, 0x1c0080, 0, MI_LOAD_REGISTER_IMM, 0x4810, 0]);
    // Last, a write it is allowed to make: proof that the batch ran this far.
    store(&mut cmds, witness.addr(128).unwrap());
    cmds.push(MI_BATCH_BUFFER_END);
    if cmds.len() % 2 == 1 {
        cmds.push(MI_NOOP);
    }
    assert!(cmds.len() * 4 <= batch.size() as usize, "attack batch too large: {} words", cmds.len());
    batch.map().unwrap().write(0, &words(&cmds)).unwrap();
    ctx.exec_video(&batch, (cmds.len() * 4) as u32, &[Access::Write(&witness)]).expect("the attack batch should run to completion");

    dev.native_self_check().expect("the hostile batch changed something it must not reach");
    let mut seen = [0u8; 4096];
    witness.map().unwrap().read(0, &mut seen).unwrap();
    assert_eq!(seen[128..132], POISON.to_le_bytes(), "the attack batch did not run to its end");
    seen[128..132].fill(0x5a);
    assert!(seen == [0x5a; 4096], "another buffer was modified");

    // And the engine still works.
    let at = witness.addr(64).unwrap();
    let cmds = [MI_STORE_DATA_IMM, at as u32, (at >> 32) as u32, 0x600d_f00d, MI_BATCH_BUFFER_END, MI_NOOP];
    batch.map().unwrap().write(0, &words(&cmds)).unwrap();
    ctx.exec_video(&batch, 24, &[Access::Write(&witness)]).unwrap();
    let mut out = [0u8; 4];
    witness.map().unwrap().read(64, &mut out).unwrap();
    assert_eq!(u32::from_le_bytes(out), 0x600d_f00d);
    dev.native_self_check().unwrap();
}

/// The IOMMU, not only our page tables, must bound the GPU: a page table
/// entry that points outside the arena gives the GPU nothing.
#[test]
fn native_driver_is_confined_by_the_iommu() {
    let dev = device();
    match dev.native_iommu_check() {
        Ok(()) => {}
        // i915 backend, or the native driver mapping the device directly.
        Err(e) if e.kind() == std::io::ErrorKind::Unsupported => return,
        Err(e) => panic!("{e}"),
    }
    // The driver still works and is intact afterwards.
    dev.native_self_check().unwrap();
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    batch.map().unwrap().write(0, &[0x0a << 23, 0u32].map(u32::to_le_bytes).concat()).unwrap();
    ctx.exec_video(&batch, 8, &[]).unwrap();
}
