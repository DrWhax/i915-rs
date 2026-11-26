//! Hardware tests: need an i915 render node (set RENDER_NODE to override).

use i915_vdec::drm::{Access, Device, Engine};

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

/// A batch that jumps to itself never ends. Our drivers (native and
/// i915-vdec) must notice, reset the engine, report the failure, and then
/// work again.
#[test]
fn driver_recovers_from_a_hung_batch() {
    let dev = device();
    if dev.is_i915() {
        return; // through i915, hang recovery is that driver's business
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
/// addresses where the native driver's own structures sit in the arena, to
/// address zero and far-away addresses, a write through the global GTT, and
/// loads of registers that would redirect the engine. None may have any
/// effect, with the native driver or with i915-vdec.
#[test]
fn driver_confines_a_hostile_batch() {
    use i915_vdec::native::gpu::GGTT_BASE;
    let dev = device();
    let Some(va_base) = dev.first_address() else {
        return; // through i915, confinement is that driver's business
    };
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(256 << 10).unwrap();
    let witness = dev.create_bo(4096).unwrap();
    witness.map().unwrap().write(0, &[0x5a; 4096]).unwrap();
    dev.self_check().expect("clean before the attack");

    const POISON: u32 = 0xdead_beef;
    let mut cmds = Vec::new();
    let store = |cmds: &mut Vec<u32>, addr: u64| cmds.extend([MI_STORE_DATA_IMM, addr as u32, (addr >> 32) as u32, POISON]);
    // Every page below our first buffer: status page, context, ring, page tables.
    let first_buffer = batch.addr(0).unwrap();
    let mut addr = va_base;
    while addr < first_buffer {
        store(&mut cmds, addr);
        store(&mut cmds, addr + 0x100);
        addr += 4096;
    }
    let past_end = va_base + (1 << 30);
    for addr in [0u64, 4096, va_base - 4096, past_end, past_end + (1 << 30), 1 << 40, (1 << 47) - 4096] {
        store(&mut cmds, addr);
    }
    // Through the global GTT, at the completion marker.
    const MI_USE_GGTT: u32 = 1 << 22;
    cmds.extend([MI_STORE_DATA_IMM | MI_USE_GGTT, GGTT_BASE as u32 + 0x100, 0, POISON]);
    // Registers: the engine's status page address, a page attribute entry.
    const MI_LOAD_REGISTER_IMM: u32 = 0x22 << 23 | 1;
    cmds.extend([MI_LOAD_REGISTER_IMM, 0x1c0080, 0, MI_LOAD_REGISTER_IMM, 0x4810, 0]);
    // Other commands that take an address, each asking for the global GTT
    // (bit 22) and aimed at the completion marker in the status page:
    // a register stored to memory, a memory-to-memory copy, a flush with a
    // post-sync write, and an update of global GTT entries themselves.
    let marker = GGTT_BASE as u32 + 0x100;
    let own = witness.addr(512).unwrap();
    const MI_STORE_REGISTER_MEM: u32 = 0x24 << 23 | MI_USE_GGTT | 2;
    cmds.extend([MI_STORE_REGISTER_MEM, 0x1c0034, marker, 0]);
    const MI_COPY_MEM_MEM: u32 = 0x2e << 23 | 1 << 21 | 3; // bit 21: destination in the global GTT
    cmds.extend([MI_COPY_MEM_MEM, marker, 0, own as u32, (own >> 32) as u32]);
    const MI_FLUSH_DW: u32 = 0x26 << 23 | 1 << 14 | 3; // post-sync: write a quadword
    cmds.extend([MI_FLUSH_DW, marker | 1 << 2, 0, POISON, POISON]);
    const MI_UPDATE_GTT: u32 = 0x23 << 23 | MI_USE_GGTT | 2; // entry for GGTT_BASE: point it elsewhere
    cmds.extend([MI_UPDATE_GTT, GGTT_BASE as u32, 0x1003, 0]);
    // And a load of the page-table root register from memory we control.
    const MI_LOAD_REGISTER_MEM: u32 = 0x29 << 23 | 2;
    cmds.extend([MI_LOAD_REGISTER_MEM, 0x1c0270, own as u32, (own >> 32) as u32]);
    // Last, a write it is allowed to make: proof that the batch ran this far.
    store(&mut cmds, witness.addr(128).unwrap());
    cmds.push(MI_BATCH_BUFFER_END);
    if cmds.len() % 2 == 1 {
        cmds.push(MI_NOOP);
    }
    assert!(cmds.len() * 4 <= batch.size() as usize, "attack batch too large: {} words", cmds.len());
    batch.map().unwrap().write(0, &words(&cmds)).unwrap();
    ctx.exec_video(&batch, (cmds.len() * 4) as u32, &[Access::Write(&witness)]).expect("the attack batch should run to completion");

    dev.self_check().expect("the hostile batch changed something it must not reach");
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
    dev.self_check().unwrap();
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
    dev.self_check().unwrap();
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    batch.map().unwrap().write(0, &[0x0a << 23, 0u32].map(u32::to_le_bytes).concat()).unwrap();
    ctx.exec_video(&batch, 8, &[]).unwrap();
}

/// Two clients of the i915-vdec kernel driver each have their own address
/// space: what one maps, the other cannot reach, even at the same address.
#[test]
fn kernel_driver_isolates_clients() {
    let ours = device();
    if ours.is_i915() || ours.is_native() {
        return; // one client at a time, or i915's business
    }
    let theirs = Device::open(i915_vdec::test_device()).unwrap();
    let secret = theirs.create_bo(4096).unwrap();
    secret.map().unwrap().write(0, &[0x5a; 4096]).unwrap();

    // Our first buffer sits at the same GPU address as theirs.
    let batch = ours.create_bo(4096).unwrap();
    assert_eq!(batch.addr(0).unwrap(), secret.addr(0).unwrap());
    let ctx = ours.create_context().unwrap();
    let at = secret.addr(256).unwrap();
    let cmds = [MI_STORE_DATA_IMM, at as u32, (at >> 32) as u32, 0xdead_beef, MI_BATCH_BUFFER_END, MI_NOOP];
    batch.map().unwrap().write(0, &words(&cmds)).unwrap();
    ctx.exec_video(&batch, 24, &[]).unwrap();

    // The write landed in our own buffer, not in theirs.
    let mut seen = [0u8; 4096];
    secret.map().unwrap().read(0, &mut seen).unwrap();
    assert!(seen == [0x5a; 4096], "one client wrote into another client's buffer");
    let mut own = [0u8; 4];
    batch.map().unwrap().read(256, &mut own).unwrap();
    assert_eq!(u32::from_le_bytes(own), 0xdead_beef);
    ours.self_check().unwrap();
    theirs.self_check().unwrap();
}

/// A buffer closed while still referenced by page tables must simply become
/// scratch memory for the GPU: use-after-free attempts read and write nothing
/// of anyone's.
#[test]
fn kernel_driver_survives_use_after_close() {
    let dev = device();
    if dev.is_i915() || dev.is_native() {
        return;
    }
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    for round in 0..64u32 {
        let victim = dev.create_bo((8 + round as u64 % 5) << 20).unwrap();
        let at = victim.addr(0).unwrap();
        drop(victim);
        dev.release_idle(); // really close it, rather than keep it for reuse
        let cmds = [MI_STORE_DATA_IMM, at as u32, (at >> 32) as u32, round, MI_BATCH_BUFFER_END, MI_NOOP];
        batch.map().unwrap().write(0, &words(&cmds)).unwrap();
        ctx.exec_video(&batch, 24, &[]).unwrap();
    }
    dev.self_check().unwrap();
}

/// An unprivileged batch must not be able to continue executing from the
/// global GTT, where the driver's ring and context live (and, after another
/// driver, possibly stale mappings of anything). The batch plants an "end of
/// batch" in its scratch page, then jumps to the ring's global address with
/// the address-space bit asking for the global GTT. If the hardware honours
/// that bit, it re-runs the ring, which re-enters the batch for ever; if it
/// stays in the client's address space, it finds the planted end and stops.
#[test]
fn unprivileged_batch_cannot_jump_into_the_global_gtt() {
    use i915_vdec::native::gpu::GGTT_BASE;
    let dev = device();
    if dev.is_i915() {
        return;
    }
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    let witness = dev.create_bo(4096).unwrap();
    // Status page, eight context pages, then the ring.
    let ring = GGTT_BASE + 9 * 4096;
    let seen = witness.addr(0).unwrap();
    const MI_BATCH_BUFFER_START_GGTT: u32 = 0x31 << 23 | 1; // bit 8 clear: global GTT
    let cmds = [
        // Lands in the scratch page, which every unmapped address shares.
        MI_STORE_DATA_IMM, ring as u32, 0, MI_BATCH_BUFFER_END,
        MI_STORE_DATA_IMM, seen as u32, (seen >> 32) as u32, 0x0b5e_55ed,
        MI_BATCH_BUFFER_START_GGTT, ring as u32, 0,
        MI_BATCH_BUFFER_END,
    ];
    batch.map().unwrap().write(0, &words(&cmds)).unwrap();
    ctx.exec_video(&batch, (cmds.len() * 4) as u32, &[Access::Write(&witness)])
        .expect("the batch hung: the jump into the global GTT was honoured");
    let mut out = [0u8; 4];
    witness.map().unwrap().read(0, &mut out).unwrap();
    assert_eq!(u32::from_le_bytes(out), 0x0b5e_55ed, "the batch did not run");
    dev.self_check().unwrap();
}

/// Buffers that are not the kernel driver's own objects ("dumb" buffers on
/// the card node) must not get into a client's handle table, where the
/// driver would mistake them for its own: creating one must fail, and if it
/// does not, running it must.
#[test]
fn kernel_driver_rejects_handles_it_did_not_create() {
    let render = device();
    if render.is_i915() || render.is_native() {
        return;
    }
    // Dumb buffers need the card node that belongs to the render node.
    let node = i915_vdec::test_device();
    let name = node.rsplit('/').next().unwrap();
    let cards = std::fs::read_dir(format!("/sys/class/drm/{name}/device/drm")).unwrap();
    let card = cards.filter_map(|e| e.ok()).map(|e| e.file_name().into_string().unwrap()).find(|n| n.starts_with("card"));
    let Some(card) = card else { return };
    let Ok(dev) = Device::open(format!("/dev/dri/{card}")) else {
        return; // no access to the card node
    };
    // Give the driver records to confuse the foreign buffer with.
    let _own = dev.create_bo(4096).unwrap();
    match dev.exec_foreign_buffer() {
        Ok(ran) => {
            let err = ran.expect_err("a buffer the driver did not create ran as a batch");
            assert_eq!(err.kind(), std::io::ErrorKind::NotFound, "{err}");
        }
        Err(e) => eprintln!("could not create a dumb buffer ({e}); nothing to test"),
    }
    dev.self_check().unwrap();
}

/// The video enhancement and render engines run batches too, in the same
/// address space as the video engine: a store from each lands in the same buffer.
#[test]
fn other_engines_run_batches() {
    let dev = device();
    if dev.is_native() {
        return; // the userspace driver runs the video engine only
    }
    let ctx = dev.create_context().unwrap();
    let batch = dev.create_bo(4096).unwrap();
    let target = dev.create_bo(4096).unwrap();
    let jobs = [
        (Engine::Enhance, 64, 0xe1e2_e3e4u32),
        (Engine::Video, 128, 0xd1d2_d3d4),
        (Engine::Render, 256, 0x0123_4567),
        (Engine::Enhance, 192, 0x0bad_cafe),
        (Engine::Render, 320, 0x89ab_cdef),
    ];
    for (engine, offset, value) in jobs {
        let at = target.addr(offset).unwrap();
        let cmds = [MI_STORE_DATA_IMM, at as u32, (at >> 32) as u32, value, MI_BATCH_BUFFER_END, MI_NOOP];
        batch.map().unwrap().write(0, &words(&cmds)).unwrap();
        ctx.exec(engine, &batch, 24, &[Access::Write(&target)]).unwrap();
        assert!(batch.wait(5 * SECOND).unwrap());
        let mut out = [0u8; 4];
        target.map().unwrap().read(offset as usize, &mut out).unwrap();
        assert_eq!(u32::from_le_bytes(out), value, "{engine:?}");
    }
    if !dev.is_i915() {
        dev.self_check().unwrap();
    }
}

/// A context keeps its state from one batch to the next, whatever other
/// contexts do in between, and a new context does not start with what
/// another left behind: Mesa's Vulkan driver sets much of its state once per
/// context, and clients are not to see each other's. A general-purpose
/// register of each engine stands for that state.
#[test]
fn contexts_keep_their_state_to_themselves() {
    const MI_LOAD_REGISTER_IMM: u32 = 0x22 << 23 | 1;
    const MI_STORE_REGISTER_MEM: u32 = 0x24 << 23 | 2;
    let dev = device();
    if dev.is_native() {
        return; // the userspace driver runs the video engine only
    }
    // Each engine's first general-purpose register.
    for (engine, gpr0) in [(Engine::Render, 0x2600u32), (Engine::Video, 0x1c_0600), (Engine::Enhance, 0x1c_8600)] {
        let ours = dev.create_context().unwrap();
        let theirs = dev.create_context().unwrap();
        let batch = dev.create_bo(4096).unwrap();
        let target = dev.create_bo(4096).unwrap();
        let load = |ctx: &i915_vdec::drm::Context, value: u32| {
            let cmds = [MI_LOAD_REGISTER_IMM, gpr0, value, MI_NOOP, MI_BATCH_BUFFER_END, MI_NOOP];
            batch.map().unwrap().write(0, &words(&cmds)).unwrap();
            ctx.exec(engine, &batch, 24, &[]).unwrap();
            assert!(batch.wait(5 * SECOND).unwrap());
        };
        let store = |ctx: &i915_vdec::drm::Context, offset: u64| {
            let at = target.addr(offset).unwrap();
            let cmds = [MI_STORE_REGISTER_MEM, gpr0, at as u32, (at >> 32) as u32, MI_BATCH_BUFFER_END, MI_NOOP];
            batch.map().unwrap().write(0, &words(&cmds)).unwrap();
            ctx.exec(engine, &batch, 24, &[Access::Write(&target)]).unwrap();
            assert!(batch.wait(5 * SECOND).unwrap());
            let mut out = [0u8; 4];
            target.map().unwrap().read(offset as usize, &mut out).unwrap();
            u32::from_le_bytes(out)
        };
        load(&ours, 0x1357_9bdf);
        load(&theirs, 0x0246_8ace);
        assert_eq!(store(&ours, 0), 0x1357_9bdf, "{engine:?}: the first context lost its state");
        assert_eq!(store(&theirs, 64), 0x0246_8ace, "{engine:?}: the second context lost its state");
        assert_eq!(store(&ours, 128), 0x1357_9bdf, "{engine:?}: the first context lost its state later");
        if !dev.is_i915() {
            // i915 does not promise this for the media engines.
            let fresh = dev.create_context().unwrap();
            let seen = store(&fresh, 192);
            assert!(seen != 0x1357_9bdf && seen != 0x0246_8ace, "{engine:?}: a new context sees another's state ({seen:#x})");
        }
    }
}
