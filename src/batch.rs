//! Command buffer under construction.

use crate::drm::{Access, Bo, Context, Device, Engine};
use crate::error::{Error, Result};
use std::io;

const MI_NOOP: u32 = 0;
const MI_BATCH_BUFFER_END: u32 = 0x0a << 23;

/// A list of command words plus the buffers they refer to. GPU addresses can
/// only enter a batch through [`Batch::addr`], which checks the offset against
/// the buffer's size and makes sure the buffer is part of the submission.
#[derive(Default)]
pub struct Batch<'a> {
    words: Vec<u32>,
    buffers: Vec<(&'a Bo, bool)>,
}

impl<'a> Batch<'a> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn words(&self) -> &[u32] {
        &self.words
    }

    /// GPU address and size of every buffer the batch refers to so far.
    pub fn buffers(&self) -> Vec<(u64, u64)> {
        self.buffers.iter().map(|(bo, _)| (bo.bound_addr(0).unwrap_or(0), bo.size())).collect()
    }

    pub fn emit(&mut self, words: &[u32]) {
        self.words.extend_from_slice(words);
    }

    fn track(&mut self, bo: &'a Bo, write: bool) {
        match self.buffers.iter_mut().find(|(b, _)| b.id() == bo.id()) {
            Some((_, w)) => *w |= write,
            None => self.buffers.push((bo, write)),
        }
    }

    /// The two address words (low, high) for `offset` inside `bo`.
    pub fn addr(&mut self, bo: &'a Bo, offset: u64, write: bool) -> Result<[u32; 2]> {
        let a = bo.addr(offset)?;
        self.track(bo, write);
        Ok([a as u32, (a >> 32) as u32])
    }

    /// Address words for an upper bound, which may be one past the end of `bo`.
    pub fn bound(&mut self, bo: &'a Bo, offset: u64) -> Result<[u32; 2]> {
        let a = bo.bound_addr(offset)?;
        self.track(bo, false);
        Ok([a as u32, (a >> 32) as u32])
    }

    /// Terminates the batch, runs it on the video engine and waits for it.
    pub fn run(self, dev: &Device, ctx: &Context, timeout_ns: i64) -> Result<()> {
        self.run_on(dev, ctx, Engine::Video, timeout_ns)
    }

    /// Terminates the batch and queues it on the video engine without
    /// waiting for it (see [`Context::exec_async`]).
    pub fn submit(mut self, dev: &Device, ctx: &Context) -> Result<()> {
        let (bo, len, access) = self.finish(dev)?;
        ctx.exec_async(Engine::Video, &bo, len, &access)?;
        Ok(())
    }

    /// Like [`Batch::run`], on the engine named.
    pub fn run_on(mut self, dev: &Device, ctx: &Context, engine: Engine, timeout_ns: i64) -> Result<()> {
        let (bo, len, access) = self.finish(dev)?;
        ctx.exec(engine, &bo, len, &access)?;
        if !bo.wait(timeout_ns)? {
            dev.stop_reuse();
            return Err(Error::Io(io::Error::new(io::ErrorKind::TimedOut, "GPU did not finish the batch")));
        }
        Ok(())
    }

    /// Ends the commands and puts them into a buffer of their own.
    fn finish(&mut self, dev: &Device) -> Result<(Bo, u32, Vec<Access<'a>>)> {
        self.words.push(MI_BATCH_BUFFER_END);
        if self.words.len() % 2 == 1 {
            self.words.push(MI_NOOP);
        }
        let mut bytes = Vec::with_capacity(self.words.len() * 4);
        for &w in &self.words {
            bytes.extend_from_slice(&w.to_le_bytes());
        }
        let bo = dev.create_bo(bytes.len() as u64)?;
        bo.map()?.write(0, &bytes)?;
        let access = self.buffers.iter().map(|&(b, w)| if w { Access::Write(b) } else { Access::Read(b) }).collect();
        Ok((bo, bytes.len() as u32, access))
    }
}
