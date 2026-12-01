// SPDX-License-Identifier: GPL-2.0

//! SDMA fence driver — interrupt-driven fence completion.
//!
//! A miniature version of amdgpu's fence driver: each emitted fence
//! writes an incrementing sequence number to a GPU-reachable coherent
//! slot (an SDMA WRITE packet) followed by a TRAP packet. The TRAP IV
//! arrives through the IH MSI handler, which reads the sequence number
//! back and wakes sleepers — so a fence wait blocks on a waitqueue
//! instead of polling.
//!
//! Packet ordering on the ring guarantees the sequence number is
//! visible before the trap fires (the engine executes packets in
//! order), which is the same invariant amdgpu's fence driver relies on.

use kernel::device::Device;
use kernel::device::Bound;
use kernel::dma::Coherent;
use kernel::prelude::*;
use kernel::sync::{CondVar, CondVarTimeoutResult, SpinLock, static_lock_class};
use kernel::time::Delta;

use crate::gart::Gart;

const SEQNO_BUF_SIZE: usize = 4096;

/// State protected by the fence lock.
struct FenceState {
    /// Next sequence number to emit.
    next: u32,
    /// Last sequence number known signalled (read from the slot by the
    /// IRQ handler).
    signalled: u32,
}

#[pin_data]
pub(crate) struct FenceDriver<'a> {
    /// The GPU-written sequence number slot (coherent, GART-mapped at
    /// `gpu_addr`): written by SDMA WRITE packets, read by the IRQ
    /// handler.
    seqno_buf: Coherent<'a, [u8]>,
    gpu_addr: u64,
    #[pin]
    state: SpinLock<FenceState>,
    #[pin]
    cond: CondVar,
}

impl<'a> FenceDriver<'a> {
    pub(crate) fn new(
        dev: &'a Device<Bound>,
        vram_bar: crate::soc15::MmioRegion<'_>,
        gart: &mut Gart,
    ) -> Result<impl PinInit<FenceDriver<'a>>> {
        let seqno_buf = Coherent::zeroed_slice(dev, SEQNO_BUF_SIZE, GFP_KERNEL)?;
        let gpu_addr = gart.map(vram_bar, seqno_buf.dma_address(), SEQNO_BUF_SIZE as u64)?;
        pr_info!("rox: fence driver: seqno slot at GPU VA {:#x}\n", gpu_addr);
        Ok(pin_init!(Self {
            seqno_buf,
            gpu_addr,
            state <- SpinLock::new(
                FenceState { next: 1, signalled: 0 },
                c"rox_fence",
                static_lock_class!(),
            ),
            cond <- CondVar::new(c"rox_fence", static_lock_class!()),
        }))
    }

    /// GPU virtual address of the sequence number slot (the WRITE
    /// packet target for fence emission).
    pub(crate) fn gpu_addr(&self) -> u64 {
        self.gpu_addr
    }

    /// DMA address of the sequence number slot (diagnostics: PTE
    /// cross-check).
    pub(crate) fn seqno_dma(&self) -> u64 {
        self.seqno_buf.dma_address() as u64
    }

    /// Scan the sequence-number buffer for a value (diagnostics: finds
    /// writes that landed at the wrong offset).
    pub(crate) fn scan_for(&self, val: u32) {
        let buf = self.seqno_buf.as_ptr().cast::<u8>();
        let mut hits = 0;
        for i in 0..SEQNO_BUF_SIZE / 4 {
            if unsafe { core::ptr::read_volatile(buf.cast::<u32>().add(i)) } == val {
                pr_err!("rox: fence buffer scan: {} at +{:#x}\n", val, i * 4);
                hits += 1;
                if hits >= 4 {
                    break;
                }
            }
        }
        if hits == 0 {
            pr_err!("rox: fence buffer scan: {} not found\n", val);
        }
    }

    /// Allocate the next sequence number to emit.
    pub(crate) fn next_seqno(&self) -> u32 {
        let mut guard = self.state.lock();
        let seq = guard.next;
        guard.next = guard.next.wrapping_add(1);
        seq
    }

    /// The sequence number currently visible in the slot (diagnostics).
    pub(crate) fn raw_seqno(&self) -> u32 {
        unsafe { core::ptr::read_volatile(self.seqno_buf.as_ptr().cast::<u32>()) }
    }

    /// Debug read of a dword in the fence buffer (diagnostics: the GPU
    /// readback scratch area lives at offset 0x100).
    #[expect(dead_code)]
    pub(crate) fn debug_read32(&self, off: usize) -> u32 {
        unsafe {
            core::ptr::read_volatile(
                (self.seqno_buf.as_ptr() as *const u8)
                    .add(off)
                    .cast::<u32>(),
            )
        }
    }

    /// Called from the IH interrupt handler when the SDMA trap IV
    /// arrives: publish the GPU-written sequence number and wake all
    /// waiters.
    pub(crate) fn on_irq(&self) {
        let seq = self.raw_seqno();
        {
            let mut guard = self.state.lock();
            if seq > guard.signalled {
                guard.signalled = seq;
            }
        }
        self.cond.notify_all();
    }

    /// Wait until `seqno` is signalled or the timeout (in ms) expires.
    /// Blocks on the fence waitqueue; woken by the interrupt handler.
    pub(crate) fn wait(&self, seqno: u32, timeout_ms: u32) -> Result {
        let mut remaining = Delta::from_millis(timeout_ms as i64).to_jiffies_timeout();
        let mut guard = self.state.lock();
        loop {
            if guard.signalled >= seqno {
                return Ok(());
            }
            if remaining == Delta::ZERO {
                return Err(ETIMEDOUT);
            }
            match self.cond.wait_interruptible_timeout(&mut guard, remaining) {
                // Woken (or a stray signal): re-check with the remaining
                // budget.
                CondVarTimeoutResult::Woken { remainder } => remaining = remainder,
                CondVarTimeoutResult::Signal { remainder } => remaining = remainder,
                CondVarTimeoutResult::Timeout => return Err(ETIMEDOUT),
            }
        }
    }
}
