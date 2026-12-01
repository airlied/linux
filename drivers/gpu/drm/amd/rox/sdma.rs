// SPDX-License-Identifier: GPL-2.0

use kernel::alloc::flags::GFP_KERNEL;
use kernel::device::Bound;
use kernel::dma::Coherent;
use kernel::prelude::*;
use kernel::time::Delta;
use kernel::time::delay::fsleep;

use crate::discovery::HwIp;
use crate::soc15;

const SDMA_RING_SIZE: usize = 64 * 1024;
const SDMA_WRITEBACK_SIZE: usize = 4096;

const WB_FENCE_OFFSET: usize = 512;

// SDMA register offsets (GC HWIP, base_idx=0 unless noted).
const RB_CNTL: u32 = 0x0080;
const RB_BASE: u32 = 0x0081;
const RB_BASE_HI: u32 = 0x0082;
const RB_RPTR: u32 = 0x0083;
const RB_RPTR_HI: u32 = 0x0084;
const RB_WPTR: u32 = 0x0085;
const RB_WPTR_HI: u32 = 0x0086;
const RB_RPTR_ADDR_LO: u32 = 0x0087;
const RB_RPTR_ADDR_HI: u32 = 0x0088;
const DOORBELL: u32 = 0x008f;
const WPTR_POLL_ADDR_LO: u32 = 0x0098;
const WPTR_POLL_ADDR_HI: u32 = 0x0099;
const MINOR_PTR_UPDATE: u32 = 0x009b;
const STATUS_REG: u32 = 0x0024;
const STATUS_UCODE_INIT_DONE: u32 = 1 << 27;
// base_idx=1 (HYP DEC region)
const MCU_CNTL: u32 = 0x588e;

// RB_CNTL field masks.
const RB_CNTL_RB_ENABLE: u32 = 1 << 0;
const RB_CNTL_RB_SIZE_MASK: u32 = 0x1F << 1;
const RB_CNTL_MCU_WPTR_POLL_ENABLE: u32 = 1 << 11;
const RB_CNTL_RPTR_WRITEBACK_ENABLE: u32 = 1 << 12;
const RB_CNTL_RB_PRIV: u32 = 1 << 23;

// MCU_CNTL bits.
const MCU_CNTL_HALT: u32 = 1 << 0;
const MCU_CNTL_RESET: u32 = 1 << 1;

// Doorbell enable bit.
const DOORBELL_ENABLE: u32 = 1 << 28;

// SDMA packet opcodes.
const SDMA_OP_WRITE: u32 = 2;

fn gc_read(
    soc: &soc15::SocAccessor<'_>,
    reg: u32,
    base_idx: usize,
) -> Result<u32> {
    soc.rreg32(HwIp::Gc, 0, reg, base_idx)
}

fn gc_write(
    soc: &soc15::SocAccessor<'_>,
    reg: u32,
    base_idx: usize,
    val: u32,
) -> Result {
    soc.wreg32(HwIp::Gc, 0, reg, base_idx, val)
}

pub(crate) struct SdmaRing<'a> {
    ring_buf: Coherent<'a, [u8]>,
    writeback_buf: Coherent<'a, [u8]>,
    #[expect(dead_code)]
    gpu_addr: u64,
    #[expect(dead_code)]
    ring_size: usize,
    wptr: u64,
}

pub(crate) fn sdma_init<'a>(
    soc: &soc15::SocAccessor<'_>,
    dev: &'a kernel::device::Device<Bound>,
) -> Result<SdmaRing<'a>> {
    let ring_buf = Coherent::zeroed_slice(dev, SDMA_RING_SIZE, GFP_KERNEL)?;
    let writeback_buf = Coherent::zeroed_slice(dev, SDMA_WRITEBACK_SIZE, GFP_KERNEL)?;

    let ring_gpu_addr = ring_buf.dma_address();
    let wb_gpu_addr = writeback_buf.dma_address();

    pr_info!(
        "rox: SDMA ring at DMA {:#x}, writeback at DMA {:#x}\n",
        ring_gpu_addr,
        wb_gpu_addr
    );

    // Wait for SDMA microcode to be loaded by RLC autoload.
    for i in 0..100_000u32 {
        let status = gc_read(soc, STATUS_REG, 0)?;
        if (status & STATUS_UCODE_INIT_DONE) != 0 {
            break;
        }
        if i == 99_999 {
            pr_err!("rox: SDMA ucode init timeout\n");
            return Err(ETIMEDOUT);
        }
        fsleep(Delta::from_micros(10));
    }

    // Halt SDMA MCU before programming (base_idx=1 for HYP DEC region).
    let mcu = gc_read(soc, MCU_CNTL, 1)?;
    gc_write(soc, MCU_CNTL, 1, mcu | MCU_CNTL_HALT)?;

    // Configure RB_CNTL: size, priv, rptr writeback, MCU wptr poll.
    let rb_bufsz = (SDMA_RING_SIZE / 4).trailing_zeros();
    let mut rb_cntl = gc_read(soc, RB_CNTL, 0)?;
    rb_cntl &= !RB_CNTL_RB_SIZE_MASK;
    rb_cntl &= !RB_CNTL_RB_ENABLE;
    rb_cntl |= (rb_bufsz << 1) & RB_CNTL_RB_SIZE_MASK;
    rb_cntl |= RB_CNTL_RB_PRIV;
    rb_cntl |= RB_CNTL_RPTR_WRITEBACK_ENABLE;
    rb_cntl |= RB_CNTL_MCU_WPTR_POLL_ENABLE;
    gc_write(soc, RB_CNTL, 0, rb_cntl)?;

    // Initialize read/write pointers to 0.
    gc_write(soc, RB_RPTR, 0, 0)?;
    gc_write(soc, RB_RPTR_HI, 0, 0)?;
    gc_write(soc, RB_WPTR, 0, 0)?;
    gc_write(soc, RB_WPTR_HI, 0, 0)?;

    // Set wptr poll address (GPU reads wptr from here).
    gc_write(soc, WPTR_POLL_ADDR_LO, 0, wb_gpu_addr as u32)?;
    gc_write(soc, WPTR_POLL_ADDR_HI, 0, (wb_gpu_addr >> 32) as u32)?;

    // Set rptr writeback address.
    gc_write(soc, RB_RPTR_ADDR_HI, 0, (wb_gpu_addr >> 32) as u32)?;
    gc_write(soc, RB_RPTR_ADDR_LO, 0, (wb_gpu_addr & 0xFFFF_FFFC) as u32)?;

    // Set ring base address (hardware expects addr >> 8).
    gc_write(soc, RB_BASE, 0, (ring_gpu_addr >> 8) as u32)?;
    gc_write(soc, RB_BASE_HI, 0, (ring_gpu_addr >> 40) as u32)?;

    // Use MINOR_PTR_UPDATE bracketing around WPTR writes.
    gc_write(soc, MINOR_PTR_UPDATE, 0, 1)?;
    gc_write(soc, RB_WPTR, 0, 0)?;
    gc_write(soc, RB_WPTR_HI, 0, 0)?;

    // Disable doorbell (use register-based WPTR for now).
    let db = gc_read(soc, DOORBELL, 0)?;
    gc_write(soc, DOORBELL, 0, db & !DOORBELL_ENABLE)?;

    gc_write(soc, MINOR_PTR_UPDATE, 0, 0)?;

    // Unhalt SDMA MCU.
    let mcu = gc_read(soc, MCU_CNTL, 1)?;
    gc_write(soc, MCU_CNTL, 1, mcu & !(MCU_CNTL_HALT | MCU_CNTL_RESET))?;

    // Enable ring buffer.
    rb_cntl |= RB_CNTL_RB_ENABLE;
    gc_write(soc, RB_CNTL, 0, rb_cntl)?;

    Ok(SdmaRing {
        ring_buf,
        writeback_buf,
        gpu_addr: ring_gpu_addr,
        ring_size: SDMA_RING_SIZE,
        wptr: 0,
    })
}

pub(crate) fn sdma_ring_test(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut SdmaRing<'_>,
) -> Result {
    let fence_gpu_addr = ring.writeback_buf.dma_address() + WB_FENCE_OFFSET as u64;

    // Write canary value to fence slot.
    let fence_ptr = unsafe {
        ring.writeback_buf
            .as_mut_ptr()
            .cast::<u8>()
            .add(WB_FENCE_OFFSET)
            .cast::<u32>()
    };
    unsafe { core::ptr::write_volatile(fence_ptr, 0xCAFE_DEAD) };

    // Build SDMA WRITE_LINEAR packet (5 dwords) in the ring buffer.
    let wptr_bytes = (ring.wptr as usize) * 4;
    let ring_slice = unsafe { ring.ring_buf.as_mut() };

    // Header: OP=WRITE(2), SUB_OP=LINEAR(0)
    let header: u32 = SDMA_OP_WRITE;
    ring_slice[wptr_bytes..wptr_bytes + 4].copy_from_slice(&header.to_le_bytes());
    // DST_ADDR_LO
    ring_slice[wptr_bytes + 4..wptr_bytes + 8]
        .copy_from_slice(&(fence_gpu_addr as u32).to_le_bytes());
    // DST_ADDR_HI
    ring_slice[wptr_bytes + 8..wptr_bytes + 12]
        .copy_from_slice(&((fence_gpu_addr >> 32) as u32).to_le_bytes());
    // COUNT (0 = 1 dword)
    ring_slice[wptr_bytes + 12..wptr_bytes + 16].copy_from_slice(&0u32.to_le_bytes());
    // DATA
    ring_slice[wptr_bytes + 16..wptr_bytes + 20]
        .copy_from_slice(&0xDEAD_BEEFu32.to_le_bytes());

    // Advance wptr (in dwords).
    ring.wptr += 5;

    // Write wptr to hardware (register expects byte offset = wptr << 2).
    let wptr_bytes_hw = ring.wptr << 2;
    gc_write(soc, RB_WPTR, 0, wptr_bytes_hw as u32)?;
    gc_write(soc, RB_WPTR_HI, 0, (wptr_bytes_hw >> 32) as u32)?;

    // Poll for completion.
    for _ in 0..100_000u32 {
        let val = unsafe { core::ptr::read_volatile(fence_ptr) };
        if val == 0xDEAD_BEEF {
            pr_info!("rox: SDMA ring test passed!\n");
            return Ok(());
        }
        fsleep(Delta::from_micros(10));
    }

    let val = unsafe { core::ptr::read_volatile(fence_ptr) };
    pr_err!(
        "rox: SDMA ring test timeout (fence={:#x}, expected 0xDEADBEEF)\n",
        val
    );
    Err(ETIMEDOUT)
}
