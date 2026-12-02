// SPDX-License-Identifier: GPL-2.0

use kernel::alloc::flags::GFP_KERNEL;
use kernel::device::Bound;
use kernel::dma::Coherent;
use kernel::io::Io as _;
use kernel::bitfield;
use kernel::num::Bounded;
use kernel::prelude::*;
use kernel::time::Delta;
use kernel::time::delay::fsleep;

use crate::discovery::HwIp;
use crate::soc15;

const SDMA_RING_SIZE: usize = 64 * 1024;
const SDMA_WRITEBACK_SIZE: usize = 4096;

// Writeback buffer layout — the wptr shadow slot (polled by the MCU) and the
// rptr writeback slot (written by the engine) must be distinct slots or they
// race on the same bytes.
const WB_RPTR_OFFSET: usize = 0;
const WB_WPTR_OFFSET: usize = 8;
// (The old fence canary slot at wb+512 is retired — fence sequence
// numbers now live in the fence driver's own GART-mapped slot.)

// SDMA register offsets (GC HWIP, base_idx=0 unless noted; instance 0 only —
// instance != 0 adds SDMA1_REG_OFFSET 0x600 in the C driver).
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
const DOORBELL_OFFSET: u32 = 0x0091;
const WPTR_POLL_ADDR_LO: u32 = 0x0098;
const WPTR_POLL_ADDR_HI: u32 = 0x0099;
const MINOR_PTR_UPDATE: u32 = 0x009b;
const WATCHDOG_CNTL: u32 = 0x002b;
const UTCL1_CNTL: u32 = 0x0035;
const UTCL1_PAGE: u32 = 0x0038;
const IB_CNTL: u32 = 0x0089;
const STATUS_REG: u32 = 0x0024;
const SDMA0_CNTL_REG: u32 = 0x000d;
const SDMA0_INT_STATUS_REG: u32 = 0x0061;
const STATUS_UCODE_INIT_DONE: u32 = 1 << 27;
// base_idx=1 (HYP DEC region)
const MCU_CNTL: u32 = 0x588e;

bitfield! {
    /// SDMA0_QUEUE0_RB_CNTL (sdma_v7_0_sh_mask.h).
    struct SdmaRbCntl(u32) {
        0:0     rb_enable => bool;
        /// Ring size, in dwords.
        5:1     rb_size;
        11:11   mcu_wptr_poll_enable => bool;
        12:12   rptr_writeback_enable => bool;
        23:23   rb_priv => bool;
        /// Kernel queues run on VMID 0 (the system domain / GART).
        27:24   rb_vmid;
    }
}

bitfield! {
    /// SDMA0_QUEUE0_WATCHDOG_CNTL: QUEUE_HANG_COUNT [7:0]
    /// (100ms per unit).
    struct WatchdogCntl(u32) {
        7:0     queue_hang_count;
    }
}

bitfield! {
    /// SDMA0_UTCL1_CNTL: RESP_MODE [10:9], REDO_DELAY [4:0].
    struct Utcl1Cntl(u32) {
        4:0     redo_delay;
        10:9    resp_mode;
    }
}
bitfield! {
    /// SDMA0_UTCL1_PAGE. ADDR_IS_PA [23]: when set, the engine treats
    /// every address (queue fetch, writeback, packet targets) as a raw
    /// physical/MC address, silently bypassing UTCL1 translation; reset
    /// default is 0 (virtual). REQ_TYPE [4:1], reset default 0.
    struct Utcl1Page(u32) {
        /// REQ_TYPE.
        4:1     req_type;
        /// Read cache policy.
        13:12   read_policy;
        /// Write cache policy.
        15:14   write_policy;
        /// ADDR_IS_PA.
        23:23   addr_is_pa => bool;
    }
}

bitfield! {
    /// SDMA0_MCU_CNTL.
    struct McuCntl(u32) {
        0:0     halt => bool;
        1:1     reset => bool;
    }
}

bitfield! {
    /// SDMA0_QUEUE0_DOORBELL: ENABLE [28].
    struct SdmaDoorbell(u32) {
        28:28   enable => bool;
    }
}

bitfield! {
    /// SDMA0_QUEUE0_DOORBELL_OFFSET: OFFSET [27:2], in dwords.
    struct SdmaDoorbellOffset(u32) {
        27:2    offset;
    }
}

bitfield! {
    /// SDMA0_QUEUE0_IB_CNTL: IB_ENABLE [0].
    struct IbCntl(u32) {
        0:0     ib_enable => bool;
    }
}

// Doorbell: AMDGPU_NAVI10_DOORBELL_sDMA_ENGINE0 = 0x100; the ring's
// doorbell_index is (0x100 << 1) in dwords, so the doorbell lands at byte
// offset 0x800 in the doorbell BAR (amdgpu_mm_wdoorbell64 uses a u32 pointer).
const SDMA_DOORBELL_INDEX: u32 = 0x100 << 1;
const SDMA_DOORBELL_BYTE_OFFSET: usize = 0x800;

fn gc_read(
    soc: &soc15::SocAccessor<'_>,
    reg: u32,
    base_idx: usize,
) -> Result<u32> {
    soc.rreg32(HwIp::Gc, 0, reg, base_idx)
}

// SDMA packet opcodes.
const SDMA_OP_WRITE: u32 = 2;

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
    // GART (GPU) addresses; the SDMA engine reaches these through the hub.
    gpu_addr: u64,
    wb_gpu_addr: u64,
    #[expect(dead_code)]
    ring_size: usize,
    wptr: u64,
}

pub(crate) fn sdma_init<'a>(
    soc: &soc15::SocAccessor<'_>,
    dev: &'a kernel::device::Device<Bound>,
    vram_bar: crate::soc15::MmioRegion<'_>,
    gart: &mut crate::gart::Gart,
    num_instances: u32,
) -> Result<SdmaRing<'a>> {
    let ring_buf = Coherent::zeroed_slice(dev, SDMA_RING_SIZE, GFP_KERNEL)?;
    let writeback_buf = Coherent::zeroed_slice(dev, SDMA_WRITEBACK_SIZE, GFP_KERNEL)?;

    // Map the ring and writeback buffers into the GART — the SDMA engine
    // fetches the ring and writes back pointers through the hub.
    let ring_gpu_addr = gart.map(vram_bar, ring_buf.dma_address(), SDMA_RING_SIZE as u64)?;
    let wb_gpu_addr = gart.map(vram_bar, writeback_buf.dma_address(), SDMA_WRITEBACK_SIZE as u64)?;
    let rptr_gpu_addr = wb_gpu_addr + WB_RPTR_OFFSET as u64;
    let wptr_gpu_addr = wb_gpu_addr + WB_WPTR_OFFSET as u64;

    pr_info!(
        "rox: SDMA ring at {:#x}, writeback at {:#x} (GART)\n",
        ring_gpu_addr,
        wb_gpu_addr
    );

    // Diagnostic only: in the PSP load path the SDMA firmware is already
    // running from the RLC autoload — the C driver does not wait for this bit
    // (that happens in the direct-load path only).
    let status = gc_read(soc, STATUS_REG, 0)?;
    if status & STATUS_UCODE_INIT_DONE == 0 {
        pr_warn!("rox: SDMA ucode not initialized yet (STATUS={:#x})\n", status);
    }

    // Ring setup — mirrors sdma_v7_0_gfx_resume_instance (fresh init).
    let rb_bufsz = (SDMA_RING_SIZE / 4).trailing_zeros();
    let mut rb = SdmaRbCntl::from(gc_read(soc, RB_CNTL, 0)?);
    // RB_VMID [27:24]: kernel queues must run on VMID 0 (the system
    // domain / GART). A stale non-zero value from firmware state would
    // tag every queue fetch with a context we never programmed — and
    // with the L2 default-page redirect enabled those accesses are
    // silently sent to a (zero) default page instead of faulting.
    let rb_vmid = rb.rb_vmid().get();
    if rb_vmid != 0 {
        pr_warn!(
            "rox: SDMA queue0 stale RB_VMID={} (RB_CNTL={:#x}) — clearing to 0\n",
            rb_vmid,
            u32::from(rb)
        );
    }
    rb = rb
        .with_const_rb_vmid::<0>()
        .with_rb_size(Bounded::<u32, 5>::try_new(rb_bufsz).ok_or(EINVAL)?)
        .with_rb_priv(true);
    gc_write(soc, RB_CNTL, 0, rb.into())?;

    // Initialize read/write pointers.
    gc_write(soc, RB_RPTR, 0, 0)?;
    gc_write(soc, RB_RPTR_HI, 0, 0)?;
    gc_write(soc, RB_WPTR, 0, 0)?;
    gc_write(soc, RB_WPTR_HI, 0, 0)?;

    // wptr shadow polling (driver writes, MCU polls) and rptr writeback
    // (engine writes) — distinct writeback slots.
    gc_write(soc, WPTR_POLL_ADDR_LO, 0, wptr_gpu_addr as u32)?;
    gc_write(soc, WPTR_POLL_ADDR_HI, 0, (wptr_gpu_addr >> 32) as u32)?;
    gc_write(soc, RB_RPTR_ADDR_HI, 0, (rptr_gpu_addr >> 32) as u32)?;
    gc_write(soc, RB_RPTR_ADDR_LO, 0, (rptr_gpu_addr & 0xFFFF_FFFC) as u32)?;

    // Bare metal: RPTR_WRITEBACK_ENABLE | MCU_WPTR_POLL_ENABLE, but NOT
    // WPTR_POLL_ENABLE (that is SR-IOV only).
    rb = rb.with_rptr_writeback_enable(true).with_mcu_wptr_poll_enable(true);

    // Ring base (hardware expects addr >> 8).
    gc_write(soc, RB_BASE, 0, (ring_gpu_addr >> 8) as u32)?;
    gc_write(soc, RB_BASE_HI, 0, (ring_gpu_addr >> 40) as u32)?;

    // Bracket the wptr writes with MINOR_PTR_UPDATE.
    gc_write(soc, MINOR_PTR_UPDATE, 0, 1)?;
    gc_write(soc, RB_WPTR, 0, 0)?;
    gc_write(soc, RB_WPTR_HI, 0, 0)?;

    // Enable the queue doorbell and program its offset
    // (SDMA0_QUEUE0_DOORBELL_OFFSET.OFFSET is in dwords).
    let doorbell = SdmaDoorbell::from(gc_read(soc, DOORBELL, 0)?).with_enable(true);
    gc_write(soc, DOORBELL, 0, doorbell.into())?;
    let doorbell_offset = SdmaDoorbellOffset::from(gc_read(soc, DOORBELL_OFFSET, 0)?)
        .with_const_offset::<SDMA_DOORBELL_INDEX>();
    gc_write(soc, DOORBELL_OFFSET, 0, doorbell_offset.into())?;

    // Route the SDMA doorbells through the NBIO GDC S2A entry 2
    // (nbif_v6_3_1_sdma_doorbell_range: AWID 0xe, range = doorbell_index ..
    // + 20 per SDMA instance, upper address bits 0x3).
    soc15::sdma_doorbell_range(soc, true, SDMA_DOORBELL_INDEX, 20 * num_instances)?;

    gc_write(soc, MINOR_PTR_UPDATE, 0, 0)?;

    // Watchdog: QUEUE_HANG_COUNT (100ms per unit); C uses
    // max(usec_timeout / 100000, 1) == 1 for the default timeout.
    let watchdog = WatchdogCntl::from(gc_read(soc, WATCHDOG_CNTL, 0)?)
        .with_const_queue_hang_count::<1>();
    gc_write(soc, WATCHDOG_CNTL, 0, watchdog.into())?;

    // UTCL1: RESP_MODE = 3 (non-copy addresses), REDO_DELAY = 9.
    let utcl1 = Utcl1Cntl::from(gc_read(soc, UTCL1_CNTL, 0)?)
        .with_const_resp_mode::<3>()
        .with_const_redo_delay::<9>();
    gc_write(soc, UTCL1_CNTL, 0, utcl1.into())?;

    // UTCL1_PAGE: clear ADDR_IS_PA (physical addressing — firmware-era
    // SDMA use can leave this set, making the engine fetch/write raw MC
    // addresses and silently bypass the GART entirely; reset default is
    // 0/virtual), restore REQ_TYPE to the reset default, and set the
    // default cache policies (read NOA = 2, write BYPASS = 3).
    let page_pre = gc_read(soc, UTCL1_PAGE, 0)?;
    let pre = Utcl1Page::from(page_pre);
    if pre.addr_is_pa() || pre.req_type().get() != 0 {
        pr_warn!(
            "rox: SDMA UTCL1_PAGE in physical/legacy mode ({:#x}) — forcing virtual\n",
            page_pre
        );
    }
    let page = pre
        .with_addr_is_pa(false)
        .with_const_req_type::<0>()
        .with_const_read_policy::<2>() // read NOA
        .with_const_write_policy::<3>(); // write BYPASS
    gc_write(soc, UTCL1_PAGE, 0, page.into())?;
    pr_info!(
        "rox: SDMA UTCL1_PAGE: {:#x} -> {:#x}\n",
        page_pre,
        u32::from(page)
    );

    // Unhalt the engine (the PSP path never halts the MCU — matches
    // sdma_v7_0_start which calls sdma_v7_0_enable before gfx_resume).
    let mcu = McuCntl::from(gc_read(soc, MCU_CNTL, 1)?).with_halt(false).with_reset(false);
    gc_write(soc, MCU_CNTL, 1, mcu.into())?;

    // Enable the ring buffer.
    rb = rb.with_rb_enable(true);
    gc_write(soc, RB_CNTL, 0, rb.into())?;

    // Enable DMA IBs.
    let ib_cntl = IbCntl::from(gc_read(soc, IB_CNTL, 0)?).with_ib_enable(true);
    gc_write(soc, IB_CNTL, 0, ib_cntl.into())?;

    // State dump at init end — catches register writes that never land or
    // are clobbered immediately after programming (e.g. by an RLC
    // save/restore event), which is the prime suspect when sdma_init runs
    // after gfx_init.
    {
        let rb_base = gc_read(soc, RB_BASE, 0)?;
        let rb_base_hi = gc_read(soc, RB_BASE_HI, 0)?;
        let rb_cntl_v = gc_read(soc, RB_CNTL, 0)?;
        let rptr_addr = gc_read(soc, RB_RPTR_ADDR_LO, 0)?;
        let wptr_poll = gc_read(soc, WPTR_POLL_ADDR_LO, 0)?;
        pr_info!(
            "rox: SDMA init state: RB_CNTL={:#x} RB_BASE={:#x}:{:#x} RPTR_ADDR={:#x} WPTR_POLL={:#x}\n",
            rb_cntl_v, rb_base_hi, rb_base, rptr_addr, wptr_poll
        );
    }

    // Flush BOTH hubs' TLBs now that the PTEs are in place. The GFXHUB
    // flush is the critical one: the L2 caches the page-table's VRAM
    // lines, and a PTE written via BAR0 after a neighbouring PTE's line
    // was already fetched (e.g. the fence slot next to the KIQ wb) would
    // otherwise be read back stale from the L2 — the write then goes to
    // wherever the stale garbage PTE points (mirrors C's
    // amdgpu_gart_invalidate_tlb after GART updates).
    crate::gmc::flush_gfxhub_tlb(soc)?;
    crate::gmc::flush_mmhub_tlb(soc)?;

    Ok(SdmaRing {
        ring_buf,
        writeback_buf,
        gpu_addr: ring_gpu_addr,
        wb_gpu_addr,
        ring_size: SDMA_RING_SIZE,
        wptr: 0,
    })
}

// SDMA CONST_FILL (op 11) — the header's top bits [31:30] are FILLSIZE:
// 0 = byte fill (broadcasts the pattern's low byte — what you get if you
// leave them clear, as C's dead-code emit_fill_buffer does), 2 = dword
// fill. The compress bit (16) is set like C's sdma_v7_0_emit_fill_buffer.
const SDMA_OP_CONST_FILL: u32 = 11;
const CONST_FILL_COMPRESS: u32 = 1 << 16;
const CONST_FILL_FILLSIZE_DWORD: u32 = 2 << 30;

/// Append a CONST_FILL (dword mode) of `byte_len` bytes of `value` to
/// `dst`. The count field is in BYTES even in dword fillsize mode (C's
/// sdma_v7_0_emit_fill_buffer passes byte_count - 1). Returns without
/// fencing; pair with [`fence_submit`].
fn append_const_fill(
    ring: &mut SdmaRing<'_>,
    dst: u64,
    byte_len: usize,
    value: u32,
) -> Result {
    let ring_slice = unsafe { ring.ring_buf.as_mut() };
    let wptr_bytes = (ring.wptr as usize) * 4;
    if wptr_bytes + 5 * 4 > SDMA_RING_SIZE {
        return Err(ENOSPC);
    }
    let header = SDMA_OP_CONST_FILL | CONST_FILL_COMPRESS | CONST_FILL_FILLSIZE_DWORD;
    ring_slice[wptr_bytes..wptr_bytes + 4].copy_from_slice(&header.to_le_bytes());
    ring_slice[wptr_bytes + 4..wptr_bytes + 8].copy_from_slice(&(dst as u32).to_le_bytes());
    ring_slice[wptr_bytes + 8..wptr_bytes + 12]
        .copy_from_slice(&((dst >> 32) as u32).to_le_bytes());
    ring_slice[wptr_bytes + 12..wptr_bytes + 16].copy_from_slice(&value.to_le_bytes());
    ring_slice[wptr_bytes + 16..wptr_bytes + 20]
        .copy_from_slice(&((byte_len as u32) - 1).to_le_bytes());
    ring.wptr += 5;
    Ok(())
}

/// Submit CONST_FILL packets (dword mode) covering `runs` (byte offset,
/// length in the destination object, mapped at GART base `dst_base`),
/// then a fence and commit. Returns the fence sequence number.
pub(crate) fn sdma_fill(
    _soc: &soc15::SocAccessor<'_>,
    ring: &mut SdmaRing<'_>,
    doorbell: crate::soc15::MmioRegion<'_>,
    fence: &crate::fence::FenceDriver<'_>,
    dst_base: u64,
    runs: &[(u64, usize)],
    value: u32,
) -> Result<u32> {
    for &(off, len) in runs {
        append_const_fill(ring, dst_base + off, len, value)?;
    }
    fence_submit(ring, doorbell, fence)
}

/// DIAGNOSTIC: append a COPY_LINEAR (CPV=0 — CPV=1 raises an illegal
/// command on this firmware) of 32 bytes from `src` to `dst`, plus a
/// fence. Returns the fence sequence number.
pub(crate) fn sdma_copy_readback(
    ring: &mut SdmaRing<'_>,
    doorbell: crate::soc15::MmioRegion<'_>,
    fence: &crate::fence::FenceDriver<'_>,
    src: u64,
    dst: u64,
) -> Result<u32> {
    let ring_slice = unsafe { ring.ring_buf.as_mut() };
    let wptr_bytes = (ring.wptr as usize) * 4;
    if wptr_bytes + 14 * 4 > SDMA_RING_SIZE {
        return Err(ENOSPC);
    }
    // COPY_LINEAR: op 1 | sub_op 0 (CPV=0); count-1, endian swap,
    // src lo/hi, dst lo/hi.
    ring_slice[wptr_bytes..wptr_bytes + 4].copy_from_slice(&1u32.to_le_bytes());
    ring_slice[wptr_bytes + 4..wptr_bytes + 8].copy_from_slice(&31u32.to_le_bytes());
    ring_slice[wptr_bytes + 8..wptr_bytes + 12].copy_from_slice(&0u32.to_le_bytes());
    ring_slice[wptr_bytes + 12..wptr_bytes + 16].copy_from_slice(&(src as u32).to_le_bytes());
    ring_slice[wptr_bytes + 16..wptr_bytes + 20]
        .copy_from_slice(&((src >> 32) as u32).to_le_bytes());
    ring_slice[wptr_bytes + 20..wptr_bytes + 24].copy_from_slice(&(dst as u32).to_le_bytes());
    ring_slice[wptr_bytes + 24..wptr_bytes + 28]
        .copy_from_slice(&((dst >> 32) as u32).to_le_bytes());
    ring.wptr += 7;

    fence_submit(ring, doorbell, fence)
}

/// Append a fence (seqno WRITE + TRAP), pad and commit. Shared tail of
/// the diagnostic submissions.
fn fence_submit(
    ring: &mut SdmaRing<'_>,
    doorbell: crate::soc15::MmioRegion<'_>,
    fence: &crate::fence::FenceDriver<'_>,
) -> Result<u32> {
    let ring_slice = unsafe { ring.ring_buf.as_mut() };
    let seqno = fence.next_seqno();
    let fence_addr = fence.gpu_addr();
    let wptr_bytes = (ring.wptr as usize) * 4;
    ring_slice[wptr_bytes..wptr_bytes + 4].copy_from_slice(&2u32.to_le_bytes());
    ring_slice[wptr_bytes + 4..wptr_bytes + 8].copy_from_slice(&(fence_addr as u32).to_le_bytes());
    ring_slice[wptr_bytes + 8..wptr_bytes + 12]
        .copy_from_slice(&((fence_addr >> 32) as u32).to_le_bytes());
    ring_slice[wptr_bytes + 12..wptr_bytes + 16].copy_from_slice(&0u32.to_le_bytes());
    ring_slice[wptr_bytes + 16..wptr_bytes + 20].copy_from_slice(&seqno.to_le_bytes());
    ring_slice[wptr_bytes + 20..wptr_bytes + 24].copy_from_slice(&0x0000_0006u32.to_le_bytes());
    ring_slice[wptr_bytes + 24..wptr_bytes + 28].copy_from_slice(&0u32.to_le_bytes());
    ring.wptr += 7;

    let pad = (16u64 - (ring.wptr & 0xF)) & 0xF;
    for _ in 0..pad {
        let off = (ring.wptr as usize) * 4;
        ring_slice[off..off + 4].copy_from_slice(&0u32.to_le_bytes());
        ring.wptr += 1;
    }

    let wptr_bytes = ring.wptr << 2;
    let wptr_shadow_ptr = unsafe {
        ring.writeback_buf
            .as_mut_ptr()
            .cast::<u8>()
            .add(WB_WPTR_OFFSET)
            .cast::<u64>()
    };
    unsafe { core::ptr::write_volatile(wptr_shadow_ptr, wptr_bytes) };
    doorbell.try_write64(wptr_bytes, SDMA_DOORBELL_BYTE_OFFSET)?;

    Ok(seqno)
}

pub(crate) fn sdma_ring_test(
    soc: &soc15::SocAccessor<'_>,
    gart: &mut crate::gart::Gart,
    vram_bar: crate::soc15::MmioRegion<'_>,
    vram_start: u64,
    ring: &mut SdmaRing<'_>,
    doorbell: crate::soc15::MmioRegion<'_>,
    label: &str,
    fence: &crate::fence::FenceDriver<'_>,
) -> Result {
    // Dump the engine mode registers — something running between our init
    // and this test (gfx_init, RLC, CGC) flipping these would send the
    // fetch path raw while data accesses still translate. The queue
    // register readbacks catch writes that never landed.
    let utcl1_cntl = gc_read(soc, UTCL1_CNTL, 0)?;
    let utcl1_page = gc_read(soc, UTCL1_PAGE, 0)?;
    let mcu_cntl = gc_read(soc, MCU_CNTL, 1)?;
    let rb_cntl_full = gc_read(soc, RB_CNTL, 0)?;
    let rb_base = gc_read(soc, RB_BASE, 0)?;
    let rb_base_hi = gc_read(soc, RB_BASE_HI, 0)?;
    let rptr_addr = gc_read(soc, RB_RPTR_ADDR_LO, 0)?;
    let wptr_poll = gc_read(soc, WPTR_POLL_ADDR_LO, 0)?;
    pr_info!(
        "rox: SDMA [{}] state: UTCL1_CNTL={:#x} UTCL1_PAGE={:#x} MCU_CNTL={:#x} RB_CNTL={:#x} RB_BASE={:#x}:{:#x} RPTR_ADDR={:#x} WPTR_POLL={:#x}\n",
        label,
        utcl1_cntl,
        utcl1_page,
        mcu_cntl,
        rb_cntl_full,
        rb_base_hi,
        rb_base,
        rptr_addr,
        wptr_poll
    );

    let fence_gpu_addr = fence.gpu_addr();
    let seqno = fence.next_seqno();

    // DIAGNOSTIC: also write to a VRAM GART page — distinguishes
    // "sysmem writes broken" (VRAM write lands) from "engine not executing"
    // (neither lands). Use a scratch page in VRAM (vram_start + 256MB,
    // well away from the table at +128MB).
    let vram_probe_mc = crate::gmc::vram_probe_mc(vram_start);
    let vram_probe_gpu = gart.map_vram_page(vram_bar, vram_probe_mc)?;
    // Pre-write a canary through BAR0 so the post-test readback can tell
    // "engine write landed" (0xFEED_C0DE) from "stale VRAM garbage".
    vram_bar.try_write32(0xABAD_1DEA, (vram_probe_mc - vram_start) as usize)?;
    // The PTE was just written — flush both hubs' TLBs so the engine's
    // walk sees it (see the note in sdma_init about stale L2 table
    // lines).
    crate::gmc::flush_gfxhub_tlb(soc)?;
    crate::gmc::flush_mmhub_tlb(soc)?;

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
    // DATA — the fence sequence number.
    ring_slice[wptr_bytes + 16..wptr_bytes + 20]
        .copy_from_slice(&seqno.to_le_bytes());

    // Advance wptr (in dwords).
    ring.wptr += 5;

    // Second packet: same write, but to the VRAM probe page.
    let wptr_bytes = (ring.wptr as usize) * 4;
    ring_slice[wptr_bytes..wptr_bytes + 4].copy_from_slice(&header.to_le_bytes());
    ring_slice[wptr_bytes + 4..wptr_bytes + 8]
        .copy_from_slice(&(vram_probe_gpu as u32).to_le_bytes());
    ring_slice[wptr_bytes + 8..wptr_bytes + 12]
        .copy_from_slice(&((vram_probe_gpu >> 32) as u32).to_le_bytes());
    ring_slice[wptr_bytes + 12..wptr_bytes + 16].copy_from_slice(&0u32.to_le_bytes());
    ring_slice[wptr_bytes + 16..wptr_bytes + 20]
        .copy_from_slice(&0xFEED_C0DEu32.to_le_bytes());
    ring.wptr += 5;

    // TRAP packet (op 6, 2 dwords): raises the SDMA trap interrupt once
    // executed — the end-to-end IH delivery test (the IH ring must be up
    // before this runs).
    let wptr_bytes = (ring.wptr as usize) * 4;
    ring_slice[wptr_bytes..wptr_bytes + 4].copy_from_slice(&0x0000_0006u32.to_le_bytes());
    ring_slice[wptr_bytes + 4..wptr_bytes + 8].copy_from_slice(&0u32.to_le_bytes());
    ring.wptr += 2;

    // Pad with NOP packets up to the next 16-dword boundary
    // (amdgpu_ring_commit with SDMA align_mask = 0xf). A NOP packet is a
    // single dword with op = SDMA_OP_NOP (= 0) and count = 0.
    let pad = (16u64 - (ring.wptr & 0xF)) & 0xF;
    for _ in 0..pad {
        let off = (ring.wptr as usize) * 4;
        ring_slice[off..off + 4].copy_from_slice(&0u32.to_le_bytes());
        ring.wptr += 1;
    }

    // Commit: write the wptr (in bytes) to the wptr shadow slot for MCU
    // polling, then ring the doorbell (matches sdma_v7_0_ring_set_wptr).
    let wptr_bytes = ring.wptr << 2;
    let wptr_shadow_ptr = unsafe {
        ring.writeback_buf
            .as_mut_ptr()
            .cast::<u8>()
            .add(WB_WPTR_OFFSET)
            .cast::<u64>()
    };
    unsafe { core::ptr::write_volatile(wptr_shadow_ptr, wptr_bytes) };
    doorbell.try_write64(wptr_bytes, SDMA_DOORBELL_BYTE_OFFSET)?;

    // Wait for fence completion — blocks on the fence waitqueue and is
    // woken by the IH interrupt handler when the trap arrives.
    if fence.wait(seqno, 1000).is_err() {
    // Timed out — dump engine and MMHUB VM fault state for diagnostics.
    let val = fence.raw_seqno();
    let rptr = gc_read(soc, RB_RPTR, 0)?;
    let wptr_hw = gc_read(soc, RB_WPTR, 0)?;
    // MMVM_L2_PROTECTION_FAULT_STATUS_LO32 (0x04f0) / FAULT_ADDR_LO32 (0x04f2).
    let fault_status = soc.rreg32(HwIp::Mmhub, 0, 0x04f0, 0)?;
    let fault_addr = soc.rreg32(HwIp::Mmhub, 0, 0x04f2, 0)?;
    // The SDMA is a GFXHUB client on gfx12 — its faults land in the GC
    // fault registers, not the MMHUB's. GCVM_L2_PROTECTION_FAULT_STATUS
    // (0x15d0), FAULT_ADDR (0x15d2/0x15d3).
    let gc_fault_status = gc_read(soc, 0x15d0, 0)?;
    let gc_fault_addr_lo = gc_read(soc, 0x15d2, 0)?;
    let gc_fault_addr_hi = gc_read(soc, 0x15d3, 0)?;
    let int_status_first = gc_read(soc, SDMA0_INT_STATUS_REG, 0)?;
    pr_err!(
        "rox: SDMA [{}] ring test timeout (seqno slot={:#x}, expected {}, rptr={:#x}, wptr={:#x})\n",
        label, val, seqno, rptr, wptr_hw
    );
    {
        let rb_base_t = gc_read(soc, RB_BASE, 0)?;
        let rb_cntl_t = gc_read(soc, RB_CNTL, 0)?;
        let mcu_t = gc_read(soc, MCU_CNTL, 1)?;
        pr_err!(
            "rox: SDMA timeout state: RB_CNTL={:#x} RB_BASE={:#x} MCU_CNTL={:#x}\n",
            rb_cntl_t, rb_base_t, mcu_t
        );
    }
    pr_err!(
        "rox: MMHUB VM_FAULT={:#x} FAULT_ADDR={:#x}\n",
        fault_status,
        fault_addr
    );
    pr_err!(
        "rox: GFXHUB VM_FAULT={:#x} FAULT_ADDR={:#x}:{:#x} INT_STATUS={:#x}\n",
        gc_fault_status, gc_fault_addr_hi, gc_fault_addr_lo, int_status_first
    );

    // Did the engine's own writes land? The rptr writeback (wb+0) and the
    // wptr shadow (wb+8) are written by the engine/MCU through the same
    // GART page as the fence target — if the rptr writeback advanced, the
    // engine's GART write path works and only the packet write failed; if
    // not, all engine writes through the MMHUB GART are being lost.
    let wb_rptr = unsafe {
        core::ptr::read_volatile(ring.writeback_buf.as_ptr().cast::<u32>())
    };
    let wb_wptr_shadow = unsafe {
        core::ptr::read_volatile(
            (ring.writeback_buf.as_ptr() as *const u8)
                .add(WB_WPTR_OFFSET)
                .cast::<u32>(),
        )
    };
    let wb_writes = if wb_rptr != 0 { "WORK" } else { "BROKEN" };
    pr_err!(
        "rox: SDMA wb: rptr_writeback={:#x} wptr_shadow={:#x} (engine memory writes {})\n",
        wb_rptr,
        wb_wptr_shadow,
        wb_writes
    );

    // Flush the HDP and re-read the fence and wb slots — if the values
    // change, this was a visibility/ordering problem, not a lost write.
    soc.hdp_flush()?;
    let val_post = fence.raw_seqno();
    let wb_rptr_post = unsafe {
        core::ptr::read_volatile(ring.writeback_buf.as_ptr().cast::<u32>())
    };
    let hdp_note = if val_post != val || wb_rptr_post != wb_rptr {
        " (HDP flush mattered!)"
    } else {
        ""
    };
    pr_err!(
        "rox: SDMA after HDP flush: seqno slot={:#x} rptr_writeback={:#x}{}\n",
        val_post,
        wb_rptr_post,
        hdp_note
    );

    // Did the VRAM probe write land? Read the scratch page back through
    // BAR0 (BAR0 offset = MC address - vram_start, i.e. +256MB).
    let probe_val = vram_bar.try_read32((vram_probe_mc - vram_start) as usize);
    let probe_val = probe_val.unwrap_or(0xDEAD_0001);
    let probe_note = if probe_val == 0xFEED_C0DE {
        " (VRAM write LANDED)"
    } else {
        ""
    };
    pr_err!(
        "rox: SDMA VRAM probe @{:#x} (GPU VA {:#x}) = {:#x}{}\n",
        vram_probe_mc,
        vram_probe_gpu,
        probe_val,
        probe_note
    );

    // Dump the PTEs the engine used for the ring (page 1) and the
    // writeback (page 0x11), read back from the VRAM table via MM_INDEX.
    let pte_ring = gart.read_pte_soc(soc, ring.gpu_addr);
    let pte_wb = gart.read_pte_soc(soc, ring.wb_gpu_addr);
    let pte_probe = gart.read_pte_soc(soc, vram_probe_gpu);
    pr_err!(
        "rox: SDMA GART PTE[ring {:#x}]={:#018x} PTE[wb {:#x}]={:#018x} PTE[probe {:#x}]={:#018x}\n",
        ring.gpu_addr,
        pte_ring,
        ring.wb_gpu_addr,
        pte_wb,
        vram_probe_gpu,
        pte_probe
    );

    // Cross-check: the PTE targets must equal the buffers' DMA addresses.
    let ring_dma = ring.ring_buf.dma_address() as u64;
    let wb_dma = ring.writeback_buf.dma_address() as u64;
    let dma_ok = (pte_ring & !0xFFFu64) == ring_dma && (pte_wb & !0xFFFu64) == wb_dma;
    pr_err!(
        "rox: SDMA dma: ring={:#x} wb={:#x} (PTE match: {})\n",
        ring_dma,
        wb_dma,
        if dma_ok { "YES" } else { "NO — PTE points elsewhere!" }
    );

    // Scan our coherent buffers for the fence sequence number — if the
    // engine wrote it to the wrong place, this finds it.
    unsafe {
        let scan = |name: &str, ptr: *const u8, len: usize| {
            let mut hits = 0;
            for i in 0..len / 4 {
                if core::ptr::read_volatile(ptr.cast::<u32>().add(i)) == seqno {
                    pr_err!(
                        "rox: SDMA fence scan: seqno {} at {}+{:#x}\n",
                        name,
                        seqno,
                        i * 4
                    );
                    hits += 1;
                    if hits >= 4 {
                        break;
                    }
                }
            }
            if hits == 0 {
                pr_err!("rox: SDMA fence scan: seqno {} not in {}\n", seqno, name);
            }
        };
        scan("wb", ring.writeback_buf.as_ptr().cast::<u8>(), SDMA_WRITEBACK_SIZE);
        scan("ring", ring.ring_buf.as_ptr().cast::<u8>(), SDMA_RING_SIZE);
    }

    // Dump the packet bytes from the ring buffer (CPU view) so we can
    // verify what the engine should have fetched.
    {
        let ring_slice = unsafe { ring.ring_buf.as_mut() };
        let mut dwords = [0u32; 5];
        for (i, dw) in dwords.iter_mut().enumerate() {
            let b = [ring_slice[i * 4], ring_slice[i * 4 + 1], ring_slice[i * 4 + 2], ring_slice[i * 4 + 3]];
            *dw = u32::from_le_bytes(b);
        }
        pr_err!(
            "rox: SDMA packet: {:#010x} {:#010x} {:#010x} {:#010x} {:#010x}\n",
            dwords[0], dwords[1], dwords[2], dwords[3], dwords[4]
        );
    }

    // FENCE-SPECIFIC DIAGNOSTICS: the engine executed the submission
    // (rptr advanced, probe/trap landed) but the seqno write to the fence
    // slot vanished. Dump the fence slot's PTE and dma handle, scan the
    // fence buffer, then retry the submission twice — unchanged first
    // (transient?), then after a GFXHUB TLB flush (stale translation for
    // the fence VA?).
    {
        let pte_fence = gart.read_pte_soc(soc, fence.gpu_addr());
        let fence_dma = fence.seqno_dma();
        let pte_target = pte_fence & !0xFFFu64;
        let dma_match = if pte_target == fence_dma { "YES" } else { "NO" };
        pr_err!(
            "rox: SDMA fence slot: VA {:#x} dma={:#x} PTE={:#018x} (target {:#x}, match {}) raw={:#x}\n",
            fence.gpu_addr(),
            fence_dma,
            pte_fence,
            pte_target,
            dma_match,
            fence.raw_seqno()
        );
        fence.scan_for(seqno);

        // Reusable rewind: disable RB, zero rptr, re-submit the EXISTING
        // ring bytes (the fence packets are still at offset 0) — the
        // doorbell alone carries the wptr.
        let rewind_and_resubmit = || -> Result {
            let rb_cntl = gc_read(soc, RB_CNTL, 0)?;
            let rb_disabled = SdmaRbCntl::from(rb_cntl).with_rb_enable(false);
            gc_write(soc, RB_CNTL, 0, rb_disabled.into())?;
            gc_write(soc, RB_RPTR, 0, 0)?;
            gc_write(soc, RB_RPTR_HI, 0, 0)?;
            gc_write(soc, MINOR_PTR_UPDATE, 0, 1)?;
            gc_write(soc, RB_WPTR, 0, 0)?;
            gc_write(soc, RB_WPTR_HI, 0, 0)?;
            gc_write(soc, MINOR_PTR_UPDATE, 0, 0)?;
            let rb_enabled = SdmaRbCntl::from(rb_cntl).with_rb_enable(true);
            gc_write(soc, RB_CNTL, 0, rb_enabled.into())?;
            doorbell.try_write64(0x40, SDMA_DOORBELL_BYTE_OFFSET)
        };

        // Retry 1: identical resubmission.
        rewind_and_resubmit()?;
        fsleep(Delta::from_millis(200));
        let raw1 = fence.raw_seqno();
        let r1_note = if raw1 == seqno { "— LANDED" } else { "— still missing" };
        pr_err!("rox: SDMA fence retry 1 (resubmit): seqno slot={:#x} {}\n", raw1, r1_note);

        // Retry 2: GFXHUB TLB flush, then resubmit.
        crate::gmc::flush_gfxhub_tlb(soc)?;
        rewind_and_resubmit()?;
        fsleep(Delta::from_millis(200));
        let raw2 = fence.raw_seqno();
        let r2_note = if raw2 == seqno { "— LANDED" } else { "— still missing" };
        pr_err!(
            "rox: SDMA fence retry 2 (after GFXHUB TLB flush): seqno slot={:#x} {}\n",
            raw2, r2_note
        );
    }

    // FETCH AUTHENTICITY PROBES — three rounds of the same differential:
    // rewind the queue, make the engine fetch 16 dwords of ILLEGAL opcodes
    // stored somewhere different each time, ring the doorbell, and see
    // whether the engine chokes (rptr stops before wptr = it read our
    // bytes) or sails to wptr (it read harmless zeros/NOPs elsewhere).
    //   [ring/sysmem]  opcodes in the ring buffer (GART sysmem page)
    //   [PTE->VRAM]    ring's GART PTE repointed at a VRAM page holding
    //                  the opcodes — tests whether the fetch follows our
    //                  page table at all
    //   [RB_BASE=MC]   RB_BASE programmed with the VRAM MC address
    //                  directly — tests whether the fetch reads the
    //                  RB_BASE value as a raw/aperture address
    let rewind_and_kick = |ring: &mut SdmaRing<'_>| -> Result {
        let rb_cntl = SdmaRbCntl::from(gc_read(soc, RB_CNTL, 0)?).with_rb_enable(false);
        gc_write(soc, RB_CNTL, 0, rb_cntl.into())?;
        gc_write(soc, RB_RPTR, 0, 0)?;
        gc_write(soc, RB_RPTR_HI, 0, 0)?;
        gc_write(soc, MINOR_PTR_UPDATE, 0, 1)?;
        gc_write(soc, RB_WPTR, 0, 0)?;
        gc_write(soc, RB_WPTR_HI, 0, 0)?;
        gc_write(soc, MINOR_PTR_UPDATE, 0, 0)?;
        gc_write(soc, RB_CNTL, 0, rb_cntl.with_rb_enable(true).into())?;
        let wb = 16u64 * 4;
        unsafe {
            core::ptr::write_volatile(
                (ring.writeback_buf.as_mut_ptr().cast::<u8>())
                    .add(WB_WPTR_OFFSET)
                    .cast::<u64>(),
                wb,
            );
        }
        ring.wptr = 16;
        doorbell.try_write64(wb, SDMA_DOORBELL_BYTE_OFFSET)
    };
    let read_state = |label: &str| -> Result {
        fsleep(Delta::from_millis(200));
        let rptr = gc_read(soc, RB_RPTR, 0)?;
        let int_status = gc_read(soc, SDMA0_INT_STATUS_REG, 0)?;
        let cntl = gc_read(soc, SDMA0_CNTL_REG, 0)?;
        let verdict = if rptr == 0x40 {
            "SAILED (read zeros/NOPs elsewhere)"
        } else {
            "HALTED (read our illegal opcodes)"
        };
        pr_err!(
            "rox: SDMA fetch probe [{}]: rptr={:#x}/0x40 INT_STATUS={:#x} CNTL={:#x}: {}\n",
            label, rptr, int_status, cntl, verdict
        );
        Ok(())
    };

    // A) opcodes in the ring buffer itself (GART sysmem page).
    {
        let ring_slice = unsafe { ring.ring_buf.as_mut() };
        for i in 0..16usize {
            let off = i * 4;
            ring_slice[off..off + 4].copy_from_slice(&0xFFFF_FFFFu32.to_le_bytes());
        }
        rewind_and_kick(ring)?;
        read_state("ring/sysmem")?;
    }

    // B) repoint the ring's GART PTE at the VRAM probe page (opcodes
    // written via BAR0), flush, and re-run.
    {
        let probe_off = (vram_probe_mc - vram_start) as usize;
        for i in 0..16usize {
            vram_bar.try_write32(0xFFFF_FFFF, probe_off + i * 4)?;
        }
        gart.repoint(vram_bar, ring.gpu_addr, vram_probe_mc)?;
        crate::gmc::flush_mmhub_tlb(soc)?;
        rewind_and_kick(ring)?;
        read_state("PTE->VRAM")?;
    }

    // C) RB_BASE = the VRAM MC address of the probe page (bypassing the
    // GART VA entirely — inside the system aperture either way).
    {
        let rb_cntl = SdmaRbCntl::from(gc_read(soc, RB_CNTL, 0)?).with_rb_enable(false);
        gc_write(soc, RB_CNTL, 0, rb_cntl.into())?;
        gc_write(soc, RB_BASE, 0, (vram_probe_mc >> 8) as u32)?;
        gc_write(soc, RB_BASE_HI, 0, (vram_probe_mc >> 40) as u32)?;
        rewind_and_kick(ring)?;
        read_state("RB_BASE=VRAM MC")?;
        // Restore RB_BASE to the ring's GART VA.
        let rb_cntl = SdmaRbCntl::from(gc_read(soc, RB_CNTL, 0)?).with_rb_enable(false);
        gc_write(soc, RB_CNTL, 0, rb_cntl.into())?;
        gc_write(soc, RB_BASE, 0, (ring.gpu_addr >> 8) as u32)?;
        gc_write(soc, RB_BASE_HI, 0, (ring.gpu_addr >> 40) as u32)?;
        gc_write(soc, RB_CNTL, 0, rb_cntl.with_rb_enable(true).into())?;
    }

    // Non-fatal during bring-up: the diagnostics above tell the story, and
    // continuing lets the rest of the driver come up in the same boot.
    pr_err!("rox: SDMA [{}] ring test FAILED — continuing for diagnostics\n", label);
    return Ok(());
    } // timeout diagnostics

    // Fence signalled by the interrupt handler — verify the VRAM probe
    // write landed as well.
    let probe_val = vram_bar
        .try_read32((vram_probe_mc - vram_start) as usize)
        .unwrap_or(0xDEAD_0001);
    if probe_val != 0xFEED_C0DE {
        pr_err!(
            "rox: SDMA [{}] fence passed but VRAM probe = {:#x} (expected 0xFEEDC0DE)\n",
            label,
            probe_val
        );
        return Err(EIO);
    }
    pr_info!(
        "rox: SDMA [{}] ring test passed! (fence seqno {}, VRAM probe = {:#x})\n",
        label,
        seqno,
        probe_val
    );
    Ok(())
}
