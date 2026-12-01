// SPDX-License-Identifier: GPL-2.0

//! IH (Interrupt Handler) block — OSSSYS 7.0, ring 0.
//!
//! Mirrors amdgpu's ih_v7_0 for the PSP-load path: the ring lives at a GPU
//! virtual address (GART, MC_SPACE=4), the write pointer is written back to
//! a coherent slot for the CPU to poll, and the CPU acknowledges the read
//! pointer through the IH doorbell (NBIO GDC S2A entry 1).
//!
//! This first milestone runs the ring in POLL MODE: RB_ENABLE is set but
//! ENABLE_INTR (the MSI output gate) stays off, so no interrupt handler has
//! to be registered to see entries arrive — `ih_process_poll` drains the
//! ring and logs every decoded interrupt vector. The MSI vector + IRQ
//! registration are the next step on top of this.

use kernel::alloc::flags::GFP_KERNEL;
use kernel::device::Device;
use kernel::device::Bound;
use kernel::dma::Coherent;
use kernel::irq::IrqReturn;
use kernel::prelude::*;

use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use crate::discovery::HwIp;
use crate::gart::Gart;
use crate::soc15::SocAccessor;

// C: amdgpu_ih_ring_init(&adev->irq.ih, 256 * 1024, use_bus_addr=false).
const IH_RING_SIZE: usize = 256 * 1024;
const WB_SIZE: usize = 4096;

// OSSSYS 7.0 registers (base_idx 0, from osssys_7_0_0_offset.h).
const IH_RB_CNTL: u32 = 0x0080;
const IH_RB_RPTR: u32 = 0x0081;
const IH_RB_WPTR: u32 = 0x0082;
const IH_RB_BASE: u32 = 0x0083;
const IH_RB_BASE_HI: u32 = 0x0084;
const IH_RB_WPTR_ADDR_HI: u32 = 0x0085;
const IH_RB_WPTR_ADDR_LO: u32 = 0x0086;
const IH_DOORBELL_RPTR: u32 = 0x0087;
const IH_STORM_CLIENT_LIST_CNTL: u32 = 0x00aa;
const IH_INT_FLOOD_CNTL: u32 = 0x00d5;
const IH_MSI_STORM_CTRL: u32 = 0x00f1;

// IH_RB_CNTL fields (osssys_7_0_0_sh_mask.h).
const RB_CNTL_RB_ENABLE: u32 = 1 << 0;
const RB_CNTL_WPTR_WRITEBACK_ENABLE: u32 = 1 << 8;
const RB_CNTL_WPTR_OVERFLOW_ENABLE: u32 = 1 << 16;
const RB_CNTL_ENABLE_INTR: u32 = 1 << 17;
const RB_CNTL_MC_SNOOP: u32 = 1 << 20;
// RPTR_REARM [21] — set only once the MSI output (ENABLE_INTR) is live.
const RB_CNTL_MC_VMID_MASK: u32 = 0x0F << 24;
const RB_CNTL_MC_SPACE_MASK: u32 = 0x7 << 28;
const RB_CNTL_WPTR_OVERFLOW_CLEAR: u32 = 1 << 31;

// IH_DOORBELL_RPTR fields: OFFSET [27:0] (raw doorbell index units),
// ENABLE [28].
const IH_DOORBELL_RPTR_ENABLE: u32 = 1 << 28;

// The IH doorbell: adev->doorbell_index.ih = AMDGPU_NAVI10_DOORBELL_IH
// (0x178), << 1 for the ring → 0x2F0 in doorbell dword units. The CPU
// rings it at BAR2 byte offset 0x2F0 * 4.
const IH_DOORBELL_INDEX: u32 = 0x178 << 1;
const IH_DOORBELL_BYTE_OFFSET: usize = 0x178 as usize * 2 * 4;

// NBIO (nbif_v6_3_1, segment 2): interrupt control + the IH doorbell S2A
// routing (GDC_S2A0_S2A_DOORBELL_ENTRY_1_CTRL, same field layout as the
// SDMA's entry 2).
const BIF_BX0_INTERRUPT_CNTL: u32 = 0x00f1;
const BIF_BX0_INTERRUPT_CNTL2: u32 = 0x00f2;
const GDC_S2A0_S2A_DOORBELL_ENTRY_1_CTRL: u32 = 0x01cc;

// Interrupt vector entry: 32 bytes (8 dwords). dw0 packs the routing.
const IV_SIZE: u32 = 32;

pub(crate) struct Ih<'a> {
    ring: Coherent<'a, [u8]>,
    #[expect(dead_code)]
    ring_gpu: u64,
    /// Wptr writeback slot (GPU-written, CPU-polled).
    wptr_wb: Coherent<'a, [u8]>,
    #[expect(dead_code)]
    wptr_wb_gpu: u64,
    /// BIF dummy page (BIF_BX0_INTERRUPT_CNTL2 target).
    #[expect(dead_code)]
    dummy_page: Coherent<'a, [u8]>,
    /// CPU read pointer, in bytes (ring registers are byte-granular).
    rptr: u32,
}

fn ih_read32(
    soc: &SocAccessor<'_>,
    reg: u32,
) -> Result<u32> {
    soc.rreg32(HwIp::Osssys, 0, reg, 0)
}

fn ih_write32(
    soc: &SocAccessor<'_>,
    reg: u32,
    val: u32,
) -> Result {
    soc.wreg32(HwIp::Osssys, 0, reg, 0, val)
}

/// Bring up IH ring 0 in poll mode (mirrors ih_v7_0_irq_init for the
/// PSP-load path, minus the MSI-only bits: RPTR_REARM and ENABLE_INTR stay
/// off until an IRQ handler is registered).
pub(crate) fn ih_init<'a>(
    soc: &SocAccessor<'_>,
    dev: &'a Device<Bound>,
    vram_bar: crate::soc15::MmioRegion<'_>,
    gart: &mut Gart,
) -> Result<Ih<'a>> {    // Buffers: the interrupt ring, the wptr writeback slot and the BIF
    // dummy page. The ring is mapped at a GPU VA (MC_SPACE=4) like every
    // other engine buffer.
    let ring = Coherent::zeroed_slice(dev, IH_RING_SIZE, GFP_KERNEL)?;
    let wptr_wb = Coherent::zeroed_slice(dev, WB_SIZE, GFP_KERNEL)?;
    let dummy_page = Coherent::zeroed_slice(dev, 4096, GFP_KERNEL)?;
    let ring_gpu = gart.map(vram_bar, ring.dma_address(), IH_RING_SIZE as u64)?;
    let wptr_wb_gpu = gart.map(vram_bar, wptr_wb.dma_address(), WB_SIZE as u64)?;

    // 1. Disable the ring (ih_v7_0_toggle_ring_interrupts(enable=false))
    //    and zero the pointers.
    let rb = ih_read32(soc, IH_RB_CNTL)?;
    ih_write32(
        soc,
        IH_RB_CNTL,
        rb & !RB_CNTL_RB_ENABLE & !RB_CNTL_ENABLE_INTR,
    )?;
    ih_write32(soc, IH_RB_RPTR, 0)?;
    ih_write32(soc, IH_RB_WPTR, 0)?;

    // 2. NBIO ih_control (nbif_v6_3_1_ih_control): program the dummy page
    //    into BIF_BX0_INTERRUPT_CNTL2 and clear the dummy-read override /
    //    non-snoop request bits in BIF_BX0_INTERRUPT_CNTL.
    soc.wreg32(
        HwIp::Nbio,
        0,
        BIF_BX0_INTERRUPT_CNTL2,
        2,
        (dummy_page.dma_address() >> 8) as u32,
    )?;
    let ic = soc.rreg32(HwIp::Nbio, 0, BIF_BX0_INTERRUPT_CNTL, 2)?;
    soc.wreg32(
        HwIp::Nbio,
        0,
        BIF_BX0_INTERRUPT_CNTL,
        2,
        ic & !(1 << 0) & !(1 << 3), // IH_DUMMY_RD_OVERRIDE=0, IH_REQ_NONSNOOP_EN=0
    )?;

    // 3. Ring programming (ih_v7_0_enable_ring).
    ih_write32(soc, IH_RB_BASE, (ring_gpu >> 8) as u32)?;
    ih_write32(soc, IH_RB_BASE_HI, ((ring_gpu >> 40) & 0xff) as u32)?;

    let rb = ih_read32(soc, IH_RB_CNTL)?;
    let rb_bufsz = (IH_RING_SIZE / 4).trailing_zeros();
    let mut rb = rb;
    rb = (rb & !RB_CNTL_MC_SPACE_MASK) | (4 << 28); // MC_SPACE = 4 (GPU VA)
    rb |= RB_CNTL_WPTR_OVERFLOW_CLEAR | RB_CNTL_WPTR_OVERFLOW_ENABLE;
    rb = (rb & !0x3E) | (rb_bufsz << 1); // RB_SIZE (in dwords)
    rb |= RB_CNTL_WPTR_WRITEBACK_ENABLE | RB_CNTL_MC_SNOOP;
    rb &= !(1 << 22); // MC_RO = 0
    rb &= !RB_CNTL_MC_VMID_MASK; // MC_VMID = 0
    // RPTR_REARM stays off (MSI not wired up yet).
    ih_write32(soc, IH_RB_CNTL, rb)?;

    // Wptr writeback address (ring 0) — where the IH publishes its wptr.
    ih_write32(soc, IH_RB_WPTR_ADDR_LO, wptr_wb_gpu as u32)?;
    ih_write32(soc, IH_RB_WPTR_ADDR_HI, ((wptr_wb_gpu >> 32) & 0xFFFF) as u32)?;

    ih_write32(soc, IH_RB_WPTR, 0)?;
    ih_write32(soc, IH_RB_RPTR, 0)?;

    // IH rptr doorbell: OFFSET [27:0] takes the doorbell index directly.
    ih_write32(
        soc,
        IH_DOORBELL_RPTR,
        IH_DOORBELL_INDEX | IH_DOORBELL_RPTR_ENABLE,
    )?;

    // 4. NBIO ih_doorbell_range: route the IH doorbell through GDC S2A
    //    entry 1 (nbif_v6_3_1_ih_doorbell_range: AWID=0, RANGE_SIZE=2).
    let mut val = soc.rreg32(HwIp::Nbio, 0, GDC_S2A0_S2A_DOORBELL_ENTRY_1_CTRL, 2)?;
    val |= 1; // S2A_DOORBELL_PORT1_ENABLE
    val &= !0x3E; // S2A_DOORBELL_PORT1_AWID = 0
    val = (val & !0x0001_FF80) | (IH_DOORBELL_INDEX << 7); // RANGE_OFFSET
    val = (val & !0x01FE_0000) | (2 << 17); // RANGE_SIZE = 2
    val &= !0xF000_0000; // AWADDR_31_28_VALUE = 0
    soc.wreg32(HwIp::Nbio, 0, GDC_S2A0_S2A_DOORBELL_ENTRY_1_CTRL, 2, val)?;

    // 5. Storm/flood control (ih_v7_0_irq_init tail).
    let sc = ih_read32(soc, IH_STORM_CLIENT_LIST_CNTL)?;
    ih_write32(soc, IH_STORM_CLIENT_LIST_CNTL, sc | (1 << 18))?; // CLIENT18_IS_STORM_CLIENT
    let fc = ih_read32(soc, IH_INT_FLOOD_CNTL)?;
    ih_write32(soc, IH_INT_FLOOD_CNTL, fc | (1 << 3))?; // FLOOD_CNTL_ENABLE
    let ms = ih_read32(soc, IH_MSI_STORM_CTRL)?;
    ih_write32(soc, IH_MSI_STORM_CTRL, (ms & !0xFFF) | 3)?; // DELAY = 3

    // Flush both hubs' TLBs so the freshly-written ring/wptr PTEs are
    // visible to the walks (see the stale-L2-table-line note in
    // sdma_init).
    crate::gmc::flush_gfxhub_tlb(soc)?;
    crate::gmc::flush_mmhub_tlb(soc)?;

    // 6. Enable the ring in poll mode: RB_ENABLE only. ENABLE_INTR (the
    //    MSI output) stays off until an IRQ handler exists.
    let rb = ih_read32(soc, IH_RB_CNTL)?;
    ih_write32(soc, IH_RB_CNTL, rb | RB_CNTL_RB_ENABLE)?;

    pr_info!(
        "rox: IH ring initialized: VA {:#x}, wptr wb {:#x}, doorbell {:#x}, RB_CNTL={:#x}\n",
        ring_gpu,
        wptr_wb_gpu,
        IH_DOORBELL_BYTE_OFFSET,
        ih_read32(soc, IH_RB_CNTL)?
    );

    Ok(Ih {
        ring,
        ring_gpu,
        wptr_wb,
        wptr_wb_gpu,
        dummy_page,
        rptr: 0,
    })
}

/// Switch the IH to interrupt-driven mode: enable the MSI output
/// (ENABLE_INTR) and the read-pointer rearm (RPTR_REARM). Must only be
/// called after the IRQ handler has been registered.
pub(crate) fn ih_enable_intr(
    soc: &SocAccessor<'_>,
) -> Result {
    const RB_CNTL_RPTR_REARM: u32 = 1 << 21;
    let rb = ih_read32(soc, IH_RB_CNTL)?;
    ih_write32(
        soc,
        IH_RB_CNTL,
        rb | RB_CNTL_ENABLE_INTR | RB_CNTL_RPTR_REARM,
    )?;
    pr_info!(
        "rox: IH interrupt mode enabled (RB_CNTL={:#x})\n",
        ih_read32(soc, IH_RB_CNTL)?
    );
    Ok(())
}

/// MSI interrupt handler for the IH ring.
///
/// Self-contained so it can run in hard IRQ context: it holds raw
/// addresses for the two MMIO acknowledgement targets (the IH_RB_RPTR
/// register and the rptr doorbell — both inside devres-owned BAR
/// mappings that outlive the registration) and for the coherent ring
/// buffers, plus an atomic read pointer. After registration it is the
/// sole owner of the ring's rptr.
pub(crate) struct IhIrq {
    /// Iomem address of the IH_RB_RPTR register.
    rptr_reg: usize,
    /// Iomem address of the IH rptr doorbell.
    doorbell: usize,
    /// The wptr writeback slot (coherent, GPU-written).
    wptr_wb: *const u32,
    /// The interrupt ring (coherent, GPU-written).
    ring: *const u8,
    ring_mask: u32,
    rptr: AtomicU32,
    entries_seen: AtomicUsize,
    /// The fence driver, notified on SDMA trap IVs (GFX client 0xa,
    /// source 0x31). Valid for the device lifetime; owned by the driver
    /// data alongside this registration.
    fence: *const crate::fence::FenceDriver<'static>,
}

// SAFETY: the pointers address distinct MMIO and coherent regions that
// stay mapped for the lifetime of the device (the BARs are devres-owned
// and the registration is stored alongside them in the driver data);
// `rptr` and `entries_seen` are atomics.
unsafe impl Send for IhIrq {}
unsafe impl Sync for IhIrq {}

impl IhIrq {
    /// Build the handler. The returned `Result` doubles as the
    /// `PinInit<IhIrq, Error>` that the irq registration API takes
    /// (`Result<T, E>` implements `PinInit<T, E>`).
    pub(crate) fn new(
        soc: &SocAccessor<'_>,
        ih: &Ih<'_>,
        mmio_view: crate::soc15::MmioRegion<'_>,
        doorbell_view: crate::soc15::MmioRegion<'_>,
        fence: &crate::fence::FenceDriver<'_>,
    ) -> Result<Self> {
        let mmio_addr = crate::soc15::mmio_base(mmio_view);
        let doorbell_addr = crate::soc15::mmio_base(doorbell_view);
        let osssys_base = soc.base_address(HwIp::Osssys, 0, 0).ok_or(ENODEV)? as usize;
        Ok(Self {
            rptr_reg: mmio_addr + (osssys_base + IH_RB_RPTR as usize) * 4,
            doorbell: doorbell_addr + IH_DOORBELL_BYTE_OFFSET,
            wptr_wb: ih.wptr_wb.as_ptr().cast::<u32>(),
            ring: ih.ring.as_ptr().cast::<u8>(),
            ring_mask: (IH_RING_SIZE - 1) as u32,
            rptr: AtomicU32::new(ih.rptr),
            entries_seen: AtomicUsize::new(0),
            // SAFETY: the fence driver is owned by the driver data for the
            // whole binding; the handler only runs while the IRQ
            // registration (also owned by the driver data) is alive.
            fence: (fence as *const crate::fence::FenceDriver<'_> as usize)
                as *const crate::fence::FenceDriver<'static>,
        })
    }

    /// Number of interrupt vectors processed so far.
    #[expect(dead_code)]
    pub(crate) fn entries(&self) -> usize {
        self.entries_seen.load(Ordering::Relaxed)
    }

    fn read_entry(&self, rptr: u32) -> [u32; 8] {
        let idx = (rptr & self.ring_mask) as usize;
        let mut dw = [0u32; 8];
        for (i, d) in dw.iter_mut().enumerate() {
            *d = unsafe {
                core::ptr::read_volatile(self.ring.add(idx + i * 4).cast::<u32>())
            };
        }
        dw
    }
}

impl kernel::irq::Handler for IhIrq {
    fn handle(&self) -> IrqReturn {
        let wptr = unsafe { core::ptr::read_volatile(self.wptr_wb) } & self.ring_mask;
        let mut rptr = self.rptr.load(Ordering::Relaxed);
        let mut processed = 0usize;

        while rptr != wptr && processed < 32 {
            let dw = self.read_entry(rptr);
            let client_id = dw[0] & 0xff;
            let src_id = (dw[0] >> 8) & 0xff;
            let ring_id = (dw[0] >> 16) & 0xff;
            let vmid = (dw[0] >> 24) & 0xf;
            pr_info!(
                "rox: IH entry (irq): client={:#x} src={:#x} ring={:#x} vmid={:#x} ctx={:#x} ts={:#x}:{:#x}\n",
                client_id,
                src_id,
                ring_id,
                vmid,
                dw[3],
                dw[2] & 0xffff,
                dw[1]
            );

            // SDMA trap (GFX client, SDMA_TRAP source): fence completion.
            // The trap packet executes after the fence seqno WRITE, so the
            // slot already holds the latest sequence number.
            if client_id == 0x0a && src_id == 0x31 {
                // SAFETY: `fence` points at the fence driver owned by the
                // driver data, which outlives this registration.
                unsafe { (*self.fence).on_irq() };
            }

            // CP EOP interrupt (src 0xB5, client GRBM_CP per C's
            // registration): the RELEASE_MEM fence completed — the CP
            // wrote the sequence number before raising the interrupt.
            if src_id == 0xB5 {
                // SAFETY: see above.
                unsafe { (*self.fence).on_irq() };
            }

            rptr = rptr.wrapping_add(IV_SIZE) & self.ring_mask;
            processed += 1;
        }

        if processed == 0 {
            return IrqReturn::None;
        }

        self.rptr.store(rptr, Ordering::Relaxed);
        self.entries_seen.fetch_add(processed, Ordering::Relaxed);

        // Acknowledge: publish the new rptr to the register and ring the
        // rptr doorbell (which rearms the interrupt output).
        unsafe {
            core::ptr::write_volatile(self.rptr_reg as *mut u32, rptr);
            core::ptr::write_volatile(self.doorbell as *mut u32, rptr);
        }
        IrqReturn::Handled
    }
}
