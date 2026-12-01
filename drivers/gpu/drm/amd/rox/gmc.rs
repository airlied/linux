// SPDX-License-Identifier: GPL-2.0

use kernel::io::Io as _;
use kernel::prelude::*;
use kernel::time::Delta;
use kernel::time::delay::fsleep;

use crate::discovery::HwIp;
use crate::soc15;

// CP_STAT (base_idx=0) and RLC_RLCS_BOOTLOAD_STATUS (base_idx=1).
const CP_STAT: u32 = 0x0f40;
const RLC_RLCS_BOOTLOAD_STATUS: u32 = 0x4e7c;
const BOOTLOAD_COMPLETE: u32 = 1 << 31;

struct HubRegs {
    hw_ip: HwIp,
    agp_base: u32,
    agp_bot: u32,
    agp_top: u32,
    sys_aperture_low: u32,
    sys_aperture_high: u32,
    l1_tlb_cntl: u32,
    l2_cntl: u32,
    l2_cntl2: u32,
    l2_cntl3: u32,
    l2_cntl4: u32,
    l2_cntl5: u32,
    context0_cntl: u32,
    ctx0_ptb_lo: u32,
    ctx0_ptb_hi: u32,
    ctx0_start_lo: u32,
    ctx0_start_hi: u32,
    ctx0_end_lo: u32,
    ctx0_end_hi: u32,
    id_aperture_low_lo: u32,
    id_aperture_low_hi: u32,
    id_aperture_high_lo: u32,
    id_aperture_high_hi: u32,
    id_phys_offset_lo: u32,
    id_phys_offset_hi: u32,
}

const MMHUB_REGS: HubRegs = HubRegs {
    hw_ip: HwIp::Mmhub,
    agp_base: 0x0558,
    agp_bot: 0x0557,
    agp_top: 0x0556,
    sys_aperture_low: 0x0559,
    sys_aperture_high: 0x055a,
    l1_tlb_cntl: 0x055b,
    l2_cntl: 0x04e4,
    l2_cntl2: 0x04e5,
    l2_cntl3: 0x04e6,
    l2_cntl4: 0x04fd,
    l2_cntl5: 0x0503,
    context0_cntl: 0x0564,
    ctx0_ptb_lo: 0x05cf,
    ctx0_ptb_hi: 0x05d0,
    ctx0_start_lo: 0x05ef,
    ctx0_start_hi: 0x05f0,
    ctx0_end_lo: 0x060f,
    ctx0_end_hi: 0x0610,
    id_aperture_low_lo: 0x04f7,
    id_aperture_low_hi: 0x04f8,
    id_aperture_high_lo: 0x04f9,
    id_aperture_high_hi: 0x04fa,
    id_phys_offset_lo: 0x04fb,
    id_phys_offset_hi: 0x04fc,
};

const GFXHUB_REGS: HubRegs = HubRegs {
    hw_ip: HwIp::Gc,
    agp_base: 0x1618,
    agp_bot: 0x1617,
    agp_top: 0x1616,
    sys_aperture_low: 0x1619,
    sys_aperture_high: 0x161a,
    l1_tlb_cntl: 0x161b,
    l2_cntl: 0x15c4,
    l2_cntl2: 0x15c5,
    l2_cntl3: 0x15c6,
    l2_cntl4: 0x15dd,
    l2_cntl5: 0x15e3,
    context0_cntl: 0x1624,
    ctx0_ptb_lo: 0x168f,
    ctx0_ptb_hi: 0x1690,
    ctx0_start_lo: 0x16af,
    ctx0_start_hi: 0x16b0,
    ctx0_end_lo: 0x16cf,
    ctx0_end_hi: 0x16d0,
    id_aperture_low_lo: 0x15d7,
    id_aperture_low_hi: 0x15d8,
    id_aperture_high_lo: 0x15d9,
    id_aperture_high_hi: 0x15da,
    id_phys_offset_lo: 0x15db,
    id_phys_offset_hi: 0x15dc,
};

pub(crate) fn wait_for_rlc_autoload(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    if let Some(base0) = soc.base_address(HwIp::Gc, 0, 0) {
        pr_info!(
            "rox: GC base_idx=0: {:#x} (GRBM_STATUS byte={:#x})\n",
            base0,
            (base0 as usize + 0x0da4) * 4
        );
    }
    if let Some(base1) = soc.base_address(HwIp::Gc, 0, 1) {
        pr_info!(
            "rox: GC base_idx=1: {:#x} (BOOTLOAD_STATUS byte={:#x})\n",
            base1,
            (base1 as usize + RLC_RLCS_BOOTLOAD_STATUS as usize) * 4
        );
    }

    let cp_stat_init = soc.rreg32(HwIp::Gc, 0, CP_STAT, 0)?;
    let boot_init = soc.rreg32(HwIp::Gc, 0, RLC_RLCS_BOOTLOAD_STATUS, 1)?;
    let rlc_cntl = soc.rreg32(HwIp::Gc, 0, 0x4c00, 1)?;
    let rlc_gpm_stat = soc.rreg32(HwIp::Gc, 0, 0x4e6c, 1)?;
    let grbm_status = soc.rreg32(HwIp::Gc, 0, 0x0da4, 0)?;
    pr_info!(
        "rox: RLC autoload initial: CP_STAT={:#x} BOOTLOAD_STATUS={:#x} RLC_CNTL={:#x} GPM_STAT={:#x} GRBM={:#x}\n",
        cp_stat_init, boot_init, rlc_cntl, rlc_gpm_stat, grbm_status
    );

    let mut cp_stat = 0u32;
    let mut boot_status = 0u32;
    for i in 0..200_000u32 {
        cp_stat = soc.rreg32(HwIp::Gc, 0, CP_STAT, 0)?;
        boot_status = soc.rreg32(HwIp::Gc, 0, RLC_RLCS_BOOTLOAD_STATUS, 1)?;
        if (cp_stat == 0) && (boot_status & BOOTLOAD_COMPLETE) != 0 {
            pr_info!("rox: RLC autoload complete (after {} us)\n", i * 10);
            return Ok(());
        }
        if i % 100_000 == 0 && i > 0 {
            pr_info!(
                "rox: RLC autoload waiting: CP_STAT={:#x} BOOTLOAD_STATUS={:#x}\n",
                cp_stat,
                boot_status
            );
        }
        fsleep(Delta::from_micros(10));
    }
    pr_err!(
        "rox: RLC autoload timeout (CP_STAT={:#x}, BOOTLOAD_STATUS={:#x})\n",
        cp_stat,
        boot_status
    );
    Err(ETIMEDOUT)
}

pub(crate) struct GmcInfo {
    pub(crate) vram_start: u64,
    pub(crate) vram_end: u64,
}

fn init_hub(
    soc: &soc15::SocAccessor<'_>,
    hub: &HubRegs,
    vram_start: u64,
    vram_end: u64,
    gart: &crate::gart::Gart,
) -> Result {
    let w = |reg: u32, val: u32| soc.wreg32(hub.hw_ip, 0, reg, 0, val);
    let rmw = |reg: u32, clear: u32, set: u32| -> Result {
        let val = soc.rreg32(hub.hw_ip, 0, reg, 0)?;
        soc.wreg32(hub.hw_ip, 0, reg, 0, (val & !clear) | set)
    };

    // AGP aperture: disabled (BOT > TOP), matching the C driver — with the
    // AGP window empty, the GART is reached through the VM_CONTEXT0
    // START/END range instead.
    w(hub.agp_base, 0)?;
    w(hub.agp_bot, 0xFFFF_FFFF)?;
    w(hub.agp_top, 0)?;

    // System aperture: VRAM only. It must NOT overlap the GART window at
    // VA 0 — an overlapping system aperture shadows the GART translations
    // (the C driver's [min(fb,agp), max(fb,agp)] reduces to the VRAM range
    // with the AGP window disabled).
    w(hub.sys_aperture_low, (vram_start >> 18) as u32)?;
    w(hub.sys_aperture_high, (vram_end >> 18) as u32)?;

    // L1 TLB: ENABLE=1, SYSTEM_ACCESS_MODE=3, ADVANCED_DRIVER_MODEL=1,
    // UNMAPPED_ACCESS=0, ECO_BITS=0, MTYPE=UC(3)
    rmw(
        hub.l1_tlb_cntl,
        0x1FFF, // clear bits [12:0]
        (1 << 0)        // ENABLE_L1_TLB
        | (3 << 3)      // SYSTEM_ACCESS_MODE = 3
        | (1 << 6)      // ENABLE_ADVANCED_DRIVER_MODEL
        | (3 << 11),    // MTYPE = UC (3)
    )?;

    // L2 cache setup — match C driver's individual REG_SET_FIELD approach
    // to preserve BIOS defaults for fields we don't explicitly set.
    rmw(hub.l2_cntl, 0x01, 0x01)?;     // ENABLE_L2_CACHE = 1
    rmw(hub.l2_cntl, 0x02, 0)?;        // ENABLE_L2_FRAGMENT_PROCESSING = 0
    rmw(hub.l2_cntl, 1 << 8, 0)?;      // L2_PDE0_CACHE_TAG_GENERATION_MODE = 0
    rmw(hub.l2_cntl, 1 << 11, 1 << 11)?; // ENABLE_DEFAULT_PAGE_OUT_TO_SYSTEM_MEMORY = 1
    rmw(hub.l2_cntl, 1 << 18, 0)?;     // PDE_FAULT_CLASSIFICATION = 0
    rmw(hub.l2_cntl, 3 << 19, 1 << 19)?; // CONTEXT1_IDENTITY_ACCESS_MODE = 1
    rmw(hub.l2_cntl, 0x1F << 21, 0)?;  // IDENTITY_MODE_FRAGMENT_SIZE = 0

    // Invalidate all L1 TLBs and L2 cache.
    rmw(hub.l2_cntl2, 0x3, 0x3)?;

    // L2 CNTL3/4/5: match gfxhub_v12_0_init_cache_regs / mmhub_v4_1_0_init_cache_regs
    // (BANK_SELECT=9, L2_CACHE_BIGK_FRAGMENT_SIZE=6, TAP PDE/PTE request physical
    // bits cleared; SMALLK fragment size default keeps 0).
    w(hub.l2_cntl3, 0x8013_0009)?;
    w(hub.l2_cntl4, 0x0000_0001)?;
    w(hub.l2_cntl5, 0x0000_3fe0)?;

    if true {
        // VMID0 (system) context: point it at the GART page table covering
        // the GART window at VA 0 (C: init_gart_aperture_regs +
        // enable_system_domain).
        w(hub.ctx0_ptb_lo, gart.ptb() as u32)?;
        w(hub.ctx0_ptb_hi, (gart.ptb() >> 32) as u32)?;
        w(hub.ctx0_start_lo, (gart.base() >> 12) as u32)?;
        w(hub.ctx0_start_hi, (gart.base() >> 44) as u32)?;
        w(hub.ctx0_end_lo, (gart.end() >> 12) as u32)?;
        w(hub.ctx0_end_hi, (gart.end() >> 44) as u32)?;
        rmw(
            hub.context0_cntl,
            0x01FF, // clear bits [8:0]
            1,      // ENABLE_CONTEXT = 1, PAGE_TABLE_DEPTH = 0, RETRY = 0
        )?;
    }

    // Disable identity aperture (set low > high).
    w(hub.id_aperture_low_lo, 0xFFFF_FFFF)?;
    w(hub.id_aperture_low_hi, 0x0000_000F)?;
    w(hub.id_aperture_high_lo, 0)?;
    w(hub.id_aperture_high_hi, 0)?;
    w(hub.id_phys_offset_lo, 0)?;
    w(hub.id_phys_offset_hi, 0)?;

    Ok(())
}

/// Dump the AGESA/BIOS MMHUB VM state before we reprogram it — this is the
/// configuration under which the PSP bootloader and TOS provably fetch
/// correctly (the June-order boot), so it is the reference for what our own
/// programming must preserve.
fn dump_mmhub_agesa_state(soc: &soc15::SocAccessor<'_>) -> Result {
    let r = |reg: u32| soc.rreg32(HwIp::Mmhub, 0, reg, 0);

    let agp_base = r(MMHUB_REGS.agp_base)?;
    let agp_bot = r(MMHUB_REGS.agp_bot)?;
    let agp_top = r(MMHUB_REGS.agp_top)?;
    let sys_lo = r(MMHUB_REGS.sys_aperture_low)?;
    let sys_hi = r(MMHUB_REGS.sys_aperture_high)?;
    let ctx0_cntl = r(MMHUB_REGS.context0_cntl)?;
    let ptb_lo = r(MMHUB_REGS.ctx0_ptb_lo)?;
    let ptb_hi = r(MMHUB_REGS.ctx0_ptb_hi)?;
    let start_lo = r(MMHUB_REGS.ctx0_start_lo)?;
    let start_hi = r(MMHUB_REGS.ctx0_start_hi)?;
    let end_lo = r(MMHUB_REGS.ctx0_end_lo)?;
    let end_hi = r(MMHUB_REGS.ctx0_end_hi)?;
    let l2_cntl = r(MMHUB_REGS.l2_cntl)?;
    let l2_cntl2 = r(MMHUB_REGS.l2_cntl2)?;
    let l2_cntl3 = r(MMHUB_REGS.l2_cntl3)?;
    let l2_cntl4 = r(MMHUB_REGS.l2_cntl4)?;
    let l2_cntl5 = r(MMHUB_REGS.l2_cntl5)?;
    let l1_tlb = r(MMHUB_REGS.l1_tlb_cntl)?;

    pr_info!(
        "rox: MMHUB AGESA state: AGP base/bot/top={:#x}/{:#x}/{:#x} SYS_AP={:#x}-{:#x}\n",
        agp_base, agp_bot, agp_top, sys_lo, sys_hi
    );
    pr_info!(
        "rox: MMHUB AGESA ctx0: CNTL={:#x} PTB={:#x}:{:#x} range={:#x}:{:#x}-{:#x}:{:#x}\n",
        ctx0_cntl, ptb_hi, ptb_lo, start_hi, start_lo, end_hi, end_lo
    );
    pr_info!(
        "rox: MMHUB AGESA L2: cntl={:#x} cntl2={:#x} cntl3={:#x} cntl4={:#x} cntl5={:#x} l1_tlb={:#x}\n",
        l2_cntl, l2_cntl2, l2_cntl3, l2_cntl4, l2_cntl5, l1_tlb
    );
    Ok(())
}

pub(crate) fn gmc_init(
    soc: &soc15::SocAccessor<'_>,
    vram_io: crate::soc15::MmioRegion<'_>,
    vram_size_mb: u32,
) -> Result<(GmcInfo, crate::gart::Gart)> {
    // Read FB location from MMHUB (programmed by BIOS/PSP).
    let fb_base_raw = soc.rreg32(HwIp::Mmhub, 0, 0x0554, 0)? & 0x00FF_FFFF;
    let fb_top_raw = soc.rreg32(HwIp::Mmhub, 0, 0x0555, 0)? & 0x00FF_FFFF;

    let vram_start = (fb_base_raw as u64) << 24;
    let vram_end = ((fb_top_raw as u64) << 24) | 0xFF_FFFF;

    pr_info!(
        "rox: VRAM MC range: {:#x} - {:#x} ({} MB)\n",
        vram_start,
        vram_end,
        vram_size_mb
    );

    // Dump the AGESA MMHUB state — the reference configuration under which
    // the PSP bootloader and TOS provably fetch correctly. rox runs its
    // whole PSP phase under this state (see driver.rs) and only programs
    // the MMHUB afterwards (mmhub_program).
    dump_mmhub_agesa_state(soc)?;

    // GART at GPU VA 0, 16MB with a bump allocator — plenty for the
    // post-PSP GPU buffers (KIQ ring/EOP/MQD/writeback/CSB, SDMA
    // ring/writeback ≈ 100KB). The window must not overlap VRAM (512GB
    // here), matching the C driver's BEST_FIT placement at VA 0.
    //
    // The page table lives in VRAM, written by the CPU through the BAR0
    // VRAM aperture (BAR0 offset 0 maps to MC vram_start, C's aper_base).
    // A sysmem table was tried first (like C's alloc_pages gart table) but
    // the page-table walker faulted on it, and MM_INDEX/MM_DATA writes to
    // VRAM turned out not to land (reads work — discovery uses them — but
    // writes read back as zero), hence BAR0. The table sits at 128MB into
    // VRAM when the BAR covers it — past any vBIOS/GOP framebuffer at the
    // bottom and far below the TMR at the top.
    //
    // NOTE: this only records the table location — no MMHUB registers are
    // touched here. The PSP phase runs entirely under the AGESA state
    // (passthrough fetches at raw DMA addresses); the GART is programmed and
    // used only after mmhub_program.
    const GART_SIZE: u64 = 16 << 20;
    let bar_size = vram_io.size();
    let table_off = if bar_size >= (132 << 20) {
        128 << 20
    } else {
        // Small BAR: use the upper half of the visible window.
        bar_size / 2
    };
    let table_mc = vram_start + table_off as u64;
    // The VM walker's VRAM base: PTBs and VRAM PTE addresses are
    // vram_base_offset + (mc - vram_start), NOT raw MC (C:
    // gmc_v12_0_get_vm_pde; the base is MMMC_VM_FB_OFFSET << 24 — 0 on
    // this part while vram_start is 0x8000000000, so raw MC addresses land
    // ~512GB outside the walker's VRAM and every walk faults).
    let vram_base_offset = (soc.rreg32(HwIp::Mmhub, 0, 0x04c7, 0)? as u64) << 24;
    let gart = crate::gart::Gart::new_vram(
        table_mc,
        table_off,
        GART_SIZE,
        vram_start,
        vram_base_offset,
    );
    pr_info!(
        "rox: GART window: {:#x}-{:#x} (table in VRAM at MC {:#x}, BAR0 {:#x}/{:#x} bytes, PTB phys {:#x})\n",
        gart.base(),
        gart.end(),
        table_mc,
        table_off,
        bar_size,
        gart.ptb() & !1u64
    );

    Ok((
        GmcInfo {
            vram_start,
            vram_end,
        },
        gart,
    ))
}

/// Program the MMHUB (and its GART) — must run only after the whole PSP
/// phase is complete: the PSP bootloader and TOS run under the AGESA MMHUB
/// state (ctx0 disabled = passthrough fetches), and reprogramming the MMHUB
/// underneath them breaks their memory access.
pub(crate) fn mmhub_program(
    soc: &soc15::SocAccessor<'_>,
    gmc_info: &GmcInfo,
    gart: &crate::gart::Gart,
) -> Result {
    init_hub(
        soc,
        &MMHUB_REGS,
        gmc_info.vram_start,
        gmc_info.vram_end,
        gart,
    )?;

    // Flush HDP after MMHUB init (matches gmc_v12_0_gart_enable ordering),
    // then invalidate the MMHUB TLBs so the new GART translations are live
    // (this also publishes any PTEs written during the PSP phase).
    soc.hdp_flush()?;
    flush_mmhub_tlb(soc)?;

    // Read back the critical context-0 state — the SDMA ring fetch depends
    // on all of these having landed.
    {
        let r = |reg: u32| soc.rreg32(HwIp::Mmhub, 0, reg, 0);
        let cntl = r(MMHUB_REGS.context0_cntl)?;
        let ptb_lo = r(MMHUB_REGS.ctx0_ptb_lo)?;
        let ptb_hi = r(MMHUB_REGS.ctx0_ptb_hi)?;
        let start_lo = r(MMHUB_REGS.ctx0_start_lo)?;
        let end_lo = r(MMHUB_REGS.ctx0_end_lo)?;
        let l1 = r(MMHUB_REGS.l1_tlb_cntl)?;
        // MMMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR (0x04c8/0x04c9): the
        // default page redirected to when a walk can't resolve — we do not
        // program it (C points it at mem_scratch), so this shows the AGESA
        // leftover.
        let def_lsb = r(0x04c8)?;
        let def_msb = r(0x04c9)?;
        pr_info!(
            "rox: MMHUB ctx0 readback: CNTL={:#x} PTB={:#x}:{:#x} START={:#x} END={:#x} L1_TLB={:#x} DEF_PAGE={:#x}:{:#x}\n",
            cntl, ptb_hi, ptb_lo, start_lo, end_lo, l1, def_msb, def_lsb
        );
    }
    pr_info!("rox: MMHUB initialized (with GART)\n");
    Ok(())
}

// MMHUB invalidation engine registers (base_idx=0, from mmhub_4_1_0_offset.h;
// eng_distance = 1, eng_addr_distance = 2 like the GFXHUB).
const MMVM_INVALIDATE_ENG0_SEM: u32 = 0x0575;
const MMVM_INVALIDATE_ENG0_REQ: u32 = 0x0587;
const MMVM_INVALIDATE_ENG0_ACK: u32 = 0x0599;
const MMVM_INVALIDATE_ENG0_ADDR_RANGE_LO32: u32 = 0x05ab;
// MMVM_L2_BANK_SELECT_RESERVED_CID2 — bit 25 triggers a private invalidation.
const MMVM_L2_BANK_SELECT_RESERVED_CID2: u32 = 0x0500;

/// MC address of the scratch VRAM page used for engine-write diagnostics:
/// vram_start + 256MB, well away from the GART table at +128MB and the
/// discovery TMR at the top of VRAM.
#[expect(dead_code)]
pub(crate) fn vram_probe_mc(vram_start: u64) -> u64 {
    vram_start + (256 << 20)
}

/// MMHUB TLB flush for VMID 0 (mirrors gmc_v12_0_flush_vm_hub for the MMHUB:
/// semaphore acquire, engine-17 invalidate, ACK poll, semaphore release and
/// the additional private invalidation).
pub(crate) fn flush_mmhub_tlb(soc: &soc15::SocAccessor<'_>) -> Result {
    const ENG: u32 = 17; // "Use register 17 for GART"
    let sem_reg = MMVM_INVALIDATE_ENG0_SEM + ENG;
    let req_reg = MMVM_INVALIDATE_ENG0_REQ + ENG;
    let ack_reg = MMVM_INVALIDATE_ENG0_ACK + ENG;

    // Program all 18 engine address ranges (mmhub program_invalidation).
    for i in 0..18u32 {
        soc.wreg32(HwIp::Mmhub, 0, MMVM_INVALIDATE_ENG0_ADDR_RANGE_LO32 + i * 2, 0, 0xFFFF_FFFF)?;
        soc.wreg32(HwIp::Mmhub, 0, MMVM_INVALIDATE_ENG0_ADDR_RANGE_LO32 + i * 2 + 1, 0, 0x1F)?;
    }

    // Semaphore acquire (a read value of 1 means acquired).
    for i in 0..200_000u32 {
        let tmp = soc.rreg32(HwIp::Mmhub, 0, sem_reg, 0)?;
        if tmp & 0x1 != 0 {
            break;
        }
        if i == 199_999 {
            pr_warn!("rox: MMHUB TLB flush semaphore acquire timeout\n");
        }
        fsleep(Delta::from_micros(1));
    }

    let req: u32 = (1 << 0)    // PER_VMID_INVALIDATE_REQ bit 0 = VMID 0
        | (0 << 16)            // FLUSH_TYPE [18:16] = 0
        | (1 << 19)            // INVALIDATE_L2_PTES
        | (1 << 20)            // INVALIDATE_L2_PDE0
        | (1 << 21)            // INVALIDATE_L2_PDE1
        | (1 << 22)            // INVALIDATE_L2_PDE2
        | (1 << 23);           // INVALIDATE_L1_PTES
    soc.wreg32(HwIp::Mmhub, 0, req_reg, 0, req)?;

    let mut acked = false;
    for i in 0..200_000u32 {
        let ack = soc.rreg32(HwIp::Mmhub, 0, ack_reg, 0)?;
        if ack & 1 != 0 {
            pr_info!("rox: MMHUB TLB flush complete (after {} us)\n", i);
            acked = true;
            break;
        }
        fsleep(Delta::from_micros(1));
    }

    // Semaphore release (write 0).
    soc.wreg32(HwIp::Mmhub, 0, sem_reg, 0, 0)?;

    // Additional private VM invalidation (bit 25), with a readback to make
    // sure it completed.
    let cid2 = soc.rreg32(HwIp::Mmhub, 0, MMVM_L2_BANK_SELECT_RESERVED_CID2, 0)?;
    soc.wreg32(HwIp::Mmhub, 0, MMVM_L2_BANK_SELECT_RESERVED_CID2, 0, cid2 | (1 << 25))?;
    let _ = soc.rreg32(HwIp::Mmhub, 0, MMVM_L2_BANK_SELECT_RESERVED_CID2, 0)?;

    if !acked {
        pr_warn!("rox: MMHUB TLB flush timeout, continuing\n");
    }
    Ok(())
}

// GFXHUB invalidation engine registers (base_idx=0, from gc_12_0_0_offset.h).
const GCVM_INVALIDATE_ENG0_REQ: u32 = 0x1647;
const GCVM_INVALIDATE_ENG0_ACK: u32 = 0x1659;
const GCVM_INVALIDATE_ENG0_ADDR_RANGE_LO32: u32 = 0x166b;
const GCVM_INVALIDATE_ENG0_ADDR_RANGE_HI32: u32 = 0x166c;

// CP_DEBUG (base_idx=0) — CPG_UTCL1_ERROR_HALT_DISABLE is bit 15.
const CP_DEBUG: u32 = 0x1e1f;
const CPG_UTCL1_ERROR_HALT_DISABLE: u32 = 1 << 15;

// GCVM_L2_PROTECTION_FAULT_CNTL (base_idx=0) — fault enable bits [12:2].
const GCVM_L2_PROTECTION_FAULT_CNTL: u32 = 0x15cc;

// System aperture default address (base_idx=0) — fallback for unmapped accesses.
const GCMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_LSB: u32 = 0x15a8;
const GCMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_MSB: u32 = 0x15a9;

// L2 protection fault default address (base_idx=0) — target for faulted accesses.
const GCVM_L2_PROTECTION_FAULT_DEFAULT_ADDR_LO32: u32 = 0x15d4;
const GCVM_L2_PROTECTION_FAULT_DEFAULT_ADDR_HI32: u32 = 0x15d5;
const GCVM_L2_PROTECTION_FAULT_CNTL2: u32 = 0x15cd;

fn program_invalidation(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    // eng_addr_distance = 2 (LO32/HI32 interleaved per engine).
    for i in 0..18u32 {
        soc.wreg32(HwIp::Gc, 0, GCVM_INVALIDATE_ENG0_ADDR_RANGE_LO32 + i * 2, 0, 0xFFFF_FFFF)?;
        soc.wreg32(HwIp::Gc, 0, GCVM_INVALIDATE_ENG0_ADDR_RANGE_HI32 + i * 2, 0, 0x1F)?;
    }
    Ok(())
}

pub(crate) fn flush_gfxhub_tlb(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    // C driver uses engine 17 for all GFXHUB flushes (eng_distance=1).
    const ENG: u32 = 17;
    let req_reg = GCVM_INVALIDATE_ENG0_REQ + ENG;
    let ack_reg = GCVM_INVALIDATE_ENG0_ACK + ENG;

    // No semaphore for GFXHUB — C driver only uses semaphore for MMHUB.
    let req: u32 = (1 << 0)    // PER_VMID_INVALIDATE_REQ bit 0 = VMID 0
        | (0 << 16)            // FLUSH_TYPE [18:16] = 0
        | (1 << 19)            // INVALIDATE_L2_PTES
        | (1 << 20)            // INVALIDATE_L2_PDE0
        | (1 << 21)            // INVALIDATE_L2_PDE1
        | (1 << 22)            // INVALIDATE_L2_PDE2
        | (1 << 23);           // INVALIDATE_L1_PTES

    soc.wreg32(HwIp::Gc, 0, req_reg, 0, req)?;

    for i in 0..200_000u32 {
        let ack = soc.rreg32(HwIp::Gc, 0, ack_reg, 0)?;
        if ack & 1 != 0 {
            pr_info!("rox: GFXHUB TLB flush complete (after {} us)\n", i);
            return Ok(());
        }
        fsleep(Delta::from_micros(1));
    }

    let ack = soc.rreg32(HwIp::Gc, 0, ack_reg, 0)?;
    pr_warn!("rox: GFXHUB TLB flush timeout (ACK={:#x}), continuing\n", ack);
    Ok(())
}

pub(crate) fn gfxhub_init(
    soc: &soc15::SocAccessor<'_>,
    gmc_info: &GmcInfo,
    gart: &crate::gart::Gart,
) -> Result {
    // Dump RLC-programmed GFXHUB state before our init overwrites it.
    let rlc_sys_lo = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.sys_aperture_low, 0)?;
    let rlc_sys_hi = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.sys_aperture_high, 0)?;
    let rlc_ctx0 = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.context0_cntl, 0)?;
    let rlc_ptb_lo = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.ctx0_ptb_lo, 0)?;
    let rlc_ptb_hi = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.ctx0_ptb_hi, 0)?;
    let rlc_start = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.ctx0_start_lo, 0)?;
    let rlc_end = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.ctx0_end_lo, 0)?;
    pr_info!("rox: GFXHUB RLC state: SYS_AP={:#x}-{:#x} CTX0_CNTL={:#x} PTB={:#x}:{:#x} range={:#x}-{:#x}\n",
        rlc_sys_lo, rlc_sys_hi, rlc_ctx0, rlc_ptb_hi, rlc_ptb_lo, rlc_start, rlc_end);

    // C driver calls gfxhub_v12_0_gart_enable AFTER autoload. Program the
    // GFXHUB with the GART (AGP aperture, system aperture, L2/TLB, VMID0
    // context pointing at the GART page table).
    init_hub(soc, &GFXHUB_REGS, gmc_info.vram_start, gmc_info.vram_end, gart)?;

    // Read back the ctx0 programming and dump the first GART PTEs to verify
    // what the walker will see.
    {
        let r = |reg: u32| soc.rreg32(HwIp::Gc, 0, reg, 0);
        let cntl = r(GFXHUB_REGS.context0_cntl)?;
        let ptb_lo = r(GFXHUB_REGS.ctx0_ptb_lo)?;
        let ptb_hi = r(GFXHUB_REGS.ctx0_ptb_hi)?;
        let start = r(GFXHUB_REGS.ctx0_start_lo)?;
        let end = r(GFXHUB_REGS.ctx0_end_lo)?;
        pr_info!(
            "rox: GFXHUB ctx0 readback: CNTL={:#x} PTB={:#x}:{:#x} START={:#x} END={:#x}\n",
            cntl, ptb_hi, ptb_lo, start, end
        );
    }

    // Set default page address for unmapped accesses within the system aperture.
    // C driver uses mem_scratch.gpu_addr; we use VRAM start as a safe fallback.
    let default_addr = gmc_info.vram_start >> 12;
    soc.wreg32(HwIp::Gc, 0, GCMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_LSB, 0, default_addr as u32)?;
    soc.wreg32(HwIp::Gc, 0, GCMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_MSB, 0, (gmc_info.vram_start >> 44) as u32)?;

    // Protection fault default address (C driver uses dummy_page_addr).
    soc.wreg32(HwIp::Gc, 0, GCVM_L2_PROTECTION_FAULT_DEFAULT_ADDR_LO32, 0, default_addr as u32)?;
    soc.wreg32(HwIp::Gc, 0, GCVM_L2_PROTECTION_FAULT_DEFAULT_ADDR_HI32, 0, (gmc_info.vram_start >> 44) as u32)?;

    // Enable active page migration PTE read retry (bit 18).
    let cntl2 = soc.rreg32(HwIp::Gc, 0, GCVM_L2_PROTECTION_FAULT_CNTL2, 0)?;
    soc.wreg32(HwIp::Gc, 0, GCVM_L2_PROTECTION_FAULT_CNTL2, 0, cntl2 | (1 << 18))?;

    program_invalidation(soc)?;

    // Flush HDP after gart_enable and before set_fault_enable_default
    // (matches gfx_v12_0_gfxhub_enable ordering).
    soc.hdp_flush()?;

    // set_fault_enable_default: must come after gart_enable (init_hub), matching C driver.
    // Disable CP halt on UTCL1 errors.
    let cp_debug = soc.rreg32(HwIp::Gc, 0, CP_DEBUG, 0)?;
    soc.wreg32(HwIp::Gc, 0, CP_DEBUG, 0, cp_debug | CPG_UTCL1_ERROR_HALT_DISABLE)?;

    // Enable fault reporting (bits 2-12) and clear CRASH_ON_NO_RETRY_FAULT (bit 30)
    // + CRASH_ON_RETRY_FAULT (bit 31). If CRASH_ON bits are set, any VM fault during
    // MEC startup crashes the GPU pipeline instead of reporting the fault.
    let fault_cntl = soc.rreg32(HwIp::Gc, 0, GCVM_L2_PROTECTION_FAULT_CNTL, 0)?;
    let new_fault_cntl = (fault_cntl & !(0x1FFC | (3u32 << 30))) | 0x1FFC;
    soc.wreg32(HwIp::Gc, 0, GCVM_L2_PROTECTION_FAULT_CNTL, 0, new_fault_cntl)?;

    // Readback to verify and dump GFXHUB aperture for diagnostics.
    let fault_cntl_rb = soc.rreg32(HwIp::Gc, 0, GCVM_L2_PROTECTION_FAULT_CNTL, 0)?;
    let fb_loc_base = soc.rreg32(HwIp::Gc, 0, 0x1614, 0)?; // GCMC_VM_FB_LOCATION_BASE
    let fb_loc_top = soc.rreg32(HwIp::Gc, 0, 0x1615, 0)?;  // GCMC_VM_FB_LOCATION_TOP
    let fb_offset = soc.rreg32(HwIp::Gc, 0, 0x15a7, 0)?;   // GCMC_VM_FB_OFFSET
    let sys_lo = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.sys_aperture_low, 0)?;
    let sys_hi = soc.rreg32(HwIp::Gc, 0, GFXHUB_REGS.sys_aperture_high, 0)?;
    pr_info!("rox: GFXHUB fault_cntl: {:#x}->{:#x} (readback={:#x}) FB_LOC={:#x}-{:#x} FB_OFF={:#x} SYS_AP={:#x}-{:#x}\n",
        fault_cntl, new_fault_cntl, fault_cntl_rb,
        fb_loc_base, fb_loc_top, fb_offset, sys_lo, sys_hi);

    flush_gfxhub_tlb(soc)?;

    pr_info!("rox: GFXHUB initialized\n");
    Ok(())
}
