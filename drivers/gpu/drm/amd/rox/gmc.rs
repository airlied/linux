// SPDX-License-Identifier: GPL-2.0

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
    vram_end: u64,
) -> Result {
    let w = |reg: u32, val: u32| soc.wreg32(hub.hw_ip, 0, reg, 0, val);
    let rmw = |reg: u32, clear: u32, set: u32| -> Result {
        let val = soc.rreg32(hub.hw_ip, 0, reg, 0)?;
        soc.wreg32(hub.hw_ip, 0, reg, 0, (val & !clear) | set)
    };

    // Disable AGP aperture.
    w(hub.agp_base, 0)?;
    w(hub.agp_bot, 0)?;
    w(hub.agp_top, 0)?;

    // System aperture: cover 0 to max(vram_end, full 44-bit DMA range).
    // DMA handles from Coherent allocations will fall within this range.
    w(hub.sys_aperture_low, 0)?;
    let high = core::cmp::max(vram_end, 0xFFF_FFFF_FFFF) >> 18;
    w(hub.sys_aperture_high, high as u32)?;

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

    // L2 cache setup.
    rmw(
        hub.l2_cntl,
        0x0FFF_FFFF, // clear bits [27:0]
        (1 << 0)        // ENABLE_L2_CACHE
        | (1 << 11)     // ENABLE_DEFAULT_PAGE_OUT_TO_SYSTEM_MEMORY
        | (1 << 19),    // CONTEXT1_IDENTITY_ACCESS_MODE = 1
    )?;

    // Invalidate all L1 TLBs and L2 cache.
    rmw(hub.l2_cntl2, 0x3, 0x3)?;

    // L2 CNTL3/4/5: use defaults matching C driver.
    w(hub.l2_cntl3, 0x8010_0007)?;
    w(hub.l2_cntl4, 0x0000_00c1)?;
    w(hub.l2_cntl5, 0x0000_3fe0)?;

    // VMID0 context: ENABLE=1, PAGE_TABLE_DEPTH=0 (flat), no retry.
    rmw(
        hub.context0_cntl,
        0x01FF, // clear bits [8:0]
        1,      // ENABLE_CONTEXT = 1, DEPTH = 0
    )?;

    // VMID0 page table range: cover full 48-bit VA space (in 4KB page units).
    w(hub.ctx0_ptb_lo, 0)?;
    w(hub.ctx0_ptb_hi, 0)?;
    w(hub.ctx0_start_lo, 0)?;
    w(hub.ctx0_start_hi, 0)?;
    w(hub.ctx0_end_lo, 0xFFFF_FFFF)?;
    w(hub.ctx0_end_hi, 0x0000_000F)?;

    // Disable identity aperture (set low > high).
    w(hub.id_aperture_low_lo, 0xFFFF_FFFF)?;
    w(hub.id_aperture_low_hi, 0x0000_000F)?;
    w(hub.id_aperture_high_lo, 0)?;
    w(hub.id_aperture_high_hi, 0)?;
    w(hub.id_phys_offset_lo, 0)?;
    w(hub.id_phys_offset_hi, 0)?;

    Ok(())
}

pub(crate) fn gmc_init(
    soc: &soc15::SocAccessor<'_>,
    vram_size_mb: u32,
) -> Result<GmcInfo> {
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

    init_hub(soc, &MMHUB_REGS, vram_end)?;
    pr_info!("rox: MMHUB initialized\n");

    init_hub(soc, &GFXHUB_REGS, vram_end)?;
    pr_info!("rox: GFXHUB initialized\n");

    Ok(GmcInfo {
        vram_start,
        vram_end,
    })
}
