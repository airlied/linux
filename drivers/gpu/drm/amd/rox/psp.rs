// SPDX-License-Identifier: GPL-2.0

use kernel::device::{Bound, Device};
use kernel::dma::Coherent;
use kernel::firmware::Firmware;
use kernel::prelude::*;
use kernel::str::CString;
use kernel::time::Delta;
use kernel::time::delay::fsleep;

use crate::discovery::{DiscoveryInfo, HwIp, IpVersion};
use crate::{psp_cmd, psp_reg, soc15};

// PSP firmware component types (from psp_gfx_if.h enum psp_fw_type)
const PSP_FW_TYPE_PSP_SOS: u32 = 1;
const PSP_FW_TYPE_PSP_SYS_DRV: u32 = 2;
const PSP_FW_TYPE_PSP_KDB: u32 = 3;
const PSP_FW_TYPE_PSP_TOC: u32 = 4;
const PSP_FW_TYPE_PSP_SPL: u32 = 5;
const PSP_FW_TYPE_PSP_RL: u32 = 6;
const PSP_FW_TYPE_PSP_SOC_DRV: u32 = 7;
const PSP_FW_TYPE_PSP_INTF_DRV: u32 = 8;
const PSP_FW_TYPE_PSP_DBG_DRV: u32 = 9;
const PSP_FW_TYPE_PSP_RAS_DRV: u32 = 10;
const PSP_FW_TYPE_PSP_IPKEYMGR_DRV: u32 = 11;

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct FwComponent {
    pub(crate) fw_version: u32,
    pub(crate) offset: usize,
    pub(crate) size: usize,
}

#[derive(Default)]
struct SosComponents {
    sos: FwComponent,
    sys_drv: FwComponent,
    kdb: FwComponent,
    spl: FwComponent,
    soc_drv: FwComponent,
    intf_drv: FwComponent,
    dbg_drv: FwComponent,
    ras_drv: FwComponent,
    ipkeymgr_drv: FwComponent,
    toc: FwComponent,
    rl: FwComponent,
}

pub(crate) struct PspFirmware {
    pub(crate) sos_fw: Firmware,
    pub(crate) sos: FwComponent,
    pub(crate) sys_drv: FwComponent,
    pub(crate) kdb: FwComponent,
    pub(crate) spl: FwComponent,
    pub(crate) soc_drv: FwComponent,
    pub(crate) intf_drv: FwComponent,
    pub(crate) dbg_drv: FwComponent,
    pub(crate) ras_drv: FwComponent,
    pub(crate) ipkeymgr_drv: FwComponent,
    pub(crate) toc: FwComponent,
    pub(crate) rl: FwComponent,
}

impl PspFirmware {
    #[expect(unused)]
    pub(crate) fn component_data(&self, comp: &FwComponent) -> Option<&[u8]> {
        if comp.size == 0 {
            return None;
        }
        self.sos_fw.data().get(comp.offset..comp.offset + comp.size)
    }
}

fn read_u16_le(data: &[u8], offset: usize) -> Result<u16> {
    let bytes = data.get(offset..offset + 2).ok_or(EINVAL)?;
    Ok(u16::from_le_bytes([bytes[0], bytes[1]]))
}

fn read_u32_le(data: &[u8], offset: usize) -> Result<u32> {
    let bytes = data.get(offset..offset + 4).ok_or(EINVAL)?;
    Ok(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
}

struct CommonHeader {
    header_version_major: u16,
    header_version_minor: u16,
    ucode_version: u32,
    ucode_array_offset: usize,
}

// common_firmware_header is 32 bytes:
// 0x00: size_bytes (u32)
// 0x04: header_size_bytes (u32)
// 0x08: header_version_major (u16)
// 0x0A: header_version_minor (u16)
// 0x0C: ip_version_major (u16)
// 0x0E: ip_version_minor (u16)
// 0x10: ucode_version (u32)
// 0x14: ucode_size_bytes (u32)
// 0x18: ucode_array_offset_bytes (u32)
// 0x1C: crc32 (u32)
const COMMON_HEADER_SIZE: usize = 0x20;
const LEGACY_DESC_SIZE: usize = 12;

fn parse_common_header(data: &[u8]) -> Result<CommonHeader> {
    if data.len() < COMMON_HEADER_SIZE {
        pr_err!("rox: PSP firmware too small for common header\n");
        return Err(EINVAL);
    }

    Ok(CommonHeader {
        header_version_major: read_u16_le(data, 0x08)?,
        header_version_minor: read_u16_le(data, 0x0A)?,
        ucode_version: read_u32_le(data, 0x10)?,
        ucode_array_offset: read_u32_le(data, 0x18)? as usize,
    })
}

fn parse_legacy_desc(data: &[u8], desc_offset: usize, array_offset: usize) -> Result<FwComponent> {
    let fw_version = read_u32_le(data, desc_offset)?;
    let offset_bytes = read_u32_le(data, desc_offset + 4)? as usize;
    let size_bytes = read_u32_le(data, desc_offset + 8)? as usize;

    if size_bytes == 0 {
        return Ok(FwComponent::default());
    }

    let abs_offset = array_offset + offset_bytes;
    if abs_offset + size_bytes > data.len() {
        pr_err!("rox: PSP legacy descriptor out of bounds\n");
        return Err(EINVAL);
    }

    Ok(FwComponent {
        fw_version,
        offset: abs_offset,
        size: size_bytes,
    })
}

fn parse_v2_descriptor(
    comps: &mut SosComponents,
    data: &[u8],
    desc_offset: usize,
    array_offset: usize,
) -> Result {
    let fw_type = read_u32_le(data, desc_offset)?;
    let fw_version = read_u32_le(data, desc_offset + 4)?;
    let offset_bytes = read_u32_le(data, desc_offset + 8)? as usize;
    let size_bytes = read_u32_le(data, desc_offset + 12)? as usize;

    if size_bytes == 0 {
        return Ok(());
    }

    let abs_offset = array_offset + offset_bytes;
    if abs_offset + size_bytes > data.len() {
        pr_err!("rox: PSP v2 descriptor type {} out of bounds\n", fw_type);
        return Err(EINVAL);
    }

    let comp = FwComponent {
        fw_version,
        offset: abs_offset,
        size: size_bytes,
    };

    match fw_type {
        PSP_FW_TYPE_PSP_SOS => comps.sos = comp,
        PSP_FW_TYPE_PSP_SYS_DRV => comps.sys_drv = comp,
        PSP_FW_TYPE_PSP_KDB => comps.kdb = comp,
        PSP_FW_TYPE_PSP_TOC => comps.toc = comp,
        PSP_FW_TYPE_PSP_SPL => comps.spl = comp,
        PSP_FW_TYPE_PSP_RL => comps.rl = comp,
        PSP_FW_TYPE_PSP_SOC_DRV => comps.soc_drv = comp,
        PSP_FW_TYPE_PSP_INTF_DRV => comps.intf_drv = comp,
        PSP_FW_TYPE_PSP_DBG_DRV => comps.dbg_drv = comp,
        PSP_FW_TYPE_PSP_RAS_DRV => comps.ras_drv = comp,
        PSP_FW_TYPE_PSP_IPKEYMGR_DRV => comps.ipkeymgr_drv = comp,
        _ => {}
    }

    Ok(())
}

fn parse_sos_v1(data: &[u8], hdr: &CommonHeader) -> Result<SosComponents> {
    let ao = hdr.ucode_array_offset;
    let mut comps = SosComponents::default();

    // v1.0: common_header(0x20) + sos(12)
    let sos_off = COMMON_HEADER_SIZE;
    comps.sos = parse_legacy_desc(data, sos_off, ao)?;

    match hdr.header_version_minor {
        0 => {}
        1 => {
            // v1.1: v1.0 + toc(12) + kdb(12)
            let toc_off = sos_off + LEGACY_DESC_SIZE;
            let kdb_off = toc_off + LEGACY_DESC_SIZE;
            comps.toc = parse_legacy_desc(data, toc_off, ao)?;
            comps.kdb = parse_legacy_desc(data, kdb_off, ao)?;
        }
        2 => {
            // v1.2: v1.0 + res(12) + kdb(12)
            let kdb_off = sos_off + LEGACY_DESC_SIZE + LEGACY_DESC_SIZE;
            comps.kdb = parse_legacy_desc(data, kdb_off, ao)?;
        }
        3 => {
            // v1.3: v1.1 + spl(12) + rl(12) + sys_drv_aux(12) + sos_aux(12)
            let toc_off = sos_off + LEGACY_DESC_SIZE;
            let kdb_off = toc_off + LEGACY_DESC_SIZE;
            let spl_off = kdb_off + LEGACY_DESC_SIZE;
            let rl_off = spl_off + LEGACY_DESC_SIZE;
            comps.toc = parse_legacy_desc(data, toc_off, ao)?;
            comps.kdb = parse_legacy_desc(data, kdb_off, ao)?;
            comps.spl = parse_legacy_desc(data, spl_off, ao)?;
            comps.rl = parse_legacy_desc(data, rl_off, ao)?;
        }
        _ => {
            pr_warn!("rox: unknown PSP SOS header v1.{}\n", hdr.header_version_minor);
        }
    }

    Ok(comps)
}

fn parse_sos_v2(data: &[u8], hdr: &CommonHeader) -> Result<SosComponents> {
    let array_offset = hdr.ucode_array_offset;
    let mut comps = SosComponents::default();

    // v2.0: common_header(0x20) + bin_count(4) + psp_fw_bin[]
    // v2.1: common_header(0x20) + bin_count(4) + aux_index(4) + psp_fw_bin[]
    let bin_count = read_u32_le(data, COMMON_HEADER_SIZE)? as usize;
    if bin_count > 64 {
        pr_err!("rox: PSP SOS v2 bin_count {} too large\n", bin_count);
        return Err(EINVAL);
    }

    let mut desc_start = COMMON_HEADER_SIZE + 4; // skip bin_count (all v2.x headers)
    let mut effective_count = bin_count;

    if hdr.header_version_minor >= 1 {
        let aux_index = read_u32_le(data, COMMON_HEADER_SIZE + 4)? as usize;
        desc_start += 4; // v2.1 additionally skips the aux index
        // On bare metal the aux SOS bins at the end are skipped unless an aux
        // load is required (amdgpu_psp.c psp_init_sos_microcode):
        // fw_bin_count -= psp_aux_fw_bin_index.
        effective_count = bin_count.saturating_sub(aux_index).min(bin_count);
    }

    for i in 0..effective_count {
        let desc_offset = desc_start + i * 16;
        parse_v2_descriptor(&mut comps, data, desc_offset, array_offset)?;
    }

    Ok(comps)
}

pub(crate) fn load_sos_firmware(
    dev: &Device,
    discovery: &DiscoveryInfo,
) -> Result<PspFirmware> {
    let mp0 = discovery.find(HwIp::Mp0, 0).ok_or(ENODEV)?;
    let ver = &mp0.version;

    let fw_name = CString::try_from_fmt(fmt!(
        "amdgpu/psp_{}_{}_{}_sos.bin",
        ver.major,
        ver.minor,
        ver.revision
    ))?;

    pr_info!("rox: requesting PSP firmware: {}\n", &*fw_name);

    let sos_fw = Firmware::request(&fw_name, dev)?;

    pr_info!("rox: PSP firmware loaded, {} bytes\n", sos_fw.size());

    let data = sos_fw.data();
    let hdr = parse_common_header(data)?;

    pr_info!(
        "rox: PSP SOS header v{}.{}, ucode version {:#x}\n",
        hdr.header_version_major,
        hdr.header_version_minor,
        hdr.ucode_version
    );

    let comps = match hdr.header_version_major {
        1 => parse_sos_v1(data, &hdr)?,
        2 => parse_sos_v2(data, &hdr)?,
        _ => {
            pr_err!(
                "rox: unsupported PSP SOS header version {}\n",
                hdr.header_version_major
            );
            return Err(EINVAL);
        }
    };

    let fw = PspFirmware {
        sos_fw,
        sos: comps.sos,
        sys_drv: comps.sys_drv,
        kdb: comps.kdb,
        spl: comps.spl,
        soc_drv: comps.soc_drv,
        intf_drv: comps.intf_drv,
        dbg_drv: comps.dbg_drv,
        ras_drv: comps.ras_drv,
        ipkeymgr_drv: comps.ipkeymgr_drv,
        toc: comps.toc,
        rl: comps.rl,
    };

    log_components(&fw, ver);

    Ok(fw)
}

const PSP_FW_BUF_SIZE: usize = 0x10_0000; // 1MB staging buffer
const PSP_TMR_SIZE: u64 = 0x40_0000; // 4MB default TMR size
const PSP_TMR_ALIGNMENT: u64 = 0x10_0000; // 1MB alignment

// MMHUB v4.1.0 registers for VRAM base addresses (dword offsets, seg 0).
const MMMC_VM_FB_LOCATION_BASE: u32 = 0x0554;
const MMMC_VM_FB_OFFSET: u32 = 0x04c7;
const USEC_TIMEOUT: u32 = 100_000;

fn copy_to_coherent(buf: &Coherent<'_, [u8]>, data: &[u8]) {
    // SAFETY: No device access during this write (bootloader hasn't been told to read yet).
    let slice = unsafe { buf.as_mut() };
    slice.fill(0);
    slice[..data.len()].copy_from_slice(data);
}

fn wait_for_reg(
    soc: &soc15::SocAccessor<'_>,
    reg: u32,
    mask: u32,
    expected: u32,
) -> Result {
    for _ in 0..USEC_TIMEOUT {
        let val = soc.rreg32(HwIp::Mp0, 0, reg, 0)?;
        if (val & mask) == expected {
            return Ok(());
        }
        fsleep(Delta::from_micros(1));
    }
    Err(ETIMEDOUT)
}

/// Log the PSP mailbox state. Called early in probe, before any NBIO/MMHUB
/// initialization, so we can tell whether our own writes affect the
/// bootloader interface (C2PMSG_35 bit 31 = bootloader ready).
pub(crate) fn log_bl_state(soc: &soc15::SocAccessor<'_>) {
    let msg33 = soc
        .rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_33, 0)
        .unwrap_or(0xDEAD_BEEF);
    let msg35 = soc
        .rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_35, 0)
        .unwrap_or(0xDEAD_BEEF);
    pr_info!("rox: PSP initial state: C2PMSG_33={:#x} C2PMSG_35={:#x}\n", msg33, msg35);
}

fn wait_for_bootloader(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    for _ in 0..10 {
        if wait_for_reg(soc, psp_reg::C2PMSG_35, 0x8000_0000, 0x8000_0000).is_ok() {
            return Ok(());
        }
    }
    // Dump the PSP mailbox state — this distinguishes a fresh-boot "BL never
    // ready" from a PSP stuck mid-command (e.g. a previous probe that sent
    // LOAD_SOS and timed out during the handoff) or an already-booted SOS.
    let msg33 = soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_33, 0);
    let msg35 = soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_35, 0);
    let msg36 = soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_36, 0);
    let sol = soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_81, 0);
    pr_err!(
        "rox: PSP bootloader timeout waiting for ready (C2PMSG_33={:#x} 35={:#x} 36={:#x} SOL_81={:#x})\n",
        msg33.unwrap_or(0xDEAD_BEEF),
        msg35.unwrap_or(0xDEAD_BEEF),
        msg36.unwrap_or(0xDEAD_BEEF),
        sol.unwrap_or(0xDEAD_BEEF)
    );
    pr_err!(
        "rox: PSP bootloader timeout (C2PMSG_33={:#x} 35={:#x} 36={:#x} SOL_81={:#x}) — the BL acked a command but never completed it, likely a firmware fetch problem (it needs a GPU virtual address for the staging buffer)\n",
        msg33.unwrap_or(0xDEAD_BEEF),
        msg35.unwrap_or(0xDEAD_BEEF),
        msg36.unwrap_or(0xDEAD_BEEF),
        sol.unwrap_or(0xDEAD_BEEF)
    );
    Err(ETIMEDOUT)
}

/// Pre-command bootloader wait. If the ready bit never comes but the IFWI
/// side is alive (C2PMSG_33 bit 31, per amdgpu_discovery "IFWI init
/// complete"), send the command anyway — the bootloader is a mailbox poller
/// and may still process it; the strict post-command wait is the real gate.
fn wait_for_bootloader_for_cmd(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    for _ in 0..10 {
        if wait_for_reg(soc, psp_reg::C2PMSG_35, 0x8000_0000, 0x8000_0000).is_ok() {
            return Ok(());
        }
    }

    if let Ok(msg33) = soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_33, 0) {
        if msg33 & 0x8000_0000 != 0 {
            let msg35 = soc
                .rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_35, 0)
                .unwrap_or(0xDEAD_BEEF);
            pr_warn!(
                "rox: PSP BL ready bit not set (C2PMSG_35={:#x}) but IFWI is up — sending command anyway\n",
                msg35
            );
            return Ok(());
        }
    }

    // IFWI is not up either — the PSP is not responding at all.
    wait_for_bootloader(soc)
}

fn is_sos_alive(soc: &soc15::SocAccessor<'_>) -> bool {
    soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_81, 0)
        .map(|v| v != 0)
        .unwrap_or(false)
}

fn bootloader_load_component(
    soc: &soc15::SocAccessor<'_>,
    buf: &Coherent<'_, [u8]>,
    fw_gpu_addr: u64,
    fw_data: &[u8],
    comp: &FwComponent,
    cmd: u32,
    name: &str,
) -> Result {
    if comp.size == 0 {
        return Ok(());
    }

    if is_sos_alive(soc) {
        return Ok(());
    }

    wait_for_bootloader_for_cmd(soc)?;

    let data = fw_data
        .get(comp.offset..comp.offset + comp.size)
        .ok_or(EINVAL)?;
    copy_to_coherent(buf, data);

    // The bootloader fetches the firmware through the MMHUB, so it needs the
    // GART (GPU virtual) address of the staging buffer — raw system DMA
    // addresses only worked under the BIOS MMHUB state.
    soc.wreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_36, 0, (fw_gpu_addr >> 20) as u32)?;
    soc.wreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_35, 0, cmd)?;

    wait_for_bootloader(soc)?;

    pr_info!("rox: PSP loaded {} (version {:#x})\n", name, comp.fw_version);
    Ok(())
}

fn bootloader_load_sos(
    soc: &soc15::SocAccessor<'_>,
    buf: &Coherent<'_, [u8]>,
    fw_gpu_addr: u64,
    fw_data: &[u8],
    comp: &FwComponent,
) -> Result {
    if comp.size == 0 {
        pr_err!("rox: PSP SOS firmware component missing\n");
        return Err(EINVAL);
    }

    if is_sos_alive(soc) {
        pr_info!("rox: PSP SOS already running\n");
        return Ok(());
    }

    wait_for_bootloader_for_cmd(soc)?;

    let data = fw_data
        .get(comp.offset..comp.offset + comp.size)
        .ok_or(EINVAL)?;
    copy_to_coherent(buf, data);

    let sol_before = soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_81, 0)?;

    soc.wreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_36, 0, (fw_gpu_addr >> 20) as u32)?;
    soc.wreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_35, 0, psp_reg::PSP_BL_LOAD_SOSDRV)?;

    fsleep(Delta::from_millis(20));

    // Wait for sign-of-life to change (SOS booted).
    for _ in 0..USEC_TIMEOUT {
        let val = soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_81, 0)?;
        if val != sol_before {
            pr_info!("rox: PSP SOS booted (SOL={:#x})\n", val);
            return Ok(());
        }
        fsleep(Delta::from_micros(1));
    }

    pr_err!("rox: PSP SOS boot timeout\n");
    Err(ETIMEDOUT)
}

pub(crate) fn boot_psp(
    soc: &soc15::SocAccessor<'_>,
    dev: &Device<Bound>,
    psp_fw: &PspFirmware,
) -> Result {
    let buf = Coherent::zeroed_slice(dev, PSP_FW_BUF_SIZE, GFP_KERNEL)?;

    // The whole PSP phase runs under the untouched AGESA MMHUB state
    // (ctx0 disabled = passthrough), so the bootloader fetches the firmware
    // at the staging buffer's raw DMA address. C2PMSG_36 carries the address
    // in MB units, so the allocation must be 1MB-aligned.
    if buf.dma_address() & 0xF_FFFF != 0 {
        pr_err!(
            "rox: PSP BL staging buffer at misaligned DMA {:#x}\n",
            buf.dma_address()
        );
        return Err(EINVAL);
    }
    let fw_gpu_addr = buf.dma_address();
    pr_info!("rox: PSP BL staging at {:#x} (DMA {:#x})\n", fw_gpu_addr, buf.dma_address());

    let fw_data = psp_fw.sos_fw.data();

    let components: &[(&FwComponent, u32, &str)] = &[
        (&psp_fw.kdb, psp_reg::PSP_BL_LOAD_KEY_DB, "KDB"),
        (&psp_fw.spl, psp_reg::PSP_BL_LOAD_SPL, "SPL"),
        (&psp_fw.sys_drv, psp_reg::PSP_BL_LOAD_SYSDRV, "SYS_DRV"),
        (&psp_fw.soc_drv, psp_reg::PSP_BL_LOAD_SOC_DRV, "SOC_DRV"),
        (&psp_fw.intf_drv, psp_reg::PSP_BL_LOAD_INTF_DRV, "INTF_DRV"),
        (&psp_fw.dbg_drv, psp_reg::PSP_BL_LOAD_DBG_DRV, "DBG_DRV"),
        (&psp_fw.ras_drv, psp_reg::PSP_BL_LOAD_RAS_DRV, "RAS_DRV"),
        (
            &psp_fw.ipkeymgr_drv,
            psp_reg::PSP_BL_LOAD_IPKEYMGR_DRV,
            "IPKEYMGR_DRV",
        ),
    ];

    for &(comp, cmd, name) in components {
        bootloader_load_component(soc, &buf, fw_gpu_addr, fw_data, comp, cmd, name)?;
    }

    bootloader_load_sos(soc, &buf, fw_gpu_addr, fw_data, &psp_fw.sos)?;

    Ok(())
}

pub(crate) struct PspRing<'a> {
    ring_buf: Coherent<'a, [u8]>,
    cmd_buf: Coherent<'a, [u8]>,
    fence_buf: Coherent<'a, [u8]>,
    fence_value: u32,
}

pub(crate) fn ring_create<'a>(
    soc: &soc15::SocAccessor<'_>,
    dev: &'a Device<Bound>,
) -> Result<PspRing<'a>> {
    let ring_buf = Coherent::zeroed_slice(dev, psp_cmd::PSP_RING_SIZE, GFP_KERNEL)?;
    let cmd_buf = Coherent::zeroed_slice(dev, psp_cmd::PSP_CMD_BUFFER_SIZE, GFP_KERNEL)?;
    let fence_buf = Coherent::zeroed_slice(dev, psp_cmd::PSP_FENCE_BUFFER_SIZE, GFP_KERNEL)?;

    // The TOS reaches these at their raw DMA addresses via the AGESA
    // passthrough (the whole PSP phase runs before mmhub_program).

    // Wait for TOS ready
    wait_for_reg(
        soc,
        psp_reg::C2PMSG_64,
        psp_cmd::MBOX_TOS_READY_MASK,
        psp_cmd::MBOX_TOS_READY_FLAG,
    )?;

    // Write ring base address
    let ring_dma = ring_buf.dma_address();
    soc.wreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_69, 0, ring_dma as u32)?;
    soc.wreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_70, 0, (ring_dma >> 32) as u32)?;

    // Write ring size
    soc.wreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_71, 0, psp_cmd::PSP_RING_SIZE as u32)?;

    // Send init command: ring_type << 16
    soc.wreg32(
        HwIp::Mp0,
        0,
        psp_reg::C2PMSG_64,
        0,
        psp_cmd::PSP_RING_TYPE_KM << 16,
    )?;

    fsleep(Delta::from_millis(20));

    // Wait for response flag
    wait_for_reg(
        soc,
        psp_reg::C2PMSG_64,
        psp_cmd::MBOX_TOS_RESP_MASK,
        psp_cmd::MBOX_TOS_RESP_FLAG,
    )?;

    pr_info!("rox: PSP ring buffer created\n");

    Ok(PspRing {
        ring_buf,
        cmd_buf,
        fence_buf,
        fence_value: 0,
    })
}

const PSP_FENCE_TIMEOUT: u32 = 20000;

fn ring_submit(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
) -> Result {
    let ring_size_dw = psp_cmd::PSP_RING_SIZE as u32 / 4;
    let frame_size_dw = core::mem::size_of::<psp_cmd::PspGfxRbFrame>() as u32 / 4;

    // Get current write pointer (in dwords)
    let wptr = soc.rreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_67, 0)?;

    // Calculate frame pointer within the ring
    let frame_idx = if (wptr % ring_size_dw) == 0 {
        0usize
    } else {
        (wptr / frame_size_dw) as usize
    };

    if frame_idx >= psp_cmd::PSP_RING_NUM_FRAMES {
        return Err(EINVAL);
    }

    let frame_byte_offset = frame_idx * core::mem::size_of::<psp_cmd::PspGfxRbFrame>();

    // SAFETY: frame_byte_offset is within the ring buffer allocation, properly aligned.
    let frame_ptr = unsafe {
        ring.ring_buf
            .as_mut_ptr()
            .cast::<u8>()
            .add(frame_byte_offset)
            .cast::<psp_cmd::PspGfxRbFrame>()
    };

    // Increment fence value
    ring.fence_value = ring.fence_value.wrapping_add(1);

    let cmd_dma = ring.cmd_buf.dma_address();
    let fence_dma = ring.fence_buf.dma_address();

    // SAFETY: frame_ptr is within our DMA allocation and properly aligned.
    unsafe {
        core::ptr::write_bytes(frame_ptr, 0, 1);
        (*frame_ptr).cmd_buf_addr_lo = cmd_dma as u32;
        (*frame_ptr).cmd_buf_addr_hi = (cmd_dma >> 32) as u32;
        (*frame_ptr).cmd_buf_size = psp_cmd::PSP_CMD_BUFFER_SIZE as u32;
        (*frame_ptr).fence_addr_lo = fence_dma as u32;
        (*frame_ptr).fence_addr_hi = (fence_dma >> 32) as u32;
        (*frame_ptr).fence_value = ring.fence_value;
    }

    // Advance write pointer
    let new_wptr = (wptr + frame_size_dw) % ring_size_dw;
    soc.wreg32(HwIp::Mp0, 0, psp_reg::C2PMSG_67, 0, new_wptr)?;

    Ok(())
}

fn ring_wait_for_completion(ring: &PspRing<'_>) -> Result {
    let fence_ptr = ring.fence_buf.as_ptr().cast::<u32>();

    for _ in 0..PSP_FENCE_TIMEOUT {
        // SAFETY: fence_ptr points to our DMA allocation; volatile read for device-written data.
        let val = unsafe { core::ptr::read_volatile(fence_ptr) };
        if val == ring.fence_value {
            return Ok(());
        }
        fsleep(Delta::from_micros(60));
    }

    pr_err!("rox: PSP ring fence timeout (expected {}, got {})\n",
        ring.fence_value,
        unsafe { core::ptr::read_volatile(fence_ptr) }
    );
    Err(ETIMEDOUT)
}

pub(crate) fn psp_cmd_submit(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    cmd: &mut psp_cmd::PspGfxCmdResp,
) -> Result<u32> {
    // Copy command to the DMA command buffer
    // SAFETY: No device access to cmd_buf until ring_submit writes the wptr.
    let cmd_slice = unsafe { ring.cmd_buf.as_mut() };
    cmd_slice.fill(0);
    let cmd_bytes = unsafe {
        core::slice::from_raw_parts(
            cmd as *const psp_cmd::PspGfxCmdResp as *const u8,
            core::mem::size_of::<psp_cmd::PspGfxCmdResp>(),
        )
    };
    cmd_slice[..cmd_bytes.len()].copy_from_slice(cmd_bytes);

    ring_submit(soc, ring)?;
    ring_wait_for_completion(ring)?;

    // Copy response back from DMA buffer so caller can read response fields.
    // SAFETY: PSP has finished writing; we read after fence completion.
    let resp_bytes = unsafe {
        core::slice::from_raw_parts(
            ring.cmd_buf.as_ptr().cast::<u8>(),
            core::mem::size_of::<psp_cmd::PspGfxCmdResp>(),
        )
    };
    let cmd_dst = unsafe {
        core::slice::from_raw_parts_mut(
            cmd as *mut psp_cmd::PspGfxCmdResp as *mut u8,
            core::mem::size_of::<psp_cmd::PspGfxCmdResp>(),
        )
    };
    cmd_dst.copy_from_slice(resp_bytes);

    Ok(cmd.resp_status())
}

fn psp_boot_time_tmr(discovery: &DiscoveryInfo) -> bool {
    let Some(mp0) = discovery.find(HwIp::Mp0, 0) else {
        return false;
    };
    matches!(
        (mp0.version.major, mp0.version.minor),
        (14, 0)
    )
}

pub(crate) fn psp_autoload_supported(discovery: &DiscoveryInfo) -> bool {
    let Some(mp0) = discovery.find(HwIp::Mp0, 0) else {
        return false;
    };
    matches!(mp0.version.major, 13 | 14)
}

pub(crate) fn psp_load_toc(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    dev: &Device<Bound>,
    psp_fw: &PspFirmware,
    discovery: &DiscoveryInfo,
) -> Result {
    if !psp_autoload_supported(discovery) {
        return Ok(());
    }
    if psp_fw.toc.size == 0 {
        return Ok(());
    }

    let staging = Coherent::zeroed_slice(dev, PSP_FW_BUF_SIZE, GFP_KERNEL)?;
    let toc_data = psp_fw
        .sos_fw
        .data()
        .get(psp_fw.toc.offset..psp_fw.toc.offset + psp_fw.toc.size)
        .ok_or(EINVAL)?;

    copy_to_coherent(&staging, toc_data);

    let mut cmd = psp_cmd::PspGfxCmdResp::new(psp_cmd::GFX_CMD_ID_LOAD_TOC);
    cmd.set_load_toc(staging.dma_address(), psp_fw.toc.size as u32);

    let status = psp_cmd_submit(soc, ring, &mut cmd)?;
    if status != 0 {
        // Some PSP firmware versions return a non-zero status even on
        // success — the C driver only warns here (amdgpu_psp.c
        // psp_cmd_submit_buf), so do not fail the boot.
        pr_warn!("rox: LOAD_TOC returned status {:#x}, continuing\n", status);
    }

    let tmr_size = cmd.resp_tmr_size();
    pr_info!("rox: TOC loaded ({} bytes), TMR size: {} bytes\n", psp_fw.toc.size, tmr_size);

    Ok(())
}

pub(crate) fn psp_tmr_init(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    vram_size: u64,
    discovery: &DiscoveryInfo,
) -> Result {
    if psp_boot_time_tmr(discovery) && psp_autoload_supported(discovery) {
        pr_info!("rox: PSP boot-time TMR, skipping SETUP_TMR\n");
        return Ok(());
    }

    let tmr_size = PSP_TMR_SIZE;

    let fb_base = soc.rreg32(HwIp::Mmhub, 0, MMMC_VM_FB_LOCATION_BASE, 0)?;
    let vram_mc_base = ((fb_base & 0x00FF_FFFF) as u64) << 24;

    let fb_offset = soc.rreg32(HwIp::Mmhub, 0, MMMC_VM_FB_OFFSET, 0)?;
    let vram_phys_base = ((fb_offset & 0x00FF_FFFF) as u64) << 24;

    let tmr_offset = (vram_size - tmr_size) & !(PSP_TMR_ALIGNMENT - 1);
    let tmr_mc_addr = vram_mc_base + tmr_offset;
    let tmr_phys_addr = vram_phys_base + tmr_offset;

    pr_info!(
        "rox: TMR: {} bytes at MC {:#x}, phys {:#x}\n",
        tmr_size, tmr_mc_addr, tmr_phys_addr
    );

    let mut cmd = psp_cmd::PspGfxCmdResp::new(psp_cmd::GFX_CMD_ID_SETUP_TMR);
    cmd.set_setup_tmr(tmr_mc_addr, tmr_size as u32, tmr_phys_addr);

    let status = psp_cmd_submit(soc, ring, &mut cmd)?;
    if status != 0 {
        // See LOAD_TOC above: the C driver only warns on non-zero status.
        pr_warn!("rox: SETUP_TMR returned status {:#x}, continuing\n", status);
    }

    pr_info!("rox: PSP TMR setup complete\n");
    Ok(())
}

// PSP firmware types for LOAD_IP_FW (psp_gfx_fw_type from psp_gfx_if.h).
const GFX_FW_TYPE_RLC_G: u32 = 8;
const GFX_FW_TYPE_CP_MES: u32 = 33;
const GFX_FW_TYPE_MES_STACK: u32 = 34;
const GFX_FW_TYPE_CP_MES_KIQ: u32 = 81;
const GFX_FW_TYPE_MES_KIQ_STACK: u32 = 82;
const GFX_FW_TYPE_SMU: u32 = 18;
const GFX_FW_TYPE_RLC_RESTORE_LIST_GPM: u32 = 20;
const GFX_FW_TYPE_RLC_RESTORE_LIST_SRM: u32 = 21;
const GFX_FW_TYPE_RLC_RESTORE_LIST_CNTL: u32 = 22;
const GFX_FW_TYPE_RLC_IRAM: u32 = 26;
const GFX_FW_TYPE_RLC_DRAM: u32 = 48;
const GFX_FW_TYPE_IMU_I: u32 = 68;
const GFX_FW_TYPE_IMU_D: u32 = 69;
const GFX_FW_TYPE_SDMA_RS64: u32 = 71;
const GFX_FW_TYPE_REG_LIST: u32 = 67;
const GFX_FW_TYPE_RS64_PFP: u32 = 87;
const GFX_FW_TYPE_RS64_ME: u32 = 88;
const GFX_FW_TYPE_RS64_MEC: u32 = 89;
const GFX_FW_TYPE_RS64_PFP_P0_STACK: u32 = 90;
#[expect(dead_code)]
const GFX_FW_TYPE_RS64_PFP_P1_STACK: u32 = 91;
const GFX_FW_TYPE_RS64_ME_P0_STACK: u32 = 92;
#[expect(dead_code)]
const GFX_FW_TYPE_RS64_ME_P1_STACK: u32 = 93;
const GFX_FW_TYPE_RS64_MEC_P0_STACK: u32 = 94;
const GFX_FW_TYPE_RS64_MEC_P1_STACK: u32 = 95;
#[expect(dead_code)]
const GFX_FW_TYPE_RS64_MEC_P2_STACK: u32 = 96;
#[expect(dead_code)]
const GFX_FW_TYPE_RS64_MEC_P3_STACK: u32 = 97;

fn load_ip_fw_blob(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    staging: &Coherent<'_, [u8]>,
    data: &[u8],
    fw_type: u32,
    name: &str,
) -> Result {
    if data.is_empty() {
        return Ok(());
    }
    if data.len() > PSP_FW_BUF_SIZE {
        pr_err!("rox: firmware {} too large ({} bytes)\n", name, data.len());
        return Err(EINVAL);
    }
    copy_to_coherent(staging, data);
    let mut cmd = psp_cmd::PspGfxCmdResp::new(psp_cmd::GFX_CMD_ID_LOAD_IP_FW);
    cmd.set_load_ip_fw(staging.dma_address(), data.len() as u32, fw_type);
    let status = psp_cmd_submit(soc, ring, &mut cmd)?;
    if status != 0 {
        // The C driver only warns on a non-zero ucode load status on bare
        // metal (amdgpu_psp.c psp_cmd_submit_buf) — some PSP fw versions do
        // not clear the status field on success.
        pr_warn!(
            "rox: LOAD_IP_FW {} (type {}) returned status {:#x}, continuing\n",
            name, fw_type, status
        );
    }
    pr_info!("rox: loaded {} ({} bytes, type {})\n", name, data.len(), fw_type);
    Ok(())
}

fn fw_slice(data: &[u8], offset: usize, size: usize) -> Result<&[u8]> {
    data.get(offset..offset + size).ok_or(EINVAL)
}

fn load_smu_fw(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    staging: &Coherent<'_, [u8]>,
    dev: &Device<Bound>,
    discovery: &DiscoveryInfo,
) -> Result {
    let mp1 = discovery.find(HwIp::Mp1, 0).ok_or(ENODEV)?;
    let name = CString::try_from_fmt(fmt!(
        "amdgpu/smu_{}_{}_{}.bin",
        mp1.version.major, mp1.version.minor, mp1.version.revision
    ))?;
    let fw = Firmware::request(&name, dev.as_ref())?;
    let data = fw.data();
    // smc_firmware_header_v1_0: common header, ucode at array_offset with ucode_size
    let ucode_offset = read_u32_le(data, 0x18)? as usize;
    let ucode_size = read_u32_le(data, 0x14)? as usize;
    let ucode = fw_slice(data, ucode_offset, ucode_size)?;
    load_ip_fw_blob(soc, ring, staging, ucode, GFX_FW_TYPE_SMU, "SMU")
}

fn load_sdma_fw(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    staging: &Coherent<'_, [u8]>,
    dev: &Device<Bound>,
    sdma_ver: &IpVersion,
) -> Result {
    let name = CString::try_from_fmt(fmt!(
        "amdgpu/sdma_{}_{}_{}.bin",
        sdma_ver.major, sdma_ver.minor, sdma_ver.revision
    ))?;
    let fw = Firmware::request(&name, dev.as_ref())?;
    let data = fw.data();
    // sdma_firmware_header_v3_0: common(0x20) + feature(0x20) + offset(0x24) + size(0x28)
    let ucode_offset = read_u32_le(data, 0x18)? as usize;
    let ucode_size = read_u32_le(data, 0x28)? as usize;
    let ucode = fw_slice(data, ucode_offset, ucode_size)?;
    load_ip_fw_blob(soc, ring, staging, ucode, GFX_FW_TYPE_SDMA_RS64, "SDMA_RS64")
}

fn load_cp_rs64_fw(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    staging: &Coherent<'_, [u8]>,
    dev: &Device<Bound>,
    gc_ver: &IpVersion,
    suffix: &str,
    ucode_type: u32,
    stacks: &[(u32, &str)],
    ucode_name: &str,
) -> Result {
    let name = CString::try_from_fmt(fmt!(
        "amdgpu/gc_{}_{}_{}{}.bin",
        gc_ver.major, gc_ver.minor, gc_ver.revision, suffix
    ))?;
    let fw = Firmware::request(&name, dev.as_ref())?;
    let data = fw.data();
    let ucode_offset = read_u32_le(data, 0x18)? as usize;
    let ucode_size = read_u32_le(data, 0x24)? as usize;
    let data_offset = read_u32_le(data, 0x30)? as usize;
    let data_size = read_u32_le(data, 0x2C)? as usize;

    let ucode = fw_slice(data, ucode_offset, ucode_size)?;
    load_ip_fw_blob(soc, ring, staging, ucode, ucode_type, ucode_name)?;

    let stack = fw_slice(data, data_offset, data_size)?;
    for &(stack_type, stack_name) in stacks {
        load_ip_fw_blob(soc, ring, staging, stack, stack_type, stack_name)?;
    }
    Ok(())
}

fn load_imu_fw(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    staging: &Coherent<'_, [u8]>,
    dev: &Device<Bound>,
    gc_ver: &IpVersion,
) -> Result {
    let name = CString::try_from_fmt(fmt!(
        "amdgpu/gc_{}_{}_{}_imu.bin",
        gc_ver.major, gc_ver.minor, gc_ver.revision
    ))?;
    let fw = Firmware::request(&name, dev.as_ref())?;
    let data = fw.data();
    // imu_firmware_header_v1_0: common(0x20) + iram_size(0x20) + iram_offset(0x24)
    //                           + dram_size(0x28) + dram_offset(0x2C)
    let array_offset = read_u32_le(data, 0x18)? as usize;
    let iram_size = read_u32_le(data, 0x20)? as usize;
    let dram_size = read_u32_le(data, 0x28)? as usize;

    let iram = fw_slice(data, array_offset, iram_size)?;
    load_ip_fw_blob(soc, ring, staging, iram, GFX_FW_TYPE_IMU_I, "IMU_I")?;

    let dram = fw_slice(data, array_offset + iram_size, dram_size)?;
    load_ip_fw_blob(soc, ring, staging, dram, GFX_FW_TYPE_IMU_D, "IMU_D")
}

fn load_mes_fw(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    staging: &Coherent<'_, [u8]>,
    dev: &Device<Bound>,
    gc_ver: &IpVersion,
    suffix: &str,
    ucode_type: u32,
    data_type: u32,
    ucode_name: &str,
    data_name: &str,
) -> Result {
    let name = CString::try_from_fmt(fmt!(
        "amdgpu/gc_{}_{}_{}{}.bin",
        gc_ver.major, gc_ver.minor, gc_ver.revision, suffix
    ))?;
    let fw = Firmware::request(&name, dev.as_ref())?;
    let data = fw.data();
    // mes_firmware_header_v1_0: common(0x20) + mes fields
    // mes_ucode_size_bytes at 0x24, mes_ucode_offset_bytes at 0x28
    // mes_ucode_data_size_bytes at 0x30, mes_ucode_data_offset_bytes at 0x34
    let ucode_size = read_u32_le(data, 0x24)? as usize;
    let ucode_offset = read_u32_le(data, 0x28)? as usize;
    let data_size = read_u32_le(data, 0x30)? as usize;
    let data_offset = read_u32_le(data, 0x34)? as usize;

    let ucode = fw_slice(data, ucode_offset, ucode_size)?;
    load_ip_fw_blob(soc, ring, staging, ucode, ucode_type, ucode_name)?;

    let ddata = fw_slice(data, data_offset, data_size)?;
    load_ip_fw_blob(soc, ring, staging, ddata, data_type, data_name)
}

fn load_rlc_fw(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    staging: &Coherent<'_, [u8]>,
    dev: &Device<Bound>,
    gc_ver: &IpVersion,
) -> Result {
    let name = CString::try_from_fmt(fmt!(
        "amdgpu/gc_{}_{}_{}_rlc.bin",
        gc_ver.major, gc_ver.minor, gc_ver.revision
    ))?;
    let fw = Firmware::request(&name, dev.as_ref())?;
    let data = fw.data();

    let hdr_major = read_u16_le(data, 0x08)?;
    let hdr_minor = read_u16_le(data, 0x0A)?;

    if hdr_major < 2 {
        pr_err!("rox: unsupported RLC header version {}.{}\n", hdr_major, hdr_minor);
        return Err(EINVAL);
    }

    // rlc_firmware_header_v2_0: common(0x20) + 18 u32 fields = 0x68 bytes
    // rlc_firmware_header_v2_1: v2_0(0x68) + direct_len(4) + 3*(ver,feat,size,off) = 0x9C
    // rlc_firmware_header_v2_2: v2_1(0x9C) + iram(size,off) + dram(size,off) = 0xAC
    if hdr_minor >= 1 && data.len() >= 0x9C {
        let cntl_size = read_u32_le(data, 0x74)? as usize;
        let cntl_offset = read_u32_le(data, 0x78)? as usize;
        if cntl_size > 0 {
            let cntl = fw_slice(data, cntl_offset, cntl_size)?;
            load_ip_fw_blob(soc, ring, staging, cntl, GFX_FW_TYPE_RLC_RESTORE_LIST_CNTL, "RLC_CNTL")?;
        }
        let gpm_size = read_u32_le(data, 0x84)? as usize;
        let gpm_offset = read_u32_le(data, 0x88)? as usize;
        if gpm_size > 0 {
            let gpm = fw_slice(data, gpm_offset, gpm_size)?;
            load_ip_fw_blob(soc, ring, staging, gpm, GFX_FW_TYPE_RLC_RESTORE_LIST_GPM, "RLC_GPM")?;
        }
        let srm_size = read_u32_le(data, 0x94)? as usize;
        let srm_offset = read_u32_le(data, 0x98)? as usize;
        if srm_size > 0 {
            let srm = fw_slice(data, srm_offset, srm_size)?;
            load_ip_fw_blob(soc, ring, staging, srm, GFX_FW_TYPE_RLC_RESTORE_LIST_SRM, "RLC_SRM")?;
        }
    }

    if hdr_minor >= 2 && data.len() >= 0xAC {
        let iram_size = read_u32_le(data, 0x9C)? as usize;
        let iram_offset = read_u32_le(data, 0xA0)? as usize;
        if iram_size > 0 {
            let iram = fw_slice(data, iram_offset, iram_size)?;
            load_ip_fw_blob(soc, ring, staging, iram, GFX_FW_TYPE_RLC_IRAM, "RLC_IRAM")?;
        }
        let dram_size = read_u32_le(data, 0xA4)? as usize;
        let dram_offset = read_u32_le(data, 0xA8)? as usize;
        if dram_size > 0 {
            let dram = fw_slice(data, dram_offset, dram_size)?;
            load_ip_fw_blob(soc, ring, staging, dram, GFX_FW_TYPE_RLC_DRAM, "RLC_DRAM")?;
        }
    }

    // Main RLC_G microcode (always loaded last, triggers AUTOLOAD_RLC after)
    let rlc_offset = read_u32_le(data, 0x18)? as usize;
    let rlc_size = read_u32_le(data, 0x14)? as usize;
    let rlc = fw_slice(data, rlc_offset, rlc_size)?;
    load_ip_fw_blob(soc, ring, staging, rlc, GFX_FW_TYPE_RLC_G, "RLC_G")
}

pub(crate) fn psp_load_ip_firmware(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    dev: &Device<Bound>,
    psp_fw: &PspFirmware,
    discovery: &DiscoveryInfo,
) -> Result {
    let gc = discovery.find(HwIp::Gc, 0).ok_or(ENODEV)?;
    let gc_ver = &gc.version;
    let sdma = discovery.find(HwIp::Sdma0, 0).ok_or(ENODEV)?;
    let sdma_ver = &sdma.version;

    let staging = Coherent::zeroed_slice(dev, PSP_FW_BUF_SIZE, GFP_KERNEL)?;

    pr_info!(
        "rox: loading IP firmware for GC {}.{}.{}, SDMA {}.{}.{}\n",
        gc_ver.major, gc_ver.minor, gc_ver.revision,
        sdma_ver.major, sdma_ver.minor, sdma_ver.revision
    );

    // SMU firmware loaded first (before main loop in C driver).
    if psp_autoload_supported(discovery) {
        load_smu_fw(soc, ring, &staging, dev, discovery)?;
    }

    // Load in ucode_id index order to match the C driver.
    load_sdma_fw(soc, ring, &staging, dev, sdma_ver)?;

    // PFP: ucode + P0 stack only (C driver PSP path only loads P0).
    load_cp_rs64_fw(
        soc, ring, &staging, dev, gc_ver, "_pfp",
        GFX_FW_TYPE_RS64_PFP, &[
            (GFX_FW_TYPE_RS64_PFP_P0_STACK, "RS64_PFP_P0_STACK"),
        ],
        "RS64_PFP",
    )?;
    // ME: ucode + P0 stack only (C driver PSP path only loads P0).
    load_cp_rs64_fw(
        soc, ring, &staging, dev, gc_ver, "_me",
        GFX_FW_TYPE_RS64_ME, &[
            (GFX_FW_TYPE_RS64_ME_P0_STACK, "RS64_ME_P0_STACK"),
        ],
        "RS64_ME",
    )?;
    // MEC: ucode + P0/P1 stacks (C driver PSP path loads P0+P1 only).
    load_cp_rs64_fw(
        soc, ring, &staging, dev, gc_ver, "_mec",
        GFX_FW_TYPE_RS64_MEC, &[
            (GFX_FW_TYPE_RS64_MEC_P0_STACK, "RS64_MEC_P0_STACK"),
            (GFX_FW_TYPE_RS64_MEC_P1_STACK, "RS64_MEC_P1_STACK"),
        ],
        "RS64_MEC",
    )?;

    // MES firmware (pipe 0 = SCHED, pipe 1 = KIQ).
    load_mes_fw(
        soc, ring, &staging, dev, gc_ver, "_mes",
        GFX_FW_TYPE_CP_MES, GFX_FW_TYPE_MES_STACK,
        "CP_MES", "MES_STACK",
    )?;
    load_mes_fw(
        soc, ring, &staging, dev, gc_ver, "_mes1",
        GFX_FW_TYPE_CP_MES_KIQ, GFX_FW_TYPE_MES_KIQ_STACK,
        "CP_MES_KIQ", "MES_KIQ_STACK",
    )?;

    // IMU firmware (loaded before RLC in ucode_id order).
    load_imu_fw(soc, ring, &staging, dev, gc_ver)?;

    // RLC firmware (sub-sections + main RLC_G).
    load_rlc_fw(soc, ring, &staging, dev, gc_ver)?;

    // Trigger RLC autoload after RLC_G is loaded.
    if psp_autoload_supported(discovery) {
        pr_info!("rox: sending AUTOLOAD_RLC\n");
        let mut cmd = psp_cmd::PspGfxCmdResp::new(psp_cmd::GFX_CMD_ID_AUTOLOAD_RLC);
        let status = psp_cmd_submit(soc, ring, &mut cmd)?;
        if status != 0 {
            // See LOAD_IP_FW above: warn-only on bare metal, like the C driver.
            pr_warn!("rox: AUTOLOAD_RLC returned status {:#x}, continuing\n", status);
        }
        pr_info!("rox: AUTOLOAD_RLC complete\n");
    }

    // Load the RL (register list) if the SOS binary carries one
    // (mirrors psp_rl_load, which runs after the IP firmware loop).
    if psp_fw.rl.size > 0 {
        let rl_data = psp_fw
            .sos_fw
            .data()
            .get(psp_fw.rl.offset..psp_fw.rl.offset + psp_fw.rl.size)
            .ok_or(EINVAL)?;
        load_ip_fw_blob(soc, ring, &staging, rl_data, GFX_FW_TYPE_REG_LIST, "REG_LIST")?;
    }

    Ok(())
}

// SMU message interface registers (HwIp::Mp1, base_idx=1).
const SMU_MSG_REG: u32 = 0x0082; // MP1_SMN_C2PMSG_66
const SMU_ARG_REG: u32 = 0x0092; // MP1_SMN_C2PMSG_82
const SMU_RESP_REG: u32 = 0x009a; // MP1_SMN_C2PMSG_90

// The C driver uses adev->usec_timeout * 20 for SMU messages
// (smu_v14_0_0_ppt ctl->default_timeout) = 2 seconds.
const SMU_TIMEOUT_US: u32 = 2_000_000;

const PPSMC_MSG_SET_ALLOWED_FEATURE_MASK_LOW: u32 = 0x04;
const PPSMC_MSG_SET_ALLOWED_FEATURE_MASK_HIGH: u32 = 0x05;
const PPSMC_MSG_ENABLE_ALL_SMU_FEATURES: u32 = 0x06;
const PPSMC_MSG_DISALLOW_GFX_OFF: u32 = 0x29;

fn smu_send_msg(
    soc: &soc15::SocAccessor<'_>,
    msg: u32,
    param: u32,
) -> Result<u32> {
    soc.wreg32(HwIp::Mp1, 0, SMU_RESP_REG, 1, 0)?;
    soc.wreg32(HwIp::Mp1, 0, SMU_ARG_REG, 1, param)?;
    soc.wreg32(HwIp::Mp1, 0, SMU_MSG_REG, 1, msg)?;

    for _ in 0..SMU_TIMEOUT_US {
        let resp = soc.rreg32(HwIp::Mp1, 0, SMU_RESP_REG, 1)?;
        if resp != 0 {
            return Ok(resp);
        }
        fsleep(Delta::from_micros(1));
    }
    pr_err!("rox: SMU message {:#x} timeout\n", msg);
    Err(ETIMEDOUT)
}

pub(crate) fn smu_disable_gfxoff(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    // Enable all SMU features (including GFX DPM clocks).
    // The autoload can't complete until SMU enables GFX clocks.
    // NOTE: the C driver sends the allowed-feature mask HIGH first, then LOW
    // (smu_v14_0_set_allowed_mask) with a pptable-derived mask; rox has no
    // pptable support so it uses an all-ones mask. DisallowGfxOff is also
    // rox-specific: the C driver manages gfxoff dynamically, but rox polls
    // MMIO registers throughout and must keep the GFX block powered.
    smu_send_msg(soc, PPSMC_MSG_SET_ALLOWED_FEATURE_MASK_HIGH, 0xFFFF_FFFF)?;
    smu_send_msg(soc, PPSMC_MSG_SET_ALLOWED_FEATURE_MASK_LOW, 0xFFFF_FFFF)?;
    let resp = smu_send_msg(soc, PPSMC_MSG_ENABLE_ALL_SMU_FEATURES, 0)?;
    if resp != 1 {
        pr_err!("rox: EnableAllSmuFeatures failed (resp={:#x})\n", resp);
        return Err(EIO);
    }
    pr_info!("rox: SMU features enabled\n");

    let resp = smu_send_msg(soc, PPSMC_MSG_DISALLOW_GFX_OFF, 0)?;
    if resp != 1 {
        pr_err!("rox: DisallowGfxOff failed (resp={:#x})\n", resp);
        return Err(EIO);
    }
    pr_info!("rox: GFXOFF disabled via SMU\n");
    Ok(())
}

fn log_components(fw: &PspFirmware, ver: &IpVersion) {
    let components: &[(&str, &FwComponent)] = &[
        ("SOS", &fw.sos),
        ("SYS_DRV", &fw.sys_drv),
        ("KDB", &fw.kdb),
        ("SPL", &fw.spl),
        ("SOC_DRV", &fw.soc_drv),
        ("INTF_DRV", &fw.intf_drv),
        ("DBG_DRV", &fw.dbg_drv),
        ("RAS_DRV", &fw.ras_drv),
        ("IPKEYMGR_DRV", &fw.ipkeymgr_drv),
        ("TOC", &fw.toc),
        ("RL", &fw.rl),
    ];

    pr_info!(
        "rox: PSP {}.{}.{} firmware components:\n",
        ver.major,
        ver.minor,
        ver.revision
    );

    for &(name, comp) in components {
        if comp.size > 0 {
            pr_info!(
                "rox:   {}: version {:#x}, offset {:#x}, size {} bytes\n",
                name,
                comp.fw_version,
                comp.offset,
                comp.size
            );
        }
    }
}
