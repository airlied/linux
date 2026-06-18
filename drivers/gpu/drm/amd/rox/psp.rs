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

#[allow(unused)]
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

#[allow(unused)]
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

#[allow(unused)]
pub(crate) fn psp_cmd_submit(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut PspRing<'_>,
    cmd: &psp_cmd::PspGfxCmdResp,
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

    // Read response status from the command buffer
    // SAFETY: PSP has finished writing; we read the response after fence completion.
    let resp_status = unsafe {
        let resp = ring.cmd_buf.as_ptr().cast::<psp_cmd::PspGfxCmdResp>();
        (*resp).resp_status()
    };

    Ok(resp_status)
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
