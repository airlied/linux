// SPDX-License-Identifier: GPL-2.0

use kernel::device::Device;
use kernel::firmware::Firmware;
use kernel::prelude::*;
use kernel::str::CString;

use crate::discovery::{DiscoveryInfo, HwIp, IpVersion};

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
