// SPDX-License-Identifier: GPL-2.0

// PSP ring buffer frame and command/response structures.
// Mirrors psp_gfx_if.h from amdgpu.

pub(crate) const PSP_RING_SIZE: usize = 0x1000;
pub(crate) const PSP_CMD_BUFFER_SIZE: usize = 0x1000;
pub(crate) const PSP_FENCE_BUFFER_SIZE: usize = 0x1000;

#[allow(unused)]
pub(crate) const PSP_GFX_CMD_BUF_VERSION: u32 = 1;

// Ring buffer frame: 64 bytes, matches struct psp_gfx_rb_frame.
#[repr(C)]
pub(crate) struct PspGfxRbFrame {
    pub(crate) cmd_buf_addr_lo: u32,
    pub(crate) cmd_buf_addr_hi: u32,
    pub(crate) cmd_buf_size: u32,
    pub(crate) fence_addr_lo: u32,
    pub(crate) fence_addr_hi: u32,
    pub(crate) fence_value: u32,
    pub(crate) sid_lo: u32,
    pub(crate) sid_hi: u32,
    pub(crate) vmid: u8,
    pub(crate) frame_type: u8,
    pub(crate) _reserved1: [u8; 2],
    pub(crate) _reserved2: [u32; 7],
}

const _: () = assert!(core::mem::size_of::<PspGfxRbFrame>() == 64);

// Command/response buffer: 1024 bytes, matches struct psp_gfx_cmd_resp.
// We use a flat byte array for the command union + response + padding since
// we only need to set a few header fields and the cmd-specific payload.
#[repr(C)]
pub(crate) struct PspGfxCmdResp {
    pub(crate) buf_size: u32,
    pub(crate) buf_version: u32,
    pub(crate) cmd_id: u32,
    pub(crate) resp_buf_addr_lo: u32,
    pub(crate) resp_buf_addr_hi: u32,
    pub(crate) resp_offset: u32,
    pub(crate) resp_buf_size: u32,
    // cmd union + reserved + resp: remaining 996 bytes
    pub(crate) payload: [u8; 1024 - 28],
}

const _: () = assert!(core::mem::size_of::<PspGfxCmdResp>() == 1024);

#[allow(unused)]
impl PspGfxCmdResp {
    pub(crate) fn new(cmd_id: u32) -> Self {
        let mut cmd = Self {
            buf_size: 1024,
            buf_version: PSP_GFX_CMD_BUF_VERSION,
            cmd_id,
            resp_buf_addr_lo: 0,
            resp_buf_addr_hi: 0,
            resp_offset: 0,
            resp_buf_size: 0,
            payload: [0u8; 1024 - 28],
        };
        // Zero-init is already done by the array initializer, but be explicit
        cmd.payload.fill(0);
        cmd
    }

    fn set_payload_u32(&mut self, offset: usize, val: u32) {
        self.payload[offset..offset + 4].copy_from_slice(&val.to_le_bytes());
    }

    fn get_payload_u32(&self, offset: usize) -> u32 {
        u32::from_le_bytes([
            self.payload[offset],
            self.payload[offset + 1],
            self.payload[offset + 2],
            self.payload[offset + 3],
        ])
    }

    // Response status is at offset 864 in the full struct = offset 864 - 28 = 836 in payload.
    pub(crate) fn resp_status(&self) -> u32 {
        self.get_payload_u32(836)
    }

    // TMR size from LOAD_TOC response: psp_gfx_resp offset +16 = full struct 880 = payload 852.
    pub(crate) fn resp_tmr_size(&self) -> u32 {
        self.get_payload_u32(852)
    }

    // Payload fields for GFX_CMD_ID_LOAD_TOC (0x20).
    pub(crate) fn set_load_toc(&mut self, addr: u64, size: u32) {
        self.set_payload_u32(0, addr as u32);
        self.set_payload_u32(4, (addr >> 32) as u32);
        self.set_payload_u32(8, size);
    }

    // Payload fields for GFX_CMD_ID_SETUP_TMR (0x05).
    pub(crate) fn set_setup_tmr(&mut self, buf_addr: u64, buf_size: u32, sys_addr: u64) {
        self.set_payload_u32(0, buf_addr as u32);
        self.set_payload_u32(4, (buf_addr >> 32) as u32);
        self.set_payload_u32(8, buf_size);
        // bit 1 = virt_phy_addr: both virtual and physical addresses provided
        self.set_payload_u32(12, 0x2);
        self.set_payload_u32(16, sys_addr as u32);
        self.set_payload_u32(20, (sys_addr >> 32) as u32);
    }

    // Payload fields for GFX_CMD_ID_LOAD_IP_FW (0x06).
    pub(crate) fn set_load_ip_fw(&mut self, addr: u64, size: u32, fw_type: u32) {
        self.set_payload_u32(0, addr as u32);
        self.set_payload_u32(4, (addr >> 32) as u32);
        self.set_payload_u32(8, size);
        self.set_payload_u32(12, fw_type);
    }
}

// Command IDs (from enum psp_gfx_cmd_id)
#[allow(unused)]
pub(crate) const GFX_CMD_ID_LOAD_TA: u32 = 0x01;
#[allow(unused)]
pub(crate) const GFX_CMD_ID_UNLOAD_TA: u32 = 0x02;
#[allow(unused)]
pub(crate) const GFX_CMD_ID_INVOKE_CMD: u32 = 0x03;
#[allow(unused)]
pub(crate) const GFX_CMD_ID_LOAD_ASD: u32 = 0x04;
#[allow(unused)]
pub(crate) const GFX_CMD_ID_SETUP_TMR: u32 = 0x05;
#[allow(unused)]
pub(crate) const GFX_CMD_ID_LOAD_IP_FW: u32 = 0x06;
#[allow(unused)]
pub(crate) const GFX_CMD_ID_DESTROY_TMR: u32 = 0x07;
#[allow(unused)]
pub(crate) const GFX_CMD_ID_LOAD_TOC: u32 = 0x20;
#[allow(unused)]
pub(crate) const GFX_CMD_ID_AUTOLOAD_RLC: u32 = 0x21;

// Ring type (from enum psp_ring_type)
pub(crate) const PSP_RING_TYPE_KM: u32 = 2;

// TOS mailbox flags
pub(crate) const MBOX_TOS_READY_FLAG: u32 = 0x8000_0000;
pub(crate) const MBOX_TOS_READY_MASK: u32 = 0x8000_FFFF;
pub(crate) const MBOX_TOS_RESP_FLAG: u32 = 0x8000_0000;
pub(crate) const MBOX_TOS_RESP_MASK: u32 = 0x8000_FFFF;

// Number of frames in the ring buffer
#[allow(unused)]
pub(crate) const PSP_RING_NUM_FRAMES: usize = PSP_RING_SIZE / core::mem::size_of::<PspGfxRbFrame>();
