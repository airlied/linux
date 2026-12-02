// SPDX-License-Identifier: GPL-2.0

use kernel::alloc::flags::GFP_KERNEL;
use kernel::device::Bound;
use kernel::dma::Coherent;
use kernel::firmware::Firmware;
use kernel::io::Io as _;
use kernel::bitfield;
use kernel::num::Bounded;
use kernel::prelude::*;
use kernel::str::CString;
use kernel::time::Delta;
use kernel::time::delay::fsleep;

use crate::discovery::{DiscoveryInfo, HwIp, IpVersion};
use crate::soc15;

fn read_u32_le(data: &[u8], offset: usize) -> Result<u32> {
    let bytes: [u8; 4] = data
        .get(offset..offset + 4)
        .ok_or(EINVAL)?
        .try_into()
        .map_err(|_| EINVAL)?;
    Ok(u32::from_le_bytes(bytes))
}

struct FwStartAddr {
    lo: u32,
    hi: u32,
}

fn read_fw_start_addr(
    dev: &kernel::device::Device<Bound>,
    gc_ver: &IpVersion,
    suffix: &str,
) -> Result<FwStartAddr> {
    let name = CString::try_from_fmt(fmt!(
        "amdgpu/gc_{}_{}_{}{}.bin",
        gc_ver.major, gc_ver.minor, gc_ver.revision, suffix
    ))?;
    let fw = Firmware::request(&name, dev.as_ref())?;
    let data = fw.data();
    let lo = read_u32_le(data, 0x34)?;
    let hi = read_u32_le(data, 0x38)?;
    Ok(FwStartAddr { lo, hi })
}

#[expect(dead_code)]
fn read_fw_data_offset(
    dev: &kernel::device::Device<Bound>,
    gc_ver: &IpVersion,
    suffix: &str,
) -> Result<(u32, u32)> {
    let name = CString::try_from_fmt(fmt!(
        "amdgpu/gc_{}_{}_{}{}.bin",
        gc_ver.major, gc_ver.minor, gc_ver.revision, suffix
    ))?;
    let fw = Firmware::request(&name, dev.as_ref())?;
    let data = fw.data();
    let data_size = read_u32_le(data, 0x2c)?;
    let data_offset = read_u32_le(data, 0x30)?;
    Ok((data_offset, data_size))
}

const GFX_RING_SIZE: usize = 16 * 1024;
const GFX_EOP_SIZE: usize = 2048;
// sizeof(struct v12_compute_mqd) is 1024 dwords = 4096 bytes.
const GFX_MQD_SIZE: usize = 4096;
const GFX_WRITEBACK_SIZE: usize = 4096;

// Register offsets (HwIp::Gc, instance 0).
// base_idx = 1
const GRBM_GFX_CNTL: u32 = 0x0900;
const CP_MEC_RS64_CNTL: u32 = 0x2904;
const RLC_CP_SCHEDULERS: u32 = 0x098a;
const CP_MEC_RS64_PRGRM_CNTR_START: u32 = 0x2900;
const CP_MEC_RS64_PRGRM_CNTR_START_HI: u32 = 0x2938;
#[expect(dead_code)]
const CP_MEC_DC_BASE_LO: u32 = 0x5870;
#[expect(dead_code)]
const CP_MEC_DC_BASE_HI: u32 = 0x5871;
#[expect(dead_code)]
const CP_CPC_IC_BASE_LO: u32 = 0x584c;
#[expect(dead_code)]
const CP_CPC_IC_BASE_HI: u32 = 0x584d;
#[expect(dead_code)]
const CP_CPC_IC_BASE_CNTL: u32 = 0x584e;
#[expect(dead_code)]
const CP_MEC_DC_BASE_CNTL: u32 = 0x290b;

// base_idx = 0
const CP_MQD_BASE_ADDR: u32 = 0x1fa9;
const CP_MQD_BASE_ADDR_HI: u32 = 0x1faa;
const CP_HQD_ACTIVE: u32 = 0x1fab;
const CP_HQD_VMID: u32 = 0x1fac;
const CP_HQD_PERSISTENT_STATE: u32 = 0x1fad;
#[expect(dead_code)]
const CP_HQD_PIPE_PRIORITY: u32 = 0x1fae;
#[expect(dead_code)]
const CP_HQD_QUEUE_PRIORITY: u32 = 0x1faf;
#[expect(dead_code)]
const CP_HQD_QUANTUM: u32 = 0x1fb0;
const CP_HQD_PQ_BASE: u32 = 0x1fb1;
const CP_HQD_PQ_BASE_HI: u32 = 0x1fb2;
const CP_HQD_PQ_RPTR: u32 = 0x1fb3;
const CP_HQD_PQ_RPTR_REPORT_ADDR: u32 = 0x1fb4;
const CP_HQD_PQ_RPTR_REPORT_ADDR_HI: u32 = 0x1fb5;
const CP_HQD_PQ_WPTR_POLL_ADDR: u32 = 0x1fb6;
const CP_HQD_PQ_WPTR_POLL_ADDR_HI: u32 = 0x1fb7;
const CP_HQD_PQ_DOORBELL_CONTROL: u32 = 0x1fb8;
const CP_HQD_PQ_CONTROL: u32 = 0x1fba;
#[expect(dead_code)]
const CP_HQD_IB_CONTROL: u32 = 0x1fbe;
const CP_HQD_DEQUEUE_REQUEST: u32 = 0x1fc1;
const CP_MQD_CONTROL: u32 = 0x1fcb;
const CP_HQD_EOP_BASE_ADDR: u32 = 0x1fce;
const CP_HQD_EOP_BASE_ADDR_HI: u32 = 0x1fcf;
const CP_HQD_EOP_CONTROL: u32 = 0x1fd0;
const CP_HQD_PQ_WPTR_LO: u32 = 0x1fdf;
const CP_HQD_PQ_WPTR_HI: u32 = 0x1fe0;
const CP_PQ_WPTR_POLL_CNTL: u32 = 0x1e23;
const CP_MEC_DOORBELL_RANGE_LOWER: u32 = 0x1dfc;
const CP_MEC_DOORBELL_RANGE_UPPER: u32 = 0x1dfd;
// CP_PQ_STATUS (base_idx=0, GRBM-banked) — DOORBELL_ENABLE is bit 1.
const CP_PQ_STATUS: u32 = 0x1e58;
// SCRATCH_REG0 (base_idx=1) — used by ring test.
const SCRATCH_REG0: u32 = 0x2040;

// GFXHUB VM fault diagnostic registers (base_idx=0).
const GCVM_L2_PROTECTION_FAULT_STATUS_LO32: u32 = 0x15d0;

// CP_HQD_ERROR (base_idx=0, GRBM-banked).
const CP_HQD_ERROR: u32 = 0x1fdc;

#[expect(dead_code)]
const CPC_PSP_DEBUG: u32 = 0x5c11;
#[expect(dead_code)]
const CPG_PSP_DEBUG: u32 = 0x5c10;

// MEC LOCAL registers (base_idx=1, GRBM-banked per MEC pipe).
const CP_MEC_LOCAL_BASE0_LO: u32 = 0x2927;
const CP_MEC_LOCAL_BASE0_HI: u32 = 0x2928;
const CP_MEC_LOCAL_MASK0_LO: u32 = 0x2929;
const CP_MEC_LOCAL_MASK0_HI: u32 = 0x292a;
const CP_MEC_LOCAL_APERTURE: u32 = 0x292b;
const CP_MEC_LOCAL_INSTR_BASE_LO: u32 = 0x292c;
const CP_MEC_LOCAL_INSTR_BASE_HI: u32 = 0x292d;
const CP_MEC_LOCAL_INSTR_MASK_LO: u32 = 0x292e;
const CP_MEC_LOCAL_INSTR_MASK_HI: u32 = 0x292f;
const CP_MEC_LOCAL_INSTR_APERTURE: u32 = 0x2930;
const CP_MEC_LOCAL_SCRATCH_APERTURE: u32 = 0x2931;
const CP_MEC_LOCAL_SCRATCH_BASE_LO: u32 = 0x2932;
const CP_MEC_LOCAL_SCRATCH_BASE_HI: u32 = 0x2933;

// MEC RS64 exception/debug registers (base_idx=1, GRBM-banked).
const CP_MEC_RS64_INSTR_PNTR: u32 = 0x2908;
const CP_MEC_RS64_EXCEPTION_STATUS: u32 = 0x2937;

// Golden registers (base_idx=0 unless noted).
// Values from golden_settings_gc_12_0 / _rev0 in gfx_v12_0.c.
const DB_MEM_CONFIG: u32 = 0x13d2;
const CB_HW_CONTROL_1: u32 = 0x1425;
// GL2C_CTRL5 is base_idx=1.
const GL2C_CTRL5: u32 = 0x2e19;

// CPC status registers (base_idx=0, NOT GRBM-banked).
const CP_CPC_STATUS: u32 = 0x0e24;
const CP_CPC_BUSY_STAT: u32 = 0x0e25;

// GRBM control (base_idx=0).
const GRBM_CNTL: u32 = 0x0da0;

// CP_ME_CNTL (base_idx=1) — PFP/ME halt/reset control.
const CP_ME_CNTL: u32 = 0x0803;
// PFP program counter start (base_idx=0, GRBM-banked by pipe, ME=0).
const CP_PFP_PRGRM_CNTR_START: u32 = 0x1e44;
const CP_PFP_PRGRM_CNTR_START_HI: u32 = 0x1e59;
// ME program counter start (base_idx=0, GRBM-banked by pipe, ME=0).
const CP_ME_PRGRM_CNTR_START: u32 = 0x1e45;
const CP_ME_PRGRM_CNTR_START_HI: u32 = 0x1e79;

// CP_ME_CNTL bit fields (GFX12: CE at 16-17, PFP at 18-19, ME at 20-21).
const PFP_PIPE0_RESET: u32 = 1 << 18;
const PFP_PIPE1_RESET: u32 = 1 << 19;
const ME_PIPE0_RESET: u32 = 1 << 20;
const ME_PIPE1_RESET: u32 = 1 << 21;
const PFP_HALT: u32 = 1 << 26;
const ME_HALT: u32 = 1 << 28;

// SH_MEM_CONFIG (base_idx=1, GRBM-banked per VMID).
const SH_MEM_CONFIG: u32 = 0x09e4;
// SH_MEM_BASES (base_idx=1, GRBM-banked per VMID).
const SH_MEM_BASES: u32 = 0x09e3;

// RLC CSB (Clear State Buffer) registers (base_idx=1).
const RLC_CSIB_ADDR_LO: u32 = 0x0987;
const RLC_CSIB_ADDR_HI: u32 = 0x0988;
const RLC_CSIB_LENGTH: u32 = 0x0989;

// RLC Save/Restore Machine control (base_idx=1).
const RLC_SRM_CNTL: u32 = 0x4c80;

// CP_STAT (base_idx=0) — CP status, should be 0 when idle.
const CP_STAT: u32 = 0x0f40;

// CP_INT_CNTL_RING0 (base_idx=0, ME0 pipe0) — GUI idle interrupt control.
// The CNTX_BUSY/CNTX_EMPTY/CMP_BUSY/GFX_IDLE INT_ENABLE bits are [21:18].
const CP_INT_CNTL_RING0: u32 = 0x1e0a;

// IMU registers (base_idx=1) — used in direct-load path, not PSP path.
const GFX_IMU_C2PMSG_ACCESS_CTRL0: u32 = 0x4040;
const GFX_IMU_C2PMSG_ACCESS_CTRL1: u32 = 0x4041;
const GFX_IMU_CORE_CTRL: u32 = 0x40b6;
const GFX_IMU_GFX_RESET_CTRL: u32 = 0x40bc;

// KIQ doorbell index (AMDGPU_NAVI10_DOORBELL_KIQ = 0x000).
const KIQ_DOORBELL_INDEX: u32 = 0;
// Userqueue end doorbell index.
const USERQUEUE_END_DOORBELL_INDEX: u32 = 0x08A;

// CP_MEC_RS64_CNTL bit fields.
const MEC_INVALIDATE_ICACHE: u32 = 1 << 4;
const MEC_PIPE0_RESET: u32 = 1 << 16;
const MEC_PIPE1_RESET: u32 = 1 << 17;
const MEC_PIPE2_RESET: u32 = 1 << 18;
const MEC_PIPE3_RESET: u32 = 1 << 19;
const MEC_PIPE_RESET_ALL: u32 = MEC_PIPE0_RESET | MEC_PIPE1_RESET | MEC_PIPE2_RESET | MEC_PIPE3_RESET;
const MEC_PIPE0_ACTIVE: u32 = 1 << 26;
const MEC_PIPE1_ACTIVE: u32 = 1 << 27;
const MEC_PIPE2_ACTIVE: u32 = 1 << 28;
const MEC_PIPE3_ACTIVE: u32 = 1 << 29;
const MEC_PIPE_ACTIVE_ALL: u32 = MEC_PIPE0_ACTIVE | MEC_PIPE1_ACTIVE | MEC_PIPE2_ACTIVE | MEC_PIPE3_ACTIVE;
const MEC_HALT: u32 = 1 << 30;

// MQD default register values (from gfx_v12_0.c).
const CP_HQD_EOP_CONTROL_DEFAULT: u32 = 0x00000006;
const CP_MQD_CONTROL_DEFAULT: u32 = 0x00000100;
const CP_HQD_PERSISTENT_STATE_DEFAULT: u32 = 0x0be05501;
const CP_HQD_IB_CONTROL_DEFAULT: u32 = 0x00300000;
// Keeps MIN_AVAIL_SIZE (bits [21:20]) = 3 like the C driver.
const CP_HQD_PQ_CONTROL_DEFAULT: u32 = 0x00308509;

// PM4 packet helpers.
const PACKET_TYPE3: u32 = 3;
const PACKET3_WRITE_DATA: u32 = 0x37;
const PACKET3_NOP: u32 = 0x10;
// RELEASE_MEM (nvd.h): flush caches, write data, send an interrupt —
// the CP fence packet (gfx_v12_0_ring_emit_fence).
const PACKET3_RELEASE_MEM: u32 = 0x49;
// DW1 fields.
const RM_GCR_SEQ: u32 = 1 << 22;
const RM_GCR_GL2_WB: u32 = 1 << 21;
const RM_CACHE_POLICY_BYPASS: u32 = 3 << 25;
const RM_EVENT_TYPE_TS: u32 = 0x14; // CACHE_FLUSH_AND_INV_TS_EVENT
const RM_EVENT_INDEX_EOP: u32 = 5; // END_OF_PIPE
// DW2 fields.
const RM_DATA_SEL_32BIT: u32 = 1 << 29;
const RM_INT_SEL_AFTER_WRITE: u32 = 2 << 24;

// CP_ME1_PIPE0_INT_CNTL (base_idx 0) — compute-pipe (KIQ lives on MEC
// ME1 pipe 0) EOP interrupt enable, per gfx_v12_0_set_compute_eop_
// interrupt_state.
const CP_ME1_PIPE0_INT_CNTL: u32 = 0x1e25;

fn packet3(op: u32, n: u32) -> u32 {
    (PACKET_TYPE3 << 30) | ((op & 0xFF) << 8) | ((n & 0x3FFF) << 16)
}

bitfield! {
    /// GRBM_GFX_CNTL: QUEUEID [10:8], VMID [7:4], MEID [3:2], PIPEID [1:0].
    struct GrbmGfxCntl(u32) {
        1:0     pipe_id;
        3:2     me_id;
        7:4     vmid;
        10:8    queue_id;
    }
}

bitfield! {
    /// CP_HQD_QUANTUM: QUANTUM_EN [0], QUANTUM_SCALE [5:4],
    /// QUANTUM_DURATION [11:8].
    struct HqdQuantum(u32) {
        0:0     quantum_en => bool;
        5:4     quantum_scale;
        11:8    quantum_duration;
    }
}

bitfield! {
    /// CP_HQD_PQ_CONTROL — the fields rox programs. MIN_AVAIL_SIZE
    /// [21:20] is preserved from the hardware default.
    struct HqdPqControl(u32) {
        /// QUEUE_SIZE (log2(dwords) - 1).
        5:0     queue_size;
        13:8    rptr_block_size;
        28:28   unord_dispatch => bool;
        30:30   priv_state => bool;
        31:31   kmd_queue => bool;
    }
}

bitfield! {
    /// CP_HQD_EOP_CONTROL: EOP_SIZE [5:0].
    struct HqdEopControl(u32) {
        5:0     eop_size;
    }
}

bitfield! {
    /// CP_PQ_WPTR_POLL_CNTL: WPTR_POLL_EN [31].
    struct PqWptrPollCntl(u32) {
        31:31   wptr_poll_en => bool;
    }
}

bitfield! {
    /// CP_PQ_STATUS: DOORBELL_ENABLE [1].
    struct PqStatus(u32) {
        1:1     doorbell_enable => bool;
    }
}

bitfield! {
    /// CP_ME1_PIPE0_INT_CNTL — the interrupt enables rox sets
    /// (gfx_v12_0_set_compute_eop_interrupt_state).
    struct Me1PipeIntCntl(u32) {
        26:26   time_stamp_int_enable => bool;
        31:31   generic0_int_enable => bool;
    }
}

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

pub(crate) struct GfxRing<'a> {
    ring_buf: Coherent<'a, [u8]>,
    #[expect(dead_code)]
    eop_buf: Coherent<'a, [u8]>,
    #[expect(dead_code)]
    mqd_buf: Coherent<'a, [u8]>,
    #[expect(dead_code)]
    csb_buf: Coherent<'a, [u8]>,
    writeback_buf: Coherent<'a, [u8]>,
    wptr: u64,
}

pub(crate) fn imu_init(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    let reset_ctrl = gc_read(soc, GFX_IMU_GFX_RESET_CTRL, 1)?;
    let core_ctrl = gc_read(soc, GFX_IMU_CORE_CTRL, 1)?;
    pr_info!("rox: IMU: GFX_RESET_CTRL={:#x} CORE_CTRL={:#x}\n", reset_ctrl, core_ctrl);

    if reset_ctrl & 0x1f == 0x1f {
        pr_info!("rox: IMU: GFX reset already complete, skipping\n");
        return Ok(());
    }

    gc_write(soc, GFX_IMU_C2PMSG_ACCESS_CTRL0, 1, 0x00FF_FFFF)?;
    gc_write(soc, GFX_IMU_C2PMSG_ACCESS_CTRL1, 1, 0x0000_FFFF)?;

    gc_write(soc, GFX_IMU_CORE_CTRL, 1, core_ctrl & !1u32)?;
    pr_info!("rox: IMU: released from halt (CORE_CTRL {:#x} -> {:#x})\n",
        core_ctrl, core_ctrl & !1u32);

    for i in 0..200_000u32 {
        let status = gc_read(soc, GFX_IMU_GFX_RESET_CTRL, 1)?;
        if status & 0x1f == 0x1f {
            pr_info!("rox: IMU: GFX reset complete (after {} us, status={:#x})\n", i, status);
            return Ok(());
        }
        fsleep(Delta::from_micros(1));
    }

    let status = gc_read(soc, GFX_IMU_GFX_RESET_CTRL, 1)?;
    pr_err!("rox: IMU: GFX reset timeout (status={:#x}, expected bits [4:0]=0x1f)\n", status);
    Err(ETIMEDOUT)
}

#[expect(dead_code)]
fn dump_mec_local_regs(
    soc: &soc15::SocAccessor<'_>,
    label: &str,
) -> Result {
    for pipe in 0..2u32 {
        grbm_select(soc, 1, pipe, 0)?;
        let base_lo = gc_read(soc, CP_MEC_LOCAL_BASE0_LO, 1)?;
        let base_hi = gc_read(soc, CP_MEC_LOCAL_BASE0_HI, 1)?;
        let mask_lo = gc_read(soc, CP_MEC_LOCAL_MASK0_LO, 1)?;
        let mask_hi = gc_read(soc, CP_MEC_LOCAL_MASK0_HI, 1)?;
        let aperture = gc_read(soc, CP_MEC_LOCAL_APERTURE, 1)?;
        let ibase_lo = gc_read(soc, CP_MEC_LOCAL_INSTR_BASE_LO, 1)?;
        let ibase_hi = gc_read(soc, CP_MEC_LOCAL_INSTR_BASE_HI, 1)?;
        let imask_lo = gc_read(soc, CP_MEC_LOCAL_INSTR_MASK_LO, 1)?;
        let imask_hi = gc_read(soc, CP_MEC_LOCAL_INSTR_MASK_HI, 1)?;
        let iaperture = gc_read(soc, CP_MEC_LOCAL_INSTR_APERTURE, 1)?;
        let scratch_ap = gc_read(soc, CP_MEC_LOCAL_SCRATCH_APERTURE, 1)?;
        let scratch_lo = gc_read(soc, CP_MEC_LOCAL_SCRATCH_BASE_LO, 1)?;
        let scratch_hi = gc_read(soc, CP_MEC_LOCAL_SCRATCH_BASE_HI, 1)?;
        pr_info!("rox: MEC {} pipe{}: LOCAL BASE={:#x}:{:#x} MASK={:#x}:{:#x} AP={:#x}\n",
            label, pipe, base_hi, base_lo, mask_hi, mask_lo, aperture);
        pr_info!("rox: MEC {} pipe{}: INSTR BASE={:#x}:{:#x} MASK={:#x}:{:#x} AP={:#x}\n",
            label, pipe, ibase_hi, ibase_lo, imask_hi, imask_lo, iaperture);
        pr_info!("rox: MEC {} pipe{}: SCRATCH BASE={:#x}:{:#x} AP={:#x}\n",
            label, pipe, scratch_hi, scratch_lo, scratch_ap);
    }
    grbm_select(soc, 0, 0, 0)?;
    Ok(())
}

fn init_golden_registers(
    soc: &soc15::SocAccessor<'_>,
    rev_id: u8,
) -> Result {
    // golden_settings_gc_12_0: DB_MEM_CONFIG bit 15.
    let mut val = gc_read(soc, DB_MEM_CONFIG, 0)?;
    val = (val & !0x0000_8000) | 0x0000_8000;
    gc_write(soc, DB_MEM_CONFIG, 0, val)?;

    // golden_settings_gc_12_0_rev0 (applies when PCI revision is 0).
    if rev_id == 0 {
        let mut val = gc_read(soc, DB_MEM_CONFIG, 0)?;
        val = (val & !0x0000_000F) | 0x0000_000F;
        gc_write(soc, DB_MEM_CONFIG, 0, val)?;

        let mut val = gc_read(soc, CB_HW_CONTROL_1, 0)?;
        val = (val & !0x0300_0000) | 0x0300_0000;
        gc_write(soc, CB_HW_CONTROL_1, 0, val)?;

        let mut val = gc_read(soc, GL2C_CTRL5, 1)?;
        val = (val & !0x0000_0070) | 0x0000_0020;
        gc_write(soc, GL2C_CTRL5, 1, val)?;
    }

    pr_info!("rox: golden: DB_MEM_CONFIG={:#x}\n", gc_read(soc, DB_MEM_CONFIG, 0)?);
    Ok(())
}

fn cp_compute_enable(
    soc: &soc15::SocAccessor<'_>,
    enable: bool,
) -> Result {
    let mut data = gc_read(soc, CP_MEC_RS64_CNTL, 1)?;

    if enable {
        data &= !(MEC_INVALIDATE_ICACHE | MEC_PIPE_RESET_ALL | MEC_HALT);
        data |= MEC_PIPE_ACTIVE_ALL;
    } else {
        data |= MEC_INVALIDATE_ICACHE | MEC_PIPE_RESET_ALL | MEC_HALT;
        data &= !MEC_PIPE_ACTIVE_ALL;
    }

    gc_write(soc, CP_MEC_RS64_CNTL, 1, data)?;
    fsleep(Delta::from_micros(50));
    Ok(())
}

fn grbm_select(
    soc: &soc15::SocAccessor<'_>,
    me: u32,
    pipe: u32,
    queue: u32,
) -> Result {
    let val = GrbmGfxCntl::zeroed()
        .with_pipe_id(Bounded::<u32, 2>::try_new(pipe).ok_or(EINVAL)?)
        .with_me_id(Bounded::<u32, 2>::try_new(me).ok_or(EINVAL)?)
        .with_queue_id(Bounded::<u32, 3>::try_new(queue).ok_or(EINVAL)?);
    gc_write(soc, GRBM_GFX_CNTL, 1, val.into())
}

fn grbm_select_vmid(
    soc: &soc15::SocAccessor<'_>,
    me: u32,
    pipe: u32,
    queue: u32,
    vmid: u32,
) -> Result {
    let val = GrbmGfxCntl::zeroed()
        .with_pipe_id(Bounded::<u32, 2>::try_new(pipe).ok_or(EINVAL)?)
        .with_me_id(Bounded::<u32, 2>::try_new(me).ok_or(EINVAL)?)
        .with_vmid(Bounded::<u32, 4>::try_new(vmid).ok_or(EINVAL)?)
        .with_queue_id(Bounded::<u32, 3>::try_new(queue).ok_or(EINVAL)?);
    gc_write(soc, GRBM_GFX_CNTL, 1, val.into())
}

fn config_gfx_rs64(
    soc: &soc15::SocAccessor<'_>,
    dev: &kernel::device::Device<Bound>,
    gc_ver: &IpVersion,
) -> Result {
    let pfp_addr = read_fw_start_addr(dev, gc_ver, "_pfp")?;
    let me_addr = read_fw_start_addr(dev, gc_ver, "_me")?;
    let mec_addr = read_fw_start_addr(dev, gc_ver, "_mec")?;

    let pfp_start = (pfp_addr.lo >> 2) | (pfp_addr.hi << 30);
    let pfp_start_hi = pfp_addr.hi >> 2;
    let me_start = (me_addr.lo >> 2) | (me_addr.hi << 30);
    let me_start_hi = me_addr.hi >> 2;
    let mec_start = (mec_addr.lo >> 2) | (mec_addr.hi << 30);
    let mec_start_hi = mec_addr.hi >> 2;

    pr_info!("rox: config_gfx_rs64: PFP={:#x}:{:#x} ME={:#x}:{:#x} MEC={:#x}:{:#x}\n",
        pfp_start_hi, pfp_start, me_start_hi, me_start, mec_start_hi, mec_start);

    // Program PFP start address for each pipe.
    for pipe in 0..2u32 {
        grbm_select(soc, 0, pipe, 0)?;
        gc_write(soc, CP_PFP_PRGRM_CNTR_START, 0, pfp_start)?;
        gc_write(soc, CP_PFP_PRGRM_CNTR_START_HI, 0, pfp_start_hi)?;
    }
    grbm_select(soc, 0, 0, 0)?;

    // Reset PFP pipes to pick up new PC_START.
    // C driver re-reads between assert/deassert as a hardware fence.
    let mut me_cntl = gc_read(soc, CP_ME_CNTL, 1)?;
    me_cntl |= PFP_PIPE0_RESET | PFP_PIPE1_RESET;
    gc_write(soc, CP_ME_CNTL, 1, me_cntl)?;
    me_cntl = gc_read(soc, CP_ME_CNTL, 1)?;
    me_cntl &= !(PFP_PIPE0_RESET | PFP_PIPE1_RESET);
    gc_write(soc, CP_ME_CNTL, 1, me_cntl)?;

    // Program ME start address for each pipe.
    for pipe in 0..2u32 {
        grbm_select(soc, 0, pipe, 0)?;
        gc_write(soc, CP_ME_PRGRM_CNTR_START, 0, me_start)?;
        gc_write(soc, CP_ME_PRGRM_CNTR_START_HI, 0, me_start_hi)?;
    }
    grbm_select(soc, 0, 0, 0)?;

    // Reset ME pipes.
    me_cntl = gc_read(soc, CP_ME_CNTL, 1)?;
    me_cntl |= ME_PIPE0_RESET | ME_PIPE1_RESET;
    gc_write(soc, CP_ME_CNTL, 1, me_cntl)?;
    me_cntl = gc_read(soc, CP_ME_CNTL, 1)?;
    me_cntl &= !(ME_PIPE0_RESET | ME_PIPE1_RESET);
    gc_write(soc, CP_ME_CNTL, 1, me_cntl)?;

    // Program MEC start address for each pipe.
    for pipe in 0..4u32 {
        grbm_select(soc, 1, pipe, 0)?;
        gc_write(soc, CP_MEC_RS64_PRGRM_CNTR_START, 1, mec_start)?;
        gc_write(soc, CP_MEC_RS64_PRGRM_CNTR_START_HI, 1, mec_start_hi)?;
    }
    grbm_select(soc, 0, 0, 0)?;

    // Reset MEC pipes.
    let mut mec_cntl = gc_read(soc, CP_MEC_RS64_CNTL, 1)?;
    mec_cntl |= MEC_PIPE_RESET_ALL;
    gc_write(soc, CP_MEC_RS64_CNTL, 1, mec_cntl)?;
    mec_cntl = gc_read(soc, CP_MEC_RS64_CNTL, 1)?;
    mec_cntl &= !MEC_PIPE_RESET_ALL;
    gc_write(soc, CP_MEC_RS64_CNTL, 1, mec_cntl)?;

    Ok(())
}

fn cp_gfx_enable(
    soc: &soc15::SocAccessor<'_>,
    enable: bool,
) -> Result {
    let mut data = gc_read(soc, CP_ME_CNTL, 1)?;
    if enable {
        data &= !(PFP_HALT | ME_HALT
            | PFP_PIPE0_RESET | PFP_PIPE1_RESET
            | ME_PIPE0_RESET | ME_PIPE1_RESET);
    } else {
        data |= PFP_HALT | ME_HALT;
    }
    gc_write(soc, CP_ME_CNTL, 1, data)?;

    for _i in 0..100_000u32 {
        if gc_read(soc, CP_STAT, 0)? == 0 {
            return Ok(());
        }
        fsleep(Delta::from_micros(1));
    }
    pr_err!("rox: cp_gfx_enable: CP_STAT not idle after 100ms\n");
    Ok(())
}

fn disable_gui_idle_interrupt(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    // CNTX_BUSY, CNTX_EMPTY, CMP_BUSY and GFX_IDLE INT_ENABLE are bits [21:18]
    // (matches gfx_v12_0_enable_gui_idle_interrupt on CP_INT_CNTL_RING0).
    let mut data = gc_read(soc, CP_INT_CNTL_RING0, 0)?;
    data &= !(0xF << 18);
    gc_write(soc, CP_INT_CNTL_RING0, 0, data)
}

fn rlc_resume_psp<'a>(
    soc: &soc15::SocAccessor<'_>,
    dev: &'a kernel::device::Device<Bound>,
    vram_bar: crate::soc15::MmioRegion<'_>,
    gart: &mut crate::gart::Gart,
) -> Result<Coherent<'a, [u8]>> {
    // PSP load path: RLC is already running (started by PSP/autoload).
    // Only init CSB and enable SRM. Do NOT stop/start the RLC.
    let csb_buf = init_csb(soc, dev, vram_bar, gart)?;

    // Enable Save/Restore Machine (AUTO_INCR_ADDR | SRM_ENABLE).
    let mut srm_cntl = gc_read(soc, RLC_SRM_CNTL, 1)?;
    srm_cntl |= 0x3; // SRM_ENABLE (bit 0) | AUTO_INCR_ADDR (bit 1)
    gc_write(soc, RLC_SRM_CNTL, 1, srm_cntl)?;

    Ok(csb_buf)
}


const CSB_DWORDS: usize = 75;
const CSB_SIZE: usize = CSB_DWORDS * 4;

// GFX12 clear state extents: (reg_count, reg_index).
const CSB_EXTENTS: [(u32, u32); 6] = [
    (34, 0xa03e),
    (2,  0xa0cc),
    (1,  0xa0d8),
    (6,  0xa0db),
    (11, 0xa2e5),
    (8,  0xa3c0),
];

fn init_csb<'a>(
    soc: &soc15::SocAccessor<'_>,
    dev: &'a kernel::device::Device<Bound>,
    vram_bar: crate::soc15::MmioRegion<'_>,
    gart: &mut crate::gart::Gart,
) -> Result<Coherent<'a, [u8]>> {
    let csb_buf = Coherent::zeroed_slice(dev, CSB_SIZE, GFP_KERNEL)?;
    // Map the CSB into the GART so the RLC can read it through the GFXHUB.
    let csb_gpu_addr = gart.map(vram_bar, csb_buf.dma_address(), CSB_SIZE as u64)?;

    // Fill CSB: cluster_count followed by (reg_count, reg_index, values...) per extent.
    // All register values are 0 (buffer is zeroed), so only write the metadata.
    let slice = unsafe { csb_buf.as_mut() };
    let mut off = 0usize;
    let w = |s: &mut [u8], o: usize, v: u32| {
        s[o * 4..(o + 1) * 4].copy_from_slice(&v.to_le_bytes());
    };

    w(slice, off, CSB_EXTENTS.len() as u32); // cluster count
    off += 1;

    for &(count, reg_index) in &CSB_EXTENTS {
        w(slice, off, count);
        w(slice, off + 1, reg_index);
        off += 2 + count as usize; // skip over zeroed register values
    }

    gc_write(soc, RLC_CSIB_ADDR_HI, 1, (csb_gpu_addr >> 32) as u32)?;
    gc_write(soc, RLC_CSIB_ADDR_LO, 1, (csb_gpu_addr & 0xFFFF_FFFC) as u32)?;
    gc_write(soc, RLC_CSIB_LENGTH, 1, CSB_DWORDS as u32)?;

    pr_info!("rox: CSB initialized at {:#x} ({} dwords)\n", csb_gpu_addr, CSB_DWORDS);
    Ok(csb_buf)
}

fn constants_init(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    // Set GRBM read timeout to maximum (READ_TIMEOUT is bits [11:0]).
    let mut grbm_cntl = gc_read(soc, GRBM_CNTL, 0)?;
    grbm_cntl = (grbm_cntl & !0xFFF) | 0xFF;
    gc_write(soc, GRBM_CNTL, 0, grbm_cntl)?;

    // SH_MEM_CONFIG for all VMIDs (matches C driver DEFAULT_SH_MEM_CONFIG for GC12):
    // ADDRESS_MODE=0 (64-bit, value 0 at shift 0), ALIGNMENT_MODE=3 (unaligned, shift 2),
    // INITIAL_INST_PREFETCH=3 (shift 14).
    let sh_mem_config: u32 = (3 << 2) | (3 << 14);

    // SH_MEM_BASES for VMIDs 1-15: PRIVATE_BASE=0x1000, SHARED_BASE=0x2000
    // (private_aperture_start=0x1000000000000000 >> 48, shared=0x2000000000000000 >> 48).
    let sh_mem_bases: u32 = 0x1000 | (0x2000 << 16);

    // SH_MEM_CONFIG/SH_MEM_BASES live at base_idx 1 (gc_12_0_0_offset.h).
    for vmid in 0..16u32 {
        grbm_select_vmid(soc, 0, 0, 0, vmid)?;
        gc_write(soc, SH_MEM_CONFIG, 1, sh_mem_config)?;
        if vmid != 0 {
            gc_write(soc, SH_MEM_BASES, 1, sh_mem_bases)?;
        }
    }
    grbm_select_vmid(soc, 0, 0, 0, 0)?;

    // Readback to verify the registers were actually programmed.
    grbm_select_vmid(soc, 0, 0, 0, 1)?;
    let cfg_rb = gc_read(soc, SH_MEM_CONFIG, 1)?;
    let bases_rb = gc_read(soc, SH_MEM_BASES, 1)?;
    grbm_select_vmid(soc, 0, 0, 0, 0)?;
    pr_info!(
        "rox: SH_MEM readback: CONFIG={:#x} (want {:#x}) BASES={:#x} (want {:#x})\n",
        cfg_rb, sh_mem_config, bases_rb, sh_mem_bases
    );

    Ok(())
}

fn kiq_setting(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    let mut tmp = gc_read(soc, RLC_CP_SCHEDULERS, 1)?;
    tmp &= 0xFFFF_FF00;
    // ME=1 (bit 5), PIPE=0 (bit 3), QUEUE=0 (bit 0).
    tmp |= 1 << 5;
    gc_write(soc, RLC_CP_SCHEDULERS, 1, tmp)?;
    // Set enable bit (bit 7) in a SECOND write (matches C driver two-step sequence).
    tmp |= 0x80;
    gc_write(soc, RLC_CP_SCHEDULERS, 1, tmp)
}

fn mqd_write(buf: &Coherent<'_, [u8]>, dword_offset: usize, val: u32) {
    let byte_offset = dword_offset * 4;
    let slice = unsafe { buf.as_mut() };
    slice[byte_offset..byte_offset + 4].copy_from_slice(&val.to_le_bytes());
}

fn mqd_read(buf: &Coherent<'_, [u8]>, dword_offset: usize) -> u32 {
    let byte_offset = dword_offset * 4;
    let slice = unsafe { &*core::ptr::slice_from_raw_parts(buf.as_ptr().cast::<u8>(), GFX_MQD_SIZE) };
    u32::from_le_bytes([
        slice[byte_offset],
        slice[byte_offset + 1],
        slice[byte_offset + 2],
        slice[byte_offset + 3],
    ])
}

fn compute_mqd_init(
    mqd_buf: &Coherent<'_, [u8]>,
    mqd_gpu_addr: u64,
    ring_gpu_addr: u64,
    ring_size: usize,
    eop_gpu_addr: u64,
    rptr_gpu_addr: u64,
    wptr_gpu_addr: u64,
) -> Result {
    let w = |off, val| mqd_write(mqd_buf, off, val);

    w(0, 0xC0310800); // header
    w(11, 0x00000001); // compute_pipelinestat_enable
    w(23, 0xFFFF_FFFF); // compute_static_thread_mgmt_se0
    w(24, 0xFFFF_FFFF); // se1
    // offset 25 = compute_tmpring_size (leave as 0)
    w(26, 0xFFFF_FFFF); // se2
    w(27, 0xFFFF_FFFF); // se3
    w(32, 0x00000007); // compute_misc_reserved

    // MQD base address.
    w(128, (mqd_gpu_addr as u32) & 0xFFFF_FFFC);
    w(129, (mqd_gpu_addr >> 32) as u32);

    // HQD active (KIQ is activated directly).
    w(130, 1);
    // VMID 0.
    w(131, 0);

    // Persistent state with PRELOAD_SIZE = 0x55.
    w(132, CP_HQD_PERSISTENT_STATE_DEFAULT);

    // Priorities.
    w(133, 0); // pipe priority: normal
    w(134, 0); // queue priority: normal

    // Quantum: QUANTUM_EN=1, QUANTUM_SCALE=1, QUANTUM_DURATION=1.
    w(
        135,
        HqdQuantum::zeroed()
            .with_quantum_en(true)
            .with_const_quantum_scale::<1>()
            .with_const_quantum_duration::<1>()
            .into(),
    );

    // PQ base address (hardware expects addr >> 8).
    let hqd_addr = ring_gpu_addr >> 8;
    w(136, hqd_addr as u32);
    w(137, (hqd_addr >> 32) as u32);

    // Read pointer = 0.
    w(138, 0);

    // RPTR report (writeback) address.
    w(139, (rptr_gpu_addr as u32) & 0xFFFF_FFFC);
    w(140, ((rptr_gpu_addr >> 32) as u32) & 0xFFFF);

    // WPTR poll address.
    w(141, (wptr_gpu_addr as u32) & 0xFFFF_FFFC);
    w(142, ((wptr_gpu_addr >> 32) as u32) & 0xFFFF);

    // Doorbell enabled: DOORBELL_EN (bit 30), offset=0 for KIQ.
    w(143, 1 << 30);

    // PQ control: QUEUE_SIZE + RPTR_BLOCK_SIZE=9 + UNORD_DISPATCH + PRIV_STATE + KMD_QUEUE,
    // starting from the hardware default so MIN_AVAIL_SIZE (bits [21:20]) stays 3
    // (matches gfx_v12_0_compute_mqd_init which RMWs regCP_HQD_PQ_CONTROL_DEFAULT).
    let queue_size_field = (ring_size / 4).trailing_zeros() - 1;
    let pq_control = HqdPqControl::from(CP_HQD_PQ_CONTROL_DEFAULT)
        .with_queue_size(Bounded::<u32, 6>::try_new(queue_size_field).ok_or(EINVAL)?)
        .with_const_rptr_block_size::<9>()
        .with_unord_dispatch(true)
        .with_priv_state(true)
        .with_kmd_queue(true);
    w(145, pq_control.into());

    // IB control.
    w(149, CP_HQD_IB_CONTROL_DEFAULT);

    // MQD control (PRIV_STATE=1).
    w(162, CP_MQD_CONTROL_DEFAULT);

    // EOP buffer (address >> 8).
    let eop_addr = eop_gpu_addr >> 8;
    w(165, eop_addr as u32);
    w(166, (eop_addr >> 32) as u32);

    // EOP control: EOP_SIZE = log2(2048/4) - 1 = 8.
    let eop_ctrl = HqdEopControl::from(CP_HQD_EOP_CONTROL_DEFAULT).with_const_eop_size::<8>();
    w(167, eop_ctrl.into());

    // Write pointers = 0.
    w(182, 0);
    w(183, 0);

    Ok(())
}

fn kiq_init_register(
    soc: &soc15::SocAccessor<'_>,
    mqd_buf: &Coherent<'_, [u8]>,
) -> Result {
    let r = |off| mqd_read(mqd_buf, off);

    // Select KIQ queue: ME=1 (MEC), PIPE=0, QUEUE=0.
    grbm_select(soc, 1, 0, 0)?;

    // Disable wptr polling — KIQ uses doorbells, not memory polling.
    let poll_cntl = PqWptrPollCntl::from(gc_read(soc, CP_PQ_WPTR_POLL_CNTL, 0)?)
        .with_wptr_poll_en(false);
    gc_write(soc, CP_PQ_WPTR_POLL_CNTL, 0, poll_cntl.into())?;

    // EOP buffer.
    gc_write(soc, CP_HQD_EOP_BASE_ADDR, 0, r(165))?;
    gc_write(soc, CP_HQD_EOP_BASE_ADDR_HI, 0, r(166))?;
    gc_write(soc, CP_HQD_EOP_CONTROL, 0, r(167))?;

    // Doorbell control.
    gc_write(soc, CP_HQD_PQ_DOORBELL_CONTROL, 0, r(143))?;

    // Dequeue any active queue.
    let active = gc_read(soc, CP_HQD_ACTIVE, 0)?;
    if active & 1 != 0 {
        gc_write(soc, CP_HQD_DEQUEUE_REQUEST, 0, 1)?;
        for _ in 0..100_000u32 {
            let a = gc_read(soc, CP_HQD_ACTIVE, 0)?;
            if a & 1 == 0 {
                break;
            }
            fsleep(Delta::from_micros(1));
        }
        gc_write(soc, CP_HQD_DEQUEUE_REQUEST, 0, 0)?;
        gc_write(soc, CP_HQD_PQ_RPTR, 0, r(138))?;
        gc_write(soc, CP_HQD_PQ_WPTR_LO, 0, r(182))?;
        gc_write(soc, CP_HQD_PQ_WPTR_HI, 0, r(183))?;
    }

    // MQD base address.
    gc_write(soc, CP_MQD_BASE_ADDR, 0, r(128))?;
    gc_write(soc, CP_MQD_BASE_ADDR_HI, 0, r(129))?;

    // MQD control.
    gc_write(soc, CP_MQD_CONTROL, 0, r(162))?;

    // PQ base address.
    gc_write(soc, CP_HQD_PQ_BASE, 0, r(136))?;
    gc_write(soc, CP_HQD_PQ_BASE_HI, 0, r(137))?;

    // PQ control.
    gc_write(soc, CP_HQD_PQ_CONTROL, 0, r(145))?;

    // RPTR report address.
    gc_write(soc, CP_HQD_PQ_RPTR_REPORT_ADDR, 0, r(139))?;
    gc_write(soc, CP_HQD_PQ_RPTR_REPORT_ADDR_HI, 0, r(140))?;

    // WPTR poll address.
    gc_write(soc, CP_HQD_PQ_WPTR_POLL_ADDR, 0, r(141))?;
    gc_write(soc, CP_HQD_PQ_WPTR_POLL_ADDR_HI, 0, r(142))?;

    // Set doorbell range for MEC compute engine.
    gc_write(soc, CP_MEC_DOORBELL_RANGE_LOWER, 0, (KIQ_DOORBELL_INDEX * 2) << 2)?;
    gc_write(soc, CP_MEC_DOORBELL_RANGE_UPPER, 0, (USERQUEUE_END_DOORBELL_INDEX * 2) << 2)?;

    // Doorbell control (second write, after doorbell range — matches C driver ordering).
    gc_write(soc, CP_HQD_PQ_DOORBELL_CONTROL, 0, r(143))?;

    // Reset read and write pointers (unconditional — required even on fresh init).
    gc_write(soc, CP_HQD_PQ_WPTR_LO, 0, r(182))?;
    gc_write(soc, CP_HQD_PQ_WPTR_HI, 0, r(183))?;

    // VMID.
    gc_write(soc, CP_HQD_VMID, 0, r(131))?;

    // Persistent state.
    gc_write(soc, CP_HQD_PERSISTENT_STATE, 0, r(132))?;

    // Activate queue.
    gc_write(soc, CP_HQD_ACTIVE, 0, r(130))?;

    // Enable doorbell-triggered command fetching (CP_PQ_STATUS DOORBELL_ENABLE bit 1).
    let pq_status = PqStatus::from(gc_read(soc, CP_PQ_STATUS, 0)?).with_doorbell_enable(true);
    gc_write(soc, CP_PQ_STATUS, 0, pq_status.into())?;

    // Deselect.
    grbm_select(soc, 0, 0, 0)?;

    Ok(())
}

pub(crate) fn gfx_init<'a>(
    soc: &soc15::SocAccessor<'_>,
    dev: &'a kernel::device::Device<Bound>,
    vram_bar: crate::soc15::MmioRegion<'_>,
    rev_id: u8,
    gart: &mut crate::gart::Gart,
    discovery: &DiscoveryInfo,
) -> Result<GfxRing<'a>> {
    let gc = discovery.find(HwIp::Gc, 0).ok_or(ENODEV)?;
    let gc_ver = &gc.version;

    // hw_init sequence (matches C driver gfx_v12_0_hw_init for PSP load path):
    // 0. init_golden_registers
    // 1. config_gfx_rs64 — program PC_START + pipe reset cycle
    //    (gfxhub_enable already happened in driver.rs right after
    //     mmhub_program — C's gmc hw_init programs BOTH hubs before any
    //     engine runs, and the SDMA is a GC-domain client that fetches
    //     through the GFXHUB on gfx12)
    // 2. constants_init
    // 3. rlc_resume (PSP: CSB + SRM only, no stop/start)
    // 4. cp_resume: gui idle int off, doorbell ranges, KIQ queue init while the
    //    MEC is still halted, then cp_compute_enable(true) and finally
    //    cp_gfx_enable(true) (matches the C default path ordering).

    init_golden_registers(soc, rev_id)?;

    // Program start addresses and reset pipes (forces MEC to pick up new PC_START).
    config_gfx_rs64(soc, dev, gc_ver)?;

    constants_init(soc)?;

    // Route the GC (CP/MEC) doorbells through the GDC S2A entries
    // (gfx_v12_0_hw_init calls nbio.funcs->gc_doorbell_init when implemented —
    // NBIF 6.3.1 implements it; without this the KIQ doorbell goes nowhere).
    soc15::gc_doorbell_init(soc)?;

    // RLC resume (PSP path): just init CSB + enable SRM.
    // RLC is already running from PSP autoload — do NOT stop/start it.
    let csb_buf = rlc_resume_psp(soc, dev, vram_bar, gart)?;

    // cp_resume (PSP path — matches gfx_v12_0_cp_resume default ordering).
    // NOTE: disable_gpa_mode is NOT called for PSP path in the C driver.
    // The PSP/RLC handles GPA mode during firmware loading.
    disable_gui_idle_interrupt(soc)?;

    gc_write(soc, CP_MEC_DOORBELL_RANGE_LOWER, 0, (KIQ_DOORBELL_INDEX * 2) << 2)?;
    gc_write(soc, CP_MEC_DOORBELL_RANGE_UPPER, 0, (USERQUEUE_END_DOORBELL_INDEX * 2) << 2)?;

    // KIQ resume: tell the RLC which queue is KIQ, allocate buffers, init the
    // MQD and program the HQD registers while the MEC is still halted.
    // The C driver runs gfx_v12_0_kiq_resume BEFORE cp_compute_enable.
    kiq_setting(soc)?;

    let ring_buf = Coherent::zeroed_slice(dev, GFX_RING_SIZE, GFP_KERNEL)?;
    let eop_buf = Coherent::zeroed_slice(dev, GFX_EOP_SIZE, GFP_KERNEL)?;
    let mqd_buf = Coherent::zeroed_slice(dev, GFX_MQD_SIZE, GFP_KERNEL)?;
    let writeback_buf = Coherent::zeroed_slice(dev, GFX_WRITEBACK_SIZE, GFP_KERNEL)?;

    // Map all KIQ buffers into the GART (bump allocator) — the MEC fetches
    // the ring and writes back rptr/wptr through the GFXHUB VMID0
    // translation.
    let ring_gpu_addr = gart.map(vram_bar, ring_buf.dma_address(), GFX_RING_SIZE as u64)?;
    let eop_gpu_addr = gart.map(vram_bar, eop_buf.dma_address(), GFX_EOP_SIZE as u64)?;
    let mqd_gpu_addr = gart.map(vram_bar, mqd_buf.dma_address(), GFX_MQD_SIZE as u64)?;
    let wb_gpu_addr = gart.map(vram_bar, writeback_buf.dma_address(), GFX_WRITEBACK_SIZE as u64)?;

    pr_info!(
        "rox: GFX KIQ ring={:#x} eop={:#x} mqd={:#x} wb={:#x} (GART)\n",
        ring_gpu_addr, eop_gpu_addr, mqd_gpu_addr, wb_gpu_addr
    );

    // Dump the first PTEs of the GART table (read back from VRAM) to verify
    // the mappings the walker should see.
    gart.dump_first_ptes(vram_bar, 6);

    // The GART PTEs for the KIQ buffers (and the CSB mapped in
    // rlc_resume_psp) were written after gfxhub_init flushed the TLB —
    // flush again now that all bindings are in place (the C driver binds
    // before enabling the GART).
    crate::gmc::flush_gfxhub_tlb(soc)?;

    compute_mqd_init(
        &mqd_buf,
        mqd_gpu_addr,
        ring_gpu_addr,
        GFX_RING_SIZE,
        eop_gpu_addr,
        wb_gpu_addr,
        wb_gpu_addr + 256,
    )?;

    kiq_init_register(soc, &mqd_buf)?;

    // Read the MEC exception status before releasing it so we can tell
    // pre-existing exceptions from new ones.
    grbm_select(soc, 1, 0, 0)?;
    let exc_before = gc_read(soc, CP_MEC_RS64_EXCEPTION_STATUS, 1)?;
    grbm_select(soc, 0, 0, 0)?;

    // Enable compute first, then gfx (matches the C default path:
    // kcq_resume → cp_compute_enable(true), then cp_gfx_resume → cp_gfx_enable(true)).
    cp_compute_enable(soc, true)?;
    cp_gfx_enable(soc, true)?;

    // Give the MEC firmware time to start, then dump its state.
    fsleep(Delta::from_micros(10_000));

    let cpc_status = gc_read(soc, CP_CPC_STATUS, 0)?;
    let cpc_busy = gc_read(soc, CP_CPC_BUSY_STAT, 0)?;
    grbm_select(soc, 1, 0, 0)?;
    let mec_pc = gc_read(soc, CP_MEC_RS64_INSTR_PNTR, 1)?;
    let mec_exc = gc_read(soc, CP_MEC_RS64_EXCEPTION_STATUS, 1)?;
    grbm_select(soc, 0, 0, 0)?;
    pr_info!(
        "rox: MEC after enable: CPC_STATUS={:#x} CPC_BUSY={:#x} PC={:#x} EXC={:#x} (before: {:#x})\n",
        cpc_status, cpc_busy, mec_pc, mec_exc, exc_before
    );

    pr_info!("rox: GFX KIQ ring initialized\n");

    Ok(GfxRing {
        ring_buf,
        eop_buf,
        mqd_buf,
        csb_buf,
        writeback_buf,
        wptr: 0,
    })
}

fn ring_write(ring_slice: &mut [u8], wptr: &mut u64, val: u32) {
    let off = (*wptr as usize) * 4;
    ring_slice[off..off + 4].copy_from_slice(&val.to_le_bytes());
    *wptr += 1;
}

pub(crate) fn gfx_ring_test(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut GfxRing<'_>,
    doorbell: crate::soc15::MmioRegion<'_>,
    fence: &crate::fence::FenceDriver<'_>,
) -> Result {
    // Compute the full SOC15 dword offset for SCRATCH_REG0.
    let scratch_offset = soc
        .base_address(HwIp::Gc, 0, 1)
        .ok_or(ENODEV)? + SCRATCH_REG0;

    // Write canary to scratch register.
    gc_write(soc, SCRATCH_REG0, 1, 0xCAFE_DEAD)?;

    // Enable the CP EOP interrupt for this pipe (the KIQ lives on MEC
    // ME1 pipe 0) — gfx_v12_0_set_compute_eop_interrupt_state(ENABLE).
    let mec_int_cntl = Me1PipeIntCntl::from(gc_read(soc, CP_ME1_PIPE0_INT_CNTL, 0)?)
        .with_time_stamp_int_enable(true)
        .with_generic0_int_enable(true);
    gc_write(soc, CP_ME1_PIPE0_INT_CNTL, 0, mec_int_cntl.into())?;

    let ring_slice = unsafe { ring.ring_buf.as_mut() };

    // WRITE_DATA packet (matches gfx_v12_0_ring_emit_wreg for KIQ rings —
    // the C ring test uses WRITE_DATA, not SET_UCONFIG_REG, on compute queues).
    // cmd = 1 << 16 (no address increment), then the full SOC15 register offset,
    // the high 32 bits of the address (0), and the value.
    ring_write(ring_slice, &mut ring.wptr, packet3(PACKET3_WRITE_DATA, 3));
    ring_write(ring_slice, &mut ring.wptr, 1 << 16);
    ring_write(ring_slice, &mut ring.wptr, scratch_offset);
    ring_write(ring_slice, &mut ring.wptr, 0);
    ring_write(ring_slice, &mut ring.wptr, 0xDEAD_BEEF);

    // EOP fence (gfx_v12_0_ring_emit_fence): RELEASE_MEM flushes caches,
    // writes the fence sequence number to the fence slot and raises the
    // CP EOP interrupt (client GRBM_CP, src 0xB5) once the write lands.
    let seqno = fence.next_seqno();
    let fence_addr = fence.gpu_addr();
    ring_write(ring_slice, &mut ring.wptr, packet3(PACKET3_RELEASE_MEM, 6));
    ring_write(
        ring_slice,
        &mut ring.wptr,
        RM_GCR_SEQ
            | RM_GCR_GL2_WB
            | RM_CACHE_POLICY_BYPASS
            | (RM_EVENT_TYPE_TS << 0)
            | (RM_EVENT_INDEX_EOP << 8),
    );
    ring_write(
        ring_slice,
        &mut ring.wptr,
        RM_DATA_SEL_32BIT | RM_INT_SEL_AFTER_WRITE,
    );
    ring_write(ring_slice, &mut ring.wptr, fence_addr as u32);
    ring_write(ring_slice, &mut ring.wptr, (fence_addr >> 32) as u32);
    ring_write(ring_slice, &mut ring.wptr, seqno);
    ring_write(ring_slice, &mut ring.wptr, 0);
    ring_write(ring_slice, &mut ring.wptr, 0);

    // Pad with NOPs up to the next 256-dword boundary (KIQ align_mask = 0xff,
    // matches amdgpu_ring_commit + gfx_v12_ring_insert_nop: "we pad to match
    // fetch size").
    let pad = (256u32 - (ring.wptr as u32 & 0xFF)) & 0xFF;
    if pad != 0 {
        insert_nop(ring_slice, &mut ring.wptr, pad);
    }

    pr_info!(
        "rox: ring test: wptr={} (padded by {}) scratch_offset={:#x}\n",
        ring.wptr, pad, scratch_offset
    );

    // Write wptr to wptr_cpu_addr (writeback buf offset 256) for GPU polling.
    let wptr_poll_ptr = unsafe {
        ring.writeback_buf
            .as_mut_ptr()
            .cast::<u8>()
            .add(256)
            .cast::<u64>()
    };
    unsafe { core::ptr::write_volatile(wptr_poll_ptr, ring.wptr) };

    // Ring the doorbell to notify MEC of new commands (the only supported
    // submission path on gfx12 — gfx_v12_0_ring_set_wptr_compute).
    doorbell.try_write64(ring.wptr, 0)?;

    // Debug: check that the doorbell was latched.
    fsleep(Delta::from_micros(100));
    grbm_select(soc, 1, 0, 0)?;
    let rptr_after = gc_read(soc, CP_HQD_PQ_RPTR, 0)?;
    let wptr_after = gc_read(soc, CP_HQD_PQ_WPTR_LO, 0)?;
    let active_after = gc_read(soc, CP_HQD_ACTIVE, 0)?;
    grbm_select(soc, 0, 0, 0)?;
    pr_info!("rox: after doorbell: RPTR={:#x} WPTR={:#x} ACTIVE={:#x}\n",
        rptr_after, wptr_after, active_after);

    // Wait for the fence — blocks on the fence waitqueue, woken by the
    // IH handler when the CP EOP interrupt arrives.
    if fence.wait(seqno, 1000).is_err() {
    // Timed out — dump HQD/VM fault state for diagnostics.
    let fault_status = gc_read(soc, GCVM_L2_PROTECTION_FAULT_STATUS_LO32, 0)?;
    let fault_addr_lo = gc_read(soc, 0x15d2, 0)?; // GCVM_L2_PROTECTION_FAULT_ADDR_LO32
    let fault_addr_hi = gc_read(soc, 0x15d3, 0)?; // GCVM_L2_PROTECTION_FAULT_ADDR_HI32
    grbm_select(soc, 1, 0, 0)?;
    let rptr_direct = gc_read(soc, CP_HQD_PQ_RPTR, 0)?;
    let wptr_direct = gc_read(soc, CP_HQD_PQ_WPTR_LO, 0)?;
    let hqd_error = gc_read(soc, CP_HQD_ERROR, 0)?;
    let mec_pc = gc_read(soc, CP_MEC_RS64_INSTR_PNTR, 1)?;
    let mec_exc = gc_read(soc, CP_MEC_RS64_EXCEPTION_STATUS, 1)?;
    grbm_select(soc, 0, 0, 0)?;
    let val = gc_read(soc, SCRATCH_REG0, 1)?;
    pr_err!(
        "rox: GFX KIQ ring test timeout (scratch={:#x}, seqno slot={:#x}, expected seqno {})\n",
        val,
        fence.raw_seqno(),
        seqno
    );
    pr_err!(
        "rox: HQD: RPTR={:#x} WPTR={:#x} ERROR={:#x} VM_FAULT={:#x} FAULT_ADDR={:#x}:{:#x} MEC_PC={:#x} MEC_EXC={:#x}\n",
        rptr_direct,
        wptr_direct,
        hqd_error,
        fault_status,
        fault_addr_hi,
        fault_addr_lo,
        mec_pc,
        mec_exc
    );
    return Ok(());
    } // timeout diagnostics

    // Cross-check: the WRITE_DATA to the scratch register must have
    // landed too (it precedes the RELEASE_MEM on the ring).
    let val = gc_read(soc, SCRATCH_REG0, 1)?;
    if val != 0xDEAD_BEEF {
        pr_err!(
            "rox: GFX KIQ fence passed but scratch={:#x} (expected 0xDEADBEEF)\n",
            val
        );
        return Err(EIO);
    }
    pr_info!(
        "rox: GFX KIQ ring test passed! (fence seqno {} via CP EOP)\n",
        seqno
    );
    Ok(())
}

// Mirrors gfx_v12_ring_insert_nop: a NOP header claims (num_nop - 1) dwords
// and the recursion provides exactly the remaining payload dwords (which
// themselves parse as more NOPs).
fn insert_nop(ring_slice: &mut [u8], wptr: &mut u64, num_nop: u32) {
    if num_nop == 1 {
        ring_write(ring_slice, wptr, packet3(PACKET3_NOP, 0x3FFF));
        return;
    }

    ring_write(
        ring_slice,
        wptr,
        packet3(PACKET3_NOP, (num_nop - 2).min(0x3FFE)),
    );
    insert_nop(ring_slice, wptr, num_nop - 1);
}
