// SPDX-License-Identifier: GPL-2.0

use kernel::alloc::flags::GFP_KERNEL;
use kernel::device::Bound;
use kernel::dma::Coherent;
use kernel::prelude::*;
use kernel::time::Delta;
use kernel::time::delay::fsleep;

use crate::discovery::HwIp;
use crate::soc15;

const GFX_RING_SIZE: usize = 16 * 1024;
const GFX_EOP_SIZE: usize = 2048;
const GFX_MQD_SIZE: usize = 2048;
const GFX_WRITEBACK_SIZE: usize = 4096;
const WB_FENCE_OFFSET: usize = 512;

// Register offsets (HwIp::Gc, instance 0).
// base_idx = 1
const GRBM_GFX_CNTL: u32 = 0x0900;
const CP_MEC_RS64_CNTL: u32 = 0x2904;
const RLC_CP_SCHEDULERS: u32 = 0x098a;

// base_idx = 0
const CP_MQD_BASE_ADDR: u32 = 0x1fa9;
const CP_MQD_BASE_ADDR_HI: u32 = 0x1faa;
const CP_HQD_ACTIVE: u32 = 0x1fab;
const CP_HQD_VMID: u32 = 0x1fac;
const CP_HQD_PERSISTENT_STATE: u32 = 0x1fad;
const CP_HQD_PIPE_PRIORITY: u32 = 0x1fae;
const CP_HQD_QUEUE_PRIORITY: u32 = 0x1faf;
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
const CP_HQD_IB_CONTROL: u32 = 0x1fbe;
const CP_HQD_DEQUEUE_REQUEST: u32 = 0x1fc1;
const CP_MQD_CONTROL: u32 = 0x1fcb;
const CP_HQD_EOP_BASE_ADDR: u32 = 0x1fce;
const CP_HQD_EOP_BASE_ADDR_HI: u32 = 0x1fcf;
const CP_HQD_EOP_CONTROL: u32 = 0x1fd0;
const CP_HQD_PQ_WPTR_LO: u32 = 0x1fdf;
const CP_HQD_PQ_WPTR_HI: u32 = 0x1fe0;
const CP_PQ_WPTR_POLL_CNTL: u32 = 0x1e23;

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

// PM4 packet helpers.
const PACKET_TYPE3: u32 = 3;
const PACKET3_WRITE_DATA: u32 = 0x37;

fn packet3(op: u32, n: u32) -> u32 {
    (PACKET_TYPE3 << 30) | ((op & 0xFF) << 8) | ((n & 0x3FFF) << 16)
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
    writeback_buf: Coherent<'a, [u8]>,
    wptr: u64,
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
    let val = (pipe & 3) | ((me & 3) << 2) | ((queue & 7) << 8);
    gc_write(soc, GRBM_GFX_CNTL, 1, val)
}

fn kiq_setting(
    soc: &soc15::SocAccessor<'_>,
) -> Result {
    let mut tmp = gc_read(soc, RLC_CP_SCHEDULERS, 1)?;
    tmp &= 0xFFFF_FF00;
    // ME=1 (bit 5), PIPE=0 (bit 3), QUEUE=0 (bit 0), KIQ select (bit 7).
    tmp |= (1 << 5) | 0x80;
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
) {
    let w = |off, val| mqd_write(mqd_buf, off, val);

    w(0, 0xC0310800); // header
    w(11, 0x00000001); // compute_pipelinestat_enable
    w(23, 0xFFFF_FFFF); // compute_static_thread_mgmt_se0
    w(24, 0xFFFF_FFFF); // se1
    w(25, 0xFFFF_FFFF); // se2
    w(26, 0xFFFF_FFFF); // se3
    w(33, 0x00000007); // compute_misc_reserved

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
    w(135, (1 << 0) | (1 << 4) | (1 << 8));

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

    // Doorbell disabled.
    w(143, 0);

    // PQ control: QUEUE_SIZE + RPTR_BLOCK_SIZE=9 + UNORD_DISPATCH + PRIV_STATE + KMD_QUEUE.
    let queue_size_field = ((ring_size / 4).trailing_zeros() - 1) & 0x3F;
    let pq_control = queue_size_field
        | (9 << 8)   // RPTR_BLOCK_SIZE = log2(4096/4) - 1
        | (1 << 28)  // UNORD_DISPATCH
        | (1 << 30)  // PRIV_STATE
        | (1 << 31); // KMD_QUEUE
    w(145, pq_control);

    // IB control.
    w(149, CP_HQD_IB_CONTROL_DEFAULT);

    // MQD control (PRIV_STATE=1).
    w(162, CP_MQD_CONTROL_DEFAULT);

    // EOP buffer (address >> 8).
    let eop_addr = eop_gpu_addr >> 8;
    w(165, eop_addr as u32);
    w(166, (eop_addr >> 32) as u32);

    // EOP control: EOP_SIZE = log2(2048/4) - 1 = 8.
    let eop_ctrl = (CP_HQD_EOP_CONTROL_DEFAULT & !0x3F) | 8;
    w(167, eop_ctrl);

    // Write pointers = 0.
    w(182, 0);
    w(183, 0);
}

fn kiq_init_register(
    soc: &soc15::SocAccessor<'_>,
    mqd_buf: &Coherent<'_, [u8]>,
) -> Result {
    let r = |off| mqd_read(mqd_buf, off);

    // Select KIQ queue: ME=1 (MEC), PIPE=0, QUEUE=0.
    grbm_select(soc, 1, 0, 0)?;

    // Disable wptr polling.
    let poll_cntl = gc_read(soc, CP_PQ_WPTR_POLL_CNTL, 0)?;
    gc_write(soc, CP_PQ_WPTR_POLL_CNTL, 0, poll_cntl & !1)?;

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

    // VMID.
    gc_write(soc, CP_HQD_VMID, 0, r(131))?;

    // Persistent state.
    gc_write(soc, CP_HQD_PERSISTENT_STATE, 0, r(132))?;

    // IB control.
    gc_write(soc, CP_HQD_IB_CONTROL, 0, r(149))?;

    // Priorities and quantum.
    gc_write(soc, CP_HQD_PIPE_PRIORITY, 0, r(133))?;
    gc_write(soc, CP_HQD_QUEUE_PRIORITY, 0, r(134))?;
    gc_write(soc, CP_HQD_QUANTUM, 0, r(135))?;

    // Activate queue.
    gc_write(soc, CP_HQD_ACTIVE, 0, r(130))?;

    // Deselect.
    grbm_select(soc, 0, 0, 0)?;

    Ok(())
}

pub(crate) fn gfx_init<'a>(
    soc: &soc15::SocAccessor<'_>,
    dev: &'a kernel::device::Device<Bound>,
) -> Result<GfxRing<'a>> {
    // Enable MEC compute engine.
    cp_compute_enable(soc, true)?;
    pr_info!("rox: MEC compute engine enabled\n");

    // Register KIQ with RLC.
    kiq_setting(soc)?;

    // Allocate buffers.
    let ring_buf = Coherent::zeroed_slice(dev, GFX_RING_SIZE, GFP_KERNEL)?;
    let eop_buf = Coherent::zeroed_slice(dev, GFX_EOP_SIZE, GFP_KERNEL)?;
    let mqd_buf = Coherent::zeroed_slice(dev, GFX_MQD_SIZE, GFP_KERNEL)?;
    let writeback_buf = Coherent::zeroed_slice(dev, GFX_WRITEBACK_SIZE, GFP_KERNEL)?;

    let ring_gpu_addr = ring_buf.dma_address();
    let eop_gpu_addr = eop_buf.dma_address();
    let mqd_gpu_addr = mqd_buf.dma_address();
    let wb_gpu_addr = writeback_buf.dma_address();

    pr_info!(
        "rox: GFX KIQ ring={:#x} eop={:#x} mqd={:#x} wb={:#x}\n",
        ring_gpu_addr, eop_gpu_addr, mqd_gpu_addr, wb_gpu_addr
    );

    // Initialize MQD.
    compute_mqd_init(
        &mqd_buf,
        mqd_gpu_addr,
        ring_gpu_addr,
        GFX_RING_SIZE,
        eop_gpu_addr,
        wb_gpu_addr,      // rptr report at start of writeback
        wb_gpu_addr + 256, // wptr poll at offset 256
    );

    // Program HQD registers.
    kiq_init_register(soc, &mqd_buf)?;

    pr_info!("rox: GFX KIQ ring initialized\n");

    Ok(GfxRing {
        ring_buf,
        eop_buf,
        mqd_buf,
        writeback_buf,
        wptr: 0,
    })
}

pub(crate) fn gfx_ring_test(
    soc: &soc15::SocAccessor<'_>,
    ring: &mut GfxRing<'_>,
) -> Result {
    let fence_gpu_addr = ring.writeback_buf.dma_address() + WB_FENCE_OFFSET as u64;

    // Write canary to fence slot.
    let fence_ptr = unsafe {
        ring.writeback_buf
            .as_mut_ptr()
            .cast::<u8>()
            .add(WB_FENCE_OFFSET)
            .cast::<u32>()
    };
    unsafe { core::ptr::write_volatile(fence_ptr, 0xCAFE_DEAD) };

    // Build PACKET3_WRITE_DATA (5 dwords) in ring buffer.
    let wptr_bytes = (ring.wptr as usize) * 4;
    let ring_slice = unsafe { ring.ring_buf.as_mut() };

    // DW0: PACKET3(WRITE_DATA, 3)
    let header = packet3(PACKET3_WRITE_DATA, 3);
    ring_slice[wptr_bytes..wptr_bytes + 4].copy_from_slice(&header.to_le_bytes());

    // DW1: DST_SEL=MEMORY(5), WR_CONFIRM=1
    let control: u32 = (5 << 8) | (1 << 20);
    ring_slice[wptr_bytes + 4..wptr_bytes + 8].copy_from_slice(&control.to_le_bytes());

    // DW2: addr_lo
    ring_slice[wptr_bytes + 8..wptr_bytes + 12]
        .copy_from_slice(&(fence_gpu_addr as u32).to_le_bytes());

    // DW3: addr_hi
    ring_slice[wptr_bytes + 12..wptr_bytes + 16]
        .copy_from_slice(&((fence_gpu_addr >> 32) as u32).to_le_bytes());

    // DW4: data
    ring_slice[wptr_bytes + 16..wptr_bytes + 20]
        .copy_from_slice(&0xDEAD_BEEFu32.to_le_bytes());

    // Advance wptr (in dwords).
    ring.wptr += 5;

    // Write wptr to hardware (register expects byte count = wptr << 2).
    let wptr_bytes_hw = ring.wptr << 2;
    gc_write(soc, CP_HQD_PQ_WPTR_LO, 0, wptr_bytes_hw as u32)?;
    gc_write(soc, CP_HQD_PQ_WPTR_HI, 0, (wptr_bytes_hw >> 32) as u32)?;

    // Poll for completion.
    for _ in 0..100_000u32 {
        let val = unsafe { core::ptr::read_volatile(fence_ptr) };
        if val == 0xDEAD_BEEF {
            pr_info!("rox: GFX KIQ ring test passed!\n");
            return Ok(());
        }
        fsleep(Delta::from_micros(10));
    }

    let val = unsafe { core::ptr::read_volatile(fence_ptr) };
    pr_err!(
        "rox: GFX KIQ ring test timeout (fence={:#x}, expected 0xDEADBEEF)\n",
        val
    );
    Err(ETIMEDOUT)
}
