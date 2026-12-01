// SPDX-License-Identifier: GPL-2.0

use kernel::drm::ttm::{TtmBo, TtmDevice, TtmDeviceOps, TtmPlace, TtmPlacement};
use kernel::prelude::*;
use kernel::{bindings, error::to_result};

use crate::gpu::GpuInfo;

/// ROX TTM device operations.
pub(crate) struct RoxTtmOps;

// System memory placement used for eviction
static SYSTEM_PLACE: TtmPlace = TtmPlace::new(bindings::TTM_PL_SYSTEM);

impl TtmDeviceOps for RoxTtmOps {
    unsafe fn ttm_tt_create(
        bo: *mut bindings::ttm_buffer_object,
        page_flags: u32,
    ) -> *mut bindings::ttm_tt {
        // SAFETY: We allocate and initialize a ttm_tt.
        unsafe {
            let tt = bindings::krealloc_node_align(
                core::ptr::null(),
                core::mem::size_of::<bindings::ttm_tt>(),
                core::mem::align_of::<bindings::ttm_tt>(),
                bindings::GFP_KERNEL | bindings::__GFP_ZERO,
                bindings::NUMA_NO_NODE,
            );
            if tt.is_null() {
                return core::ptr::null_mut();
            }
            let tt = tt.cast::<bindings::ttm_tt>();
            let ret = bindings::ttm_tt_init(tt, bo, page_flags, bindings::ttm_caching_ttm_write_combined, 0);
            if ret != 0 {
                bindings::kfree(tt.cast());
                return core::ptr::null_mut();
            }
            tt
        }
    }

    unsafe fn evict_flags(
        _bo: *mut bindings::ttm_buffer_object,
        placement: *mut bindings::ttm_placement,
    ) {
        // SAFETY: placement is valid per TTM contract.
        unsafe {
            (*placement).num_placement = 1;
            (*placement).placement = SYSTEM_PLACE.as_raw();
        }
    }

    unsafe fn bo_move(
        bo: *mut bindings::ttm_buffer_object,
        _evict: bool,
        ctx: *mut bindings::ttm_operation_ctx,
        new_mem: *mut bindings::ttm_resource,
        _hop: *mut bindings::ttm_place,
    ) -> i32 {
        // SAFETY: bo is valid per TTM contract.
        unsafe {
            if (*bo).resource.is_null() {
                bindings::ttm_bo_move_null(bo, new_mem);
                return 0;
            }
            bindings::ttm_bo_move_memcpy(bo, ctx, new_mem)
        }
    }

    unsafe fn io_mem_reserve(
        _bdev: *mut bindings::ttm_device,
        mem: *mut bindings::ttm_resource,
    ) -> i32 {
        // SAFETY: mem is valid per TTM contract.
        unsafe {
            if (*mem).mem_type == bindings::TTM_PL_VRAM {
                (*mem).bus.is_iomem = true;
                (*mem).bus.caching = bindings::ttm_caching_ttm_write_combined;
            }
        }
        0
    }
}

/// Initialize TTM for the ROX device and run a basic verification test.
///
/// Creates a TTM device, sets up a VRAM resource manager using the built-in
/// range manager, allocates a test kernel BO, and tears everything down.
pub(crate) fn ttm_test(
    drm_dev: *mut bindings::drm_device,
    gpu_info: &GpuInfo,
) -> Result {
    // SAFETY: drm_dev is valid and has a valid parent device and vma_manager.
    let dev = unsafe { (*drm_dev).dev };
    let vma_manager = unsafe { (*drm_dev).vma_offset_manager };

    let ttm_dev = unsafe { TtmDevice::<RoxTtmOps>::new(dev, vma_manager)? };

    // Set up VRAM resource manager using the built-in range manager.
    // Size is in pages.
    let vram_pages = (gpu_info.vram_size_mb as u64) << (20 - 12); // MB -> pages
    // SAFETY: ttm_dev is valid and initialized.
    to_result(unsafe {
        bindings::ttm_range_man_init_nocheck(
            ttm_dev.as_raw(),
            bindings::TTM_PL_VRAM,
            false, // use_tt
            vram_pages as usize,
        )
    })?;

    // Allocate a test 4KB kernel BO in VRAM.
    let vram_place = TtmPlace::new(bindings::TTM_PL_VRAM);
    let mut placement = TtmPlacement::new(core::slice::from_ref(&vram_place));

    let bo = unsafe { TtmBo::<RoxTtmOps>::new_kernel(&ttm_dev, drm_dev, 4096, &mut placement)? };

    // BO starts reserved — pin it, then unreserve.
    bo.pin();
    bo.unreserve();

    // Re-reserve, unpin, unreserve, then drop.
    bo.reserve()?;
    bo.unpin();
    bo.unreserve();

    drop(bo);

    // Tear down the VRAM range manager.
    // SAFETY: ttm_dev is valid.
    to_result(unsafe {
        bindings::ttm_range_man_fini_nocheck(ttm_dev.as_raw(), bindings::TTM_PL_VRAM)
    })?;

    // ttm_dev drops here, calling ttm_device_fini.
    Ok(())
}
