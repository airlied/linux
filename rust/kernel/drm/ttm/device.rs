// SPDX-License-Identifier: GPL-2.0 OR MIT

//! TTM device abstraction.

use crate::{alloc::flags::*, bindings, error::to_result, prelude::*, types::Opaque};

/// Driver callbacks for TTM device operations.
///
/// Drivers implement this trait to handle TT (system memory backing) lifecycle,
/// buffer object eviction, movement between memory domains, and IO memory mapping.
pub trait TtmDeviceOps: Sized + Send + Sync {
    /// Create a TT (system memory backing) for a buffer object.
    ///
    /// Should allocate the `ttm_tt` structure and call `ttm_tt_init`,
    /// but NOT allocate actual pages (that's done by populate).
    ///
    /// # Safety
    ///
    /// `bo` is a valid pointer to an initialized `ttm_buffer_object`.
    unsafe fn ttm_tt_create(
        bo: *mut bindings::ttm_buffer_object,
        page_flags: u32,
    ) -> *mut bindings::ttm_tt;

    /// Allocate backing pages for a TT.
    ///
    /// Default implementation uses `ttm_pool_alloc`.
    ///
    /// # Safety
    ///
    /// `bdev`, `ttm`, and `ctx` are valid pointers.
    unsafe fn ttm_tt_populate(
        bdev: *mut bindings::ttm_device,
        ttm: *mut bindings::ttm_tt,
        ctx: *mut bindings::ttm_operation_ctx,
    ) -> i32 {
        // SAFETY: Caller guarantees valid pointers.
        unsafe { bindings::ttm_pool_alloc(&raw mut (*bdev).pool, ttm, ctx) }
    }

    /// Free backing pages from a TT.
    ///
    /// Default implementation uses `ttm_pool_free`.
    ///
    /// # Safety
    ///
    /// `bdev` and `ttm` are valid pointers.
    unsafe fn ttm_tt_unpopulate(
        bdev: *mut bindings::ttm_device,
        ttm: *mut bindings::ttm_tt,
    ) {
        // SAFETY: Caller guarantees valid pointers.
        unsafe { bindings::ttm_pool_free(&raw mut (*bdev).pool, ttm) };
    }

    /// Destroy a TT backend.
    ///
    /// Default implementation calls `ttm_tt_fini` and `kfree`.
    ///
    /// # Safety
    ///
    /// `ttm` is a valid pointer to an initialized `ttm_tt`.
    unsafe fn ttm_tt_destroy(
        _bdev: *mut bindings::ttm_device,
        ttm: *mut bindings::ttm_tt,
    ) {
        // SAFETY: Caller guarantees valid pointer.
        unsafe {
            bindings::ttm_tt_fini(ttm);
            bindings::kfree(ttm.cast());
        }
    }

    /// Return placement flags for a buffer being evicted.
    ///
    /// # Safety
    ///
    /// `bo` and `placement` are valid pointers.
    unsafe fn evict_flags(
        bo: *mut bindings::ttm_buffer_object,
        placement: *mut bindings::ttm_placement,
    );

    /// Move a buffer object to a new memory resource.
    ///
    /// # Safety
    ///
    /// All pointers are valid. `new_mem` is the target resource.
    unsafe fn bo_move(
        bo: *mut bindings::ttm_buffer_object,
        evict: bool,
        ctx: *mut bindings::ttm_operation_ctx,
        new_mem: *mut bindings::ttm_resource,
        hop: *mut bindings::ttm_place,
    ) -> i32;

    /// Reserve IO memory for CPU access to a resource.
    ///
    /// Should set `mem.bus.offset`, `mem.bus.is_iomem`, and `mem.bus.caching`
    /// for VRAM resources.
    ///
    /// # Safety
    ///
    /// `bdev` and `mem` are valid pointers.
    unsafe fn io_mem_reserve(
        bdev: *mut bindings::ttm_device,
        mem: *mut bindings::ttm_resource,
    ) -> i32 {
        let _ = bdev;
        let _ = mem;
        0
    }
}

/// Generate the `ttm_device_funcs` C vtable for a given `TtmDeviceOps` implementation.
const fn device_funcs<T: TtmDeviceOps>() -> bindings::ttm_device_funcs {
    extern "C" fn tt_create_cb<T: TtmDeviceOps>(
        bo: *mut bindings::ttm_buffer_object,
        page_flags: u32,
    ) -> *mut bindings::ttm_tt {
        // SAFETY: TTM core always passes a valid BO pointer.
        unsafe { T::ttm_tt_create(bo, page_flags) }
    }

    extern "C" fn tt_populate_cb<T: TtmDeviceOps>(
        bdev: *mut bindings::ttm_device,
        ttm: *mut bindings::ttm_tt,
        ctx: *mut bindings::ttm_operation_ctx,
    ) -> core::ffi::c_int {
        // SAFETY: TTM core always passes valid pointers.
        unsafe { T::ttm_tt_populate(bdev, ttm, ctx) }
    }

    extern "C" fn tt_unpopulate_cb<T: TtmDeviceOps>(
        bdev: *mut bindings::ttm_device,
        ttm: *mut bindings::ttm_tt,
    ) {
        // SAFETY: TTM core always passes valid pointers.
        unsafe { T::ttm_tt_unpopulate(bdev, ttm) };
    }

    extern "C" fn tt_destroy_cb<T: TtmDeviceOps>(
        bdev: *mut bindings::ttm_device,
        ttm: *mut bindings::ttm_tt,
    ) {
        // SAFETY: TTM core always passes valid pointers.
        unsafe { T::ttm_tt_destroy(bdev, ttm) };
    }

    extern "C" fn evict_flags_cb<T: TtmDeviceOps>(
        bo: *mut bindings::ttm_buffer_object,
        placement: *mut bindings::ttm_placement,
    ) {
        // SAFETY: TTM core always passes valid pointers.
        unsafe { T::evict_flags(bo, placement) };
    }

    extern "C" fn move_cb<T: TtmDeviceOps>(
        bo: *mut bindings::ttm_buffer_object,
        evict: bool,
        ctx: *mut bindings::ttm_operation_ctx,
        new_mem: *mut bindings::ttm_resource,
        hop: *mut bindings::ttm_place,
    ) -> core::ffi::c_int {
        // SAFETY: TTM core always passes valid pointers.
        unsafe { T::bo_move(bo, evict, ctx, new_mem, hop) }
    }

    extern "C" fn io_mem_reserve_cb<T: TtmDeviceOps>(
        bdev: *mut bindings::ttm_device,
        mem: *mut bindings::ttm_resource,
    ) -> core::ffi::c_int {
        // SAFETY: TTM core always passes valid pointers.
        unsafe { T::io_mem_reserve(bdev, mem) }
    }

    bindings::ttm_device_funcs {
        ttm_tt_create: Some(tt_create_cb::<T>),
        ttm_tt_populate: Some(tt_populate_cb::<T>),
        ttm_tt_unpopulate: Some(tt_unpopulate_cb::<T>),
        ttm_tt_destroy: Some(tt_destroy_cb::<T>),
        eviction_valuable: None,
        evict_flags: Some(evict_flags_cb::<T>),
        move_: Some(move_cb::<T>),
        delete_mem_notify: None,
        swap_notify: None,
        io_mem_reserve: Some(io_mem_reserve_cb::<T>),
        io_mem_free: None,
        io_mem_pfn: None,
        access_memory: None,
        release_notify: None,
    }
}

/// A TTM device instance.
///
/// Manages the TTM subsystem state for a DRM device, including resource
/// managers, page pools, and LRU tracking.
///
/// # Invariants
///
/// `self.bdev` contains a valid, initialized `struct ttm_device`.
pub struct TtmDevice<T: TtmDeviceOps> {
    bdev: Opaque<bindings::ttm_device>,
    _ops: core::marker::PhantomData<T>,
}

impl<T: TtmDeviceOps> TtmDevice<T> {
    const FUNCS: bindings::ttm_device_funcs = device_funcs::<T>();

    /// Initialize a new TTM device.
    ///
    /// `dev` is the parent kernel device, `vma_manager` is the DRM VMA offset
    /// manager (from the DRM device).
    ///
    /// The returned `TtmDevice` is heap-allocated because `ttm_device_init`
    /// creates self-referencing list heads and adds the device to a global
    /// list — the struct must not move after initialization.
    ///
    /// # Safety
    ///
    /// `dev` and `vma_manager` must be valid pointers that outlive this `TtmDevice`.
    pub unsafe fn new(
        dev: *mut bindings::device,
        vma_manager: *mut bindings::drm_vma_offset_manager,
    ) -> Result<KBox<Self>> {
        let this = KBox::new(
            Self {
                bdev: Opaque::uninit(),
                _ops: core::marker::PhantomData,
            },
            GFP_KERNEL,
        )?;

        // SAFETY: `bdev` is valid uninitialized memory at a stable heap address,
        // `FUNCS` is a valid vtable, `dev` and `vma_manager` are valid per caller
        // contract.
        to_result(unsafe {
            bindings::ttm_device_init(
                this.bdev.get(),
                &Self::FUNCS,
                dev,
                core::ptr::null_mut(),
                vma_manager,
                0,
            )
        })?;

        Ok(this)
    }

    /// Return a raw pointer to the underlying `ttm_device`.
    pub fn as_raw(&self) -> *mut bindings::ttm_device {
        self.bdev.get()
    }
}

impl<T: TtmDeviceOps> Drop for TtmDevice<T> {
    fn drop(&mut self) {
        // SAFETY: The type invariant guarantees `bdev` is valid and initialized.
        unsafe { bindings::ttm_device_fini(self.bdev.get()) };
    }
}

// SAFETY: TTM device operations are protected by internal locks.
unsafe impl<T: TtmDeviceOps> Send for TtmDevice<T> {}
// SAFETY: TTM device operations are protected by internal locks.
unsafe impl<T: TtmDeviceOps> Sync for TtmDevice<T> {}
