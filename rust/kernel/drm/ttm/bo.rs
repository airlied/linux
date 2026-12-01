// SPDX-License-Identifier: GPL-2.0 OR MIT

//! TTM buffer object abstraction.

use crate::{bindings, error::to_result, prelude::*};
use core::ptr::NonNull;

use super::device::TtmDeviceOps;
use super::operation::TtmOperationCtx;
use super::placement::TtmPlacement;
use super::TtmDevice;

unsafe extern "C" fn ttm_bo_destroy_kfree(bo: *mut bindings::ttm_buffer_object) {
    // SAFETY: bo was allocated with krealloc_node_align, kfree is the matching deallocator.
    unsafe { bindings::kfree(bo.cast()) };
}

/// A TTM buffer object.
///
/// Wraps `struct ttm_buffer_object` and provides safe access to buffer
/// operations including reservation, pinning, and CPU mapping.
///
/// # Invariants
///
/// `self.bo` points to a valid, initialized `struct ttm_buffer_object`
/// with a non-zero refcount.
pub struct TtmBo<T: TtmDeviceOps> {
    bo: NonNull<bindings::ttm_buffer_object>,
    _ops: core::marker::PhantomData<T>,
}

impl<T: TtmDeviceOps> TtmBo<T> {
    /// Create a new kernel-only buffer object.
    ///
    /// The BO is initialized and validated against the given placement.
    /// It starts in a reserved (locked) state — call `unreserve()` when done
    /// with initial setup.
    ///
    /// # Safety
    ///
    /// `drm_dev` must be a valid pointer to an initialized `drm_device`.
    pub unsafe fn new_kernel(
        bdev: &TtmDevice<T>,
        drm_dev: *mut bindings::drm_device,
        size: usize,
        placement: &mut TtmPlacement<'_>,
    ) -> Result<Self> {
        let bo = unsafe {
            bindings::krealloc_node_align(
                core::ptr::null(),
                core::mem::size_of::<bindings::ttm_buffer_object>(),
                core::mem::align_of::<bindings::ttm_buffer_object>(),
                bindings::GFP_KERNEL | bindings::__GFP_ZERO,
                bindings::NUMA_NO_NODE,
            )
        };
        if bo.is_null() {
            return Err(ENOMEM);
        }
        let bo = bo.cast::<bindings::ttm_buffer_object>();

        // SAFETY: `drm_dev` is valid per caller contract. `bo` is freshly allocated.
        unsafe {
            bindings::drm_gem_private_object_init(drm_dev, &raw mut (*bo).base, size);
        }

        let mut ctx = TtmOperationCtx::new(false);

        // SAFETY: `bo` is a valid zeroed buffer object, `bdev` is initialized,
        // `placement` is valid. We use `ttm_bo_type_kernel` for kernel-only BOs.
        let ret = unsafe {
            bindings::ttm_bo_init_reserved(
                bdev.as_raw(),
                bo,
                bindings::ttm_bo_type_ttm_bo_type_kernel,
                placement.as_raw_mut(),
                0, // alignment
                ctx.as_raw_mut(),
                core::ptr::null_mut(), // sg
                core::ptr::null_mut(), // resv
                Some(ttm_bo_destroy_kfree),
            )
        };

        if ret != 0 {
            // On failure, ttm_bo_init_reserved calls destroy (or kfree),
            // so we must NOT free `bo` again.
            return Err(Error::from_errno(ret));
        }

        // SAFETY: On success, `bo` is a valid initialized buffer object with refcount 1.
        Ok(Self {
            bo: unsafe { NonNull::new_unchecked(bo) },
            _ops: core::marker::PhantomData,
        })
    }

    /// Return the raw pointer to the underlying `ttm_buffer_object`.
    pub fn as_raw(&self) -> *mut bindings::ttm_buffer_object {
        self.bo.as_ptr()
    }

    /// Reserve (lock) this buffer object.
    pub fn reserve(&self) -> Result {
        // SAFETY: `self.bo` is valid per type invariant.
        to_result(unsafe {
            bindings::ttm_bo_reserve(
                self.bo.as_ptr(),
                true,  // interruptible
                false, // no_wait
                core::ptr::null_mut(), // ticket
            )
        })
    }

    /// Unreserve (unlock) this buffer object.
    pub fn unreserve(&self) {
        // SAFETY: `self.bo` is valid per type invariant.
        unsafe { bindings::ttm_bo_unreserve(self.bo.as_ptr()) };
    }

    /// Pin this buffer object to prevent eviction.
    ///
    /// The BO must be reserved before calling this.
    pub fn pin(&self) {
        // SAFETY: `self.bo` is valid per type invariant. Caller must hold reservation.
        unsafe { bindings::ttm_bo_pin(self.bo.as_ptr()) };
    }

    /// Unpin this buffer object.
    ///
    /// The BO must be reserved before calling this.
    pub fn unpin(&self) {
        // SAFETY: `self.bo` is valid per type invariant. Caller must hold reservation.
        unsafe { bindings::ttm_bo_unpin(self.bo.as_ptr()) };
    }

    /// Map this buffer object for CPU access.
    ///
    /// Returns the mapped address via an `iosys_map`. The BO must be reserved.
    pub fn vmap(&self) -> Result<bindings::iosys_map> {
        let mut map = bindings::iosys_map::default();
        // SAFETY: `self.bo` is valid per type invariant.
        to_result(unsafe { bindings::ttm_bo_vmap(self.bo.as_ptr(), &mut map) })?;
        Ok(map)
    }

    /// Unmap a previously mapped buffer object.
    ///
    /// The BO must be reserved.
    pub fn vunmap(&self, map: &mut bindings::iosys_map) {
        // SAFETY: `self.bo` is valid per type invariant, `map` was returned from `vmap`.
        unsafe { bindings::ttm_bo_vunmap(self.bo.as_ptr(), map) };
    }
}

impl<T: TtmDeviceOps> Drop for TtmBo<T> {
    fn drop(&mut self) {
        // SAFETY: The type invariant guarantees the BO is valid with non-zero refcount.
        unsafe { bindings::ttm_bo_fini(self.bo.as_ptr()) };
    }
}

// SAFETY: TTM BOs are refcounted and protected by dma_resv locks.
unsafe impl<T: TtmDeviceOps> Send for TtmBo<T> {}
// SAFETY: TTM BOs are refcounted and protected by dma_resv locks.
unsafe impl<T: TtmDeviceOps> Sync for TtmBo<T> {}
