// SPDX-License-Identifier: GPL-2.0 OR MIT

//! TTM resource and resource manager abstractions.

use crate::bindings;

/// A TTM resource representing an allocated region in a memory domain.
///
/// # Invariants
///
/// The pointer is valid and points to an initialized `struct ttm_resource`.
pub struct TtmResource {
    ptr: *mut bindings::ttm_resource,
}

impl TtmResource {
    /// Wrap a raw ttm_resource pointer.
    ///
    /// # Safety
    ///
    /// `ptr` must be a valid pointer to an initialized `struct ttm_resource`.
    pub unsafe fn from_raw(ptr: *mut bindings::ttm_resource) -> Self {
        Self { ptr }
    }

    /// Return the raw pointer.
    pub fn as_raw(&self) -> *mut bindings::ttm_resource {
        self.ptr
    }

    /// The start offset of this resource.
    pub fn start(&self) -> usize {
        // SAFETY: pointer is valid per type invariant.
        unsafe { (*self.ptr).start }
    }

    /// The size of this resource in bytes.
    pub fn size(&self) -> usize {
        // SAFETY: pointer is valid per type invariant.
        unsafe { (*self.ptr).size }
    }

    /// The memory type of this resource.
    pub fn mem_type(&self) -> u32 {
        // SAFETY: pointer is valid per type invariant.
        unsafe { (*self.ptr).mem_type }
    }
}

/// Trait for custom TTM resource manager backends.
///
/// # Safety
///
/// Implementors must ensure that `alloc` returns properly initialized
/// `ttm_resource` pointers, and `free` correctly releases them.
pub unsafe trait TtmResourceManagerOps {
    /// Allocate a resource from this manager.
    ///
    /// # Safety
    ///
    /// `bo` and `place` must be valid pointers.
    unsafe fn alloc(
        man: *mut bindings::ttm_resource_manager,
        bo: *mut bindings::ttm_buffer_object,
        place: *const bindings::ttm_place,
        res: *mut *mut bindings::ttm_resource,
    ) -> i32;

    /// Free a previously allocated resource.
    ///
    /// # Safety
    ///
    /// `res` must be a pointer returned from `alloc`.
    unsafe fn free(man: *mut bindings::ttm_resource_manager, res: *mut bindings::ttm_resource);
}

/// A TTM resource manager for a memory domain.
pub struct TtmResourceManager;

impl TtmResourceManager {
    /// Initialize a resource manager.
    ///
    /// # Safety
    ///
    /// `man` must point to valid, uninitialized memory for a `ttm_resource_manager`.
    /// `bdev` must be a valid pointer to an initialized `ttm_device`.
    pub unsafe fn init(
        man: *mut bindings::ttm_resource_manager,
        bdev: *mut bindings::ttm_device,
        size: u64,
    ) {
        // SAFETY: Caller guarantees pointers are valid.
        unsafe { bindings::ttm_resource_manager_init(man, bdev, size) };
    }

    /// Register a resource manager with the TTM device for a given memory type.
    ///
    /// # Safety
    ///
    /// `bdev` and `manager` must be valid pointers.
    pub unsafe fn set_driver_manager(
        bdev: *mut bindings::ttm_device,
        mem_type: i32,
        manager: *mut bindings::ttm_resource_manager,
    ) {
        // SAFETY: Caller guarantees pointers are valid.
        unsafe { bindings::ttm_set_driver_manager(bdev, mem_type, manager) };
    }

    /// Set the in-use flag for a resource manager.
    ///
    /// # Safety
    ///
    /// `man` must be a valid pointer to an initialized `ttm_resource_manager`.
    pub unsafe fn set_used(man: *mut bindings::ttm_resource_manager, used: bool) {
        // SAFETY: Caller guarantees pointer is valid.
        unsafe { bindings::ttm_resource_manager_set_used(man, used) };
    }

    /// Generate a `ttm_resource_manager_func` vtable from a `TtmResourceManagerOps` impl.
    pub const fn funcs<T: TtmResourceManagerOps>() -> bindings::ttm_resource_manager_func {
        extern "C" fn alloc_callback<T: TtmResourceManagerOps>(
            man: *mut bindings::ttm_resource_manager,
            bo: *mut bindings::ttm_buffer_object,
            place: *const bindings::ttm_place,
            res: *mut *mut bindings::ttm_resource,
        ) -> core::ffi::c_int {
            // SAFETY: TTM always passes valid pointers to this callback.
            unsafe { T::alloc(man, bo, place, res) }
        }

        extern "C" fn free_callback<T: TtmResourceManagerOps>(
            man: *mut bindings::ttm_resource_manager,
            res: *mut bindings::ttm_resource,
        ) {
            // SAFETY: TTM always passes valid pointers to this callback.
            unsafe { T::free(man, res) };
        }

        bindings::ttm_resource_manager_func {
            alloc: Some(alloc_callback::<T>),
            free: Some(free_callback::<T>),
            intersects: None,
            compatible: None,
            debug: None,
        }
    }
}
