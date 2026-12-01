// SPDX-License-Identifier: GPL-2.0 OR MIT

//! TTM placement specification.

use crate::bindings;

/// System memory placement.
pub const PL_SYSTEM: u32 = bindings::TTM_PL_SYSTEM;
/// GTT (translation table) memory placement.
pub const PL_TT: u32 = bindings::TTM_PL_TT;
/// VRAM memory placement.
pub const PL_VRAM: u32 = bindings::TTM_PL_VRAM;

/// Require the placement to be contiguous.
pub const PL_FLAG_CONTIGUOUS: u32 = bindings::TTM_PL_FLAG_CONTIGUOUS;
/// Allocate from the top of the memory region downwards.
pub const PL_FLAG_TOPDOWN: u32 = bindings::TTM_PL_FLAG_TOPDOWN;

/// A TTM placement entry specifying a memory type and constraints.
#[repr(transparent)]
pub struct TtmPlace(bindings::ttm_place);

impl TtmPlace {
    /// Create a new placement for a given memory type.
    pub const fn new(mem_type: u32) -> Self {
        Self(bindings::ttm_place {
            fpfn: 0,
            lpfn: 0,
            mem_type,
            flags: 0,
        })
    }

    /// Set placement flags.
    pub const fn flags(mut self, flags: u32) -> Self {
        self.0.flags = flags;
        self
    }

    /// Get the raw C representation of this placement.
    pub fn as_raw(&self) -> &bindings::ttm_place {
        &self.0
    }
}

/// A set of placement preferences for a buffer object.
pub struct TtmPlacement<'a> {
    inner: bindings::ttm_placement,
    _places: core::marker::PhantomData<&'a [TtmPlace]>,
}

impl<'a> TtmPlacement<'a> {
    /// Create a new placement from a slice of places.
    pub fn new(places: &'a [TtmPlace]) -> Self {
        Self {
            inner: bindings::ttm_placement {
                num_placement: places.len() as u32,
                placement: places.as_ptr().cast(),
            },
            _places: core::marker::PhantomData,
        }
    }

    /// Get the mutable raw C representation of this placement.
    pub(crate) fn as_raw_mut(&mut self) -> *mut bindings::ttm_placement {
        &mut self.inner
    }
}
