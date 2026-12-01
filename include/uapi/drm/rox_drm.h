/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */

#ifndef __ROX_DRM_H__
#define __ROX_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/*
 * Testing-only uAPI for the ROX bring-up driver. None of this is stable.
 */

/**
 * struct rox_gem_create - create a shmem-backed GEM object
 */
struct rox_gem_create {
	/** @size: object size in bytes */
	__u64 size;
	/** @handle: returned GEM handle */
	__u32 handle;
	__u32 pad;
};

/**
 * struct rox_gem_info - query GEM object metadata
 */
struct rox_gem_info {
	/** @handle: GEM handle */
	__u32 handle;
	__u32 pad;
	/** @size: object size in bytes */
	__u64 size;
	/** @offset: mmap offset for this object */
	__u64 offset;
};

/**
 * struct rox_fill - fill a GEM object with a 32-bit pattern via the SDMA
 *
 * Maps the object's pages into the GART (once), submits SDMA CONSTANT_FILL
 * packets covering the whole object, emits a fence and blocks until the
 * fence's interrupt-driven completion. Userspace can then mmap the object
 * and verify the pattern.
 */
struct rox_fill {
	/** @handle: GEM handle */
	__u32 handle;
	__u32 pad;
	/** @value: 32-bit fill pattern */
	__u64 value;
};

#define ROX_GEM_CREATE		0x00
#define ROX_GEM_INFO		0x01
#define ROX_FILL		0x02

/* Note: this is an enum so that it can be resolved by Rust bindgen. */
enum {
	DRM_IOCTL_ROX_GEM_CREATE	= DRM_IOWR(DRM_COMMAND_BASE + ROX_GEM_CREATE,
						   struct rox_gem_create),
	DRM_IOCTL_ROX_GEM_INFO		= DRM_IOWR(DRM_COMMAND_BASE + ROX_GEM_INFO,
						   struct rox_gem_info),
	DRM_IOCTL_ROX_FILL		= DRM_IOWR(DRM_COMMAND_BASE + ROX_FILL,
						   struct rox_fill),
};

#if defined(__cplusplus)
}
#endif

#endif /* __ROX_DRM_H__ */
