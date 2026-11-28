/* SPDX-License-Identifier: MIT */
/*
 * The i915-rs kernel driver speaks the i915 interface (i915_drm.h), the
 * part of it that Mesa and this project's decoder use. The kernel's Rust
 * ioctl tables need one named constant per ioctl number, without gaps: this
 * file gives every i915 number one, standing either for the i915 ioctl of
 * that number or for "not available here".
 */
#ifndef __I915_RS_DRM_H__
#define __I915_RS_DRM_H__

#include "drm.h"
#include "i915_drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/*
 * drm_i915_getparam.param, in addition to i915's: has the driver verify that
 * the engines' registers are as it set them; fails with EIO if not. For
 * tests that attack the isolation between clients. The value is 0.
 */
#define I915_RS_PARAM_SELF_CHECK	0x76640001

/* The frequency the GPU is running at, in MHz. */
#define I915_RS_PARAM_FREQUENCY	0x76640002

/* Milliseconds the GPU has spent powered down (render C6) since its last reset. */
#define I915_RS_PARAM_C6_RESIDENCY	0x76640003

/* Argument of the ioctl numbers that are not available. */
struct drm_i915_rs_unused {
	__u64 pad;
};

enum {
	DRM_IOCTL_I915_RS_00 = DRM_IOWR(DRM_COMMAND_BASE + 0x00, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_01 = DRM_IOWR(DRM_COMMAND_BASE + 0x01, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_02 = DRM_IOWR(DRM_COMMAND_BASE + 0x02, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_03 = DRM_IOWR(DRM_COMMAND_BASE + 0x03, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_04 = DRM_IOWR(DRM_COMMAND_BASE + 0x04, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_05 = DRM_IOWR(DRM_COMMAND_BASE + 0x05, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_06 = DRM_IOCTL_I915_GETPARAM,
	DRM_IOCTL_I915_RS_07 = DRM_IOWR(DRM_COMMAND_BASE + 0x07, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_08 = DRM_IOWR(DRM_COMMAND_BASE + 0x08, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_09 = DRM_IOWR(DRM_COMMAND_BASE + 0x09, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_0A = DRM_IOWR(DRM_COMMAND_BASE + 0x0a, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_0B = DRM_IOWR(DRM_COMMAND_BASE + 0x0b, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_0C = DRM_IOWR(DRM_COMMAND_BASE + 0x0c, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_0D = DRM_IOWR(DRM_COMMAND_BASE + 0x0d, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_0E = DRM_IOWR(DRM_COMMAND_BASE + 0x0e, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_0F = DRM_IOWR(DRM_COMMAND_BASE + 0x0f, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_10 = DRM_IOWR(DRM_COMMAND_BASE + 0x10, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_11 = DRM_IOWR(DRM_COMMAND_BASE + 0x11, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_12 = DRM_IOWR(DRM_COMMAND_BASE + 0x12, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_13 = DRM_IOWR(DRM_COMMAND_BASE + 0x13, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_14 = DRM_IOWR(DRM_COMMAND_BASE + 0x14, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_15 = DRM_IOWR(DRM_COMMAND_BASE + 0x15, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_16 = DRM_IOWR(DRM_COMMAND_BASE + 0x16, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_17 = DRM_IOCTL_I915_GEM_BUSY,
	DRM_IOCTL_I915_RS_18 = DRM_IOWR(DRM_COMMAND_BASE + 0x18, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_19 = DRM_IOWR(DRM_COMMAND_BASE + 0x19, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_1A = DRM_IOWR(DRM_COMMAND_BASE + 0x1a, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_1B = DRM_IOCTL_I915_GEM_CREATE,
	DRM_IOCTL_I915_RS_1C = DRM_IOWR(DRM_COMMAND_BASE + 0x1c, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_1D = DRM_IOWR(DRM_COMMAND_BASE + 0x1d, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_1E = DRM_IOWR(DRM_COMMAND_BASE + 0x1e, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_1F = DRM_IOCTL_I915_GEM_SET_DOMAIN,
	DRM_IOCTL_I915_RS_20 = DRM_IOWR(DRM_COMMAND_BASE + 0x20, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_21 = DRM_IOCTL_I915_GEM_SET_TILING,
	DRM_IOCTL_I915_RS_22 = DRM_IOCTL_I915_GEM_GET_TILING,
	DRM_IOCTL_I915_RS_23 = DRM_IOCTL_I915_GEM_GET_APERTURE,
	DRM_IOCTL_I915_RS_24 = DRM_IOCTL_I915_GEM_MMAP_OFFSET,
	DRM_IOCTL_I915_RS_25 = DRM_IOWR(DRM_COMMAND_BASE + 0x25, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_26 = DRM_IOCTL_I915_GEM_MADVISE,
	DRM_IOCTL_I915_RS_27 = DRM_IOWR(DRM_COMMAND_BASE + 0x27, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_28 = DRM_IOWR(DRM_COMMAND_BASE + 0x28, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_29 = DRM_IOCTL_I915_GEM_EXECBUFFER2_WR,
	DRM_IOCTL_I915_RS_2A = DRM_IOWR(DRM_COMMAND_BASE + 0x2a, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_2B = DRM_IOWR(DRM_COMMAND_BASE + 0x2b, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_2C = DRM_IOCTL_I915_GEM_WAIT,
	DRM_IOCTL_I915_RS_2D = DRM_IOCTL_I915_GEM_CONTEXT_CREATE_EXT,
	DRM_IOCTL_I915_RS_2E = DRM_IOCTL_I915_GEM_CONTEXT_DESTROY,
	DRM_IOCTL_I915_RS_2F = DRM_IOWR(DRM_COMMAND_BASE + 0x2f, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_30 = DRM_IOWR(DRM_COMMAND_BASE + 0x30, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_31 = DRM_IOCTL_I915_REG_READ,
	DRM_IOCTL_I915_RS_32 = DRM_IOCTL_I915_GET_RESET_STATS,
	DRM_IOCTL_I915_RS_33 = DRM_IOWR(DRM_COMMAND_BASE + 0x33, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_34 = DRM_IOCTL_I915_GEM_CONTEXT_GETPARAM,
	DRM_IOCTL_I915_RS_35 = DRM_IOCTL_I915_GEM_CONTEXT_SETPARAM,
	DRM_IOCTL_I915_RS_36 = DRM_IOWR(DRM_COMMAND_BASE + 0x36, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_37 = DRM_IOWR(DRM_COMMAND_BASE + 0x37, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_38 = DRM_IOWR(DRM_COMMAND_BASE + 0x38, struct drm_i915_rs_unused),
	DRM_IOCTL_I915_RS_39 = DRM_IOCTL_I915_QUERY,
	DRM_IOCTL_I915_RS_3A = DRM_IOCTL_I915_GEM_VM_CREATE,
	DRM_IOCTL_I915_RS_3B = DRM_IOCTL_I915_GEM_VM_DESTROY,
	DRM_IOCTL_I915_RS_3C = DRM_IOCTL_I915_GEM_CREATE_EXT,
};

#if defined(__cplusplus)
}
#endif

#endif /* __I915_RS_DRM_H__ */
