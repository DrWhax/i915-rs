/* SPDX-License-Identifier: MIT */
/*
 * User-space interface of the i915-vdec kernel driver: buffers, batch
 * submission and completion on the video engine of an Intel GPU.
 */
#ifndef __I915_VDEC_DRM_H__
#define __I915_VDEC_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* drm_i915_vdec_getparam.param */
#define I915_VDEC_PARAM_CHIPSET_ID	0x0	/* PCI device id of the GPU */
#define I915_VDEC_PARAM_VA_SIZE		0x1	/* bytes of GPU address space per client */
/*
 * Has the driver verify that the caller's page tables and the engine's
 * registers are exactly as it set them; fails with EIO if not. For tests
 * that attack the isolation. The value is 0.
 */
#define I915_VDEC_PARAM_SELF_CHECK	0x2

struct drm_i915_vdec_getparam {
	__u64 param;
	__u64 value;
};

/*
 * Creates a zeroed buffer of @size bytes (rounded up to whole pages) and maps
 * it for the GPU at @gpu_addr in the calling client's address space. mmap()
 * the device at @mmap_offset to reach it from the CPU. Closing the handle
 * (DRM_IOCTL_GEM_CLOSE) takes the buffer away from the GPU again.
 */
struct drm_i915_vdec_gem_create {
	__u64 size;
	__u32 handle;
	__u32 pad;
	__u64 gpu_addr;
	__u64 mmap_offset;
};

/*
 * Runs the first @batch_len bytes of buffer @handle on engine @engine and
 * waits until it has finished. Fails with ETIMEDOUT if the batch did not
 * finish within @timeout_ms; the engine has then been reset.
 */
/* drm_i915_vdec_exec.engine */
#define I915_VDEC_ENGINE_VIDEO		0x0	/* video decode */
#define I915_VDEC_ENGINE_ENHANCE	0x1	/* scaling and format conversion */
#define I915_VDEC_ENGINE_RENDER		0x2	/* 3D rendering */

struct drm_i915_vdec_exec {
	__u32 handle;
	__u32 batch_len;
	__u32 timeout_ms;
	__u32 engine;
};

#define DRM_I915_VDEC_GETPARAM		0x00
#define DRM_I915_VDEC_GEM_CREATE	0x01
#define DRM_I915_VDEC_EXEC		0x02

enum {
	DRM_IOCTL_I915_VDEC_GETPARAM	= DRM_IOWR(DRM_COMMAND_BASE + DRM_I915_VDEC_GETPARAM,
						   struct drm_i915_vdec_getparam),
	DRM_IOCTL_I915_VDEC_GEM_CREATE	= DRM_IOWR(DRM_COMMAND_BASE + DRM_I915_VDEC_GEM_CREATE,
						   struct drm_i915_vdec_gem_create),
	DRM_IOCTL_I915_VDEC_EXEC	= DRM_IOW(DRM_COMMAND_BASE + DRM_I915_VDEC_EXEC,
						  struct drm_i915_vdec_exec),
};

#if defined(__cplusplus)
}
#endif

#endif /* __I915_VDEC_DRM_H__ */
