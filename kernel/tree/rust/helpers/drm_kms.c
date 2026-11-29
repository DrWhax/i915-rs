// SPDX-License-Identifier: GPL-2.0

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_client_event.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/clients/drm_client_setup.h>
#include <linux/backlight.h>
#include <linux/device.h>
#include <linux/dma-resv.h>
#include <linux/pagemap.h>
#include <linux/shmem_fs.h>
#include <linux/shrinker.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

#ifdef CONFIG_DRM

__rust_helper void rust_helper_drm_plane_helper_add(struct drm_plane *plane,
						    const struct drm_plane_helper_funcs *funcs)
{
	drm_plane_helper_add(plane, funcs);
}

__rust_helper void rust_helper_drm_crtc_helper_add(struct drm_crtc *crtc,
						   const struct drm_crtc_helper_funcs *funcs)
{
	drm_crtc_helper_add(crtc, funcs);
}

__rust_helper void rust_helper_drm_connector_helper_add(struct drm_connector *connector,
							const struct drm_connector_helper_funcs *funcs)
{
	drm_connector_helper_add(connector, funcs);
}

__rust_helper struct drm_plane_state *
rust_helper_drm_atomic_get_new_plane_state(const struct drm_atomic_commit *state,
					   struct drm_plane *plane)
{
	return drm_atomic_get_new_plane_state(state, plane);
}

__rust_helper struct drm_crtc_state *
rust_helper_drm_atomic_get_new_crtc_state(const struct drm_atomic_commit *state,
					  struct drm_crtc *crtc)
{
	return drm_atomic_get_new_crtc_state(state, crtc);
}

__rust_helper u32 rust_helper_drm_crtc_mask(const struct drm_crtc *crtc)
{
	return drm_crtc_mask(crtc);
}

__rust_helper void rust_helper_drm_crtc_commit_vblank_event(struct drm_crtc *crtc,
							    struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (drm_crtc_vblank_get(crtc) == 0)
		drm_crtc_arm_vblank_event(crtc, event);
	else
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

__rust_helper void rust_helper_drm_crtc_send_vblank_event_locked(struct drm_crtc *crtc,
								 struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

__rust_helper u32 rust_helper_drm_fb_fourcc(const struct drm_framebuffer *fb)
{
	return fb && fb->format ? fb->format->format : 0;
}

__rust_helper int rust_helper_backlight_get_brightness(struct backlight_device *bd)
{
	return backlight_get_brightness(bd);
}

__rust_helper int rust_helper_drmm_add_action_or_reset(struct drm_device *dev,
						       void (*action)(struct drm_device *, void *),
						       void *data)
{
	return drmm_add_action_or_reset(dev, action, data);
}

__rust_helper void rust_helper_drm_client_dev_unregister(struct drm_device *dev)
{
	drm_client_dev_unregister(dev);
}

__rust_helper void rust_helper_drm_fdinfo_print_engine(struct drm_printer *p,
						       const char *name,
						       u64 ns)
{
	drm_printf(p, "drm-engine-%s:\t%llu ns\n", name, (unsigned long long)ns);
}

__rust_helper void rust_helper_drm_show_memory_stats(struct drm_printer *p,
						     struct drm_file *file)
{
	drm_show_memory_stats(p, file);
}

/*
 * Standard Intel i915-compatible sysfs GPU telemetry attributes attached to
 * `/sys/class/drm/cardN/` (gt_*_freq_mhz, rc6_residency_ms, gt_busy_*_ns).
 */
typedef u64 (*rust_telemetry_read_fn)(void *ctx, u32 attr_id);
typedef int (*rust_telemetry_write_fn)(void *ctx, u32 attr_id, u64 value);

#define RUST_TELEMETRY_NUM_ATTRS 12

struct rust_telemetry_group;

struct rust_telemetry_attr {
	struct device_attribute dev_attr;
	struct rust_telemetry_group *owner;
	u32 id;
};

struct rust_telemetry_group {
	struct device *kdev;
	void *ctx;
	rust_telemetry_read_fn read_fn;
	rust_telemetry_write_fn write_fn;
	struct rust_telemetry_attr attrs[RUST_TELEMETRY_NUM_ATTRS];
	struct attribute *attr_ptrs[RUST_TELEMETRY_NUM_ATTRS + 1];
	struct attribute_group group;
};

static ssize_t rust_telemetry_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct rust_telemetry_attr *ra =
		container_of(attr, struct rust_telemetry_attr, dev_attr);
	u64 val = ra->owner->read_fn(ra->owner->ctx, ra->id);

	return sysfs_emit(buf, "%llu\n", (unsigned long long)val);
}

static ssize_t rust_telemetry_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct rust_telemetry_attr *ra =
		container_of(attr, struct rust_telemetry_attr, dev_attr);
	u64 val = 0;
	int ret;

	if (!ra->owner->write_fn)
		return -EACCES;
	ret = kstrtou64(buf, 0, &val);
	if (ret)
		return ret;
	ret = ra->owner->write_fn(ra->owner->ctx, ra->id, val);
	return ret < 0 ? ret : (ssize_t)count;
}

__rust_helper void *rust_helper_drm_telemetry_register(struct drm_device *drm,
						       void *ctx,
						       rust_telemetry_read_fn read_fn,
						       rust_telemetry_write_fn write_fn)
{
	static const char *const names[RUST_TELEMETRY_NUM_ATTRS] = {
		"gt_cur_freq_mhz",
		"gt_act_freq_mhz",
		"gt_min_freq_mhz",
		"gt_max_freq_mhz",
		"gt_boost_freq_mhz",
		"gt_RP0_freq_mhz",
		"gt_RP1_freq_mhz",
		"gt_RPn_freq_mhz",
		"rc6_residency_ms",
		"gt_busy_render_ns",
		"gt_busy_video_ns",
		"gt_busy_enhance_ns",
	};
	static const umode_t modes[RUST_TELEMETRY_NUM_ATTRS] = {
		0444, 0444, 0644, 0644, 0444, 0444,
		0444, 0444, 0444, 0444, 0444, 0444,
	};
	struct rust_telemetry_group *g;
	struct device *kdev;
	int i, ret;

	if (!drm || !drm->primary || !drm->primary->kdev || !read_fn)
		return NULL;
	kdev = drm->primary->kdev;
	g = kzalloc(sizeof(*g), GFP_KERNEL);
	if (!g)
		return NULL;
	g->kdev = kdev;
	g->ctx = ctx;
	g->read_fn = read_fn;
	g->write_fn = write_fn;
	for (i = 0; i < RUST_TELEMETRY_NUM_ATTRS; i++) {
		sysfs_attr_init(&g->attrs[i].dev_attr.attr);
		g->attrs[i].dev_attr.attr.name = names[i];
		g->attrs[i].dev_attr.attr.mode = modes[i];
		g->attrs[i].dev_attr.show = rust_telemetry_show;
		g->attrs[i].dev_attr.store = (modes[i] & 0222) ? rust_telemetry_store : NULL;
		g->attrs[i].owner = g;
		g->attrs[i].id = i;
		g->attr_ptrs[i] = &g->attrs[i].dev_attr.attr;
	}
	g->attr_ptrs[RUST_TELEMETRY_NUM_ATTRS] = NULL;
	g->group.attrs = g->attr_ptrs;
	ret = sysfs_create_group(&kdev->kobj, &g->group);
	if (ret) {
		kfree(g);
		return NULL;
	}
	return g;
}

__rust_helper void rust_helper_drm_telemetry_unregister(void *handle)
{
	struct rust_telemetry_group *g = handle;

	if (!g)
		return;
	sysfs_remove_group(&g->kdev->kobj, &g->group);
	kfree(g);
}

/*
 * Memory-pressure shrinker and non-blocking GEM shmem purge helper.
 */
typedef unsigned long (*rust_shrinker_count_fn)(void *ctx);
typedef unsigned long (*rust_shrinker_scan_fn)(void *ctx, unsigned long nr_to_scan);

struct rust_shrinker_ctx {
	struct shrinker *shrinker;
	void *ctx;
	rust_shrinker_count_fn count_fn;
	rust_shrinker_scan_fn scan_fn;
};

static unsigned long rust_shrinker_count(struct shrinker *s,
					 struct shrink_control *sc)
{
	struct rust_shrinker_ctx *rc = s->private_data;

	return rc->count_fn(rc->ctx);
}

static unsigned long rust_shrinker_scan(struct shrinker *s,
					struct shrink_control *sc)
{
	struct rust_shrinker_ctx *rc = s->private_data;

	return rc->scan_fn(rc->ctx, sc->nr_to_scan);
}

__rust_helper void *rust_helper_drm_shrinker_register(void *ctx,
						      rust_shrinker_count_fn count_fn,
						      rust_shrinker_scan_fn scan_fn)
{
	struct rust_shrinker_ctx *rc;
	struct shrinker *s;

	if (!count_fn || !scan_fn)
		return NULL;
	rc = kzalloc(sizeof(*rc), GFP_KERNEL);
	if (!rc)
		return NULL;
	s = shrinker_alloc(0, "drm-i915_rs");
	if (!s) {
		kfree(rc);
		return NULL;
	}
	rc->shrinker = s;
	rc->ctx = ctx;
	rc->count_fn = count_fn;
	rc->scan_fn = scan_fn;
	s->count_objects = rust_shrinker_count;
	s->scan_objects = rust_shrinker_scan;
	s->private_data = rc;
	shrinker_register(s);
	return rc;
}

__rust_helper void rust_helper_drm_shrinker_unregister(void *handle)
{
	struct rust_shrinker_ctx *rc = handle;

	if (!rc)
		return;
	shrinker_free(rc->shrinker);
	kfree(rc);
}

__rust_helper unsigned long rust_helper_drm_gem_shmem_try_purge(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem = to_drm_gem_shmem_obj(obj);
	unsigned long pages = 0;

	if (!obj || !dma_resv_trylock(obj->resv))
		return 0;
	if (!obj->dma_buf && !drm_gem_is_imported(obj) &&
	    !refcount_read(&shmem->pages_pin_count) &&
	    !refcount_read(&shmem->vmap_use_count) &&
	    dma_resv_test_signaled(obj->resv, DMA_RESV_USAGE_BOOKKEEP)) {
		if (shmem->sgt && shmem->pages &&
		    refcount_read(&shmem->pages_use_count) == 1) {
			shmem->madv = 1;
			drm_gem_shmem_purge_locked(shmem);
			pages = obj->size >> PAGE_SHIFT;
		} else if (!shmem->sgt && !shmem->pages &&
			   !refcount_read(&shmem->pages_use_count) &&
			   obj->filp) {
			shmem->madv = -1;
			drm_vma_node_unmap(&obj->vma_node,
					   obj->dev->anon_inode->i_mapping);
			drm_gem_free_mmap_offset(obj);
			shmem_truncate_range(file_inode(obj->filp), 0, (loff_t)-1);
			invalidate_mapping_pages(file_inode(obj->filp)->i_mapping,
						 0, (loff_t)-1);
			pages = obj->size >> PAGE_SHIFT;
		}
	}
	dma_resv_unlock(obj->resv);
	return pages;
}

#endif /* CONFIG_DRM */
