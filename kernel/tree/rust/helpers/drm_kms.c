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
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/clients/drm_client_setup.h>
#include <linux/backlight.h>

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

#endif /* CONFIG_DRM */
