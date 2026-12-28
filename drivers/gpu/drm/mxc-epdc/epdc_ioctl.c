// SPDX-License-Identifier: GPL-2.0+
/*
 * The driver's own ioctls, see include/uapi/drm/mxc_epdc_drm.h.
 */

#include <linux/string.h>

#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/mxc_epdc_drm.h>

#include "mxc_epdc.h"
#include "epdc_update.h"
#include "epdc_waveform.h"
#include "epdc_ioctl.h"

static_assert(DRM_MXC_EPDC_WAVEFORM_AUTO == WAVEFORM_MODE_AUTO);
static_assert(DRM_MXC_EPDC_UPDATE_PARTIAL == UPDATE_MODE_PARTIAL);
static_assert(DRM_MXC_EPDC_UPDATE_FULL == UPDATE_MODE_FULL);
static_assert(sizeof(struct drm_mxc_epdc_query) == 64);
static_assert(sizeof(struct drm_mxc_epdc_submit) == 48);
static_assert(sizeof(struct drm_mxc_epdc_event_done) == 40);

/* everything which can be checked without the framebuffer */
int mxc_epdc_check_submit(struct mxc_epdc *priv,
			  const struct drm_mxc_epdc_submit *args)
{
	u32 width = priv->timing.hactive.typ;
	u32 height = priv->timing.vactive.typ;

	if ((args->flags & ~(DRM_MXC_EPDC_SUBMIT_PUSH |
			     DRM_MXC_EPDC_SUBMIT_BALANCE)) ||
	    args->flags == (DRM_MXC_EPDC_SUBMIT_PUSH |
			    DRM_MXC_EPDC_SUBMIT_BALANCE) ||
	    args->reserved[0] || args->reserved[1])
		return -EINVAL;

	if (args->update_mode != DRM_MXC_EPDC_UPDATE_PARTIAL &&
	    args->update_mode != DRM_MXC_EPDC_UPDATE_FULL)
		return -EINVAL;

	/*
	 * A number the file does not have would make the controller drive the
	 * panel with whatever lies there.
	 */
	if (args->waveform_mode != DRM_MXC_EPDC_WAVEFORM_AUTO &&
	    (args->waveform_mode >= priv->num_waveform_modes ||
	     args->waveform_mode == priv->wv_modes.mode_init))
		return -EINVAL;

	if (!args->width || !args->height ||
	    args->x >= width || args->width > width - args->x ||
	    args->y >= height || args->height > height - args->y)
		return -EINVAL;

	return 0;
}

/* for a rectangle which mxc_epdc_check_submit() accepted */
int mxc_epdc_check_fb(const struct drm_mxc_epdc_submit *args,
		      const struct drm_framebuffer *fb, size_t size)
{
	unsigned int cpp = fb->format->cpp[0];
	u64 end;

	if ((fb->format->format != DRM_FORMAT_XRGB8888 &&
	     fb->format->format != DRM_FORMAT_R8) ||
	    ((fb->flags & DRM_MODE_FB_MODIFIERS) &&
	     fb->modifier != DRM_FORMAT_MOD_LINEAR))
		return -EINVAL;

	if (fb->pitches[0] % cpp || fb->offsets[0] % cpp ||
	    fb->pitches[0] / cpp < fb->width)
		return -EINVAL;

	if (args->x + args->width > fb->width ||
	    args->y + args->height > fb->height)
		return -EINVAL;

	end = fb->offsets[0] +
	      (u64)(args->y + args->height - 1) * fb->pitches[0] +
	      (u64)(args->x + args->width) * cpp;
	if (end > size)
		return -EINVAL;

	return 0;
}

static int mxc_epdc_query_ioctl(struct drm_device *drm, void *data,
				struct drm_file *file)
{
	struct mxc_epdc *priv = container_of(drm, struct mxc_epdc, drm);
	struct drm_mxc_epdc_query *args = data;
	int idx;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;

	memset(args, 0, sizeof(*args));
	args->version = DRM_MXC_EPDC_INTERFACE_VERSION;
	args->width = priv->timing.hactive.typ;
	args->height = priv->timing.vactive.typ;
	args->max_running = mxc_epdc_max_running(priv);
	args->max_pending = EPDC_MAX_REQS;
	args->num_waveform_modes = priv->num_waveform_modes;
	args->waveform_init = priv->wv_modes.mode_init;
	args->waveform_du = priv->wv_modes.mode_du;
	args->waveform_gc4 = priv->wv_modes.mode_gc4;
	args->waveform_gc8 = priv->wv_modes.mode_gc8;
	args->waveform_gc16 = priv->wv_modes.mode_gc16;
	args->waveform_gc32 = priv->wv_modes.mode_gc32;
	args->temperature_index =
		mxc_epdc_fb_get_temp_index(priv, TEMP_USE_AMBIENT);

	drm_dev_exit(idx);
	return 0;
}

static int mxc_epdc_submit_ioctl(struct drm_device *drm, void *data,
				 struct drm_file *file)
{
	struct mxc_epdc *priv = container_of(drm, struct mxc_epdc, drm);
	const struct drm_mxc_epdc_submit *args = data;
	struct drm_gem_dma_object *gem;
	struct drm_framebuffer *fb;
	struct drm_rect clip;
	int ret, idx;

	ret = mxc_epdc_check_submit(priv, args);
	if (ret)
		return ret;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;

	/* a lessee is a master too, but only of what it has leased */
	if (!drm_crtc_find(drm, file, priv->pipe.crtc.base.id)) {
		ret = -EACCES;
		goto out;
	}

	fb = drm_framebuffer_lookup(drm, file, args->fb_id);
	if (!fb) {
		ret = -ENOENT;
		goto out;
	}

	gem = drm_fb_dma_get_gem_obj(fb, 0);
	ret = mxc_epdc_check_fb(args, fb, gem->base.size);
	/* imported buffers have no kernel mapping */
	if (!ret && !gem->vaddr)
		ret = -EINVAL;
	if (!ret) {
		drm_rect_init(&clip, args->x, args->y,
			      args->width, args->height);
		ret = mxc_epdc_queue_update(priv, &clip, fb->pitches[0],
					    fb->format->cpp[0],
					    gem->vaddr + fb->offsets[0],
					    args->waveform_mode,
					    args->update_mode,
					    file, args->cookie, args->flags);
	}

	drm_framebuffer_put(fb);
out:
	drm_dev_exit(idx);
	return ret;
}

const struct drm_ioctl_desc mxc_epdc_ioctls[MXC_EPDC_NUM_IOCTLS] = {
	DRM_IOCTL_DEF_DRV(MXC_EPDC_QUERY, mxc_epdc_query_ioctl, 0),
	DRM_IOCTL_DEF_DRV(MXC_EPDC_SUBMIT, mxc_epdc_submit_ioctl, DRM_MASTER),
};
