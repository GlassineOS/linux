/* SPDX-License-Identifier: GPL-2.0+ */
#include <drm/drm_ioctl.h>

struct drm_framebuffer;
struct drm_mxc_epdc_submit;
struct mxc_epdc;

#define MXC_EPDC_NUM_IOCTLS 2

extern const struct drm_ioctl_desc mxc_epdc_ioctls[MXC_EPDC_NUM_IOCTLS];

int mxc_epdc_check_submit(struct mxc_epdc *priv,
			  const struct drm_mxc_epdc_submit *args);
int mxc_epdc_check_fb(const struct drm_mxc_epdc_submit *args,
		      const struct drm_framebuffer *fb, size_t size);
