// SPDX-License-Identifier: GPL-2.0+
// Copyright (C) 2020 Andreas Kemnade

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/of_graph.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/vmalloc.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/clients/drm_client_setup.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fbdev_ttm.h>
#include <drm/drm_file.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>

#include <drm/drm_ioctl.h>
#include <drm/drm_panel.h>
#include <drm/drm_prime.h>
#include <drm/drm_probe_helper.h>
#include "mxc_epdc.h"
#include "epdc_hw.h"
#include "epdc_ioctl.h"
#include "epdc_update.h"
#include "epdc_waveform.h"

#define DRIVER_NAME "mxc_epdc"
#define DRIVER_DESC "IMX EPDC"
#define DRIVER_MAJOR 1
#define DRIVER_MINOR 0
#define DRIVER_PATCHLEVEL 0

#define to_mxc_epdc(x) container_of(x, struct mxc_epdc, drm)

static const struct drm_mode_config_funcs mxc_epdc_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check	   = drm_atomic_helper_check,
	.atomic_commit	  = drm_atomic_helper_commit,
};

static struct mxc_epdc *
drm_pipe_to_mxc_epdc(struct drm_simple_display_pipe *pipe)
{
	return container_of(pipe, struct mxc_epdc, pipe);
}

static struct mxc_epdc *
drm_connector_to_mxc_epdc(struct drm_connector *connector)
{
	return container_of(connector, struct mxc_epdc, connector);
}

static void mxc_epdc_setup_mode_config(struct drm_device *drm)
{
	drm_mode_config_init(drm);

	drm->mode_config.min_width = 0;
	drm->mode_config.min_height = 0;
	/*
	 * Maximum update buffer image width due to v2.0 and v2.1 errata
	 * ERR005313.
	 */
	drm->mode_config.max_width = 2047;
	drm->mode_config.max_height = 2048;
	drm->mode_config.funcs = &mxc_epdc_mode_config_funcs;
}


DEFINE_DRM_GEM_DMA_FOPS(fops);

static int mxc_epdc_get_modes(struct drm_connector *connector)
{
	struct mxc_epdc *priv = drm_connector_to_mxc_epdc(connector);
	struct drm_display_mode *mode;
	struct videomode vm;

	videomode_from_timing(&priv->timing, &vm);
	mode = drm_mode_create(connector->dev);
	if (!mode) {
		dev_err(priv->drm.dev, "failed to add mode\n");
		return 0;
	}

	drm_display_mode_from_videomode(&vm, mode);
	mode->type |= DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	mode->width_mm = priv->width_mm;
	mode->height_mm = priv->height_mm;
	connector->display_info.width_mm = priv->width_mm;
	connector->display_info.height_mm = priv->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct
drm_connector_helper_funcs mxc_epdc_connector_helper_funcs = {
	.get_modes = mxc_epdc_get_modes,
};

static const struct drm_connector_funcs mxc_epdc_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy  = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

int mxc_epdc_output(struct drm_device *drm)
{
	struct mxc_epdc *priv = to_mxc_epdc(drm);
	int ret;

	priv->connector.dpms = DRM_MODE_DPMS_OFF;
	priv->connector.polled = 0;
	drm_connector_helper_add(&priv->connector,
				 &mxc_epdc_connector_helper_funcs);
	ret = drm_connector_init(drm, &priv->connector,
				 &mxc_epdc_connector_funcs,
				 DRM_MODE_CONNECTOR_Unknown);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "vscan-holdoff",
				   &priv->imx_mode.vscan_holdoff);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "sdoed-width",
				   &priv->imx_mode.sdoed_width);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "sdoed-delay",
				   &priv->imx_mode.sdoed_delay);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "sdoez-width",
				   &priv->imx_mode.sdoez_width);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "sdoez-delay",
				   &priv->imx_mode.sdoez_delay);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "gdclk-hp-offs",
				   &priv->imx_mode.gdclk_hp_offs);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "gdsp-offs",
				   &priv->imx_mode.gdsp_offs);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "gdoe-offs",
				   &priv->imx_mode.gdoe_offs);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "gdclk-offs",
				   &priv->imx_mode.gdclk_offs);
	if (ret)
		return ret;

	ret = of_property_read_u32(drm->dev->of_node, "num-ce",
				   &priv->imx_mode.num_ce);
	if (ret)
		return ret;

	ret = of_get_display_timing(drm->dev->of_node, "timing", &priv->timing);
	if (ret)
		return ret;

	/* 0, unknown, without them */
	of_property_read_u32(drm->dev->of_node, "width-mm", &priv->width_mm);
	of_property_read_u32(drm->dev->of_node, "height-mm", &priv->height_mm);

	return 0;
}

static void mxc_epdc_pipe_enable(struct drm_simple_display_pipe *pipe,
				   struct drm_crtc_state *crtc_state,
				   struct drm_plane_state *plane_state)
{
	struct mxc_epdc *priv = drm_pipe_to_mxc_epdc(pipe);
	struct drm_display_mode *m = &pipe->crtc.state->adjusted_mode;

	dev_info(priv->drm.dev, "Mode: %d x %d\n", m->hdisplay, m->vdisplay);
	priv->epdc_mem_width = m->hdisplay;
	priv->epdc_mem_height = m->vdisplay;
	priv->epdc_mem_virt = dma_alloc_wc(priv->drm.dev,
					   m->hdisplay * m->vdisplay,
					   &priv->epdc_mem_phys, GFP_DMA | GFP_KERNEL);
	priv->working_buffer_size = m->hdisplay * m->vdisplay * 2;
	priv->working_buffer_virt =
		dma_alloc_coherent(priv->drm.dev,
				   priv->working_buffer_size,
				   &priv->working_buffer_phys,
				   GFP_DMA | GFP_KERNEL);
	priv->staging = vzalloc(m->hdisplay * m->vdisplay);
	/* without these two, submits cannot push */
	priv->push_pixels = m->hdisplay * m->vdisplay;
	priv->push = vzalloc(priv->push_pixels);
	priv->push_line = vzalloc(m->hdisplay);

	if (priv->working_buffer_virt && priv->epdc_mem_virt && priv->staging) {
		struct drm_rect clip;
		struct drm_gem_dma_object *gem;
		int ret = mxc_epdc_init_sequence(priv, m);

		mutex_lock(&priv->queue_mutex);
		priv->failed = ret;
		priv->hw_ready = true;
		mutex_unlock(&priv->queue_mutex);
		clip.x1 = 0;
		clip.y1 = 0;
		clip.x2 = m->hdisplay;
		clip.y2 = m->vdisplay;
		gem = drm_fb_dma_get_gem_obj(plane_state->fb, 0);
		mxc_epdc_send_single_update(&clip,
					    plane_state->fb->pitches[0],
					    plane_state->fb->format->cpp[0],
					    gem->vaddr, priv);
	}

}

static void mxc_epdc_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct mxc_epdc *priv = drm_pipe_to_mxc_epdc(pipe);

	dev_dbg(priv->drm.dev, "pipe disable\n");
	mutex_lock(&priv->queue_mutex);
	priv->hw_ready = false;
	mutex_unlock(&priv->queue_mutex);
	mxc_epdc_flush_updates(priv);
	cancel_delayed_work_sync(&priv->stall_work);
	cancel_work_sync(&priv->epdc_submit_work);
	/* high voltage off before the buffers go away; 3.3 V follows later */
	mxc_epdc_rails_off(priv);
	cancel_work_sync(&priv->epdc_intr_work);

	vfree(priv->staging);
	priv->staging = NULL;
	vfree(priv->push);
	priv->push = NULL;
	vfree(priv->push_line);
	priv->push_line = NULL;

	if (priv->epdc_mem_virt) {
		dma_free_wc(priv->drm.dev, priv->epdc_mem_width * priv->epdc_mem_height,
			    priv->epdc_mem_virt, priv->epdc_mem_phys);
		priv->epdc_mem_virt = NULL;
	}

	if (priv->working_buffer_virt) {
		dma_free_wc(priv->drm.dev, priv->working_buffer_size,
			    priv->working_buffer_virt,
			    priv->working_buffer_phys);
		priv->working_buffer_virt = NULL;
	}
}

static void mxc_epdc_pipe_update(struct drm_simple_display_pipe *pipe,
				   struct drm_plane_state *old_state)
{
	struct mxc_epdc *priv = drm_pipe_to_mxc_epdc(pipe);
	struct drm_gem_dma_object *gem;
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect clip;


	dev_dbg(priv->drm.dev, "pipe update\n");
	if (!old_state->fb) {
		dev_dbg(priv->drm.dev, "no fb, nothing to update\n");
		return;
	}

	if (priv->epdc_mem_virt == NULL)
		return;

	gem = drm_fb_dma_get_gem_obj(pipe->plane.state->fb, 0);
	drm_atomic_helper_damage_iter_init(&iter, old_state, pipe->plane.state);
	drm_atomic_for_each_plane_damage(&iter, &clip) {

		dev_dbg(priv->drm.dev, "damaged: %d,%d-%d,%d\n",
			clip.x1, clip.y1, clip.x2, clip.y2);

		mxc_epdc_send_single_update(&clip,
					    pipe->plane.state->fb->pitches[0],
					    pipe->plane.state->fb->format->cpp[0],
					    gem->vaddr, priv);
	}

	return;
}

static const struct drm_simple_display_pipe_funcs mxc_epdc_funcs = {
	.enable	 = mxc_epdc_pipe_enable,
	.disable = mxc_epdc_pipe_disable,
	.update	= mxc_epdc_pipe_update,
};


static const uint32_t mxc_epdc_formats[] = {
	DRM_FORMAT_XRGB8888,
	/* one channel, taken as grey: no colours to weigh, a quarter to copy */
	DRM_FORMAT_R8,
};

/*
 * The controller never reads a framebuffer: the CPU copies it to a buffer of
 * the driver's own. So they can be cached and nothing has to be written back
 * for the device. Reading them, here and in programs which blend, is several
 * times faster than from write-combined memory.
 */
static struct drm_gem_object *
mxc_epdc_gem_create_object(struct drm_device *drm, size_t size)
{
	struct drm_gem_dma_object *obj = kzalloc(sizeof(*obj), GFP_KERNEL);

	if (!obj)
		return ERR_PTR(-ENOMEM);
	obj->map_noncoherent = true;

	return &obj->base;
}

static int mxc_epdc_push_show(struct seq_file *m, void *unused)
{
	struct drm_debugfs_entry *entry = m->private;
	struct mxc_epdc *priv = container_of(entry->dev, struct mxc_epdc, drm);
	struct mxc_epdc_push_stats st;

	mutex_lock(&priv->queue_mutex);
	mxc_epdc_push_stats(priv, priv->push_pixels, &st);
	mutex_unlock(&priv->queue_mutex);

	seq_printf(m, "moved %u\nat the limit: white %u black %u\nnet",
		   st.moved, st.white_even, st.black_even);
	for (int i = 0; i < MXC_EPDC_PUSH_STEPS; i++)
		seq_printf(m, " %u", st.net[i]);
	seq_putc(m, '\n');
	return 0;
}

static struct drm_driver mxc_epdc_driver = {
	.gem_create_object = mxc_epdc_gem_create_object,
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &fops,
	.ioctls = mxc_epdc_ioctls,
	.num_ioctls = MXC_EPDC_NUM_IOCTLS,
	.dumb_create	    = drm_gem_dma_dumb_create,
	.gem_prime_import_sg_table = drm_gem_dma_prime_import_sg_table,
	DRM_FBDEV_TTM_DRIVER_OPS,

	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.patchlevel = DRIVER_PATCHLEVEL,
};

static int mxc_epdc_pm_suspend(struct device *dev)
{
	struct mxc_epdc *priv = dev_get_drvdata(dev);

	mutex_lock(&priv->queue_mutex);
	priv->suspended = true;
	mutex_unlock(&priv->queue_mutex);
	mxc_epdc_flush_updates(priv);
	/* the PMIC's bus may be suspended next, so wait for the discharge here */
	mxc_epdc_power_off(priv);
	return 0;
}

static int mxc_epdc_pm_resume(struct device *dev)
{
	struct mxc_epdc *priv = dev_get_drvdata(dev);

	mutex_lock(&priv->queue_mutex);
	priv->suspended = false;
	mutex_unlock(&priv->queue_mutex);
	return 0;
}

static int mxc_epdc_pm_restore(struct device *dev)
{
	struct mxc_epdc *priv = dev_get_drvdata(dev);

	mutex_lock(&priv->queue_mutex);
	mxc_epdc_restore_hw(priv, &priv->pipe.crtc.state->adjusted_mode);
	mutex_unlock(&priv->queue_mutex);

	return mxc_epdc_pm_resume(dev);
}

/* every device works again, the panel's supplies too */
static void mxc_epdc_pm_complete(struct device *dev)
{
	struct mxc_epdc *priv = dev_get_drvdata(dev);

	if (!priv->redraw)
		return;
	priv->redraw = false;
	mxc_epdc_redraw(priv);
}

/* optional: without it, the panel is cleared when the pipe is enabled */
static int mxc_epdc_find_picture(struct mxc_epdc *priv)
{
	struct device *dev = priv->drm.dev;
	struct resource res;
	void *p;

	if (of_reserved_mem_region_to_resource(dev->of_node, 0, &res))
		return 0;
	p = devm_memremap(dev, res.start, resource_size(&res), MEMREMAP_WC);
	if (IS_ERR(p))
		return dev_err_probe(dev, PTR_ERR(p),
				     "cannot map the boot loader's picture\n");
	priv->picture = p;
	priv->picture_size = resource_size(&res);
	return 0;
}

static const struct dev_pm_ops mxc_epdc_pm_ops = {
	.suspend = pm_sleep_ptr(mxc_epdc_pm_suspend),
	.resume = pm_sleep_ptr(mxc_epdc_pm_resume),
	.freeze = pm_sleep_ptr(mxc_epdc_pm_suspend),
	.thaw = pm_sleep_ptr(mxc_epdc_pm_resume),
	.poweroff = pm_sleep_ptr(mxc_epdc_pm_suspend),
	.restore = pm_sleep_ptr(mxc_epdc_pm_restore),
	.complete = pm_sleep_ptr(mxc_epdc_pm_complete),
};

static int mxc_epdc_probe(struct platform_device *pdev)
{
	struct mxc_epdc *priv;
	const struct firmware *firmware;
	int ret;

	priv = devm_drm_dev_alloc(&pdev->dev, &mxc_epdc_driver, struct mxc_epdc, drm);
	if (IS_ERR(priv))
		return PTR_ERR(priv);

	platform_set_drvdata(pdev, priv);

	priv->pwrdown_delay = EPDC_POWERDOWN_DELAY_MS;
	ret = mxc_epdc_init_hw(priv);
	if (ret)
		return ret;

	ret = mxc_epdc_find_picture(priv);
	if (ret)
		return ret;

	ret = mxc_epdc_init_update(priv);
	if (ret)
		return ret;

	ret = request_firmware(&firmware, "imx/epdc/epdc.fw", priv->drm.dev);
	if (ret)
		return ret;

	ret = mxc_epdc_prepare_waveform(priv, firmware->data, firmware->size);
	release_firmware(firmware);
	if (ret)
		return ret;

	mxc_epdc_setup_mode_config(&priv->drm);

	ret = mxc_epdc_output(&priv->drm);
	if (ret)
		return ret;

	drm_simple_display_pipe_init(&priv->drm, &priv->pipe, &mxc_epdc_funcs,
				     mxc_epdc_formats,
				     ARRAY_SIZE(mxc_epdc_formats),
				     NULL,
				     &priv->connector);
	drm_plane_enable_fb_damage_clips(&priv->pipe.plane);

	drm_mode_config_reset(&priv->drm);

	/*
	 * The driver keeps its state over a system sleep and the panel its
	 * picture. A switch to the console and back would only take the output
	 * away from the compositor.
	 */
	pm_vt_switch_required(&pdev->dev, false);

	drm_debugfs_add_file(&priv->drm, "push", mxc_epdc_push_show, NULL);
	ret = drm_dev_register(&priv->drm, 0);

	drm_client_setup(&priv->drm, NULL);
	return 0;
}

static void mxc_epdc_remove(struct platform_device *pdev)
{
	struct mxc_epdc *priv = platform_get_drvdata(pdev);

	pm_vt_switch_unregister(&pdev->dev);
	/* ioctls of files which stay open fail from now on */
	drm_dev_unplug(&priv->drm);
	drm_kms_helper_poll_fini(&priv->drm);
	/* runs pipe disable */
	drm_atomic_helper_shutdown(&priv->drm);
	mxc_epdc_fini_update(priv);
	mxc_epdc_power_off(priv);
	drm_mode_config_cleanup(&priv->drm);
}

static const struct of_device_id imx_epdc_dt_ids[] = {
	{ .compatible = "fsl,imx-epdc", },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx_epdc_dt_ids);

static struct platform_driver pdev = {
	.driver = {
		.name   = "mxc_epdc",
		.of_match_table = of_match_ptr(imx_epdc_dt_ids),
		.pm = &mxc_epdc_pm_ops,
	},
	.probe  = mxc_epdc_probe,
	.remove = mxc_epdc_remove,
};

module_platform_driver(pdev);
MODULE_DESCRIPTION("IMX EPDC driver");
MODULE_LICENSE("GPL");

