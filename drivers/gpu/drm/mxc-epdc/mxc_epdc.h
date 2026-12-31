/* SPDX-License-Identifier: GPL-2.0+ */
/* Copyright (C) 2020 Andreas Kemnade */

#include <video/display_timing.h>
#include <video/of_display_timing.h>
#include <video/videomode.h>

#include <drm/drm_drv.h>
#include <drm/drm_connector.h>
#include <drm/drm_file.h>
#include <drm/mxc_epdc_drm.h>
#include <drm/drm_simple_kms_helper.h>
#include <linux/ktime.h>
#include <linux/thermal.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include "epdc_regs.h"

#define GRAYSCALE_8BIT				0x1
#define GRAYSCALE_8BIT_INVERTED			0x2
#define GRAYSCALE_4BIT			  0x3
#define GRAYSCALE_4BIT_INVERTED		 0x4

#define AUTO_UPDATE_MODE_REGION_MODE		0
#define AUTO_UPDATE_MODE_AUTOMATIC_MODE		1

#define UPDATE_SCHEME_SNAPSHOT			0
#define UPDATE_SCHEME_QUEUE			1
#define UPDATE_SCHEME_QUEUE_AND_MERGE		2

#define UPDATE_MODE_PARTIAL			0x0
#define UPDATE_MODE_FULL			0x1

#define WAVEFORM_MODE_GLR16			4
#define WAVEFORM_MODE_GLD16			5
#define WAVEFORM_MODE_AUTO			257

#define TEMP_USE_AMBIENT			0x1000

#define FB_POWERDOWN_DISABLE			-1
/*
 * ms the high voltage stays on after the last update, so that it does not go
 * off and on between the updates of typing or scrolling
 */
#define EPDC_POWERDOWN_DELAY_MS			500

struct mxcfb_update_data {
	struct drm_rect update_region;
	u32 waveform_mode;
	u32 update_mode;
	int temp;
	int dither_mode;
	int quant_bit;
};

struct mxcfb_waveform_modes {
	int mode_init;
	int mode_du;
	int mode_gc4;
	int mode_gc8;
	int mode_gc16;
	int mode_gc32;
};

struct imx_epdc_fb_mode {
	u32 vscan_holdoff;
	u32 sdoed_width;
	u32 sdoed_delay;
	u32 sdoez_width;
	u32 sdoez_delay;
	u32 gdclk_hp_offs;
	u32 gdsp_offs;
	u32 gdoe_offs;
	u32 gdclk_offs;
	u32 num_ce;
};

/* submits which may wait for their event at once; a bit of a u64 each */
#define EPDC_MAX_REQS		64
#define EPDC_MAX_LUTS		64

/* drm_send_event() frees it: "base" must be first */
struct epdc_event {
	struct drm_pending_event base;
	struct drm_mxc_epdc_event_done done;
};

/* one submit which has not had its event yet */
struct epdc_req {
	struct epdc_event *event;
	struct drm_rect rect;
};

/*
 * What a boot loader leaves in the memory reserved for its picture. The pixels
 * follow, width * height bytes in the panel's own order: grey, 0x00 black to
 * 0xf0 white, the lower four bits not used. All numbers are little endian.
 */
struct mxc_epdc_picture {
	u8 magic[8];
	__le32 version;
	__le32 width;
	__le32 height;
	__le32 crc;		/* CRC-32 of version, width, height and the pixels */
	u8 reserved[40];
};

#define MXC_EPDC_PICTURE_MAGIC		"EPDCPICT"
#define MXC_EPDC_PICTURE_VERSION	1

struct clk;
struct regulator;

#define MXC_EPDC_PUSH_COLOURS	3	/* black, white, grey */
#define MXC_EPDC_PUSH_KEEP	0xffff

/* by colour and count: what the buffer is told, and the new count */
struct mxc_epdc_push_table {
	u16 state[MXC_EPDC_PUSH_COLOURS][256];
	s8 rec[MXC_EPDC_PUSH_COLOURS][256];
};

struct mxc_epdc {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	struct display_timing timing;
	u32 width_mm;
	u32 height_mm;
	struct imx_epdc_fb_mode imx_mode;
	void __iomem *iobase;
#if IS_ENABLED(CONFIG_DRM_MXC_EPDC_KUNIT_TEST)
	u32 *fake_regs;		/* memory instead of the controller */
#endif
	struct clk *epdc_clk_axi;
	struct clk *epdc_clk_pix;
	struct regulator *display_regulator;
	struct regulator *vcom_regulator;
	struct regulator *v3p3_regulator;
	struct thermal_zone_device *thermal;
	int rev;

	dma_addr_t epdc_mem_phys;
	void *epdc_mem_virt;
	int epdc_mem_width;
	int epdc_mem_height;
	u32 *working_buffer_virt;
	dma_addr_t working_buffer_phys;
	u32 working_buffer_size;

	/* waveform related stuff */
	int trt_entries;
	int temp_index;
	u8 *temp_range_bounds;
	int buf_pix_fmt;
	struct mxcfb_waveform_modes wv_modes;
	bool wv_modes_update;
	u32 *waveform_buffer_virt;
	dma_addr_t waveform_buffer_phys;
	u32 waveform_buffer_size;

	struct mutex power_mutex;
	bool powered;		/* high voltage rails and clocks on */
	bool powering_down;
	bool v3p3_on;		/* stays on while the rails discharge */
	ktime_t hv_off_time;
	struct delayed_work v3p3_off_work;
	int pwrdown_delay;

	/* elements related to EPDC updates */
	int num_luts;
	int max_num_updates;
#warning take of init of in_init hw_ready, hw_initializing
	bool in_init;
	bool hw_ready;
	bool hw_initializing;
	bool suspended;
	bool failed;		/* until the pipe is enabled again */
	/* what the boot loader drew, see mxc_epdc_take_picture(); or NULL */
	void *picture;
	size_t picture_size;
	bool redraw;		/* it drew over ours while the system hibernated */

	u8 *staging;		/* newest content; epdc_mem lags behind */
	/*
	 * Per pixel, for DRM_MXC_EPDC_SUBMIT_PUSH: bit 0 moved since it was
	 * last driven fully, the rest the pushes to white minus those to
	 * black. push_line holds one row of staging. NULL: no pushing.
	 */
	s8 *push;
	u8 *push_line;
	size_t push_pixels;
	struct mxc_epdc_push_table push_table;	/* for one push */
	u64 next_seq;
	u64 luts_busy;
	/*
	 * A request is done when its bit is on no queued update and on no
	 * running LUT.
	 */
	struct epdc_req reqs[EPDC_MAX_REQS];
	u64 reqs_used;
	u64 lut_reqs[EPDC_MAX_LUTS];
	int num_waveform_modes;
	bool idle;		/* for idle_wq, read without the mutex */
	wait_queue_head_t idle_wq;
	struct delayed_work stall_work;
	unsigned long last_progress;
	struct list_head upd_pending_list;
	struct list_head upd_buf_queue;
	struct list_head upd_buf_free_list;
	struct list_head upd_buf_collision_list;
	struct update_data_list *cur_update;
	struct mutex queue_mutex;
	int epdc_irq;
	struct list_head full_marker_list;
	u64 epdc_colliding_luts;
	struct delayed_work epdc_done_work;
	struct workqueue_struct *epdc_submit_workqueue;
	struct work_struct epdc_submit_work;
	struct workqueue_struct *epdc_intr_workqueue;
	struct work_struct epdc_intr_work;
};

static inline u32 epdc_read(struct mxc_epdc *priv, u32 reg)
{
#if IS_ENABLED(CONFIG_DRM_MXC_EPDC_KUNIT_TEST)
	if (priv->fake_regs)
		return priv->fake_regs[reg / 4];
#endif
	return readl(priv->iobase + reg);
}

static inline void epdc_write(struct mxc_epdc *priv, u32 reg, u32 data)
{
#if IS_ENABLED(CONFIG_DRM_MXC_EPDC_KUNIT_TEST)
	if (priv->fake_regs) {
		priv->fake_regs[reg / 4] = data;
		/* the reset waits for the clock gate it closes */
		if (reg == EPDC_CTRL_SET)
			priv->fake_regs[EPDC_CTRL / 4] |= data |
				(data & EPDC_CTRL_SFTRST ? EPDC_CTRL_CLKGATE : 0);
		if (reg == EPDC_CTRL_CLEAR)
			priv->fake_regs[EPDC_CTRL / 4] &= ~data;
		return;
	}
#endif
	writel(data, priv->iobase + reg);
}

