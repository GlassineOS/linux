// SPDX-License-Identifier: GPL-2.0+
// Copyright (C) 2020 Andreas Kemnade
//
/*
 * based on the EPDC framebuffer driver
 * Copyright (C) 2010-2016 Freescale Semiconductor, Inc.
 * Copyright 2017 NXP
 */

#include <linux/unaligned.h>
#include <linux/bits.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/minmax.h>
#include <linux/platform_device.h>
#include <linux/string.h>
#include <drm/drm_print.h>
#include <asm/cacheflush.h>
#include "mxc_epdc.h"
#include "epdc_hw.h"
#include "epdc_update.h"
#include "epdc_regs.h"
#include "epdc_waveform.h"

#define EPDC_V2_NUM_LUTS	64
#define EPDC_V2_MAX_NUM_UPDATES 64
#define INVALID_LUT	     (-1)
#define DRY_RUN_NO_LUT	  100

/* no interrupt for this long while updates are outstanding: the engine hangs */
#define EPDC_STALL_MS		10000
#define EPDC_FLUSH_MS		8000

struct update_desc_list {
	struct list_head list;
	struct mxcfb_update_data upd_data;/* Update parameters */
	u64 seq;		/* age, the oldest pending update goes first */
	u64 reqs;		/* submits whose pixels this carries */
};

/* This structure represents a list node containing both
 * a memory region allocated as an output buffer for the PxP
 * update processing task, and the update description (mode, region, etc.)
 */
struct update_data_list {
	struct list_head list;
	dma_addr_t phys_addr;	/* Pointer to phys address of processed Y buf */
	void *virt_addr;
	struct update_desc_list *update_desc;
	int lut_num;		/* Assigned before update is processed into working buffer */
	u64 collision_mask;	/* Set when update creates collision */
				/* Mask of the LUTs the update collides with */
};

/********************************************************
 * Start Low-Level EPDC Functions
 ********************************************************/

static inline void epdc_lut_complete_intr(struct mxc_epdc *priv, u32 lut_num, bool enable)
{
	if (priv->rev < 20) {
		if (enable)
			epdc_write(priv, EPDC_IRQ_MASK_SET, BIT(lut_num));
		else
			epdc_write(priv, EPDC_IRQ_MASK_CLEAR, BIT(lut_num));
	} else {
		if (enable) {
			if (lut_num < 32)
				epdc_write(priv, EPDC_IRQ_MASK1_SET, BIT(lut_num));
			else
				epdc_write(priv, EPDC_IRQ_MASK2_SET, BIT(lut_num - 32));
		} else {
			if (lut_num < 32)
				epdc_write(priv, EPDC_IRQ_MASK1_CLEAR, BIT(lut_num));
			else
				epdc_write(priv, EPDC_IRQ_MASK2_CLEAR, BIT(lut_num - 32));
		}
	}
}

static inline void epdc_working_buf_intr(struct mxc_epdc *priv, bool enable)
{
	if (enable)
		epdc_write(priv, EPDC_IRQ_MASK_SET, EPDC_IRQ_WB_CMPLT_IRQ);
	else
		epdc_write(priv, EPDC_IRQ_MASK_CLEAR, EPDC_IRQ_WB_CMPLT_IRQ);
}

static inline void epdc_clear_working_buf_irq(struct mxc_epdc *priv)
{
	epdc_write(priv, EPDC_IRQ_CLEAR,
		   EPDC_IRQ_WB_CMPLT_IRQ | EPDC_IRQ_LUT_COL_IRQ);
}

static inline void epdc_eof_intr(struct mxc_epdc *priv, bool enable)
{
	if (enable)
		epdc_write(priv, EPDC_IRQ_MASK_SET, EPDC_IRQ_FRAME_END_IRQ);
	else
		epdc_write(priv, EPDC_IRQ_MASK_CLEAR, EPDC_IRQ_FRAME_END_IRQ);
}

static inline void epdc_clear_eof_irq(struct mxc_epdc *priv)
{
	epdc_write(priv, EPDC_IRQ_CLEAR, EPDC_IRQ_FRAME_END_IRQ);
}

static inline bool epdc_signal_eof(struct mxc_epdc *priv)
{
	return (epdc_read(priv, EPDC_IRQ_MASK) & epdc_read(priv, EPDC_IRQ)
		& EPDC_IRQ_FRAME_END_IRQ) ? true : false;
}


static void epdc_set_update_area(struct mxc_epdc *priv, u32 addr,
				 u32 x, u32 y, u32 width, u32 height,
				 u32 stride)
{
	u32 val;

	epdc_write(priv, EPDC_UPD_ADDR, addr);
	val = (y << EPDC_UPD_CORD_YCORD_OFFSET) | x;
	epdc_write(priv, EPDC_UPD_CORD, val);
	val = (height << EPDC_UPD_SIZE_HEIGHT_OFFSET) | width;
	epdc_write(priv, EPDC_UPD_SIZE, val);
	epdc_write(priv, EPDC_UPD_STRIDE, stride);
}

static inline bool epdc_is_lut_complete(struct mxc_epdc *priv, u32 lut_num)
{
	u32 val;
	bool is_compl;

	if (priv->rev < 20) {
		val = epdc_read(priv, EPDC_IRQ);
		is_compl = val & BIT(lut_num) ? true : false;
	} else if (lut_num < 32) {
		val = epdc_read(priv, EPDC_IRQ1);
		is_compl = val & BIT(lut_num) ? true : false;
	} else {
		val = epdc_read(priv, EPDC_IRQ2);
		is_compl = val & BIT(lut_num - 32) ? true : false;
	}

	return is_compl;
}
static inline void epdc_clear_lut_complete_irq(struct mxc_epdc *priv, u32 lut_num)
{
	if (priv->rev < 20)
		epdc_write(priv, EPDC_IRQ_CLEAR, BIT(lut_num));
	else if (lut_num < 32)
		epdc_write(priv, EPDC_IRQ1_CLEAR, BIT(lut_num));
	else
		epdc_write(priv, EPDC_IRQ2_CLEAR, BIT(lut_num - 32));
}

static inline bool epdc_is_working_buffer_busy(struct mxc_epdc *priv)
{
	u32 val = epdc_read(priv, EPDC_STATUS);
	bool is_busy = (val & EPDC_STATUS_WB_BUSY) ? true : false;

	return is_busy;
}

static inline bool epdc_is_working_buffer_complete(struct mxc_epdc *priv)
{
	u32 val = epdc_read(priv, EPDC_IRQ);
	bool is_compl = (val & EPDC_IRQ_WB_CMPLT_IRQ) ? true : false;

	return is_compl;
}

static inline bool epdc_is_lut_cancelled(struct mxc_epdc *priv)
{
	u32 val = epdc_read(priv, EPDC_STATUS);
	bool is_void = (val & EPDC_STATUS_UPD_VOID) ? true : false;

	return is_void;
}

static inline bool epdc_is_collision(struct mxc_epdc *priv)
{
	u32 val = epdc_read(priv, EPDC_IRQ);

	return (val & EPDC_IRQ_LUT_COL_IRQ) ? true : false;
}

static inline u64 epdc_get_colliding_luts(struct mxc_epdc *priv)
{
	u64 val = (u64)(epdc_read(priv, EPDC_STATUS_COL));

	val |= (u64)epdc_read(priv, EPDC_STATUS_COL2) << 32;
	return val;
}

static irqreturn_t mxc_epdc_irq_handler(int irq, void *dev_id)
{
	struct mxc_epdc *priv = dev_id;
	u32 ints_fired, luts1_ints_fired, luts2_ints_fired;

	/*
	 * If we just completed one-time panel init, bypass
	 * queue handling, clear interrupt and return
	 */
	if (priv->in_init) {
		if (epdc_is_working_buffer_complete(priv)) {
			epdc_working_buf_intr(priv, false);
			epdc_clear_working_buf_irq(priv);
			dev_dbg(priv->drm.dev, "Cleared WB for init update\n");
		}

		if (epdc_is_lut_complete(priv, 0)) {
			epdc_lut_complete_intr(priv, 0, false);
			epdc_clear_lut_complete_irq(priv, 0);
			priv->in_init = false;
			dev_dbg(priv->drm.dev, "Cleared LUT complete for init update\n");
		}

		return IRQ_HANDLED;
	}

	ints_fired = epdc_read(priv, EPDC_IRQ_MASK) & epdc_read(priv, EPDC_IRQ);

	luts1_ints_fired = epdc_read(priv, EPDC_IRQ_MASK1) & epdc_read(priv, EPDC_IRQ1);
	luts2_ints_fired = epdc_read(priv, EPDC_IRQ_MASK2) & epdc_read(priv, EPDC_IRQ2);

	if (!(ints_fired || luts1_ints_fired || luts2_ints_fired))
		return IRQ_HANDLED;

	if (epdc_read(priv, EPDC_IRQ) & EPDC_IRQ_TCE_UNDERRUN_IRQ) {
		dev_err(priv->drm.dev,
			"TCE underrun! Will continue to update panel\n");
		/* Clear TCE underrun IRQ */
		epdc_write(priv, EPDC_IRQ_CLEAR, EPDC_IRQ_TCE_UNDERRUN_IRQ);
	}

	/* Check if we are waiting on EOF to sync a new update submission */
	if (epdc_signal_eof(priv)) {
		epdc_eof_intr(priv, false);
		epdc_clear_eof_irq(priv);
	}

	/*
	 * Workaround for EPDC v2.0/v2.1 errata: Must read collision status
	 * before clearing IRQ, or else collision status for bits 16:63
	 * will be automatically cleared.  So we read it here, and there is
	 * no conflict with using it in epdc_intr_work_func since the
	 * working buffer processing flow is strictly sequential (i.e.,
	 * only one WB processing done at a time, so the data grabbed
	 * here should be up-to-date and accurate when the WB processing
	 * completes.  Also, note that there is no impact to other versions
	 * of EPDC by reading LUT status here.
	 */
	if (priv->cur_update != NULL)
		priv->epdc_colliding_luts = epdc_get_colliding_luts(priv);

	/* Clear the interrupt mask for any interrupts signalled */
	epdc_write(priv, EPDC_IRQ_MASK_CLEAR, ints_fired);
	epdc_write(priv, EPDC_IRQ_MASK1_CLEAR, luts1_ints_fired);
	epdc_write(priv, EPDC_IRQ_MASK2_CLEAR, luts2_ints_fired);

	dev_dbg(priv->drm.dev,
		"EPDC interrupts fired = 0x%x, LUTS1 fired = 0x%x, LUTS2 fired = 0x%x\n",
		ints_fired, luts1_ints_fired, luts2_ints_fired);

	queue_work(priv->epdc_intr_workqueue,
		&priv->epdc_intr_work);


	return IRQ_HANDLED;
}

static void cleanup_update_list(void *data)
{
	struct mxc_epdc *priv = (struct mxc_epdc *)data;
	struct update_data_list *plist, *temp_list;

	list_for_each_entry_safe(plist, temp_list, &priv->upd_buf_free_list,
			list) {
		list_del(&plist->list);
		kfree(plist);
	}
}

static void epdc_done_work_func(struct work_struct *work)
{
	struct mxc_epdc *priv =
		container_of(work, struct mxc_epdc,
			epdc_done_work.work);
	mxc_epdc_powerdown(priv);
}

/********************************************************
 * Queue rules
 *
 * Waiting updates (pending, or collided and to be sent again) never overlap
 * each other: new content absorbs whatever waits below it. Together with the
 * HW buffer being written only while the working buffer is idle, this makes
 * sure that no older update with a weaker mode can pick up newer content.
 ********************************************************/

static bool epdc_rects_overlap(const struct drm_rect *a,
			       const struct drm_rect *b)
{
	return a->x1 < b->x2 && b->x1 < a->x2 && a->y1 < b->y2 && b->y1 < a->y2;
}

/* overlapping, or sharing an edge or a corner */
static bool epdc_rects_touch(const struct drm_rect *a, const struct drm_rect *b)
{
	return a->x1 <= b->x2 && b->x1 <= a->x2 &&
	       a->y1 <= b->y2 && b->y1 <= a->y2;
}

static void epdc_rect_union(struct drm_rect *a, const struct drm_rect *b)
{
	a->x1 = min(a->x1, b->x1);
	a->y1 = min(a->y1, b->y1);
	a->x2 = max(a->x2, b->x2);
	a->y2 = max(a->y2, b->y2);
}

/* the rule is written down in include/uapi/drm/mxc_epdc_drm.h */
static u32 epdc_combine_waveform(struct mxc_epdc *priv, u32 a, u32 b)
{
	u32 du = priv->wv_modes.mode_du;
	u32 gc4 = priv->wv_modes.mode_gc4;
	u32 gc16 = priv->wv_modes.mode_gc16;

	if (a == b)
		return a;
	if (a == gc16 || b == gc16)
		return gc16;
	if (a == WAVEFORM_MODE_AUTO || b == WAVEFORM_MODE_AUTO)
		return WAVEFORM_MODE_AUTO;
	if ((a == du && b == gc4) || (a == gc4 && b == du))
		return gc4;
	return gc16;
}

static bool epdc_same_modes(const struct update_desc_list *a,
			    const struct update_desc_list *b)
{
	return a->upd_data.waveform_mode == b->upd_data.waveform_mode &&
	       a->upd_data.update_mode == b->upd_data.update_mode;
}

static void epdc_flag_reqs(struct mxc_epdc *priv, u64 reqs, u32 flag)
{
	int i;

	for (i = 0; i < EPDC_MAX_REQS; i++)
		if (reqs & BIT_ULL(i))
			priv->reqs[i].event->done.flags |= flag;
}

/*
 * Tell the submits of "from" what happens to them. "newest" is the rectangle of
 * the submit which is being queued, or NULL.
 */
static void epdc_flag_merged(struct mxc_epdc *priv, u64 reqs,
			     const struct drm_rect *newest)
{
	const struct drm_rect *r;
	int i;

	for (i = 0; i < EPDC_MAX_REQS; i++) {
		if (!(reqs & BIT_ULL(i)))
			continue;
		r = &priv->reqs[i].rect;
		if (newest && r->x1 >= newest->x1 && r->y1 >= newest->y1 &&
		    r->x2 <= newest->x2 && r->y2 <= newest->y2)
			epdc_flag_reqs(priv, BIT_ULL(i),
				       DRM_MXC_EPDC_DONE_REPLACED);
		else
			epdc_flag_reqs(priv, BIT_ULL(i),
				       DRM_MXC_EPDC_DONE_MERGED);
	}
}

static void epdc_merge(struct mxc_epdc *priv, struct update_desc_list *into,
		       const struct update_desc_list *from,
		       const struct drm_rect *newest)
{
	epdc_flag_merged(priv, from->reqs, newest);
	/* at submit time both sides only share an update */
	if (!newest)
		epdc_flag_reqs(priv, into->reqs, DRM_MXC_EPDC_DONE_MERGED);
	into->reqs |= from->reqs;

	epdc_rect_union(&into->upd_data.update_region,
			&from->upd_data.update_region);
	into->upd_data.waveform_mode =
		epdc_combine_waveform(priv, into->upd_data.waveform_mode,
				      from->upd_data.waveform_mode);
	if (from->upd_data.update_mode == UPDATE_MODE_FULL)
		into->upd_data.update_mode = UPDATE_MODE_FULL;
	into->seq = min(into->seq, from->seq);
}

/*
 * May two updates which only touch be sent as one? Only if they ask for the
 * same and the rectangle around both does not reach one that asks for
 * something else.
 */
static bool epdc_may_join(struct mxc_epdc *priv,
			  const struct update_desc_list *target,
			  const struct update_desc_list *other)
{
	struct drm_rect around = target->upd_data.update_region;
	struct update_desc_list *desc;
	struct update_data_list *data;

	if (!epdc_same_modes(target, other) ||
	    !epdc_rects_touch(&target->upd_data.update_region,
			      &other->upd_data.update_region))
		return false;

	epdc_rect_union(&around, &other->upd_data.update_region);

	list_for_each_entry(desc, &priv->upd_pending_list, list)
		if (desc != target && !epdc_same_modes(target, desc) &&
		    epdc_rects_overlap(&around, &desc->upd_data.update_region))
			return false;
	list_for_each_entry(data, &priv->upd_buf_collision_list, list)
		if (!epdc_same_modes(target, data->update_desc) &&
		    epdc_rects_overlap(&around,
				       &data->update_desc->upd_data.update_region))
			return false;

	return true;
}

/*
 * Take every waiting update which overlaps "target" into it, and with "join"
 * also those which can be started now and only touch it. "target" may be on
 * the pending list, but not on the collision list. "newest" as for
 * epdc_merge(). Returns how many were taken.
 */
static int epdc_coalesce(struct mxc_epdc *priv,
			 struct update_desc_list *target, bool join,
			 const struct drm_rect *newest)
{
	struct update_desc_list *desc;
	struct update_data_list *data;
	int taken = 0;

again:
	list_for_each_entry(desc, &priv->upd_pending_list, list) {
		if (desc == target)
			continue;
		if (epdc_rects_overlap(&target->upd_data.update_region,
				       &desc->upd_data.update_region) ||
		    (join && epdc_may_join(priv, target, desc))) {
			epdc_merge(priv, target, desc, newest);
			list_del(&desc->list);
			kfree(desc);
			taken++;
			goto again;
		}
	}

	list_for_each_entry(data, &priv->upd_buf_collision_list, list) {
		desc = data->update_desc;
		if (epdc_rects_overlap(&target->upd_data.update_region,
				       &desc->upd_data.update_region) ||
		    (join && !data->collision_mask &&
		     epdc_may_join(priv, target, desc))) {
			epdc_merge(priv, target, desc, newest);
			kfree(desc);
			data->update_desc = NULL;
			list_move_tail(&data->list, &priv->upd_buf_free_list);
			taken++;
			goto again;
		}
	}

	return taken;
}

/*
 * Send the event of every submit which nothing carries any more. queue_mutex
 * held.
 */
static void epdc_complete_reqs(struct mxc_epdc *priv, int status)
{
	struct update_desc_list *desc;
	struct update_data_list *data;
	struct epdc_event *event;
	u64 carried = 0, done;
	int i;

	for (i = 0; i < EPDC_MAX_LUTS; i++)
		carried |= priv->lut_reqs[i];
	list_for_each_entry(desc, &priv->upd_pending_list, list)
		carried |= desc->reqs;
	list_for_each_entry(data, &priv->upd_buf_collision_list, list)
		carried |= data->update_desc->reqs;
	if (priv->cur_update)
		carried |= priv->cur_update->update_desc->reqs;

	done = priv->reqs_used & ~carried;
	for (i = 0; i < EPDC_MAX_REQS; i++) {
		if (!(done & BIT_ULL(i)))
			continue;
		event = priv->reqs[i].event;
		priv->reqs[i].event = NULL;
		event->done.status = status;
		event->done.timestamp_ns = ktime_get_ns();
		/* frees it, at once if the file has been closed */
		drm_send_event(&priv->drm, &event->base);
	}
	priv->reqs_used &= ~done;
}

/* queue_mutex held */
static bool epdc_is_idle(struct mxc_epdc *priv)
{
	return !priv->cur_update && !priv->luts_busy &&
	       list_empty(&priv->upd_pending_list) &&
	       list_empty(&priv->upd_buf_collision_list);
}

/* queue_mutex held; wake whoever waits for the queue to drain */
static void epdc_set_idle(struct mxc_epdc *priv)
{
	WRITE_ONCE(priv->idle, true);
	wake_up_all(&priv->idle_wq);
}

/*
 * Drop everything that is queued or running. After this the driver no longer
 * knows what the panel shows. queue_mutex held.
 */
static void epdc_abort(struct mxc_epdc *priv, int status)
{
	struct update_desc_list *desc, *temp_desc;
	struct update_data_list *data, *temp_data;
	int i;

	if (!epdc_is_idle(priv))
		drm_err(&priv->drm, "dropping updates: %d\n", status);

	list_for_each_entry_safe(desc, temp_desc, &priv->upd_pending_list, list) {
		list_del(&desc->list);
		kfree(desc);
	}
	list_for_each_entry_safe(data, temp_data,
				 &priv->upd_buf_collision_list, list) {
		kfree(data->update_desc);
		data->update_desc = NULL;
		list_move_tail(&data->list, &priv->upd_buf_free_list);
	}
	if (priv->cur_update) {
		kfree(priv->cur_update->update_desc);
		priv->cur_update->update_desc = NULL;
		list_add_tail(&priv->cur_update->list, &priv->upd_buf_free_list);
		priv->cur_update = NULL;
		if (priv->powered) {
			epdc_working_buf_intr(priv, false);
			epdc_clear_working_buf_irq(priv);
		}
	}
	for (i = 0; i < priv->num_luts; i++) {
		if (!(priv->luts_busy & BIT_ULL(i)) || !priv->powered)
			continue;
		epdc_lut_complete_intr(priv, i, false);
		epdc_clear_lut_complete_irq(priv, i);
	}
	priv->luts_busy = 0;
	memset(priv->lut_reqs, 0, sizeof(priv->lut_reqs));

	epdc_complete_reqs(priv, status);
	epdc_set_idle(priv);
}

/* The engine hangs: give up and switch the high voltage off. queue_mutex held. */
static void epdc_give_up(struct mxc_epdc *priv)
{
	priv->failed = true;
	epdc_abort(priv, -ETIMEDOUT);
	priv->powering_down = true;
	mxc_epdc_powerdown(priv);
}

static void epdc_stall_work_func(struct work_struct *work)
{
	struct mxc_epdc *priv = container_of(work, struct mxc_epdc,
					     stall_work.work);
	unsigned long deadline;

	mutex_lock(&priv->queue_mutex);
	if (!epdc_is_idle(priv)) {
		deadline = priv->last_progress +
			   msecs_to_jiffies(EPDC_STALL_MS);
		if (time_before(jiffies, deadline)) {
			mod_delayed_work(system_wq, &priv->stall_work,
					 deadline - jiffies);
		} else {
			drm_err(&priv->drm, "the display engine hangs\n");
			epdc_give_up(priv);
		}
	}
	mutex_unlock(&priv->queue_mutex);
}

static void epdc_from_rgb_clear_lower_nibble(struct drm_rect *clip, void *vaddr, int pitch, u8 *dst, int dst_pitch)
{
	unsigned int x, y;

	dst += clip->y1 * dst_pitch;

	for (y = clip->y1; y < clip->y2; y++, dst += dst_pitch) {
		u32 *src;
		src = vaddr + (y * pitch);
		src += clip->x1;
		for (x = clip->x1; x < clip->x2; x++) {
			u8 r = (*src & 0x00ff0000) >> 16;
			u8 g = (*src & 0x0000ff00) >> 8;
			u8 b =  *src & 0x000000ff;

			/* ITU BT.601: Y = 0.299 R + 0.587 G + 0.114 B */
			u8 gray = (3 * r + 6 * g + b) / 10;

			/*
			 * done in Tolino 3.0.x kernels via PXP_LUT_AA
			 * needed for 5 bit waveforms 
			 */

			dst[x] = gray & 0xF0;
			src++;
		}
	}
}

/* found by experimentation, reduced number of levels of gray */
static void epdc_from_rgb_shift(struct drm_rect *clip, void *vaddr, int pitch, u8 *dst, int dst_pitch)
{
	unsigned int x, y;

	dst += clip->y1 * dst_pitch;

	for (y = clip->y1; y < clip->y2; y++, dst += dst_pitch) {
		u32 *src;
		src = vaddr + (y * pitch);
		src += clip->x1;
		for (x = clip->x1; x < clip->x2; x++) {
			u8 r = (*src & 0x00ff0000) >> 16;
			u8 g = (*src & 0x0000ff00) >> 8;
			u8 b =  *src & 0x000000ff;

			/* ITU BT.601: Y = 0.299 R + 0.587 G + 0.114 B */
			u8 gray = (3 * r + 6 * g + b) / 10;
			dst[x] = (gray >> 2) | 0xC0;
			src++;
		}
	}
}

/* 8 bit grey, for the 5 bit waveforms: four pixels at a time */
static void epdc_from_grey(const struct drm_rect *clip, const void *vaddr,
			   int pitch, u8 *dst, int dst_pitch)
{
	int w = drm_rect_width(clip), x, y;

	for (y = clip->y1; y < clip->y2; y++) {
		const u8 *s = vaddr + y * pitch + clip->x1;
		u8 *d = dst + y * dst_pitch + clip->x1;

		for (x = 0; x + 4 <= w; x += 4)
			put_unaligned(get_unaligned((const u32 *)(s + x)) &
				      0xf0f0f0f0, (u32 *)(d + x));
		for (; x < w; x++)
			d[x] = s[x] & 0xf0;
	}
}

static void epdc_from_grey_shift(const struct drm_rect *clip,
				 const void *vaddr, int pitch, u8 *dst,
				 int dst_pitch)
{
	int x, y;

	for (y = clip->y1; y < clip->y2; y++) {
		const u8 *s = vaddr + y * pitch;
		u8 *d = dst + y * dst_pitch;

		for (x = clip->x1; x < clip->x2; x++)
			d[x] = (s[x] >> 2) | 0xC0;
	}
}

static void epdc_submit_update(struct mxc_epdc *priv,
			       u32 lut_num, u32 waveform_mode, u32 update_mode,
			       bool use_dry_run, bool use_test_mode, u32 np_val)
{
	u32 reg_val = 0;

	if (use_test_mode) {
		reg_val |=
		    ((np_val << EPDC_UPD_FIXED_FIXNP_OFFSET) &
		     EPDC_UPD_FIXED_FIXNP_MASK) | EPDC_UPD_FIXED_FIXNP_EN;

		epdc_write(priv, EPDC_UPD_FIXED, reg_val);

		reg_val = EPDC_UPD_CTRL_USE_FIXED;
	} else {
		epdc_write(priv, EPDC_UPD_FIXED, reg_val);
	}

	if (waveform_mode == WAVEFORM_MODE_AUTO)
		reg_val |= EPDC_UPD_CTRL_AUTOWV;
	else
		reg_val |= ((waveform_mode <<
				EPDC_UPD_CTRL_WAVEFORM_MODE_OFFSET) &
				EPDC_UPD_CTRL_WAVEFORM_MODE_MASK);

	reg_val |= (use_dry_run ? EPDC_UPD_CTRL_DRY_RUN : 0) |
	    ((lut_num << EPDC_UPD_CTRL_LUT_SEL_OFFSET) &
	     EPDC_UPD_CTRL_LUT_SEL_MASK) |
	    update_mode;
	epdc_write(priv, EPDC_UPD_CTRL, reg_val);
}

static inline bool epdc_is_lut_active(struct mxc_epdc *priv, u32 lut_num)
{
	u32 val;
	bool is_active;

	if (lut_num < 32) {
		val = epdc_read(priv, EPDC_STATUS_LUTS);
		is_active = val & BIT(lut_num) ? true : false;
	} else {
		val = epdc_read(priv, EPDC_STATUS_LUTS2);
		is_active = val & BIT(lut_num - 32) ? true : false;
	}

	return is_active;
}

static inline bool epdc_any_luts_active(struct mxc_epdc *priv)
{
	bool any_active;

	if (priv->rev < 20)
		any_active = epdc_read(priv, EPDC_STATUS_LUTS) ? true : false;
	else
		any_active = (epdc_read(priv, EPDC_STATUS_LUTS) |
			epdc_read(priv, EPDC_STATUS_LUTS2))	? true : false;

	return any_active;
}

static inline bool epdc_any_luts_available(struct mxc_epdc *priv)
{
	bool luts_available =
	    (epdc_read(priv, EPDC_STATUS_NEXTLUT) &
	     EPDC_STATUS_NEXTLUT_NEXT_LUT_VALID) ? true : false;
	return luts_available;
}

static inline int epdc_get_next_lut(struct mxc_epdc *priv)
{
	u32 val =
	    epdc_read(priv, EPDC_STATUS_NEXTLUT) &
	    EPDC_STATUS_NEXTLUT_NEXT_LUT_MASK;
	return val;
}

static int epdc_choose_next_lut(struct mxc_epdc *priv, int *next_lut)
{
	u64 luts_status, unprocessed_luts, used_luts;
	/* Available LUTs are reduced to 16 in 5-bit waveform mode */
	bool format_p5n = ((epdc_read(priv, EPDC_FORMAT) &
	EPDC_FORMAT_BUF_PIXEL_FORMAT_MASK) ==
	EPDC_FORMAT_BUF_PIXEL_FORMAT_P5N);

	luts_status = epdc_read(priv, EPDC_STATUS_LUTS);
	if ((priv->rev < 20) || format_p5n)
		luts_status &= 0xFFFF;
	else
		luts_status |= ((u64)epdc_read(priv, EPDC_STATUS_LUTS2) << 32);

	if (priv->rev < 20) {
		unprocessed_luts = epdc_read(priv, EPDC_IRQ) & 0xFFFF;
	} else {
		unprocessed_luts = epdc_read(priv, EPDC_IRQ1) |
			((u64)epdc_read(priv, EPDC_IRQ2) << 32);
		if (format_p5n)
			unprocessed_luts &= 0xFFFF;
	}

	/*
	 * Note on unprocessed_luts: There is a race condition
	 * where a LUT completes, but has not been processed by
	 * IRQ handler workqueue, and then a new update request
	 * attempts to use that LUT.  We prevent that here by
	 * ensuring that the LUT we choose doesn't have its IRQ
	 * bit set (indicating it has completed but not yet been
	 * processed).
	 */
	used_luts = luts_status | unprocessed_luts | priv->luts_busy;

	/*
	 * Selecting a LUT to minimize incidence of TCE Underrun Error
	 * --------------------------------------------------------
	 * We want to find the lowest order LUT that is of greater
	 * order than all other active LUTs.  If highest order LUT
	 * is active, then we want to choose the lowest order
	 * available LUT.
	 *
	 * NOTE: For EPDC version 2.0 and later, TCE Underrun error
	 *       bug is fixed, so it doesn't matter which LUT is used.
	 */

	if ((priv->rev < 20) || format_p5n) {
		*next_lut = fls64(used_luts);
		if (*next_lut > 15)
			*next_lut = ffz(used_luts);
	} else {
		if ((u32)used_luts != ~0UL)
			*next_lut = ffz((u32)used_luts);
		else if ((u32)(used_luts >> 32) != ~0UL)
			*next_lut = ffz((u32)(used_luts >> 32)) + 32;
		else
			*next_lut = INVALID_LUT;
	}

	if (used_luts & 0x8000)
		return 1;
	else
		return 0;
}




int mxc_epdc_max_running(struct mxc_epdc *priv)
{
	/* 16 LUTs with 5 bit waveforms */
	if (priv->rev < 20 ||
	    priv->buf_pix_fmt == EPDC_FORMAT_BUF_PIXEL_FORMAT_P5N)
		return 16;
	return priv->num_luts;
}

static struct update_data_list *epdc_ready_collision(struct mxc_epdc *priv)
{
	struct update_data_list *data;

	list_for_each_entry(data, &priv->upd_buf_collision_list, list)
		if (!data->collision_mask)
			return data;

	return NULL;
}

static void epdc_submit_work_func(struct work_struct *work)
{
	struct mxc_epdc *priv =
		container_of(work, struct mxc_epdc, epdc_submit_work);
	struct update_data_list *upd_data_list;
	struct update_desc_list *desc, *oldest = NULL;
	struct drm_rect *region;
	int lut, y, i, ret;

	/* Protect access to buffer queues and to update HW */
	mutex_lock(&priv->queue_mutex);

	/*
	 * One update at a time goes through the working buffer. Nothing is
	 * waited for here: the interrupt work queues this again when the
	 * working buffer or a LUT becomes free.
	 */
	if (priv->cur_update)
		goto out;

	upd_data_list = epdc_ready_collision(priv);
	if (!upd_data_list &&
	    (list_empty(&priv->upd_pending_list) ||
	     list_empty(&priv->upd_buf_free_list)))
		goto out;

	ret = mxc_epdc_powerup(priv);
	if (ret) {
		epdc_abort(priv, ret);
		goto out;
	}

	if (!epdc_any_luts_available(priv))
		goto out;
	epdc_choose_next_lut(priv, &lut);
	if (lut == INVALID_LUT || lut >= mxc_epdc_max_running(priv))
		goto out;

	if (upd_data_list) {
		list_del_init(&upd_data_list->list);
	} else {
		list_for_each_entry(desc, &priv->upd_pending_list, list)
			if (!oldest || desc->seq < oldest->seq)
				oldest = desc;
		upd_data_list = list_first_entry(&priv->upd_buf_free_list,
						 struct update_data_list, list);
		list_del_init(&upd_data_list->list);
		list_del_init(&oldest->list);
		upd_data_list->update_desc = oldest;
	}
	desc = upd_data_list->update_desc;
	epdc_coalesce(priv, desc, true, NULL);
	upd_data_list->lut_num = lut;
	region = &desc->upd_data.update_region;

	/* the working buffer is idle, the HW buffer may be changed */
	for (y = region->y1; y < region->y2; y++) {
		size_t offs = y * priv->epdc_mem_width + region->x1;

		memcpy((u8 *)priv->epdc_mem_virt + offs, priv->staging + offs,
		       drm_rect_width(region));
	}

	priv->cur_update = upd_data_list;
	priv->luts_busy |= BIT_ULL(lut);
	priv->lut_reqs[lut] = desc->reqs;
	for (i = 0; i < EPDC_MAX_REQS; i++)
		if (desc->reqs & BIT_ULL(i))
			priv->reqs[i].event->done.waveform_mode =
				desc->upd_data.waveform_mode;
	if (desc->upd_data.update_mode == UPDATE_MODE_FULL)
		epdc_flag_reqs(priv, desc->reqs, DRM_MXC_EPDC_DONE_FULL);
	priv->last_progress = jiffies;

	epdc_lut_complete_intr(priv, lut, true);

	/* Enable Collision and WB complete IRQs */
	epdc_working_buf_intr(priv, true);

	epdc_write(priv, EPDC_TEMP,
		   mxc_epdc_fb_get_temp_index(priv, TEMP_USE_AMBIENT));

	/* Program EPDC update to process buffer */

	epdc_set_update_area(priv,
			     priv->epdc_mem_phys +
			     region->y1 * priv->epdc_mem_width + region->x1,
			     region->x1, region->y1,
			     drm_rect_width(region), drm_rect_height(region),
			     priv->epdc_mem_width);

	if (priv->wv_modes_update &&
	    desc->upd_data.waveform_mode == WAVEFORM_MODE_AUTO) {
		mxc_epdc_set_update_waveform(priv, &priv->wv_modes);
		priv->wv_modes_update = false;
	}

	epdc_submit_update(priv, lut, desc->upd_data.waveform_mode,
			   desc->upd_data.update_mode, false, false, 0);

out:
	/* Release buffer queues */
	mutex_unlock(&priv->queue_mutex);
}

/*
 * Wait until nothing is queued or running. The caller has stopped new updates
 * from being queued.
 */
void mxc_epdc_flush_updates(struct mxc_epdc *priv)
{
	if (wait_event_timeout(priv->idle_wq, READ_ONCE(priv->idle),
			       msecs_to_jiffies(EPDC_FLUSH_MS)))
		return;

	mutex_lock(&priv->queue_mutex);
	if (!epdc_is_idle(priv)) {
		drm_err(&priv->drm, "Flush updates timeout!\n");
		epdc_give_up(priv);
	}
	mutex_unlock(&priv->queue_mutex);
}

int mxc_epdc_draw_mode0(struct mxc_epdc *priv)
{
	u32 *upd_buf_ptr;
	int i;
	u32 xres, yres;

	upd_buf_ptr = (u32 *)priv->epdc_mem_virt;

	epdc_working_buf_intr(priv, true);
	epdc_lut_complete_intr(priv, 0, true);

	/* Use unrotated (native) width/height */
	xres = priv->epdc_mem_width;
	yres = priv->epdc_mem_height;

	/* Program EPDC update to process buffer */
	epdc_set_update_area(priv, priv->epdc_mem_phys, 0, 0, xres, yres, 0);
	epdc_submit_update(priv, 0, priv->wv_modes.mode_init, UPDATE_MODE_FULL,
		false, true, 0xFF);

	dev_dbg(priv->drm.dev, "Mode0 update - Waiting for LUT to complete...\n");

	/* Will timeout after ~4-5 seconds */

	/*
	 * The LUT may not have started yet, so also wait for its interrupt
	 * (which clears in_init): the rails go off after this, and the next
	 * update's interrupts must not be taken for the init update's.
	 */
	for (i = 0; i < 40; i++) {
		if (!epdc_is_lut_active(priv, 0) && !READ_ONCE(priv->in_init)) {
			dev_dbg(priv->drm.dev, "Mode0 init complete\n");
			return 0;
		}
		msleep(100);
	}

	dev_err(priv->drm.dev, "Mode0 init failed!\n");
	epdc_working_buf_intr(priv, false);
	epdc_lut_complete_intr(priv, 0, false);
	return -ETIMEDOUT;
}


/* queue_mutex held; the event is reserved now, so that sending cannot fail */
static int epdc_alloc_req(struct mxc_epdc *priv, const struct drm_rect *rect,
			  u32 waveform_mode, struct drm_file *file, u64 cookie,
			  u64 *bit)
{
	struct epdc_event *event;
	int slot;

	if (priv->reqs_used == GENMASK_ULL(EPDC_MAX_REQS - 1, 0))
		return -EBUSY;
	slot = __ffs64(~priv->reqs_used);

	event = kzalloc_obj(*event);
	if (!event)
		return -ENOMEM;
	event->done.base.type = DRM_MXC_EPDC_EVENT_UPDATE_DONE;
	event->done.base.length = sizeof(event->done);
	event->done.cookie = cookie;
	event->done.waveform_mode = waveform_mode;

	/* no room: the file has not read its events */
	if (drm_event_reserve_init(&priv->drm, file, &event->base,
				   &event->done.base)) {
		kfree(event);
		return -EBUSY;
	}

	priv->reqs[slot].event = event;
	priv->reqs[slot].rect = *rect;
	priv->reqs_used |= BIT_ULL(slot);
	*bit = BIT_ULL(slot);

	return 0;
}

/*
 * Pushing, see include/uapi/drm/mxc_epdc_drm.h. The controller's buffer holds
 * per pixel: bits 0-4 where it was, 5-9 where it is, 10-15 its LUT. Telling it
 * a black pixel is white (or the other way round) makes the next partial update
 * drive it all the way.
 */
static int push_limit = 8;
module_param(push_limit, int, 0644);
MODULE_PARM_DESC(push_limit,
		 "most pushes of a pixel to one side beyond the other (0-60)");

#define EPDC_WB_LUT		0xfc00
#define EPDC_WB_STATE(v)	((v) << 5 | (v))
#define EPDC_WB_WHITE		30
#define EPDC_WB_GREY_STEP	2

/*
 * Decide for one pixel which shows "value" next, and count it: is it to be
 * driven there from the other end? "balance": only to pay an earlier push back.
 * At the limit it is driven as if it came from the grey next to it: to the other
 * end and back, which clears it as well and is next to even, but shows.
 */
enum mxc_epdc_push mxc_epdc_push_pixel(s8 *rec, u8 value, bool balance,
				       int limit)
{
	int moved = *rec & 1, net = *rec >> 1;
	int dir = value ? 1 : -1;

	if (value != 0 && value != 0xf0) {
		/* a grey is driven anyway, when it changes */
		if (!balance)
			*rec = net * 2;
		return MXC_EPDC_PUSH_NONE;
	}
	if (balance) {
		if (net * dir >= 0)
			return MXC_EPDC_PUSH_NONE;
	} else {
		if (!moved)
			return MXC_EPDC_PUSH_NONE;
		moved = 0;
		if (abs(net + dir) > limit) {
			*rec = net * 2;
			return limit ? MXC_EPDC_PUSH_EVEN : MXC_EPDC_PUSH_NONE;
		}
	}
	*rec = (net + dir) * 2 + moved;
	return MXC_EPDC_PUSH_ACROSS;
}

/* mxc_epdc_push_pixel() for every count, by colour: see epdc_push */
static void epdc_push_table(struct mxc_epdc_push_table *t, bool balance)
{
	static const u8 values[MXC_EPDC_PUSH_COLOURS] = { 0, 0xf0, 0x80 };
	int limit = clamp(READ_ONCE(push_limit), 0, 60);

	for (int c = 0; c < MXC_EPDC_PUSH_COLOURS; c++) {
		u8 value = values[c];

		for (int i = 0; i < 256; i++) {
			s8 rec = i;
			u16 from = value ? 0 : EPDC_WB_WHITE;

			switch (mxc_epdc_push_pixel(&rec, value, balance,
						    limit)) {
			case MXC_EPDC_PUSH_NONE:
				t->state[c][i] = MXC_EPDC_PUSH_KEEP;
				break;
			case MXC_EPDC_PUSH_EVEN:
				from = value ? EPDC_WB_WHITE - EPDC_WB_GREY_STEP :
					       EPDC_WB_GREY_STEP;
				fallthrough;
			case MXC_EPDC_PUSH_ACROSS:
				t->state[c][i] = EPDC_WB_STATE(from);
				break;
			}
			t->rec[c][i] = rec;
		}
	}
}

/* one pixel; true: *wb changed */
static bool epdc_push_one(const struct mxc_epdc_push_table *t, s8 *rec,
			  u8 value, u16 *wb)
{
	int c = !value ? 0 : value == 0xf0 ? 1 : 2;
	u8 was = *rec;
	u16 state = t->state[c][was];

	*rec = t->rec[c][was];
	if (state == MXC_EPDC_PUSH_KEEP)
		return false;
	*wb = (*wb & EPDC_WB_LUT) | state;

	return true;
}

/*
 * Nothing runs: the buffer is the driver's to change. It is not cached, a read
 * from it takes about as long for one pixel as for a few: so by blocks, and
 * only those in which something moved.
 */
#define EPDC_PUSH_BLOCK		16

struct epdc_push_block {
	union {
		u32 words[EPDC_PUSH_BLOCK / 2];
		u16 wb[EPDC_PUSH_BLOCK];
	};
};

static void epdc_push(struct mxc_epdc *priv, const struct drm_rect *r,
		      bool balance)
{
	const struct mxc_epdc_push_table *t = &priv->push_table;
	u16 *wb = (u16 *)priv->working_buffer_virt;
	/* nothing moved, or nothing to pay back: no change */
	u32 mask = balance ? 0xfefefefe : 0x01010101;
	int y;

	epdc_push_table(&priv->push_table, balance);

	for (y = r->y1; y < r->y2; y++) {
		size_t row = (size_t)y * priv->epdc_mem_width;
		size_t i = row + r->x1, end = row + r->x2;

		while (i < end) {
			s8 *rec = priv->push + i;
			const u8 *value = priv->staging + i;
			struct epdc_push_block b;
			bool changed = false;
			const u32 *w;

			if (i % EPDC_PUSH_BLOCK || end - i < EPDC_PUSH_BLOCK) {
				if (*rec & (u8)mask)
					epdc_push_one(t, rec, *value, wb + i);
				i++;
				continue;
			}

			/* aligned: "push" is, and so is "i" */
			w = (const u32 *)rec;
			if (!((w[0] | w[1] | w[2] | w[3]) & mask)) {
				i += EPDC_PUSH_BLOCK;
				continue;
			}
			b = *(const struct epdc_push_block *)(wb + i);
			for (int k = 0; k < EPDC_PUSH_BLOCK; k++)
				if (rec[k] & (u8)mask)
					changed |= epdc_push_one(t, rec + k,
								 value[k],
								 b.wb + k);
			if (changed)
				*(struct epdc_push_block *)(wb + i) = b;
			i += EPDC_PUSH_BLOCK;
		}
	}
}

/*
 * What the counts say, for debugfs: "at the limit" are the pixels which show
 * black or white and are driven evenly, no longer pushed, to that side.
 */
void mxc_epdc_push_stats(struct mxc_epdc *priv, size_t pixels,
			 struct mxc_epdc_push_stats *st)
{
	int limit = clamp(READ_ONCE(push_limit), 0, 60);

	lockdep_assert_held(&priv->queue_mutex);
	memset(st, 0, sizeof(*st));
	if (!priv->push || !priv->staging)
		return;
	for (size_t i = 0; i < pixels; i++) {
		int net = priv->push[i] >> 1;
		u8 value = priv->staging[i];

		st->moved += priv->push[i] & 1;
		st->net[min(abs(net), MXC_EPDC_PUSH_STEPS - 1)]++;
		if (value == 0xf0 && net >= limit)
			st->white_even++;
		else if (!value && net <= -limit)
			st->black_even++;
	}
}

/* only the format with 5 bit states and staging in 16 grey steps */
static bool epdc_can_push(struct mxc_epdc *priv)
{
	return priv->push && priv->push_line && priv->working_buffer_virt &&
	       priv->rev < 30 &&
	       priv->buf_pix_fmt == EPDC_FORMAT_BUF_PIXEL_FORMAT_P5N;
}

/*
 * A boot loader which drew on the panel says so in memory reserved for it: a
 * header, then the panel's pixels, one grey byte each, in 16 steps. The
 * controller's buffer is set to that picture, so nothing has to be cleared and
 * the next update starts from what the panel shows. Good for one time only:
 * from then on the panel shows something else.
 *
 * With "staging", the picture is noted there as the newest content too.
 */
bool mxc_epdc_take_picture(struct mxc_epdc *priv, bool staging)
{
	struct mxc_epdc_picture *head = priv->picture;
	u16 *wb = (u16 *)priv->working_buffer_virt;
	size_t pixels = (size_t)priv->epdc_mem_width * priv->epdc_mem_height;
	const u8 *from;
	bool good;
	u32 crc;

	if (!head || priv->picture_size < sizeof(*head) ||
	    memcmp(head->magic, MXC_EPDC_PICTURE_MAGIC, sizeof(head->magic)))
		return false;

	good = epdc_can_push(priv) && priv->staging &&
	       le32_to_cpu(head->version) == MXC_EPDC_PICTURE_VERSION &&
	       le32_to_cpu(head->width) == priv->epdc_mem_width &&
	       le32_to_cpu(head->height) == priv->epdc_mem_height &&
	       pixels <= priv->picture_size - sizeof(*head);
	from = (const u8 *)(head + 1);
	if (good) {
		crc = crc32_le(~0, (const u8 *)&head->version,
			       offsetof(struct mxc_epdc_picture, crc) -
			       offsetof(struct mxc_epdc_picture, version));
		crc = ~crc32_le(crc, from, pixels);
		good = crc == le32_to_cpu(head->crc);
	}
	if (good) {
		for (size_t i = 0; i < pixels; i++) {
			u8 value = from[i] & 0xf0;

			/* a grey step is two states */
			wb[i] = EPDC_WB_STATE(value >> 3);
			if (staging)
				priv->staging[i] = value;
		}
	} else {
		dev_warn(priv->drm.dev,
			 "the boot loader's picture is not usable\n");
	}
	memset(head->magic, 0, sizeof(head->magic));

	return good;
}

/* nothing of the rectangle is left to be pushed */
static void epdc_push_cleared(struct mxc_epdc *priv,
			      const struct drm_rect *clip)
{
	int y, x;

	for (y = clip->y1; y < clip->y2; y++) {
		s8 *p = priv->push + (size_t)y * priv->epdc_mem_width;

		for (x = clip->x1; x < clip->x2; x++)
			p[x] &= ~1;
	}
}

/* cpp: bytes per pixel, 4 (XRGB8888) or 1 (R8, taken as grey) */
static void epdc_convert(struct mxc_epdc *priv, struct drm_rect *area,
			 void *vaddr, int pitch, int cpp)
{
	bool nibble = priv->rev < 30 ||
		      priv->buf_pix_fmt == EPDC_FORMAT_BUF_PIXEL_FORMAT_P4N;

	if (cpp == 1 && nibble)
		epdc_from_grey(area, vaddr, pitch, priv->staging,
			       priv->epdc_mem_width);
	else if (cpp == 1)
		epdc_from_grey_shift(area, vaddr, pitch, priv->staging,
				     priv->epdc_mem_width);
	else if (nibble)
		epdc_from_rgb_clear_lower_nibble(area, vaddr, pitch,
						 priv->staging,
						 priv->epdc_mem_width);
	else
		epdc_from_rgb_shift(area, vaddr, pitch, priv->staging,
				    priv->epdc_mem_width);
}

/*
 * The content into staging, noting what changed: a partial update which is not
 * GC16 leaves it to be pushed, any other drives it fully.
 */
static void epdc_convert_noting(struct mxc_epdc *priv,
				const struct drm_rect *clip, void *vaddr,
				int pitch, int cpp, bool fully)
{
	int y, x, w = drm_rect_width(clip);

	for (y = clip->y1; y < clip->y2; y++) {
		struct drm_rect row = *clip;
		size_t offs = (size_t)y * priv->epdc_mem_width + clip->x1;

		row.y1 = y;
		row.y2 = y + 1;
		memcpy(priv->push_line, priv->staging + offs, w);
		epdc_convert(priv, &row, vaddr, pitch, cpp);
		for (x = 0; x < w; x++) {
			/* most of a rectangle did not change */
			while (x + 4 <= w &&
			       get_unaligned((u32 *)(priv->push_line + x)) ==
			       get_unaligned((u32 *)(priv->staging + offs + x)))
				x += 4;
			if (x == w)
				break;
			if (priv->push_line[x] == priv->staging[offs + x])
				continue;
			if (fully)
				priv->push[offs + x] &= ~1;
			else
				priv->push[offs + x] |= 1;
		}
	}
}

/* the same for grey, in one pass and four pixels at a time */
static void epdc_grey_noting(struct mxc_epdc *priv, const struct drm_rect *clip,
			     const void *vaddr, int pitch, bool fully)
{
	int y, x, w = drm_rect_width(clip);

	for (y = clip->y1; y < clip->y2; y++) {
		size_t offs = (size_t)y * priv->epdc_mem_width + clip->x1;
		const u8 *s = vaddr + y * pitch + clip->x1;
		u8 *d = priv->staging + offs;
		s8 *p = priv->push + offs;

		for (x = 0; x + 4 <= w; x += 4) {
			u32 new = get_unaligned((const u32 *)(s + x)) &
				  0xf0f0f0f0;
			u32 diff = new ^ get_unaligned((u32 *)(d + x));
			u32 rec;

			if (!diff)
				continue;
			put_unaligned(new, (u32 *)(d + x));
			/* bit 0 of each byte: did its high nibble change? */
			diff = (((diff >> 4) & 0x0f0f0f0f) + 0x0f0f0f0f) >> 4 &
			       0x01010101;
			rec = get_unaligned((u32 *)(p + x));
			put_unaligned(fully ? rec & ~diff : rec | diff,
				      (u32 *)(p + x));
		}
		for (; x < w; x++) {
			u8 new = s[x] & 0xf0;

			if (new == d[x])
				continue;
			d[x] = new;
			p[x] = fully ? p[x] & ~1 : p[x] | 1;
		}
	}
}

/*
 * Queue one update; the content of "clip" is copied before this returns. With
 * "file", it gets an event if and only if this returns 0.
 */
int mxc_epdc_queue_update(struct mxc_epdc *priv, const struct drm_rect *clip,
			  int pitch, int cpp, void *vaddr, u32 waveform_mode,
			  u32 update_mode, struct drm_file *file, u64 cookie,
			  u32 flags)
{
	struct update_desc_list *upd_desc;
	struct drm_rect area = *clip;
	u64 bit = 0;
	int ret = 0;

	mutex_lock(&priv->queue_mutex);

	if (!priv->hw_ready || priv->suspended) {
		ret = -ENODEV;
		goto out;
	}
	if (priv->failed) {
		ret = -EIO;
		goto out;
	}

	/* the enabled mode may be smaller than the panel */
	if (clip->x1 < 0 || clip->y1 < 0 || clip->x2 > priv->epdc_mem_width ||
	    clip->y2 > priv->epdc_mem_height) {
		ret = -EINVAL;
		goto out;
	}

	if (flags) {
		if (!epdc_can_push(priv)) {
			ret = -EOPNOTSUPP;
			goto out;
		}
		/* the buffer may only be changed at rest */
		if (!epdc_is_idle(priv)) {
			ret = -EBUSY;
			goto out;
		}
	}

	upd_desc = kzalloc(sizeof(*upd_desc), GFP_KERNEL);
	if (!upd_desc) {
		ret = -ENOMEM;
		goto out;
	}
	if (file) {
		ret = epdc_alloc_req(priv, clip, waveform_mode, file, cookie,
				     &bit);
		if (ret) {
			kfree(upd_desc);
			goto out;
		}
	}

	if (epdc_can_push(priv)) {
		bool fully = update_mode == UPDATE_MODE_FULL ||
			     /* what this one changes it drives */
			     flags & DRM_MXC_EPDC_SUBMIT_PUSH ||
			     waveform_mode == priv->wv_modes.mode_gc16;

		if (cpp == 1)
			epdc_grey_noting(priv, clip, vaddr, pitch, fully);
		else
			epdc_convert_noting(priv, clip, vaddr, pitch, cpp,
					    fully);
	} else {
		epdc_convert(priv, &area, vaddr, pitch, cpp);
	}
	/* a flash clears every pixel of it, not only what it changes */
	if (epdc_can_push(priv) && update_mode == UPDATE_MODE_FULL &&
	    waveform_mode == priv->wv_modes.mode_gc16)
		epdc_push_cleared(priv, clip);
	if (flags)
		epdc_push(priv, clip, flags & DRM_MXC_EPDC_SUBMIT_BALANCE);

	upd_desc->upd_data.update_region = *clip;
	upd_desc->upd_data.waveform_mode = waveform_mode;
	upd_desc->upd_data.temp = TEMP_USE_AMBIENT;
	upd_desc->upd_data.update_mode = update_mode;
	upd_desc->seq = priv->next_seq++;
	upd_desc->reqs = bit;

	/* the stall timer starts with the first update after a rest */
	if (epdc_is_idle(priv))
		priv->last_progress = jiffies;

	/* newer content replaces what waits below it */
	if (epdc_coalesce(priv, upd_desc, false, clip))
		epdc_flag_reqs(priv, bit, DRM_MXC_EPDC_DONE_MERGED);
	list_add_tail(&upd_desc->list, &priv->upd_pending_list);
	WRITE_ONCE(priv->idle, false);
	schedule_delayed_work(&priv->stall_work,
			      msecs_to_jiffies(EPDC_STALL_MS));
out:
	mutex_unlock(&priv->queue_mutex);

	/* Signal workqueue to handle new update */
	if (!ret)
		queue_work(priv->epdc_submit_workqueue,
			   &priv->epdc_submit_work);

	return ret;
}

int mxc_epdc_send_single_update(struct drm_rect *clip, int pitch, int cpp,
				void *vaddr,
				struct mxc_epdc *priv)
{
	return mxc_epdc_queue_update(priv, clip, pitch, cpp, vaddr,
				     WAVEFORM_MODE_AUTO, UPDATE_MODE_PARTIAL,
				     NULL, 0, 0);
}

/* the newest content once more, over whatever the controller believes is shown */
void mxc_epdc_redraw(struct mxc_epdc *priv)
{
	struct drm_rect all = DRM_RECT_INIT(0, 0, priv->epdc_mem_width,
					    priv->epdc_mem_height);

	mxc_epdc_send_single_update(&all, priv->epdc_mem_width, 1,
				    priv->staging, priv);
}

static void epdc_intr_work_func(struct work_struct *work)
{
	struct mxc_epdc *priv =
		container_of(work, struct mxc_epdc, epdc_intr_work);
	struct update_data_list *collision_update;
	struct drm_rect *region, collided, panel;
	u32 epdc_wb_busy, epdc_lut_cancelled, epdc_collision;
	u64 epdc_irq_stat;
	u32 coll_coord, coll_size;
	int i, lut;

	/* Protect access to buffer queues and to update HW */
	mutex_lock(&priv->queue_mutex);

	/* nothing runs, and the registers may have no clock */
	if (!priv->cur_update && !priv->luts_busy)
		goto out;

	/* Capture EPDC status one time to limit exposure to race conditions */
	epdc_wb_busy = epdc_is_working_buffer_busy(priv);
	epdc_lut_cancelled = epdc_is_lut_cancelled(priv);
	epdc_collision = epdc_is_collision(priv);

	epdc_irq_stat = (u64)epdc_read(priv, EPDC_IRQ1) |
			((u64)epdc_read(priv, EPDC_IRQ2) << 32);

	/* Free any LUTs that have completed */
	for (i = 0; i < priv->num_luts; i++) {
		if (!(epdc_irq_stat & BIT_ULL(i)))
			continue;

		dev_dbg(priv->drm.dev, "LUT %d completed\n", i);

		/* Disable IRQ for completed LUT */
		epdc_lut_complete_intr(priv, i, false);

		/*
		 * Go through all updates in the collision list and
		 * unmask any updates that were colliding with
		 * the completed LUT.
		 */
		list_for_each_entry(collision_update,
				    &priv->upd_buf_collision_list, list)
			collision_update->collision_mask &= ~BIT_ULL(i);

		epdc_clear_lut_complete_irq(priv, i);

		priv->luts_busy &= ~BIT_ULL(i);
		priv->lut_reqs[i] = 0;
		priv->last_progress = jiffies;
	}

	/* Is Working Buffer busy? Can't submit another update until done */
	if (!priv->cur_update || epdc_wb_busy)
		goto out;

	/* The working buffer has completed: update queues, check collisions */
	dev_dbg(priv->drm.dev, "Working buffer completed\n");
	lut = priv->cur_update->lut_num;

	/*
	 * The update is void if it changed no pixel, or if all of them
	 * collided. Either way its LUT does not run and will not complete.
	 */
	if (epdc_lut_cancelled) {
		/*
		 * Even though the LUT is cancelled in HW, the LUT
		 * complete bit may be set if AUTOWV not used.
		 */
		epdc_lut_complete_intr(priv, lut, false);
		epdc_clear_lut_complete_irq(priv, lut);
		priv->luts_busy &= ~BIT_ULL(lut);
		priv->lut_reqs[lut] = 0;
	}

	if (epdc_collision) {
		/*
		 * Send the collided part again when the LUTs in the way are
		 * done. It reads the HW buffer of that time, so it cannot
		 * bring back old content.
		 */
		priv->cur_update->collision_mask =
			priv->epdc_colliding_luts & priv->luts_busy &
			~BIT_ULL(lut);

		dev_dbg(priv->drm.dev, "Collision mask = 0x%llx\n",
			priv->epdc_colliding_luts);

		/*
		 * For EPDC 2.0 and later, minimum collision bounds
		 * are provided by HW.  Recompute new bounds here.
		 */
		coll_coord = epdc_read(priv, EPDC_UPD_COL_CORD);
		coll_size = epdc_read(priv, EPDC_UPD_COL_SIZE);
		drm_rect_init(&collided,
			(coll_coord & EPDC_UPD_COL_CORD_XCORD_MASK)
				>> EPDC_UPD_COL_CORD_XCORD_OFFSET,
			(coll_coord & EPDC_UPD_COL_CORD_YCORD_MASK)
				>> EPDC_UPD_COL_CORD_YCORD_OFFSET,
			(coll_size & EPDC_UPD_COL_SIZE_WIDTH_MASK)
				>> EPDC_UPD_COL_SIZE_WIDTH_OFFSET,
			(coll_size & EPDC_UPD_COL_SIZE_HEIGHT_MASK)
				>> EPDC_UPD_COL_SIZE_HEIGHT_OFFSET);
		/* never copy outside the buffers, whatever HW says */
		region = &priv->cur_update->update_desc->upd_data.update_region;
		drm_rect_init(&panel, 0, 0, priv->epdc_mem_width,
			      priv->epdc_mem_height);
		if (drm_rect_intersect(&collided, &panel))
			*region = collided;

		/* Move to collision list */
		list_add_tail(&priv->cur_update->list,
			      &priv->upd_buf_collision_list);
	} else {
		/* Free update descriptor */
		kfree(priv->cur_update->update_desc);
		priv->cur_update->update_desc = NULL;

		/* Add to free buffer list */
		list_add_tail(&priv->cur_update->list,
			      &priv->upd_buf_free_list);
	}

	/* Clear current update */
	priv->cur_update = NULL;
	priv->last_progress = jiffies;

	/* Clear IRQ for working buffer */
	epdc_working_buf_intr(priv, false);
	epdc_clear_working_buf_irq(priv);

out:
	epdc_complete_reqs(priv, 0);
	if (epdc_is_idle(priv)) {
		cancel_delayed_work(&priv->stall_work);
		if (priv->powered && priv->pwrdown_delay != FB_POWERDOWN_DISABLE) {
			/*
			 * Set variable to prevent overlapping
			 * enable/disable requests
			 */
			priv->powering_down = true;

			/*
			 * Schedule task to disable EPDC HW until next update.
			 * One may still be pending from before the last power
			 * up: start its time again.
			 */
			mod_delayed_work(system_wq, &priv->epdc_done_work,
				msecs_to_jiffies(priv->pwrdown_delay));
		}
		epdc_set_idle(priv);
	} else if (!priv->cur_update) {
		/* Schedule task to submit collision and pending update */
		queue_work(priv->epdc_submit_workqueue,
			   &priv->epdc_submit_work);
	}

	/* Release buffer queues */
	mutex_unlock(&priv->queue_mutex);
}


/* everything of the queue which needs no interrupt; the tests use it too */
static int mxc_epdc_init_queue(struct mxc_epdc *priv)
{
	struct update_data_list *upd_list;
	int i;
	/*
	 * Initialize lists for pending updates,
	 * active update requests, update collisions,
	 * and freely available updates.
	 */
	priv->num_luts = EPDC_V2_NUM_LUTS;
	priv->max_num_updates = EPDC_V2_MAX_NUM_UPDATES;

	INIT_LIST_HEAD(&priv->upd_pending_list);
	INIT_LIST_HEAD(&priv->upd_buf_queue);
	INIT_LIST_HEAD(&priv->upd_buf_free_list);
	INIT_LIST_HEAD(&priv->upd_buf_collision_list);

	devm_add_action_or_reset(priv->drm.dev, cleanup_update_list, priv);
	/* Allocate update buffers and add them to the list */
	for (i = 0; i < priv->max_num_updates; i++) {
		upd_list = kzalloc(sizeof(*upd_list), GFP_KERNEL);
		if (upd_list == NULL)
			return -ENOMEM;

		/* Add newly allocated buffer to free list */
		list_add(&upd_list->list, &priv->upd_buf_free_list);
	}



	/* Initialize marker list */
	INIT_LIST_HEAD(&priv->full_marker_list);

	INIT_DELAYED_WORK(&priv->epdc_done_work, epdc_done_work_func);
	INIT_DELAYED_WORK(&priv->stall_work, epdc_stall_work_func);
	init_waitqueue_head(&priv->idle_wq);
	priv->idle = true;
	priv->epdc_submit_workqueue = alloc_workqueue("EPDC Submit",
					WQ_MEM_RECLAIM | WQ_HIGHPRI |
					WQ_CPU_INTENSIVE | WQ_UNBOUND, 1);
	INIT_WORK(&priv->epdc_submit_work, epdc_submit_work_func);
	priv->epdc_intr_workqueue = alloc_workqueue("EPDC Interrupt",
					WQ_MEM_RECLAIM | WQ_HIGHPRI |
					WQ_CPU_INTENSIVE | WQ_UNBOUND, 1);
	INIT_WORK(&priv->epdc_intr_work, epdc_intr_work_func);

	mutex_init(&priv->queue_mutex);

	return 0;
}

int mxc_epdc_init_update(struct mxc_epdc *priv)
{
	int ret;
	int irq;

	ret = mxc_epdc_init_queue(priv);
	if (ret)
		return ret;

	/* Retrieve EPDC IRQ num */
	irq = platform_get_irq(to_platform_device(priv->drm.dev), 0);
	if (irq < 0) {
		dev_err(priv->drm.dev, "cannot get IRQ resource\n");
		return -ENODEV;
	}
	priv->epdc_irq = irq;

	/* Register IRQ handler */
	ret = devm_request_irq(priv->drm.dev, priv->epdc_irq,
				mxc_epdc_irq_handler, 0, "epdc", priv);
	if (ret) {
		dev_err(priv->drm.dev, "request_irq (%d) failed with error %d\n",
			priv->epdc_irq, ret);
		return ret;
	}

	return 0;

}

/* after the last pipe disable, nothing can queue updates any more */
static void mxc_epdc_fini_queue(struct mxc_epdc *priv)
{
	cancel_delayed_work_sync(&priv->stall_work);
	cancel_work_sync(&priv->epdc_intr_work);
	cancel_work_sync(&priv->epdc_submit_work);
	destroy_workqueue(priv->epdc_intr_workqueue);
	destroy_workqueue(priv->epdc_submit_workqueue);
}

void mxc_epdc_fini_update(struct mxc_epdc *priv)
{
	disable_irq(priv->epdc_irq);
	mxc_epdc_fini_queue(priv);
}

#if IS_ENABLED(CONFIG_DRM_MXC_EPDC_KUNIT_TEST)
#include "epdc_kunit.c"
#endif
