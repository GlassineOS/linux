// SPDX-License-Identifier: GPL-2.0+
/*
 * KUnit tests of the update queue, the events and the power states, included at
 * the end of epdc_update.c. The controller's registers are plain memory which a
 * test writes before it runs the interrupt work, and the supplies are fake
 * regulators. What the hardware does with any of this is not tested here.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/random.h>
#include <linux/prandom.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/vmalloc.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_kunit_helpers.h>

#include "epdc_ioctl.h"

#define TW		32
#define TH		32
#define TREGS		0x2000
#define EPDC_TEST_DISCHARGE_MS	4000

enum { T_V3P3, T_DISPLAY, T_VCOM, T_SUPPLIES };

struct t_supply {
	bool on;
	int enables, disables;
	int fail_enable;	/* error for the next enables */
	int lingers;		/* polls for which it still says "on" */
	ktime_t off_at;
};

struct t_ctx {
	struct mxc_epdc *priv;
	struct drm_file *file;
	u32 *fb;		/* TW * TH XRGB8888 */
	u32 flags;		/* of the next submits */
	struct t_supply supply[T_SUPPLIES];
	struct regulator_desc desc[T_SUPPLIES];
};

static int t_enable(struct regulator_dev *rdev)
{
	struct t_supply *s = rdev_get_drvdata(rdev);

	if (s->fail_enable)
		return s->fail_enable;
	s->on = true;
	s->enables++;
	return 0;
}

static int t_disable(struct regulator_dev *rdev)
{
	struct t_supply *s = rdev_get_drvdata(rdev);

	s->on = false;
	s->disables++;
	s->off_at = ktime_get();
	return 0;
}

static int t_is_enabled(struct regulator_dev *rdev)
{
	struct t_supply *s = rdev_get_drvdata(rdev);

	if (!s->on && s->lingers > 0) {
		s->lingers--;
		return 1;
	}
	return s->on;
}

static const struct regulator_ops t_regulator_ops = {
	.enable = t_enable,
	.disable = t_disable,
	.is_enabled = t_is_enabled,
};

static void t_register_supplies(struct kunit *test, struct t_ctx *t,
				struct device *consumer)
{
	static const char * const names[T_SUPPLIES] = {
		"V3P3", "DISPLAY", "VCOM"
	};
	struct device *dev;
	int i;

	dev = kunit_device_register(test, "epdc-test-pmic");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	for (i = 0; i < T_SUPPLIES; i++) {
		struct regulator_consumer_supply *use;
		struct regulator_init_data *init;
		struct regulator_config config = {
			.dev = dev,
			.driver_data = &t->supply[i],
		};
		struct regulator_dev *rdev;

		use = kunit_kzalloc(test, sizeof(*use), GFP_KERNEL);
		init = kunit_kzalloc(test, sizeof(*init), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, use);
		KUNIT_ASSERT_NOT_NULL(test, init);
		use->dev_name = dev_name(consumer);
		use->supply = names[i];
		init->constraints.valid_ops_mask = REGULATOR_CHANGE_STATUS;
		init->consumer_supplies = use;
		init->num_consumer_supplies = 1;
		config.init_data = init;

		t->desc[i].name = names[i];
		t->desc[i].id = i;
		t->desc[i].type = REGULATOR_VOLTAGE;
		t->desc[i].ops = &t_regulator_ops;
		t->desc[i].owner = THIS_MODULE;

		rdev = devm_regulator_register(dev, &t->desc[i], &config);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, rdev);
	}
}

static void t_reg(struct t_ctx *t, u32 reg, u32 val)
{
	t->priv->fake_regs[reg / 4] = val;
}

static int t_init(struct kunit *test)
{
	struct mxc_epdc *priv;
	struct device *dev;
	struct t_ctx *t;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;

	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	priv = drm_kunit_helper_alloc_drm_device(test, dev, struct mxc_epdc,
						 drm,
						 DRIVER_GEM | DRIVER_MODESET);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, priv);
	t->priv = priv;

	priv->fake_regs = kunit_kzalloc(test, TREGS, GFP_KERNEL);
	priv->epdc_mem_virt = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	priv->staging = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	t->fb = kunit_kzalloc(test, TW * TH * 4, GFP_KERNEL);
	t->file = kunit_kzalloc(test, sizeof(*t->file), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->fake_regs);
	KUNIT_ASSERT_NOT_NULL(test, priv->epdc_mem_virt);
	KUNIT_ASSERT_NOT_NULL(test, priv->staging);
	KUNIT_ASSERT_NOT_NULL(test, t->fb);
	KUNIT_ASSERT_NOT_NULL(test, t->file);

	INIT_LIST_HEAD(&t->file->pending_event_list);
	INIT_LIST_HEAD(&t->file->event_list);
	init_waitqueue_head(&t->file->event_wait);
	t->file->event_space = 100 * sizeof(struct drm_mxc_epdc_event_done);

	priv->rev = 20;
	priv->buf_pix_fmt = EPDC_FORMAT_BUF_PIXEL_FORMAT_P4N;
	priv->epdc_mem_width = TW;
	priv->epdc_mem_height = TH;
	priv->timing.hactive.typ = TW;
	priv->timing.vactive.typ = TH;
	priv->wv_modes.mode_init = 0;
	priv->wv_modes.mode_du = 1;
	priv->wv_modes.mode_gc4 = 3;
	priv->wv_modes.mode_gc8 = 2;
	priv->wv_modes.mode_gc16 = 2;
	priv->wv_modes.mode_gc32 = 2;
	priv->num_waveform_modes = 6;
	priv->trt_entries = 2;
	priv->temp_range_bounds = kunit_kzalloc(test, 2, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->temp_range_bounds);
	priv->temp_range_bounds[1] = 50;
	priv->hw_ready = true;
	priv->pwrdown_delay = FB_POWERDOWN_DISABLE;
	t_reg(t, EPDC_STATUS_NEXTLUT, EPDC_STATUS_NEXTLUT_NEXT_LUT_VALID);

	t_register_supplies(test, t, dev);
	priv->v3p3_regulator = regulator_get(dev, "V3P3");
	priv->display_regulator = regulator_get(dev, "DISPLAY");
	priv->vcom_regulator = regulator_get(dev, "VCOM");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, priv->v3p3_regulator);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, priv->display_regulator);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, priv->vcom_regulator);

	mxc_epdc_init_power(priv);
	KUNIT_ASSERT_EQ(test, mxc_epdc_init_queue(priv), 0);

	return 0;
}

static void t_drop_events(struct t_ctx *t)
{
	struct drm_pending_event *e, *tmp;

	list_for_each_entry_safe(e, tmp, &t->file->event_list, link) {
		list_del(&e->link);
		kfree(e);
	}
}

static void t_exit(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct mxc_epdc *priv;

	if (!t || !t->priv || !t->priv->epdc_submit_workqueue)
		return;
	priv = t->priv;

	mutex_lock(&priv->queue_mutex);
	epdc_abort(priv, -ECANCELED);
	mutex_unlock(&priv->queue_mutex);
	mxc_epdc_fini_queue(priv);

	/* like mxc_epdc_power_off(), without waiting for fake rails */
	mxc_epdc_rails_off(priv);
	cancel_delayed_work_sync(&priv->v3p3_off_work);
	if (priv->v3p3_on)
		regulator_disable(priv->v3p3_regulator);

	regulator_put(priv->vcom_regulator);
	regulator_put(priv->display_regulator);
	regulator_put(priv->v3p3_regulator);
	t_drop_events(t);
}

/* let the queued works run; the interrupt work queues the submit work */
static void t_settle(struct t_ctx *t)
{
	flush_work(&t->priv->epdc_submit_work);
	flush_work(&t->priv->epdc_intr_work);
	flush_work(&t->priv->epdc_submit_work);
}

static void t_interrupt(struct t_ctx *t)
{
	queue_work(t->priv->epdc_intr_workqueue, &t->priv->epdc_intr_work);
	t_settle(t);
}

static void t_lut_done(struct t_ctx *t, int lut)
{
	/* the working buffer is busy with something, if anything runs there */
	t_reg(t, EPDC_STATUS, t->priv->cur_update ? EPDC_STATUS_WB_BUSY : 0);
	t_reg(t, EPDC_IRQ, 0);
	t_reg(t, lut < 32 ? EPDC_IRQ1 : EPDC_IRQ2, BIT(lut % 32));
	t_interrupt(t);
	t_reg(t, EPDC_IRQ1, 0);
	t_reg(t, EPDC_IRQ2, 0);
}

/* "collided" NULL: no collision */
static void t_wb_done(struct t_ctx *t, const struct drm_rect *collided,
		      u64 colliding_luts, bool is_void)
{
	t_reg(t, EPDC_STATUS, is_void ? EPDC_STATUS_UPD_VOID : 0);
	t_reg(t, EPDC_IRQ, EPDC_IRQ_WB_CMPLT_IRQ |
			   (collided ? EPDC_IRQ_LUT_COL_IRQ : 0));
	if (collided) {
		t->priv->epdc_colliding_luts = colliding_luts;
		t_reg(t, EPDC_UPD_COL_CORD, collided->y1 << 16 | collided->x1);
		t_reg(t, EPDC_UPD_COL_SIZE,
		      drm_rect_height(collided) << 16 |
		      drm_rect_width(collided));
	}
	t_interrupt(t);
	t_reg(t, EPDC_IRQ, 0);
	t_reg(t, EPDC_STATUS, 0);
}

static int t_submit(struct t_ctx *t, int x1, int y1, int x2, int y2,
		    u8 gray, u32 wf, u32 mode, u64 cookie)
{
	struct drm_rect r = DRM_RECT_INIT(x1, y1, x2 - x1, y2 - y1);
	int x, y, ret;

	for (y = y1; y < y2; y++)
		for (x = x1; x < x2; x++)
			t->fb[y * TW + x] = gray * 0x010101;

	ret = mxc_epdc_queue_update(t->priv, &r, TW * 4, 4, t->fb, wf, mode,
				    t->file, cookie, t->flags);
	t_settle(t);
	return ret;
}

static struct drm_mxc_epdc_event_done *
t_next_event(struct t_ctx *t, struct drm_mxc_epdc_event_done *out)
{
	struct drm_pending_event *e;
	struct epdc_event *event;

	e = list_first_entry_or_null(&t->file->event_list,
				     struct drm_pending_event, link);
	if (!e)
		return NULL;
	list_del(&e->link);
	event = container_of(e, struct epdc_event, base);
	*out = event->done;
	t->file->event_space += out->base.length;
	kfree(e);
	return out;
}

static int t_lut(struct t_ctx *t)
{
	return t->priv->cur_update->lut_num;
}

#define DU	1
#define GC16	2
#define GC4	3
#define AUTO	WAVEFORM_MODE_AUTO
#define PART	UPDATE_MODE_PARTIAL
#define FULL	UPDATE_MODE_FULL

static void t_push_counts(struct kunit *test)
{
	s8 rec = 0;
	int i;

	/* nothing moved: nothing to push, nothing to pay back */
	KUNIT_EXPECT_FALSE(test, mxc_epdc_push_pixel(&rec, 0xf0, false, 8));
	KUNIT_EXPECT_FALSE(test, mxc_epdc_push_pixel(&rec, 0, true, 8));
	/* moved to white: once */
	rec = 1;
	KUNIT_EXPECT_TRUE(test, mxc_epdc_push_pixel(&rec, 0xf0, false, 8));
	KUNIT_EXPECT_EQ(test, rec, 2);
	KUNIT_EXPECT_FALSE(test, mxc_epdc_push_pixel(&rec, 0xf0, false, 8));
	/* paid back at black, not at white */
	KUNIT_EXPECT_FALSE(test, mxc_epdc_push_pixel(&rec, 0xf0, true, 8));
	KUNIT_EXPECT_TRUE(test, mxc_epdc_push_pixel(&rec, 0, true, 8));
	KUNIT_EXPECT_EQ(test, rec, 0);
	/* a grey is not pushed */
	rec = 1;
	KUNIT_EXPECT_FALSE(test, mxc_epdc_push_pixel(&rec, 0x80, false, 8));
	KUNIT_EXPECT_EQ(test, rec, 0);
	/* never further from even than the limit, to either side */
	for (i = 0; i < 100; i++) {
		rec |= 1;
		mxc_epdc_push_pixel(&rec, 0, false, 8);
	}
	KUNIT_EXPECT_EQ(test, rec >> 1, -8);
	/* from there on evenly, once each time it moved */
	rec |= 1;
	KUNIT_EXPECT_EQ(test, mxc_epdc_push_pixel(&rec, 0, false, 8),
			MXC_EPDC_PUSH_EVEN);
	KUNIT_EXPECT_EQ(test, mxc_epdc_push_pixel(&rec, 0, false, 8),
			MXC_EPDC_PUSH_NONE);
	KUNIT_EXPECT_EQ(test, rec, -16);
	for (i = 0; i < 100; i++)
		mxc_epdc_push_pixel(&rec, 0xf0, true, 8);
	KUNIT_EXPECT_EQ(test, rec >> 1, 0);
}

/* run the update just submitted to its end */
static void t_finish(struct t_ctx *t)
{
	int lut = t->priv->cur_update->lut_num;

	t_wb_done(t, NULL, 0, false);
	t_lut_done(t, lut);
	t_drop_events(t);
}

static void t_push_needs_rest(struct kunit *test)
{
	struct mxc_epdc_push_stats st;
	struct t_ctx *t = test->priv;
	u16 *wb;

	/* the format of the test's other cases cannot push */
	t->flags = DRM_MXC_EPDC_SUBMIT_PUSH;
	KUNIT_EXPECT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xff, DU, PART, 1),
			-EOPNOTSUPP);

	t->priv->buf_pix_fmt = EPDC_FORMAT_BUF_PIXEL_FORMAT_P5N;
	t->priv->push = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	t->priv->push_line = kunit_kzalloc(test, TW, GFP_KERNEL);
	wb = kunit_kzalloc(test, TW * TH * 2, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->priv->push);
	KUNIT_ASSERT_NOT_NULL(test, t->priv->push_line);
	KUNIT_ASSERT_NOT_NULL(test, wb);
	t->priv->working_buffer_virt = (void *)wb;

	t->flags = 0;
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xff, DU, PART, 2), 0);
	KUNIT_EXPECT_EQ(test, t->priv->push[0], 1);
	t->flags = DRM_MXC_EPDC_SUBMIT_PUSH;
	KUNIT_EXPECT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xff, GC16, PART, 3),
			-EBUSY);
	t_finish(t);

	wb[0] = 0x0400 | 30 << 5 | 30;
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xff, GC16, PART, 4), 0);
	/* white is told to be black; the LUT bits stay */
	KUNIT_EXPECT_EQ(test, wb[0], 0x0400);
	KUNIT_EXPECT_EQ(test, t->priv->push[0], 2);
	/* outside the rectangle nothing changes */
	KUNIT_EXPECT_EQ(test, wb[8], 0);
	t_finish(t);

	/* at the limit: as if from the grey next to it */
	t->priv->push[0] = 8 * 2 | 1;
	wb[0] = 0x0400 | 30 << 5 | 30;
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xff, GC16, PART, 5), 0);
	KUNIT_EXPECT_EQ(test, wb[0], 0x0400 | 28 << 5 | 28);
	KUNIT_EXPECT_EQ(test, t->priv->push[0], 8 * 2);
	t_finish(t);

	/* a flash clears what it does not change, too; a DU over it does not */
	t->flags = 0;
	t->priv->push[0] = 2 * 2 | 1;
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xff, DU, PART, 6), 0);
	KUNIT_EXPECT_EQ(test, t->priv->push[0], 2 * 2 | 1);
	t_finish(t);
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xff, GC16, FULL, 7), 0);
	KUNIT_EXPECT_EQ(test, t->priv->push[0], 2 * 2);
	t_finish(t);

	/* the counts: a white at the limit, a white far from it, a grey */
	t->priv->push[0] = 8 * 2;
	t->priv->staging[0] = 0xf0;
	t->priv->push[1] = -8 * 2;
	t->priv->staging[1] = 0xf0;
	t->priv->push[2] = 12 * 2 | 1;
	t->priv->staging[2] = 0x80;
	mutex_lock(&t->priv->queue_mutex);
	mxc_epdc_push_stats(t->priv, 3, &st);
	mutex_unlock(&t->priv->queue_mutex);
	KUNIT_EXPECT_EQ(test, st.white_even, 1);
	KUNIT_EXPECT_EQ(test, st.black_even, 0);
	KUNIT_EXPECT_EQ(test, st.moved, 1);
	KUNIT_EXPECT_EQ(test, st.net[8], 2);
	KUNIT_EXPECT_EQ(test, st.net[9], 1);

	t->priv->working_buffer_virt = NULL;
}

/* a push by blocks does what the rule for one pixel says, at any edge */
static void t_push_by_blocks(struct kunit *test)
{
	static const u8 colours[] = { 0, 0xf0, 0x80, 0x10 };
	struct t_ctx *t = test->priv;
	struct mxc_epdc *priv = t->priv;
	s8 *rec = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	u16 *want = kunit_kzalloc(test, TW * TH * 2, GFP_KERNEL);
	u16 *wb = kunit_kzalloc(test, TW * TH * 2, GFP_KERNEL);
	u8 *grey = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	int n, i, x, y;

	priv->buf_pix_fmt = EPDC_FORMAT_BUF_PIXEL_FORMAT_P5N;
	priv->push = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	priv->push_line = kunit_kzalloc(test, TW, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, rec);
	KUNIT_ASSERT_NOT_NULL(test, want);
	KUNIT_ASSERT_NOT_NULL(test, wb);
	KUNIT_ASSERT_NOT_NULL(test, grey);
	KUNIT_ASSERT_NOT_NULL(test, priv->push);
	KUNIT_ASSERT_NOT_NULL(test, priv->push_line);
	priv->working_buffer_virt = (void *)wb;

	for (n = 0; n < 64; n++) {
		struct drm_rect r = { n % 19, n % 3, TW - n % 11, TH - n % 2 };
		bool balance = n & 1;

		for (i = 0; i < TW * TH; i++) {
			/* runs in which nothing moved, and every count */
			priv->push[i] = (i / 16 + n) % 3 ? i * 5 + n : 0;
			grey[i] = colours[(i * 7 / 3 + n) % 4];
			wb[i] = i * 2654435761u >> 16;
		}
		memcpy(priv->staging, grey, TW * TH);
		memcpy(rec, priv->push, TW * TH);
		memcpy(want, wb, TW * TH * 2);
		for (y = r.y1; y < r.y2; y++) {
			for (x = r.x1; x < r.x2; x++) {
				u8 v;
				int from;

				i = y * TW + x;
				v = grey[i];
				from = v ? 0 : 30;
				switch (mxc_epdc_push_pixel(&rec[i], v, balance,
							    8)) {
				case MXC_EPDC_PUSH_NONE:
					continue;
				case MXC_EPDC_PUSH_EVEN:
					from = v ? 28 : 2;
					break;
				case MXC_EPDC_PUSH_ACROSS:
					break;
				}
				want[i] = (want[i] & 0xfc00) | from << 5 | from;
			}
		}
		KUNIT_ASSERT_EQ(test, mxc_epdc_queue_update(priv, &r, TW, 1,
				grey, GC16, PART, NULL, 0,
				balance ? DRM_MXC_EPDC_SUBMIT_BALANCE :
					  DRM_MXC_EPDC_SUBMIT_PUSH), 0);
		KUNIT_EXPECT_MEMEQ(test, wb, want, TW * TH * 2);
		KUNIT_EXPECT_MEMEQ(test, priv->push, rec, TW * TH);
		t_settle(t);
		t_finish(t);
	}
	priv->working_buffer_virt = NULL;
}

static void t_one_event_when_the_lut_is_done(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct drm_mxc_epdc_event_done ev;
	u8 *hw = t->priv->epdc_mem_virt;
	int lut;

	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xff, DU, PART, 42), 0);
	KUNIT_ASSERT_NOT_NULL(test, t->priv->cur_update);
	KUNIT_EXPECT_EQ(test, hw[0], 0xf0);
	lut = t_lut(t);

	t_wb_done(t, NULL, 0, false);
	KUNIT_EXPECT_NULL(test, t_next_event(t, &ev));

	t_lut_done(t, lut);
	KUNIT_ASSERT_NOT_NULL(test, t_next_event(t, &ev));
	KUNIT_EXPECT_EQ(test, ev.base.type, DRM_MXC_EPDC_EVENT_UPDATE_DONE);
	KUNIT_EXPECT_EQ(test, ev.cookie, 42);
	KUNIT_EXPECT_EQ(test, ev.status, 0);
	KUNIT_EXPECT_EQ(test, ev.flags, 0);
	KUNIT_EXPECT_EQ(test, ev.waveform_mode, DU);
	KUNIT_EXPECT_NE(test, ev.timestamp_ns, 0);
	KUNIT_EXPECT_NULL(test, t_next_event(t, &ev));
	KUNIT_EXPECT_TRUE(test, t->priv->idle);
}

static void t_hw_buffer_waits_for_the_working_buffer(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	u8 *hw = t->priv->epdc_mem_virt;

	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0x40, GC16, PART, 1), 0);
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0x80, GC16, PART, 2), 0);
	/* copied at submit, but not under the feet of the running one */
	KUNIT_EXPECT_EQ(test, hw[0], 0x40);
	KUNIT_EXPECT_EQ(test, t->priv->staging[0], 0x80);
	t->fb[0] = 0;
	t_wb_done(t, NULL, 0, false);
	KUNIT_EXPECT_EQ(test, hw[0], 0x80);
}

static struct update_desc_list *t_only_pending(struct kunit *test)
{
	struct t_ctx *t = test->priv;

	KUNIT_ASSERT_TRUE(test, list_is_singular(&t->priv->upd_pending_list));
	return list_first_entry(&t->priv->upd_pending_list,
				struct update_desc_list, list);
}

static void t_waiting_updates_merge(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct drm_mxc_epdc_event_done ev;
	struct update_desc_list *desc;
	u32 flags[5] = {};
	int first, second;

	/* occupies the working buffer, far from the others */
	KUNIT_ASSERT_EQ(test, t_submit(t, 24, 24, 32, 32, 0, DU, PART, 1), 0);
	first = t_lut(t);

	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 2), 0);
	KUNIT_ASSERT_EQ(test, t_submit(t, 4, 4, 12, 12, 0x80, GC16, FULL, 3), 0);
	desc = t_only_pending(test);
	KUNIT_EXPECT_EQ(test, desc->upd_data.waveform_mode, GC16);
	KUNIT_EXPECT_EQ(test, desc->upd_data.update_mode, FULL);
	KUNIT_EXPECT_EQ(test, desc->upd_data.update_region.x1, 0);
	KUNIT_EXPECT_EQ(test, desc->upd_data.update_region.x2, 12);

	/* covers number 2, but not all of number 3 */
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 10, 10, 0, DU, PART, 4), 0);
	desc = t_only_pending(test);
	KUNIT_EXPECT_EQ(test, desc->upd_data.waveform_mode, GC16);
	KUNIT_EXPECT_EQ(test, desc->upd_data.update_mode, FULL);

	t_wb_done(t, NULL, 0, false);
	second = t_lut(t);
	t_wb_done(t, NULL, 0, false);
	t_lut_done(t, first);
	t_lut_done(t, second);

	while (t_next_event(t, &ev)) {
		KUNIT_ASSERT_LT(test, ev.cookie, 5);
		flags[ev.cookie] = ev.flags;
		if (ev.cookie > 1)
			KUNIT_EXPECT_EQ(test, ev.waveform_mode, GC16);
	}
	KUNIT_EXPECT_EQ(test, flags[1], 0);
	/* first merged with 3, later covered by 4 */
	KUNIT_EXPECT_EQ(test, flags[2], DRM_MXC_EPDC_DONE_MERGED |
					DRM_MXC_EPDC_DONE_REPLACED |
					DRM_MXC_EPDC_DONE_FULL);
	KUNIT_EXPECT_EQ(test, flags[3], DRM_MXC_EPDC_DONE_MERGED |
					DRM_MXC_EPDC_DONE_FULL);
	KUNIT_EXPECT_EQ(test, flags[4], DRM_MXC_EPDC_DONE_MERGED |
					DRM_MXC_EPDC_DONE_FULL);
}

static void t_touching_updates_join_only_if_alike(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct update_desc_list *desc;

	KUNIT_ASSERT_EQ(test, t_submit(t, 24, 24, 32, 32, 0, DU, PART, 1), 0);
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 2), 0);
	KUNIT_ASSERT_EQ(test, t_submit(t, 8, 0, 16, 8, 0, GC16, PART, 3), 0);
	KUNIT_EXPECT_EQ(test, list_count_nodes(&t->priv->upd_pending_list), 2);

	t_wb_done(t, NULL, 0, false);
	/* the DU one went alone */
	KUNIT_ASSERT_NOT_NULL(test, t->priv->cur_update);
	desc = t->priv->cur_update->update_desc;
	KUNIT_EXPECT_EQ(test, desc->upd_data.waveform_mode, DU);
	KUNIT_EXPECT_EQ(test, desc->upd_data.update_region.x2, 8);
}

static void t_waveform_combinations(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	static const u32 cases[][3] = {
		{ DU, DU, DU }, { AUTO, AUTO, AUTO }, { 4, 4, 4 },
		{ DU, GC16, GC16 }, { AUTO, GC16, GC16 }, { 4, GC16, GC16 },
		{ DU, AUTO, AUTO }, { GC4, AUTO, AUTO }, { 4, AUTO, AUTO },
		{ DU, GC4, GC4 }, { DU, 4, GC16 }, { GC4, 5, GC16 },
		{ 4, 5, GC16 },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		KUNIT_EXPECT_EQ(test, epdc_combine_waveform(t->priv,
				cases[i][0], cases[i][1]), cases[i][2]);
		KUNIT_EXPECT_EQ(test, epdc_combine_waveform(t->priv,
				cases[i][1], cases[i][0]), cases[i][2]);
	}
}

static void t_collided_part_is_sent_again_with_its_mode(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct drm_rect hit = DRM_RECT_INIT(4, 4, 4, 4);
	struct drm_mxc_epdc_event_done ev;
	struct update_desc_list *desc;
	int a, b, again;

	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 1), 0);
	a = t_lut(t);
	t_wb_done(t, NULL, 0, false);
	KUNIT_ASSERT_EQ(test, t_submit(t, 4, 4, 12, 12, 0x80, 4, PART, 2), 0);
	b = t_lut(t);
	KUNIT_EXPECT_NE(test, a, b);
	t_wb_done(t, &hit, BIT_ULL(a), false);
	KUNIT_EXPECT_NULL(test, t->priv->cur_update);

	t_lut_done(t, b);
	KUNIT_EXPECT_NULL(test, t_next_event(t, &ev));

	t_lut_done(t, a);
	KUNIT_ASSERT_NOT_NULL(test, t->priv->cur_update);
	desc = t->priv->cur_update->update_desc;
	KUNIT_EXPECT_EQ(test, desc->upd_data.waveform_mode, 4);
	KUNIT_EXPECT_TRUE(test, drm_rect_equals(&desc->upd_data.update_region,
						&hit));
	again = t_lut(t);
	KUNIT_ASSERT_NOT_NULL(test, t_next_event(t, &ev));
	KUNIT_EXPECT_EQ(test, ev.cookie, 1);
	KUNIT_EXPECT_NULL(test, t_next_event(t, &ev));

	t_wb_done(t, NULL, 0, false);
	t_lut_done(t, again);
	KUNIT_ASSERT_NOT_NULL(test, t_next_event(t, &ev));
	KUNIT_EXPECT_EQ(test, ev.cookie, 2);
	KUNIT_EXPECT_EQ(test, ev.status, 0);
}

static void t_void_update_completes_without_its_lut(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct drm_mxc_epdc_event_done ev;

	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 7), 0);
	t_wb_done(t, NULL, 0, true);
	KUNIT_ASSERT_NOT_NULL(test, t_next_event(t, &ev));
	KUNIT_EXPECT_EQ(test, ev.cookie, 7);
	KUNIT_EXPECT_EQ(test, t->priv->luts_busy, 0);
	KUNIT_EXPECT_TRUE(test, t->priv->idle);
}

static int t_atomic(struct t_ctx *t, int x)
{
	struct drm_rect r = DRM_RECT_INIT(x, 0, 8, 8);
	int ret = mxc_epdc_send_single_update(&r, TW * 4, 4, t->fb, t->priv);

	t_settle(t);
	return ret;
}

static void t_refused_submits_have_no_event(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct drm_mxc_epdc_event_done ev;
	int i;

	for (i = 0; i < EPDC_MAX_REQS; i++)
		KUNIT_ASSERT_EQ(test,
				t_submit(t, 0, 0, 8, 8, 0, DU, PART, i), 0);
	KUNIT_EXPECT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 99), -EBUSY);

	/* atomic updates still go in */
	KUNIT_EXPECT_EQ(test, t_atomic(t, 0), 0);
	/* larger than the enabled mode */
	t->priv->epdc_mem_width = 16;
	KUNIT_EXPECT_EQ(test, t_atomic(t, 10), -EINVAL);
	t->priv->epdc_mem_width = TW;

	t->priv->hw_ready = false;
	KUNIT_EXPECT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 99), -ENODEV);
	t->priv->hw_ready = true;
	t->priv->suspended = true;
	KUNIT_EXPECT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 99), -ENODEV);
	t->priv->suspended = false;

	KUNIT_EXPECT_NULL(test, t_next_event(t, &ev));
}

static void t_no_room_for_events(struct kunit *test)
{
	struct t_ctx *t = test->priv;

	t->file->event_space = 0;
	KUNIT_EXPECT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 1), -EBUSY);
	KUNIT_EXPECT_EQ(test, t->priv->reqs_used, 0);
	KUNIT_EXPECT_TRUE(test, list_empty(&t->priv->upd_pending_list));
}

static void t_closed_file(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct drm_pending_event *e, *tmp;
	int lut;

	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 1), 0);
	lut = t_lut(t);
	/* what drm_events_release() does to the events still to come */
	list_for_each_entry_safe(e, tmp, &t->file->pending_event_list,
				 pending_link) {
		list_del(&e->pending_link);
		e->file_priv = NULL;
	}
	t_wb_done(t, NULL, 0, false);
	t_lut_done(t, lut);
	KUNIT_EXPECT_TRUE(test, list_empty(&t->file->event_list));
	KUNIT_EXPECT_EQ(test, t->priv->reqs_used, 0);
}

static void t_hang_fails_everything_and_powers_down(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct drm_mxc_epdc_event_done ev;
	int n = 0;

	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 1), 0);
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 2), 0);
	KUNIT_EXPECT_TRUE(test, t->supply[T_DISPLAY].on);

	t->priv->last_progress = jiffies - msecs_to_jiffies(EPDC_STALL_MS) - 1;
	mod_delayed_work(system_wq, &t->priv->stall_work, 0);
	flush_delayed_work(&t->priv->stall_work);

	while (t_next_event(t, &ev)) {
		KUNIT_EXPECT_EQ(test, ev.status, -ETIMEDOUT);
		n++;
	}
	KUNIT_EXPECT_EQ(test, n, 2);
	KUNIT_EXPECT_FALSE(test, t->supply[T_DISPLAY].on);
	KUNIT_EXPECT_FALSE(test, t->supply[T_VCOM].on);
	KUNIT_EXPECT_TRUE(test, t->supply[T_V3P3].on);
	KUNIT_EXPECT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 3), -EIO);
}

static void t_failed_power_up(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct drm_mxc_epdc_event_done ev;
	int i;

	for (i = T_DISPLAY; i <= T_VCOM; i++) {
		t->supply[i].fail_enable = -ETIMEDOUT;
		KUNIT_ASSERT_EQ(test,
				t_submit(t, 0, 0, 8, 8, 0, DU, PART, i), 0);
		KUNIT_ASSERT_NOT_NULL(test, t_next_event(t, &ev));
		KUNIT_EXPECT_EQ(test, ev.status, -ETIMEDOUT);
		KUNIT_EXPECT_FALSE(test, t->priv->powered);
		KUNIT_EXPECT_FALSE(test, t->supply[T_DISPLAY].on);
		KUNIT_EXPECT_FALSE(test, t->supply[T_VCOM].on);
		KUNIT_EXPECT_TRUE(test,
				  delayed_work_pending(&t->priv->v3p3_off_work));
		t->supply[i].fail_enable = 0;
	}

	/* the next one works */
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0, DU, PART, 9), 0);
	KUNIT_EXPECT_TRUE(test, t->priv->powered);
}

static void t_rails_off(struct t_ctx *t)
{
	mxc_epdc_rails_off(t->priv);
}

static void t_3v3_stays_for_the_discharge(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct t_supply *v3p3 = &t->supply[T_V3P3];
	struct t_supply *rails = &t->supply[T_DISPLAY];
	ktime_t before;
	s64 ms;

	KUNIT_ASSERT_EQ(test, mxc_epdc_powerup(t->priv), 0);
	t_rails_off(t);
	KUNIT_EXPECT_FALSE(test, rails->on);
	KUNIT_EXPECT_TRUE(test, v3p3->on);

	/* the rails come up again during the wait, at once */
	msleep(1000);
	before = ktime_get();
	KUNIT_ASSERT_EQ(test, mxc_epdc_powerup(t->priv), 0);
	KUNIT_EXPECT_LT(test, ktime_ms_delta(ktime_get(), before), 100);
	KUNIT_EXPECT_TRUE(test, rails->on);
	KUNIT_EXPECT_EQ(test, v3p3->disables, 0);

	/* the old timer must not count for the new power down */
	msleep(3500);
	t_rails_off(t);
	/* even if something runs the work early */
	flush_delayed_work(&t->priv->v3p3_off_work);
	KUNIT_EXPECT_TRUE(test, v3p3->on);
	msleep(3000);
	KUNIT_EXPECT_TRUE(test, v3p3->on);
	msleep(1500);
	KUNIT_EXPECT_FALSE(test, v3p3->on);
	ms = ktime_ms_delta(v3p3->off_at, rails->off_at);
	KUNIT_EXPECT_GE(test, ms, EPDC_TEST_DISCHARGE_MS);
	kunit_info(test, "3.3 V went off %lld ms after the rails", ms);
}

static void t_suspend_waits_for_the_discharge(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	s64 ms;

	KUNIT_ASSERT_EQ(test, mxc_epdc_powerup(t->priv), 0);
	mxc_epdc_power_off(t->priv);
	KUNIT_EXPECT_FALSE(test, t->supply[T_DISPLAY].on);
	KUNIT_EXPECT_FALSE(test, t->supply[T_V3P3].on);
	ms = ktime_ms_delta(t->supply[T_V3P3].off_at,
			    t->supply[T_DISPLAY].off_at);
	KUNIT_EXPECT_GE(test, ms, EPDC_TEST_DISCHARGE_MS);
}

/* hibernation: registers gone, memory and picture there */
static void t_registers_come_back(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct mxc_epdc *priv = t->priv;
	struct drm_display_mode m = {
		.hdisplay = TW, .hsync_start = TW + 4, .hsync_end = TW + 6,
		.htotal = TW + 10, .vdisplay = TH, .vsync_start = TH + 4,
		.vsync_end = TH + 5, .vtotal = TH + 9,
	};
	struct drm_mxc_epdc_event_done ev;
	u32 *before;
	int lut;

	before = kunit_kmalloc(test, TREGS, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, before);
	priv->waveform_buffer_phys = 0x1000;
	priv->working_buffer_phys = 0x2000;
	mutex_lock(&priv->queue_mutex);
	mxc_epdc_restore_hw(priv, &m);
	memcpy(before, priv->fake_regs, TREGS);

	/* lost, and written again by the restore */
	memset(priv->fake_regs, 0, TREGS);
	mxc_epdc_restore_hw(priv, &m);
	KUNIT_EXPECT_EQ(test, priv->fake_regs[EPDC_WVADDR / 4], 0x1000);
	KUNIT_EXPECT_EQ(test, priv->fake_regs[EPDC_RES / 4], TH << 16 | TW);
	for (int i = 0; i < TREGS / 4; i++)
		if (i != EPDC_STATUS_NEXTLUT / 4)
			KUNIT_EXPECT_EQ(test, priv->fake_regs[i], before[i]);

	/* no display was on: nothing to restore */
	memset(priv->fake_regs, 0, TREGS);
	priv->hw_ready = false;
	mxc_epdc_restore_hw(priv, &m);
	KUNIT_EXPECT_EQ(test, priv->fake_regs[EPDC_WVADDR / 4], 0);
	priv->hw_ready = true;
	mxc_epdc_restore_hw(priv, &m);
	mutex_unlock(&priv->queue_mutex);

	/* the first update after it is an ordinary one */
	t_reg(t, EPDC_STATUS_NEXTLUT, EPDC_STATUS_NEXTLUT_NEXT_LUT_VALID);
	KUNIT_ASSERT_EQ(test, t_submit(t, 0, 0, 8, 8, 0xf0, DU, PART, 1), 0);
	KUNIT_ASSERT_NOT_NULL(test, priv->cur_update);
	KUNIT_EXPECT_FALSE(test, priv->in_init);
	lut = t_lut(t);
	t_wb_done(t, NULL, 0, false);
	t_lut_done(t, lut);
	KUNIT_ASSERT_NOT_NULL(test, t_next_event(t, &ev));
	KUNIT_EXPECT_EQ(test, ev.cookie, 1);
}

/* what a boot loader would leave: black, with a grey and a white column */
static struct mxc_epdc_picture *t_picture(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct mxc_epdc *priv = t->priv;
	struct mxc_epdc_picture *head;
	u8 *px;
	u32 crc;

	priv->picture_size = sizeof(*head) + TW * TH;
	head = kunit_kzalloc(test, priv->picture_size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, head);
	px = (u8 *)(head + 1);
	for (int y = 0; y < TH; y++) {
		px[y * TW + 1] = 0x7f;	/* the lower bits do not count */
		px[y * TW + 2] = 0xf0;
	}
	memcpy(head->magic, MXC_EPDC_PICTURE_MAGIC, sizeof(head->magic));
	head->version = cpu_to_le32(MXC_EPDC_PICTURE_VERSION);
	head->width = cpu_to_le32(TW);
	head->height = cpu_to_le32(TH);
	crc = crc32_le(~0, (u8 *)&head->version, 12);
	head->crc = cpu_to_le32(~crc32_le(crc, px, TW * TH));
	priv->picture = head;

	priv->buf_pix_fmt = EPDC_FORMAT_BUF_PIXEL_FORMAT_P5N;
	priv->working_buffer_virt = kunit_kzalloc(test, TW * TH * 2, GFP_KERNEL);
	priv->push = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	priv->push_line = kunit_kzalloc(test, TW, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->working_buffer_virt);
	KUNIT_ASSERT_NOT_NULL(test, priv->push);
	KUNIT_ASSERT_NOT_NULL(test, priv->push_line);
	return head;
}

static void t_boot_picture_is_taken_once(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct mxc_epdc *priv = t->priv;
	u16 *wb;

	t_picture(test);
	wb = (u16 *)priv->working_buffer_virt;
	memset(wb, 0xff, TW * TH * 2);
	memset(priv->staging, 0x50, TW * TH);

	KUNIT_EXPECT_TRUE(test, mxc_epdc_take_picture(priv, true));
	for (int i = 0; i < TW * TH; i++) {
		u8 want = i % TW == 1 ? 0x70 : i % TW == 2 ? 0xf0 : 0;

		KUNIT_ASSERT_EQ(test, priv->staging[i], want);
		KUNIT_ASSERT_EQ(test, wb[i], (want >> 3) << 5 | want >> 3);
	}
	/* the state INIT leaves for white, and the one pushes take for it */
	KUNIT_EXPECT_EQ(test, wb[2], EPDC_WB_STATE(EPDC_WB_WHITE));

	/* by now the panel shows something else */
	memset(wb, 0, TW * TH * 2);
	KUNIT_EXPECT_FALSE(test, mxc_epdc_take_picture(priv, true));
	KUNIT_EXPECT_EQ(test, wb[2], 0);
	priv->working_buffer_virt = NULL;
}

static void t_bad_boot_picture_is_refused(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct mxc_epdc *priv = t->priv;
	struct mxc_epdc_picture *head;

	KUNIT_EXPECT_FALSE(test, mxc_epdc_take_picture(priv, true));

	for (int bad = 0; bad < 7; bad++) {
		head = t_picture(test);
		switch (bad) {
		case 0:
			head->magic[7] ^= 1;
			break;
		case 1:
			head->version = cpu_to_le32(2);
			break;
		case 2:
			head->width = cpu_to_le32(TW - 1);
			break;
		case 3:
			head->height = cpu_to_le32(~0);
			break;
		case 4:
			((u8 *)(head + 1))[TW * TH - 1] ^= 0x10;
			break;
		case 5:
			priv->picture_size--;
			break;
		case 6:
			priv->buf_pix_fmt = EPDC_FORMAT_BUF_PIXEL_FORMAT_P4N;
			break;
		}
		KUNIT_EXPECT_FALSE_MSG(test, mxc_epdc_take_picture(priv, true),
				       "case %d", bad);
		/* nothing touched, and not looked at again */
		for (int i = 0; i < TW * TH; i++)
			KUNIT_ASSERT_EQ(test, priv->staging[i], 0);
		KUNIT_EXPECT_FALSE(test, mxc_epdc_take_picture(priv, true));
	}
	priv->working_buffer_virt = NULL;
}

/* the boot loader drew over the picture of a hibernated system */
static void t_restore_over_a_boot_picture(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct mxc_epdc *priv = t->priv;
	struct drm_display_mode m = {
		.hdisplay = TW, .hsync_start = TW + 4, .hsync_end = TW + 6,
		.htotal = TW + 10, .vdisplay = TH, .vsync_start = TH + 4,
		.vsync_end = TH + 5, .vtotal = TH + 9,
	};
	int lut;

	t_picture(test);
	memset(priv->staging, 0x50, TW * TH);
	mutex_lock(&priv->queue_mutex);
	mxc_epdc_restore_hw(priv, &m);
	mutex_unlock(&priv->queue_mutex);
	KUNIT_EXPECT_TRUE(test, priv->redraw);
	/* ours is still what is wanted, theirs what is shown */
	KUNIT_EXPECT_EQ(test, priv->staging[2], 0x50);
	KUNIT_EXPECT_EQ(test, ((u16 *)priv->working_buffer_virt)[2],
			EPDC_WB_STATE(EPDC_WB_WHITE));

	t_reg(t, EPDC_STATUS_NEXTLUT, EPDC_STATUS_NEXTLUT_NEXT_LUT_VALID);
	mxc_epdc_redraw(priv);
	t_settle(t);
	KUNIT_ASSERT_NOT_NULL(test, priv->cur_update);
	KUNIT_EXPECT_EQ(test, priv->fake_regs[EPDC_UPD_SIZE / 4], TH << 16 | TW);
	KUNIT_EXPECT_EQ(test, *(u8 *)priv->epdc_mem_virt, 0x50);
	lut = t_lut(t);
	t_wb_done(t, NULL, 0, false);
	t_lut_done(t, lut);

	/* the usual one: the loader left the screen alone */
	mutex_lock(&priv->queue_mutex);
	mxc_epdc_restore_hw(priv, &m);
	mutex_unlock(&priv->queue_mutex);
	KUNIT_EXPECT_FALSE(test, priv->redraw);
	priv->working_buffer_virt = NULL;
}

static void t_power_good_lingers(struct kunit *test)
{
	struct t_ctx *t = test->priv;

	KUNIT_ASSERT_EQ(test, mxc_epdc_powerup(t->priv), 0);
	t_rails_off(t);
	t->supply[T_DISPLAY].lingers = 5;
	KUNIT_ASSERT_EQ(test, mxc_epdc_powerup(t->priv), 0);
	/* without the wait, the regulator core would not call enable */
	KUNIT_EXPECT_TRUE(test, t->supply[T_DISPLAY].on);
	KUNIT_EXPECT_EQ(test, t->supply[T_DISPLAY].enables, 2);

	t_rails_off(t);
	t->supply[T_DISPLAY].lingers = INT_MAX;
	KUNIT_EXPECT_EQ(test, mxc_epdc_powerup(t->priv), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, t->priv->powered);
	/* and the supply was told to go off once more */
	KUNIT_EXPECT_EQ(test, t->supply[T_DISPLAY].disables, 3);
	t->supply[T_DISPLAY].lingers = 0;
}

static void t_submit_fields(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	const struct drm_mxc_epdc_submit good = {
		.width = TW, .height = TH, .waveform_mode = AUTO,
	};
	struct drm_mxc_epdc_submit a;
	struct drm_framebuffer fb = {
		.format = drm_format_info(DRM_FORMAT_XRGB8888),
		.width = TW, .height = TH, .pitches = { TW * 4 },
	};

#define BAD(field, value) do {					\
	a = good;						\
	a.field = (value);					\
	KUNIT_EXPECT_EQ(test,					\
		mxc_epdc_check_submit(t->priv, &a), -EINVAL);	\
} while (0)

	KUNIT_EXPECT_EQ(test, mxc_epdc_check_submit(t->priv, &good), 0);
	BAD(flags, 4);
	BAD(flags, DRM_MXC_EPDC_SUBMIT_PUSH | DRM_MXC_EPDC_SUBMIT_BALANCE);
	BAD(reserved[0], 1);
	BAD(reserved[1], 1);
	BAD(update_mode, 2);
	BAD(waveform_mode, 0);		/* INIT */
	BAD(waveform_mode, 6);		/* past the file */
	BAD(waveform_mode, 258);
	BAD(width, 0);
	BAD(height, 0);
	BAD(width, TW + 1);
	BAD(height, TH + 1);
	BAD(x, 1);
	BAD(y, 1);
	BAD(x, 0xffffffff);
	BAD(width, 0xffffffff);
#undef BAD

	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH * 4), 0);
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH * 4 - 1),
			-EINVAL);
	fb.offsets[0] = 4;
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH * 4),
			-EINVAL);
	fb.offsets[0] = 2;
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH * 8),
			-EINVAL);
	fb.offsets[0] = 0;
	fb.pitches[0] = TW * 4 - 4;
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH * 4),
			-EINVAL);
	fb.pitches[0] = TW * 4;
	fb.height = TH - 1;
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH * 4),
			-EINVAL);
	fb.height = TH;
	fb.format = drm_format_info(DRM_FORMAT_RGB565);
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH * 4),
			-EINVAL);
	/* grey: a byte per pixel */
	fb.format = drm_format_info(DRM_FORMAT_R8);
	fb.pitches[0] = TW;
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH), 0);
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH - 1),
			-EINVAL);
	fb.pitches[0] = TW - 1;
	KUNIT_EXPECT_EQ(test, mxc_epdc_check_fb(&good, &fb, TW * TH),
			-EINVAL);
}

/* the same picture in both formats ends as the same content, at any edge */
static void t_grey_is_the_same(struct kunit *test)
{
	struct t_ctx *t = test->priv;
	struct mxc_epdc *priv = t->priv;
	u8 *grey = kunit_kmalloc(test, TW * TH, GFP_KERNEL);
	u8 *want = kunit_kmalloc(test, TW * TH, GFP_KERNEL);
	u32 *rgb = kunit_kmalloc(test, TW * TH * 4, GFP_KERNEL);
	s8 *notes;
	int i, n;

	KUNIT_ASSERT_NOT_NULL(test, grey);
	KUNIT_ASSERT_NOT_NULL(test, want);
	KUNIT_ASSERT_NOT_NULL(test, rgb);
	for (n = 0; n < 12; n++) {
		struct drm_rect r = { n % 5, n % 3, TW - n % 7, TH - n % 2 };

		for (i = 0; i < TW * TH; i++) {
			grey[i] = i * 37 + n * 11;
			rgb[i] = grey[i] * 0x010101;
		}
		memset(priv->staging, 0x50, TW * TH);
		KUNIT_ASSERT_EQ(test, mxc_epdc_queue_update(priv, &r, TW * 4, 4,
				rgb, AUTO, 0, NULL, 0, 0), 0);
		memcpy(want, priv->staging, TW * TH);
		memset(priv->staging, 0x50, TW * TH);
		KUNIT_ASSERT_EQ(test, mxc_epdc_queue_update(priv, &r, TW, 1,
				grey, AUTO, 0, NULL, 0, 0), 0);
		KUNIT_EXPECT_MEMEQ(test, priv->staging, want, TW * TH);
	}

	/* and with the same notes of what moved, from any notes before */
	priv->buf_pix_fmt = EPDC_FORMAT_BUF_PIXEL_FORMAT_P5N;
	priv->push = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	priv->push_line = kunit_kzalloc(test, TW, GFP_KERNEL);
	priv->working_buffer_virt = kunit_kzalloc(test, TW * TH * 2, GFP_KERNEL);
	notes = kunit_kzalloc(test, TW * TH, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, priv->push);
	KUNIT_ASSERT_NOT_NULL(test, priv->push_line);
	KUNIT_ASSERT_NOT_NULL(test, priv->working_buffer_virt);
	KUNIT_ASSERT_NOT_NULL(test, notes);
	for (n = 0; n < 24; n++) {
		struct drm_rect r = { n % 5, n % 3, TW - n % 7, TH - n % 2 };
		u32 wave = n & 1 ? GC16 : DU;
		int k;

		for (i = 0; i < TW * TH; i++) {
			/* some the same, some off by less than a level */
			grey[i] = (i * 7 + n) % 3 ? 0x50 + i % 16 : i * 29 + n;
			rgb[i] = grey[i] * 0x010101;
		}
		for (k = 0; k < 2; k++) {
			memset(priv->staging, 0x50, TW * TH);
			for (i = 0; i < TW * TH; i++)
				priv->push[i] = (i + n) % 9 - 4;
			KUNIT_ASSERT_EQ(test,
				mxc_epdc_queue_update(priv, &r, k ? TW : TW * 4,
						      k ? 1 : 4,
						      k ? (void *)grey : rgb,
						      wave, PART, NULL, 0, 0), 0);
			if (k)
				break;
			memcpy(want, priv->staging, TW * TH);
			memcpy(notes, priv->push, TW * TH);
		}
		KUNIT_EXPECT_MEMEQ(test, priv->staging, want, TW * TH);
		KUNIT_EXPECT_MEMEQ(test, priv->push, notes, TW * TH);
	}
	priv->working_buffer_virt = NULL;
}

/*
 * A controller which keeps what it was told to show (cp) and drives a pixel to
 * the end once its LUT started. Random submits, in random order with the ends
 * of the working buffer and of the LUTs. Afterwards it must show the newest
 * content everywhere, no pixel may have been driven with a weaker mode than the
 * newest submit of it asked for, and every submit must have had one event.
 */
struct t_model {
	u8 cp[TW * TH];
	s8 owner[TW * TH];	/* running LUT which drives it, or -1 */
	u8 want[TW * TH];
	u8 rank[TW * TH];
	/* as they were when the update in the working buffer started */
	u8 started_hw[TW * TH];
	u8 started_want[TW * TH];
	u8 started_rank[TW * TH];
	bool started;
	u64 running;
	int collisions, voids, replaced, merged;
	u8 seen[4096];
};

static int t_rank(u32 wf)
{
	switch (wf) {
	case DU:
		return 1;
	case GC4:
		return 2;
	case GC16:
	case AUTO:		/* picks by content */
		return 4;
	default:
		return 3;
	}
}

/* call after anything which may start an update */
static void t_model_look(struct kunit *test, struct t_model *m)
{
	struct t_ctx *t = test->priv;

	if (!t->priv->cur_update || m->started)
		return;
	memcpy(m->started_hw, t->priv->epdc_mem_virt, TW * TH);
	memcpy(m->started_want, m->want, TW * TH);
	memcpy(m->started_rank, m->rank, TW * TH);
	m->started = true;
}

static void t_model_wb(struct kunit *test, struct t_model *m)
{
	struct t_ctx *t = test->priv;
	struct update_desc_list *desc = t->priv->cur_update->update_desc;
	struct drm_rect r = desc->upd_data.update_region, hit = { TW, TH, 0, 0 };
	u32 wf = desc->upd_data.waveform_mode;
	bool full = desc->upd_data.update_mode == FULL;
	const u8 *hw = t->priv->epdc_mem_virt;
	int lut = t_lut(t), x, y, driven = 0;
	u64 colliding = 0;

	/* nobody touched the buffer while the controller was reading it */
	KUNIT_EXPECT_EQ(test, memcmp(hw, m->started_hw, TW * TH), 0);

	for (y = r.y1; y < r.y2; y++) {
		for (x = r.x1; x < r.x2; x++) {
			int p = y * TW + x;

			if (!full && hw[p] == m->cp[p])
				continue;
			if (m->owner[p] >= 0) {
				colliding |= BIT_ULL(m->owner[p]);
				hit.x1 = min(hit.x1, x);
				hit.y1 = min(hit.y1, y);
				hit.x2 = max(hit.x2, x + 1);
				hit.y2 = max(hit.y2, y + 1);
				continue;
			}
			KUNIT_EXPECT_EQ(test, hw[p], m->started_want[p]);
			if (hw[p] != m->cp[p])
				KUNIT_EXPECT_GE(test, t_rank(wf),
						m->started_rank[p]);
			m->cp[p] = hw[p];
			m->owner[p] = lut;
			driven++;
		}
	}
	if (driven)
		m->running |= BIT_ULL(lut);
	m->started = false;
	m->collisions += !!colliding;
	m->voids += !driven;
	t_wb_done(t, colliding ? &hit : NULL, colliding, !driven);
}

static void t_model_lut(struct kunit *test, struct t_model *m, u32 pick)
{
	struct t_ctx *t = test->priv;
	int n = pick % hweight64(m->running), lut, p;

	for (lut = 0; ; lut++)
		if ((m->running & BIT_ULL(lut)) && !n--)
			break;
	m->running &= ~BIT_ULL(lut);
	for (p = 0; p < TW * TH; p++)
		if (m->owner[p] == lut)
			m->owner[p] = -1;
	t_lut_done(t, lut);
}

static void t_model_events(struct kunit *test, struct t_model *m)
{
	struct t_ctx *t = test->priv;
	struct drm_mxc_epdc_event_done ev;

	while (t_next_event(t, &ev)) {
		KUNIT_ASSERT_LT(test, ev.cookie, ARRAY_SIZE(m->seen));
		KUNIT_EXPECT_EQ(test, ev.status, 0);
		m->seen[ev.cookie]++;
		m->merged += !!(ev.flags & DRM_MXC_EPDC_DONE_MERGED);
		m->replaced += !!(ev.flags & DRM_MXC_EPDC_DONE_REPLACED);
	}
}

static void t_random_updates(struct kunit *test)
{
	static const u32 modes[] = { DU, GC4, GC16, AUTO, 4 };
	struct t_ctx *t = test->priv;
	struct t_model *m;
	struct rnd_state rnd;
	int round, step, p, total = 0;

	m = kunit_kzalloc(test, sizeof(*m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, m);
	memset(m->owner, -1, sizeof(m->owner));
	prandom_seed_state(&rnd, 1);

	for (round = 0; round < 40; round++) {
		int submits = 0, i;

		memset(m->seen, 0, sizeof(m->seen));
		for (step = 0; step < 300; step++) {
			u32 what = prandom_u32_state(&rnd) % 8;

			if (what < 3) {
				u32 r = prandom_u32_state(&rnd);
				int x1 = r % (TW - 1), y1 = (r >> 8) % (TH - 1);
				int x2 = min(TW, x1 + 1 + (int)((r >> 16) % 12));
				int y2 = min(TH, y1 + 1 + (int)((r >> 24) % 12));
				u32 r2 = prandom_u32_state(&rnd);
				u32 wf = modes[r2 % ARRAY_SIZE(modes)];
				u32 mode = (r2 >> 8) % 4 ? PART : FULL;
				u8 gray = (r2 >> 16) & 0xf0;
				int x, y;

				if (hweight64(t->priv->reqs_used) ==
				    EPDC_MAX_REQS)
					continue;
				/* before the submit: it may start at once */
				for (y = y1; y < y2; y++)
					for (x = x1; x < x2; x++) {
						m->want[y * TW + x] = gray;
						m->rank[y * TW + x] =
							t_rank(wf);
					}
				KUNIT_ASSERT_EQ(test,
					t_submit(t, x1, y1, x2, y2, gray, wf,
						 mode, submits), 0);
				submits++;
			} else if (what < 6) {
				if (t->priv->cur_update)
					t_model_wb(test, m);
			} else if (m->running) {
				t_model_lut(test, m, prandom_u32_state(&rnd));
			}
			t_model_look(test, m);
			t_model_events(test, m);
		}

		for (i = 0; i < 2000 && !t->priv->idle; i++) {
			if (t->priv->cur_update)
				t_model_wb(test, m);
			else if (m->running)
				t_model_lut(test, m, 0);
			t_model_look(test, m);
			t_model_events(test, m);
		}
		KUNIT_ASSERT_TRUE(test, t->priv->idle);
		for (i = 0; i < submits; i++)
			KUNIT_ASSERT_EQ(test, m->seen[i], 1);
		for (p = 0; p < TW * TH; p++)
			KUNIT_ASSERT_EQ(test, m->cp[p], m->want[p]);
		total += submits;
	}
	kunit_info(test, "%d submits, %d merged, %d replaced, %d collisions, %d void\n",
		   total, m->merged, m->replaced, m->collisions, m->voids);
	/* or the test tests less than it says */
	KUNIT_EXPECT_GT(test, m->collisions, 100);
	KUNIT_EXPECT_GT(test, m->replaced, 100);
}

static struct kunit_case t_cases[] = {
	KUNIT_CASE(t_push_counts),
	KUNIT_CASE(t_push_needs_rest),
	KUNIT_CASE(t_push_by_blocks),
	KUNIT_CASE(t_one_event_when_the_lut_is_done),
	KUNIT_CASE(t_hw_buffer_waits_for_the_working_buffer),
	KUNIT_CASE(t_waiting_updates_merge),
	KUNIT_CASE(t_touching_updates_join_only_if_alike),
	KUNIT_CASE(t_waveform_combinations),
	KUNIT_CASE(t_collided_part_is_sent_again_with_its_mode),
	KUNIT_CASE(t_void_update_completes_without_its_lut),
	KUNIT_CASE(t_refused_submits_have_no_event),
	KUNIT_CASE(t_no_room_for_events),
	KUNIT_CASE(t_closed_file),
	KUNIT_CASE(t_hang_fails_everything_and_powers_down),
	KUNIT_CASE(t_failed_power_up),
	KUNIT_CASE_SLOW(t_3v3_stays_for_the_discharge),
	KUNIT_CASE_SLOW(t_suspend_waits_for_the_discharge),
	KUNIT_CASE(t_registers_come_back),
	KUNIT_CASE(t_boot_picture_is_taken_once),
	KUNIT_CASE(t_bad_boot_picture_is_refused),
	KUNIT_CASE(t_restore_over_a_boot_picture),
	KUNIT_CASE(t_power_good_lingers),
	KUNIT_CASE(t_submit_fields),
	KUNIT_CASE(t_grey_is_the_same),
	KUNIT_CASE_SLOW(t_random_updates),
	{}
};

static struct kunit_suite t_suite = {
	.name = "mxc_epdc",
	.init = t_init,
	.exit = t_exit,
	.test_cases = t_cases,
};
kunit_test_suite(t_suite);
