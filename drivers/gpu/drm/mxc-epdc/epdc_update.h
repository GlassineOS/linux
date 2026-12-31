/* SPDX-License-Identifier: GPL-2.0+ */
/* Copyright (C) 2020 Andreas Kemnade */
bool mxc_epdc_take_picture(struct mxc_epdc *priv, bool staging);
void mxc_epdc_redraw(struct mxc_epdc *priv);
int mxc_epdc_send_single_update(struct drm_rect *clip, int pitch, int cpp,
				void *vaddr,
                                struct mxc_epdc *priv);
int mxc_epdc_draw_mode0(struct mxc_epdc *priv);
int mxc_epdc_init_update(struct mxc_epdc *priv);
void mxc_epdc_flush_updates(struct mxc_epdc *priv);
int mxc_epdc_queue_update(struct mxc_epdc *priv, const struct drm_rect *clip,
			  int pitch, int cpp, void *vaddr, u32 waveform_mode,
			  u32 update_mode, struct drm_file *file, u64 cookie,
			  u32 flags);

enum mxc_epdc_push {
	MXC_EPDC_PUSH_NONE,
	MXC_EPDC_PUSH_ACROSS,	/* from the other end, one-sided */
	MXC_EPDC_PUSH_EVEN,	/* to the other end and back */
};

enum mxc_epdc_push mxc_epdc_push_pixel(s8 *rec, u8 value, bool balance,
				       int limit);
int mxc_epdc_max_running(struct mxc_epdc *priv);

void mxc_epdc_fini_update(struct mxc_epdc *priv);

#define MXC_EPDC_PUSH_STEPS	10

struct mxc_epdc_push_stats {
	u32 moved, white_even, black_even;
	u32 net[MXC_EPDC_PUSH_STEPS];	/* by pushes to one side; last: or more */
};

void mxc_epdc_push_stats(struct mxc_epdc *priv, size_t pixels,
			 struct mxc_epdc_push_stats *st);
