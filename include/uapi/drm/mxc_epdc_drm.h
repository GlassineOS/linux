/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * i.MX EPDC: choose how each update of the panel is driven, and learn when the
 * panel has finished it.
 *
 * The pipe is set up with KMS as usual. While it is enabled, the DRM master
 * sends updates with DRM_IOCTL_MXC_EPDC_SUBMIT instead of page flips or dirty
 * rectangles. Those keep working; their updates are AUTO and partial, and the
 * rules below apply to them too. A commit without damage clips redraws the
 * whole panel.
 *
 * Merging and replacing
 *
 * An update which has not been started yet is "waiting". So is the part of a
 * started one which hit an area still being driven, and has to be sent again.
 *
 *  - The panel always ends up with the newest content. A new update takes
 *    every waiting update it overlaps into itself; they become one update of
 *    the rectangle around them, at the age of the oldest.
 *  - Waiting updates which only share an edge or a corner are sent as one if
 *    they ask for the same waveform and update mode, unless the rectangle
 *    around them would reach one which asks for something else.
 *  - The combined update is full if any of its parts is. The rectangle around
 *    them is then driven full.
 *  - Its waveform mode is, in this order: the common one, if all parts ask for
 *    the same; GC16, if one asks for GC16; AUTO, if one asks for AUTO; GC4 for
 *    DU with GC4; GC16 for any other mixture, including modes which only have
 *    a number.
 *
 * So a full request stays full, and an explicit mode is only left for one
 * which can show at least the same, or for AUTO, which picks by the content.
 * The event tells what was used.
 *
 * Content and modes
 *
 * The rectangle is copied during the ioctl; the buffer may be reused when it
 * returns. Nothing waits for fences: finish drawing first. A mode which drives
 * only some grey levels (DU: black and white) must only be given such content.
 * The controller records the content as shown, and a later partial update
 * skips pixels which did not change since.
 *
 * INIT cannot be submitted: it clears the panel whatever the content is, while
 * the controller would record the content as shown. The driver runs it when
 * the pipe is enabled, unless the boot loader handed over what it drew: that
 * picture stays until the framebuffer's, which is drawn over it.
 *
 * Pushing and balancing
 *
 * A fast mode (DU, or a numbered black and white mode) stops short of full
 * black and white, and a pixel which is white already is not driven again, so
 * what moved leaves a shadow. Two flags of a submit drive such pixels once
 * more, as far as the controller knows from the other end, so that they get
 * the mode's whole drive. That drive is one-sided, outside what the waveform
 * balances, so the driver counts it per pixel:
 *
 *  - DRM_MXC_EPDC_SUBMIT_PUSH: the pixels of the rectangle which a partial
 *    update other than GC16 changed since they were last pushed or driven
 *    fully, and which are black or white now (what this submit changes is
 *    not pushed: its own waveform drives that). A pixel gets at most a fixed
 *    number more pushes to one side than to the other (module parameter
 *    push_limit); past that it is driven to the other end and back instead,
 *    which is next to even and clears it as well, but can be seen.
 *  - DRM_MXC_EPDC_SUBMIT_BALANCE: every black or white pixel of the rectangle
 *    which was pushed more often to the other side than to the one it shows.
 *    One step each; nothing changes its colour. Shown black and then white,
 *    with a balancing submit after each, the whole panel is paid back.
 *
 * The driver only counts; when to push and when to balance is the program's
 * choice. The counts are lost when the pipe is disabled.
 *
 * Such a submit changes what the controller believes, which is possible only
 * at rest: it fails with EBUSY unless nothing runs or waits. It exists from
 * interface version 2, and fails with EOPNOTSUPP where the controller's buffer
 * format does not allow it.
 *
 * Completion
 *
 * Every submit which returns 0 yields exactly one DRM_MXC_EPDC_EVENT_UPDATE_DONE
 * event on the file, readable with poll() and read(). A submit which returns an
 * error yields none. If the file is closed, its updates still run and their
 * events are dropped. Events must be read: each file has room for a limited
 * number of unread ones (and shares it with page flip events).
 */
#ifndef _UAPI_MXC_EPDC_DRM_H_
#define _UAPI_MXC_EPDC_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* raised when something is added which a program has to know about */
#define DRM_MXC_EPDC_INTERFACE_VERSION	2

#define DRM_MXC_EPDC_QUERY		0x00
#define DRM_MXC_EPDC_SUBMIT		0x01

#define DRM_IOCTL_MXC_EPDC_QUERY \
	DRM_IOR(DRM_COMMAND_BASE + DRM_MXC_EPDC_QUERY, \
		struct drm_mxc_epdc_query)
#define DRM_IOCTL_MXC_EPDC_SUBMIT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_MXC_EPDC_SUBMIT, \
		struct drm_mxc_epdc_submit)

/* drm_mxc_epdc_submit.waveform_mode: the controller picks by the content */
#define DRM_MXC_EPDC_WAVEFORM_AUTO	257

/* drm_mxc_epdc_submit.update_mode */
#define DRM_MXC_EPDC_UPDATE_PARTIAL	0	/* drive the pixels which changed */
#define DRM_MXC_EPDC_UPDATE_FULL	1	/* drive every pixel */

/* drm_mxc_epdc_submit.flags: not both */
#define DRM_MXC_EPDC_SUBMIT_PUSH	(1 << 0)
#define DRM_MXC_EPDC_SUBMIT_BALANCE	(1 << 1)

/**
 * struct drm_mxc_epdc_query - what the controller and the waveform can do
 * @version: DRM_MXC_EPDC_INTERFACE_VERSION of the driver
 * @width: panel width in pixels
 * @height: panel height in pixels
 * @max_running: updates the controller can drive at the same time
 * @max_pending: submits which may be without their event at the same time
 * @num_waveform_modes: modes in the loaded waveform file; any mode number
 *	below this one, except @waveform_init, may be submitted
 * @waveform_init: mode number the driver uses for INIT
 * @waveform_du: ... for DU
 * @waveform_gc4: ... for GC4
 * @waveform_gc8: ... for GC8
 * @waveform_gc16: ... for GC16
 * @waveform_gc32: ... for GC32
 * @temperature_index: range of the waveform file for the temperature now
 * @reserved: zero
 */
struct drm_mxc_epdc_query {
	__u32 version;
	__u32 width;
	__u32 height;
	__u32 max_running;
	__u32 max_pending;
	__u32 num_waveform_modes;
	__u32 waveform_init;
	__u32 waveform_du;
	__u32 waveform_gc4;
	__u32 waveform_gc8;
	__u32 waveform_gc16;
	__u32 waveform_gc32;
	__u32 temperature_index;
	__u32 reserved[3];
};

/**
 * struct drm_mxc_epdc_submit - one update of the panel
 * @cookie: returned in the event
 * @fb_id: framebuffer with the content, linear: XRGB8888, pitch and offset
 *	multiples of 4, or R8, taken as grey and faster (a driver without it
 *	refuses to add such a framebuffer); a pixel of the buffer is the pixel
 *	of the panel at the same coordinates
 * @x: left edge of the rectangle, which must lie inside the panel and the buffer
 * @y: top edge
 * @width: not zero
 * @height: not zero
 * @waveform_mode: a mode number, or DRM_MXC_EPDC_WAVEFORM_AUTO
 * @update_mode: DRM_MXC_EPDC_UPDATE_PARTIAL or DRM_MXC_EPDC_UPDATE_FULL
 * @flags: 0, DRM_MXC_EPDC_SUBMIT_PUSH or DRM_MXC_EPDC_SUBMIT_BALANCE
 * @reserved: zero
 *
 * Errors: EINVAL for a bad field, ENOENT for an unknown framebuffer, EACCES
 * without being master, ENODEV while the pipe is disabled or suspended, EBUSY
 * with max_pending updates outstanding, no room for another event (read the
 * events), or a flag while anything runs or waits, EOPNOTSUPP for a flag the
 * controller cannot do, EIO after the controller failed (disable and enable the pipe to try
 * again), ENOMEM.
 */
struct drm_mxc_epdc_submit {
	__u64 cookie;
	__u32 fb_id;
	__u32 x;
	__u32 y;
	__u32 width;
	__u32 height;
	__u32 waveform_mode;
	__u32 update_mode;
	__u32 flags;
	__u32 reserved[2];
};

/* drm_event.type */
#define DRM_MXC_EPDC_EVENT_UPDATE_DONE	0x80000000

/* drm_mxc_epdc_event_done.flags */
/* sent as one hardware update with others */
#define DRM_MXC_EPDC_DONE_MERGED	(1 << 0)
/*
 * A newer submit or commit covered the whole rectangle before all of it had
 * been started. The event comes when the panel shows the newer content. It
 * can be set together with MERGED.
 */
#define DRM_MXC_EPDC_DONE_REPLACED	(1 << 1)
/* it was driven full, as asked or because of a merge */
#define DRM_MXC_EPDC_DONE_FULL		(1 << 2)

/**
 * struct drm_mxc_epdc_event_done - the panel has finished an update
 * @base: type DRM_MXC_EPDC_EVENT_UPDATE_DONE
 * @cookie: from the submit
 * @timestamp_ns: CLOCK_MONOTONIC when the driver saw the update finished
 * @status: 0, or a negative error number: the panel may not show the content.
 *	-ETIMEDOUT: the controller or a supply did not answer. Other values are
 *	passed on from the supplies.
 * @flags: DRM_MXC_EPDC_DONE_*
 * @waveform_mode: the mode last used to drive it (the requested one if it never
 *	got that far)
 * @reserved: zero
 */
struct drm_mxc_epdc_event_done {
	struct drm_event base;
	__u64 cookie;
	__u64 timestamp_ns;
	__s32 status;
	__u32 flags;
	__u32 waveform_mode;
	__u32 reserved;
};

#if defined(__cplusplus)
}
#endif

#endif /* _UAPI_MXC_EPDC_DRM_H_ */
