/* SPDX-License-Identifier: GPL-2.0 */
/* Spreadtrum VSP video decoder */
#ifndef _VSP_H_
#define _VSP_H_

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/reset.h>
#include <linux/workqueue.h>
#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>

#include "vsp_h264_regs.h"

#define VSP_NAME		"sprd-vsp"
/* The bitstream reader fetches up to 128 bytes past the end. */
#define VSP_STREAM_PAD		256
#define VSP_MAX_STREAM		SZ_1M	/* a slice's length has 20 bits */
#define VSP_MAX_HEADER_BITS	16384

struct vsp_dev {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data clks[3];
	struct reset_control *reset;
	int irq;

	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct media_device mdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex lock;		/* the video device and its queues */
	struct delayed_work watchdog;

	void *table;			/* what the hardware reads: vsp_cavlc_table */
	dma_addr_t table_dma;

	/* The picture the hardware is in the middle of, if any */
	const struct vsp_buffer *open_pic;

	/* The job that is running */
	u32 irq_raw;			/* interrupt status, written by the interrupt */
	u32 first_mb;
	u32 width_mbs;
	u32 total_mbs;
	bool cabac_slice;
	bool running;	/* a slice was started and is not known to be over */
	struct vsp_reg regs[VSP_MAX_REGS];
	u32 cabac[VSP_CABAC_WORDS];
};

struct vsp_buffer {
	struct v4l2_m2m_buffer m2m;	/* first */
	/* motion data of this picture, for the pictures that refer to it */
	void *mv;
	dma_addr_t mv_dma;
	size_t mv_size;
	u32 slices;
	bool failed;
};

struct vsp_ctx {
	struct v4l2_fh fh;
	struct vsp_dev *vsp;
	struct v4l2_ctrl_handler hdl;
	struct v4l2_pix_format src_fmt;
	struct v4l2_pix_format dst_fmt;
};

/* One slice for the hardware */
struct vsp_run {
	struct vsp_h264_job job;
	dma_addr_t stream;
	u32 size;			/* bytes, without start code */
	bool more;			/* of the picture the hardware worked on last */
};

static inline struct vsp_buffer *to_vsp_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct vsp_buffer, m2m.vb);
}

int vsp_hw_prepare(struct vsp_dev *vsp, struct vsp_run *run);
void vsp_hw_start(struct vsp_dev *vsp);
int vsp_hw_finish(struct vsp_dev *vsp);
void vsp_hw_abort(struct vsp_dev *vsp);
int vsp_hw_settle(struct vsp_dev *vsp);
irqreturn_t vsp_hw_irq(int irq, void *data);

#endif
