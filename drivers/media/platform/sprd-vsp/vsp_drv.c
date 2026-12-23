// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum VSP video decoder: a stateless H.264 decoder.
 *
 * User space parses the stream and passes every slice in a request, with the
 * parsed headers as controls.
 */
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "vsp.h"

#define VSP_MAX_SIDE		(VSP_MAX_SIDE_MBS * 16)
#define VSP_WATCHDOG_MS		200
#define VSP_AUTOSUSPEND_MS	100

static struct vsp_ctx *file_to_vsp_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct vsp_ctx, fh);
}

/* ---- Controls ---- */

static int vsp_try_ctrl(struct v4l2_ctrl *ctrl)
{
	switch (ctrl->id) {
	case V4L2_CID_STATELESS_H264_SPS:
		return vsp_h264_check_sps(ctrl->p_new.p_h264_sps);
	case V4L2_CID_STATELESS_H264_PPS:
		return ctrl->p_new.p_h264_pps->num_slice_groups_minus1 ? -EINVAL : 0;
	}
	return 0;
}

static const struct v4l2_ctrl_ops vsp_ctrl_ops = {
	.try_ctrl = vsp_try_ctrl,
};

/* An all-zero one would be monochrome and interlaced, and refused. */
static const struct v4l2_ctrl_h264_sps vsp_default_sps = {
	.chroma_format_idc = 1,
	.flags = V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY,
};

static const struct v4l2_ctrl_config vsp_ctrls[] = {
	{ .id = V4L2_CID_STATELESS_H264_SPS, .ops = &vsp_ctrl_ops,
	  .p_def.p_const = &vsp_default_sps },
	{ .id = V4L2_CID_STATELESS_H264_PPS, .ops = &vsp_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_H264_SCALING_MATRIX },
	{ .id = V4L2_CID_STATELESS_H264_PRED_WEIGHTS },
	{ .id = V4L2_CID_STATELESS_H264_SLICE_PARAMS },
	{ .id = V4L2_CID_STATELESS_H264_DECODE_PARAMS },
	{
		.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
		.max = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
		.def = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
	}, {
		.id = V4L2_CID_STATELESS_H264_START_CODE,
		.max = V4L2_STATELESS_H264_START_CODE_NONE,
		.def = V4L2_STATELESS_H264_START_CODE_NONE,
	}, {
		.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		.min = V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE,
		.max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
		.menu_skip_mask = BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
		.def = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
	},
};

static int vsp_init_ctrls(struct vsp_ctx *ctx)
{
	int i;

	v4l2_ctrl_handler_init(&ctx->hdl, ARRAY_SIZE(vsp_ctrls));
	for (i = 0; i < ARRAY_SIZE(vsp_ctrls); i++)
		v4l2_ctrl_new_custom(&ctx->hdl, &vsp_ctrls[i], NULL);
	if (ctx->hdl.error) {
		int ret = ctx->hdl.error;

		v4l2_ctrl_handler_free(&ctx->hdl);
		return ret;
	}
	ctx->fh.ctrl_handler = &ctx->hdl;
	return v4l2_ctrl_handler_setup(&ctx->hdl);
}

static const void *vsp_ctrl(struct vsp_ctx *ctx, u32 id)
{
	return v4l2_ctrl_find(&ctx->hdl, id)->p_cur.p_const;
}

/* ---- Decoding ---- */

static void vsp_job_done(struct vsp_dev *vsp, struct vsp_ctx *ctx, int error)
{
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct vsp_buffer *buf = to_vsp_buffer(&dst->vb2_buf);

	if (error)
		buf->failed = true;
	vsp->open_pic = error ? NULL : buf;
	/* One bad slice spoils the picture, also if it was not the last. */
	v4l2_m2m_buf_done_and_job_finish(vsp->m2m_dev, ctx->fh.m2m_ctx,
					 buf->failed ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	pm_runtime_put_autosuspend(vsp->dev);
}

static irqreturn_t vsp_irq_thread(int irq, void *data)
{
	struct vsp_dev *vsp = data;
	struct vsp_ctx *ctx;

	/* Not pending any more: the watchdog has taken the job. */
	if (!cancel_delayed_work(&vsp->watchdog))
		return IRQ_HANDLED;
	ctx = v4l2_m2m_get_curr_priv(vsp->m2m_dev);
	if (ctx)
		vsp_job_done(vsp, ctx, vsp_hw_finish(vsp));
	return IRQ_HANDLED;
}

static void vsp_watchdog(struct work_struct *work)
{
	struct vsp_dev *vsp = container_of(to_delayed_work(work), struct vsp_dev, watchdog);
	struct vsp_ctx *ctx;

	vsp_hw_abort(vsp);
	/* A late interrupt must not end the next job. */
	synchronize_irq(vsp->irq);
	dev_warn_ratelimited(vsp->dev, "decoding timed out\n");
	ctx = v4l2_m2m_get_curr_priv(vsp->m2m_dev);
	if (ctx)
		vsp_job_done(vsp, ctx, -ETIMEDOUT);
}

static void vsp_fill_pic(struct vsp_ctx *ctx, struct vsp_pic *pic, struct vb2_buffer *vb)
{
	struct vsp_buffer *buf = to_vsp_buffer(vb);

	pic->luma = vb2_dma_contig_plane_dma_addr(vb, 0);
	pic->chroma = pic->luma + ctx->dst_fmt.bytesperline * ctx->dst_fmt.height;
	pic->mv = buf->mv_dma;
	pic->id = vb->index;
}

/* Everything that comes from user space is checked here or in vsp_h264_build(). */
static int vsp_fill_run(struct vsp_ctx *ctx, struct vsp_run *run,
			struct vb2_v4l2_buffer *src, struct vb2_v4l2_buffer *dst)
{
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct vsp_buffer *buf = to_vsp_buffer(&dst->vb2_buf);
	struct vsp_h264_job *job = &run->job;
	int i;

	job->sps = vsp_ctrl(ctx, V4L2_CID_STATELESS_H264_SPS);
	job->pps = vsp_ctrl(ctx, V4L2_CID_STATELESS_H264_PPS);
	job->slice = vsp_ctrl(ctx, V4L2_CID_STATELESS_H264_SLICE_PARAMS);
	job->dec = vsp_ctrl(ctx, V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	job->weights = vsp_ctrl(ctx, V4L2_CID_STATELESS_H264_PRED_WEIGHTS);
	job->scaling = vsp_ctrl(ctx, V4L2_CID_STATELESS_H264_SCALING_MATRIX);
	job->table = ctx->vsp->table_dma;
	job->slice_num = buf->slices & 0x1ff;
	run->more = buf->slices && ctx->vsp->open_pic == buf;

	/* The buffers were made for one size, the hardware writes the other. */
	if ((job->sps->pic_width_in_mbs_minus1 + 1) * 16 != ctx->dst_fmt.width ||
	    (job->sps->pic_height_in_map_units_minus1 + 1) * 16 != ctx->dst_fmt.height)
		return -EINVAL;

	run->stream = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	run->size = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (run->size < 2 || run->size >= VSP_MAX_STREAM ||
	    job->slice->header_bit_size > VSP_MAX_HEADER_BITS)
		return -EINVAL;

	vsp_fill_pic(ctx, &job->cur, &dst->vb2_buf);
	for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
		struct vb2_buffer *vb;

		if (!(job->dec->dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;
		vb = vb2_find_buffer(cap, job->dec->dpb[i].reference_ts);
		if (vb)
			vsp_fill_pic(ctx, &job->ref[i], vb);
	}
	return 0;
}

static void vsp_device_run(void *priv)
{
	struct vsp_ctx *ctx = priv;
	struct vsp_dev *vsp = ctx->vsp;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct vsp_buffer *buf = to_vsp_buffer(&dst->vb2_buf);
	struct media_request *req = src->vb2_buf.req_obj.req;
	struct vsp_run run = {};
	int ret;

	if (ctx->fh.m2m_ctx->new_frame) {
		buf->slices = 0;
		buf->failed = false;
	}
	v4l2_m2m_buf_copy_metadata(src, dst);
	v4l2_ctrl_request_setup(req, &ctx->hdl);

	ret = pm_runtime_resume_and_get(vsp->dev);
	if (ret)
		pm_runtime_get_noresume(vsp->dev);	/* for the put in vsp_job_done() */
	else
		ret = vsp_fill_run(ctx, &run, src, dst);
	if (!ret)
		ret = vsp_hw_prepare(vsp, &run);
	buf->slices++;
	v4l2_ctrl_request_complete(req, &ctx->hdl);
	if (ret) {
		dev_dbg(vsp->dev, "slice refused: %d\n", ret);
		vsp_job_done(vsp, ctx, ret);
		return;
	}
	/* From here on the interrupt or the watchdog may end the job any time. */
	schedule_delayed_work(&vsp->watchdog, msecs_to_jiffies(VSP_WATCHDOG_MS));
	vsp_hw_start(vsp);
}

/* ---- Formats ---- */

static int vsp_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, VSP_NAME, sizeof(cap->driver));
	strscpy(cap->card, "SC9830 video decoder", sizeof(cap->card));
	return 0;
}

static int vsp_enum_fmt_vid_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int vsp_enum_fmt_vid_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_H264_SLICE;
	return 0;
}

static int vsp_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	if (fs->index || fs->pixel_format != V4L2_PIX_FMT_H264_SLICE)
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = 16;
	fs->stepwise.max_width = VSP_MAX_SIDE;
	fs->stepwise.step_width = 16;
	fs->stepwise.min_height = 16;
	fs->stepwise.max_height = VSP_MAX_SIDE;
	fs->stepwise.step_height = 16;
	return 0;
}

static void vsp_clamp_size(struct v4l2_pix_format *pix)
{
	pix->width = ALIGN(clamp(pix->width, 16U, VSP_MAX_SIDE), 16);
	pix->height = ALIGN(clamp(pix->height, 16U, VSP_MAX_SIDE), 16);
	/* At most as many macroblocks as 1280x720 */
	pix->height = min(pix->height, VSP_MAX_MBS / (pix->width / 16) * 16);
	pix->field = V4L2_FIELD_NONE;
}

static void vsp_fill_src_fmt(struct v4l2_pix_format *pix)
{
	vsp_clamp_size(pix);
	pix->pixelformat = V4L2_PIX_FMT_H264_SLICE;
	pix->bytesperline = 0;
	if (!pix->sizeimage)
		pix->sizeimage = pix->width * pix->height * 3 / 2;
	pix->sizeimage = clamp(pix->sizeimage, SZ_64K, VSP_MAX_STREAM);
}

/* The hardware has no stride: it writes the coded size, tightly packed. */
static void vsp_fill_dst_fmt(struct vsp_ctx *ctx, struct v4l2_pix_format *pix)
{
	*pix = ctx->src_fmt;
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->bytesperline = pix->width;
	pix->sizeimage = pix->width * pix->height * 3 / 2;
}

static int vsp_g_fmt_vid_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix = file_to_vsp_ctx(file)->dst_fmt;
	return 0;
}

static int vsp_g_fmt_vid_out(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix = file_to_vsp_ctx(file)->src_fmt;
	return 0;
}

static int vsp_try_fmt_vid_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	vsp_fill_dst_fmt(file_to_vsp_ctx(file), &f->fmt.pix);
	return 0;
}

static int vsp_try_fmt_vid_out(struct file *file, void *priv, struct v4l2_format *f)
{
	vsp_fill_src_fmt(&f->fmt.pix);
	return 0;
}

static int vsp_s_fmt_vid_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vsp_ctx *ctx = file_to_vsp_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	vsp_fill_dst_fmt(ctx, &f->fmt.pix);
	ctx->dst_fmt = f->fmt.pix;
	return 0;
}

static int vsp_s_fmt_vid_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vsp_ctx *ctx = file_to_vsp_ctx(file);

	/* This also changes the size of the pictures. */
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	vsp_fill_src_fmt(&f->fmt.pix);
	ctx->src_fmt = f->fmt.pix;
	vsp_fill_dst_fmt(ctx, &ctx->dst_fmt);
	return 0;
}

static const struct v4l2_ioctl_ops vsp_ioctl_ops = {
	.vidioc_querycap = vsp_querycap,
	.vidioc_enum_framesizes = vsp_enum_framesizes,

	.vidioc_enum_fmt_vid_cap = vsp_enum_fmt_vid_cap,
	.vidioc_g_fmt_vid_cap = vsp_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap = vsp_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap = vsp_s_fmt_vid_cap,

	.vidioc_enum_fmt_vid_out = vsp_enum_fmt_vid_out,
	.vidioc_g_fmt_vid_out = vsp_g_fmt_vid_out,
	.vidioc_try_fmt_vid_out = vsp_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out = vsp_s_fmt_vid_out,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_stateless_try_decoder_cmd,
	.vidioc_decoder_cmd = v4l2_m2m_ioctl_stateless_decoder_cmd,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- Buffers ---- */

static struct v4l2_pix_format *vsp_queue_fmt(struct vb2_queue *vq)
{
	struct vsp_ctx *ctx = vb2_get_drv_priv(vq);

	return V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->src_fmt : &ctx->dst_fmt;
}

static int vsp_queue_setup(struct vb2_queue *vq, unsigned int *nbufs, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	u32 size = vsp_queue_fmt(vq)->sizeimage;

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int vsp_buf_init(struct vb2_buffer *vb)
{
	struct vsp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vsp_buffer *buf = to_vsp_buffer(vb);

	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return 0;
	buf->mv_size = ctx->dst_fmt.width * ctx->dst_fmt.height / 256 * VSP_MV_BYTES_PER_MB;
	buf->mv = dma_alloc_attrs(ctx->vsp->dev, buf->mv_size, &buf->mv_dma,
				  GFP_KERNEL | __GFP_NOWARN, DMA_ATTR_NO_KERNEL_MAPPING);
	return buf->mv ? 0 : -ENOMEM;
}

static void vsp_buf_cleanup(struct vb2_buffer *vb)
{
	struct vsp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vsp_buffer *buf = to_vsp_buffer(vb);

	if (V4L2_TYPE_IS_CAPTURE(vb->type))
		dma_free_attrs(ctx->vsp->dev, buf->mv_size, buf->mv, buf->mv_dma,
			       DMA_ATTR_NO_KERNEL_MAPPING);
}

static int vsp_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static int vsp_buf_prepare(struct vb2_buffer *vb)
{
	u32 size = vsp_queue_fmt(vb->vb2_queue)->sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		/* What the reader fetches past the end must be harmless. */
		u32 used = vb2_get_plane_payload(vb, 0);

		if (used > vb2_plane_size(vb, 0) - VSP_STREAM_PAD)
			return -EINVAL;
		memset(vb2_plane_vaddr(vb, 0) + used, 0, VSP_STREAM_PAD);
	} else {
		vb2_set_plane_payload(vb, 0, size);
	}
	return 0;
}

static void vsp_buf_queue(struct vb2_buffer *vb)
{
	struct vsp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void vsp_buf_request_complete(struct vb2_buffer *vb)
{
	struct vsp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->hdl);
}

static void vsp_stop_streaming(struct vb2_queue *vq)
{
	struct vsp_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req, &ctx->hdl);
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops vsp_vb2_ops = {
	.queue_setup = vsp_queue_setup,
	.buf_init = vsp_buf_init,
	.buf_cleanup = vsp_buf_cleanup,
	.buf_out_validate = vsp_buf_out_validate,
	.buf_prepare = vsp_buf_prepare,
	.buf_queue = vsp_buf_queue,
	.buf_request_complete = vsp_buf_request_complete,
	.stop_streaming = vsp_stop_streaming,
};

static int vsp_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct vsp_ctx *ctx = priv;
	struct vb2_queue *vq[] = { src_vq, dst_vq };
	int i, ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->supports_requests = true;
	src_vq->requires_requests = true;
	src_vq->subsystem_flags = VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	for (i = 0; i < ARRAY_SIZE(vq); i++) {
		/*
		 * No imported buffers: a picture is still used as a reference
		 * after it has been given back, so its memory must stay.
		 */
		vq[i]->io_modes = VB2_MMAP;
		vq[i]->drv_priv = ctx;
		vq[i]->buf_struct_size = sizeof(struct vsp_buffer);
		vq[i]->ops = &vsp_vb2_ops;
		vq[i]->mem_ops = &vb2_dma_contig_memops;
		vq[i]->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		vq[i]->lock = &ctx->vsp->lock;
		vq[i]->dev = ctx->vsp->dev;
		ret = vb2_queue_init(vq[i]);
		if (ret)
			return ret;
	}
	return 0;
}

/* ---- Device ---- */

static int vsp_open(struct file *file)
{
	struct vsp_dev *vsp = video_drvdata(file);
	struct vsp_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->vsp = vsp;
	v4l2_fh_init(&ctx->fh, &vsp->vfd);
	ctx->src_fmt.colorspace = V4L2_COLORSPACE_REC709;
	vsp_fill_src_fmt(&ctx->src_fmt);
	vsp_fill_dst_fmt(ctx, &ctx->dst_fmt);

	ret = vsp_init_ctrls(ctx);
	if (ret)
		goto err_fh;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vsp->m2m_dev, ctx, vsp_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->hdl);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int vsp_release(struct file *file)
{
	struct vsp_ctx *ctx = file_to_vsp_ctx(file);
	struct vsp_dev *vsp = ctx->vsp;

	v4l2_fh_del(&ctx->fh, file);
	mutex_lock(&vsp->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&vsp->lock);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations vsp_fops = {
	.owner = THIS_MODULE,
	.open = vsp_open,
	.release = vsp_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static const struct v4l2_m2m_ops vsp_m2m_ops = {
	.device_run = vsp_device_run,
};

static int vsp_request_validate(struct media_request *req)
{
	/* One slice each; vb2 refuses a request without a buffer. */
	if (vb2_request_buffer_cnt(req) > 1)
		return -EINVAL;
	return vb2_request_validate(req);
}

static const struct media_device_ops vsp_media_ops = {
	.req_validate = vsp_request_validate,
	.req_queue = v4l2_m2m_request_queue,
};

static void vsp_release_mem(void *data)
{
	of_reserved_mem_device_release(data);
}

static int vsp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct video_device *vfd;
	struct vsp_dev *vsp;
	int ret;

	vsp = devm_kzalloc(dev, sizeof(*vsp), GFP_KERNEL);
	if (!vsp)
		return -ENOMEM;
	vsp->dev = dev;
	platform_set_drvdata(pdev, vsp);
	INIT_DELAYED_WORK(&vsp->watchdog, vsp_watchdog);
	ret = devm_mutex_init(dev, &vsp->lock);
	if (ret)
		return ret;

	vsp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vsp->base))
		return PTR_ERR(vsp->base);
	vsp->clks[0].id = "core";
	vsp->clks[1].id = "ahb";
	vsp->clks[2].id = "axi";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(vsp->clks), vsp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "no clocks\n");
	vsp->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(vsp->reset))
		return dev_err_probe(dev, PTR_ERR(vsp->reset), "no reset\n");
	vsp->irq = platform_get_irq(pdev, 0);
	if (vsp->irq < 0)
		return vsp->irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/* A pool of its own, if the device tree has one */
	ret = of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		return ret;
	if (!ret) {
		ret = devm_add_action_or_reset(dev, vsp_release_mem, dev);
		if (ret)
			return ret;
	}
	vsp->table = dmam_alloc_coherent(dev, VSP_CAVLC_TABLE_SIZE, &vsp->table_dma, GFP_KERNEL);
	if (!vsp->table)
		return -ENOMEM;
	memcpy(vsp->table, vsp_cavlc_table, VSP_CAVLC_TABLE_SIZE);

	pm_runtime_set_autosuspend_delay(dev, VSP_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, vsp->irq, vsp_hw_irq, vsp_irq_thread, 0,
					VSP_NAME, vsp);
	if (ret)
		return ret;

	ret = v4l2_device_register(dev, &vsp->v4l2_dev);
	if (ret)
		return ret;
	vsp->m2m_dev = v4l2_m2m_init(&vsp_m2m_ops);
	if (IS_ERR(vsp->m2m_dev)) {
		ret = PTR_ERR(vsp->m2m_dev);
		goto err_v4l2;
	}

	vsp->mdev.dev = dev;
	strscpy(vsp->mdev.model, VSP_NAME, sizeof(vsp->mdev.model));
	media_device_init(&vsp->mdev);
	vsp->mdev.ops = &vsp_media_ops;
	vsp->v4l2_dev.mdev = &vsp->mdev;

	vfd = &vsp->vfd;
	strscpy(vfd->name, VSP_NAME, sizeof(vfd->name));
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->fops = &vsp_fops;
	vfd->ioctl_ops = &vsp_ioctl_ops;
	vfd->release = video_device_release_empty;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	vfd->lock = &vsp->lock;
	vfd->v4l2_dev = &vsp->v4l2_dev;
	video_set_drvdata(vfd, vsp);
	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_media;
	ret = v4l2_m2m_register_media_controller(vsp->m2m_dev, vfd,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto err_video;
	ret = media_device_register(&vsp->mdev);
	if (ret)
		goto err_mc;
	return 0;

err_mc:
	v4l2_m2m_unregister_media_controller(vsp->m2m_dev);
err_video:
	video_unregister_device(vfd);
err_media:
	media_device_cleanup(&vsp->mdev);
	v4l2_m2m_release(vsp->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&vsp->v4l2_dev);
	return ret;
}

static void vsp_remove(struct platform_device *pdev)
{
	struct vsp_dev *vsp = platform_get_drvdata(pdev);

	media_device_unregister(&vsp->mdev);
	v4l2_m2m_unregister_media_controller(vsp->m2m_dev);
	video_unregister_device(&vsp->vfd);
	media_device_cleanup(&vsp->mdev);
	v4l2_m2m_release(vsp->m2m_dev);
	v4l2_device_unregister(&vsp->v4l2_dev);
	cancel_delayed_work_sync(&vsp->watchdog);
}

static int vsp_runtime_suspend(struct device *dev)
{
	struct vsp_dev *vsp = dev_get_drvdata(dev);

	if (vsp_hw_settle(vsp))
		return -EBUSY;
	clk_bulk_disable_unprepare(ARRAY_SIZE(vsp->clks), vsp->clks);
	return 0;
}

static int vsp_runtime_resume(struct device *dev)
{
	struct vsp_dev *vsp = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(ARRAY_SIZE(vsp->clks), vsp->clks);
}

static const struct dev_pm_ops vsp_pm_ops = {
	RUNTIME_PM_OPS(vsp_runtime_suspend, vsp_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id vsp_of_match[] = {
	{ .compatible = "sprd,sc9830-vsp" },
	{ }
};
MODULE_DEVICE_TABLE(of, vsp_of_match);

static struct platform_driver vsp_driver = {
	.probe = vsp_probe,
	.remove = vsp_remove,
	.driver = {
		.name = VSP_NAME,
		.of_match_table = vsp_of_match,
		.pm = pm_ptr(&vsp_pm_ops),
	},
};
module_platform_driver(vsp_driver);

MODULE_DESCRIPTION("Spreadtrum VSP stateless H.264 decoder");
MODULE_LICENSE("GPL");
