// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum VSP, H.264: from V4L2 controls to register values.
 *
 * There is no public manual. The fields were worked out from register writes
 * recorded while decoding known streams.
 */
#include "vsp_h264_regs.h"

#define NO_REF_ID	0x3f

struct vsp_list {
	struct vsp_reg *reg;
	int n;
};

static void put(struct vsp_list *l, u32 off, u32 val)
{
	l->reg[l->n].off = off;
	l->reg[l->n].val = val;
	l->n++;
}

/* What the hardware is known to decode. Anything else must be refused. */
int vsp_h264_check_sps(const struct v4l2_ctrl_h264_sps *sps)
{
	u32 w = sps->pic_width_in_mbs_minus1 + 1;
	u32 h = sps->pic_height_in_map_units_minus1 + 1;

	if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ||
	    sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE ||
	    sps->chroma_format_idc != 1 ||
	    sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8)
		return -EINVAL;
	if (w > VSP_MAX_SIDE_MBS || h > VSP_MAX_SIDE_MBS || w * h > VSP_MAX_MBS)
		return -EINVAL;
	return 0;
}

static bool pic_ok(const struct vsp_pic *p)
{
	return p->luma && p->chroma && p->mv && p->id < NO_REF_ID &&
	       !((p->luma | p->chroma | p->mv) & 7);
}

static s32 frame_poc(s32 top, s32 bottom)
{
	return top < bottom ? top : bottom;
}

/* Reference numbers, 6 bits each, 5 to a word; number 15 sits in the top bits */
static void put_ref_ids(struct vsp_list *out, int list, const u8 *id)
{
	int w, i;

	for (w = 0; w < 3; w++) {
		u32 val = (u32)(id[15] >> (2 * w) & 3) << 30;

		for (i = 0; i < 5; i++)
			val |= (u32)id[5 * w + i] << (6 * i);
		put(out, VSP_REF_ID(list) + 4 * w, val);
	}
}

static const struct vsp_pic *ref_pic(const struct vsp_h264_job *job,
				     const struct v4l2_h264_reference *ref)
{
	if (ref->index >= V4L2_H264_NUM_DPB_ENTRIES ||
	    !(job->dec->dpb[ref->index].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE) ||
	    !pic_ok(&job->ref[ref->index]))
		return NULL;
	return &job->ref[ref->index];
}

static int put_refs(const struct vsp_h264_job *job, struct vsp_list *out,
		    int list, int active, u8 ids[2][VSP_MAX_REFS],
		    u32 *short_term)
{
	const struct v4l2_h264_reference *refs = list ?
		job->slice->ref_pic_list1 : job->slice->ref_pic_list0;
	const struct vsp_pic *spare = NULL;
	u8 *id = ids[list];
	int i;

	/*
	 * Some may be missing: lost, or never there, as streams may leave gaps in
	 * their frame numbers. A good stream does not use those, but lists them.
	 */
	for (i = 0; i < active && !spare; i++)
		spare = ref_pic(job, &refs[i]);
	if (active && !spare)
		return -EINVAL;

	for (i = 0; i < VSP_MAX_REFS; i++) {
		/* unused entries point at something harmless */
		const struct vsp_pic *p = &job->cur;
		s32 poc = 0;

		id[i] = NO_REF_ID;
		if (i < active) {
			const struct v4l2_h264_dpb_entry *e;

			p = ref_pic(job, &refs[i]);
			if (!p) {
				p = spare;
				goto put;
			}
			e = &job->dec->dpb[refs[i].index];
			id[i] = p->id;
			if (!(e->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM))
				*short_term |= BIT(i + 16 * list);
			poc = frame_poc(e->top_field_order_cnt, e->bottom_field_order_cnt);
		}
put:
		put(out, VSP_REF_POC(list, i), poc);
		put(out, VSP_REF_LUMA(list, i), p->luma >> 3);
		put(out, VSP_REF_CHROMA(list, i), p->chroma >> 3);
		put(out, VSP_REF_MV(list, i), p->mv >> 3);
	}
	return 0;
}

/* List 0 also names the pictures that only list 1 uses, after its own */
static void add_list1_ids(u8 ids[2][VSP_MAX_REFS], const int active[2])
{
	int n = active[0], i, k;

	for (i = 0; i < active[1]; i++) {
		for (k = 0; k < n && ids[0][k] != ids[1][i]; k++)
			;
		if (k == n && n < VSP_MAX_REFS)
			ids[0][n++] = ids[1][i];
	}
}

static void put_weights(const struct vsp_h264_job *job, struct vsp_list *out,
			int list, int active)
{
	const struct v4l2_h264_weight_factors *f = &job->weights->weight_factors[list];
	int i;

	for (i = 0; i < active; i++) {
		put(out, VSP_WEIGHT(list, i),
		    (f->luma_weight[i] & 0x1ff) |
		    (f->chroma_weight[i][0] & 0x1ff) << 9 |
		    (f->chroma_weight[i][1] & 0x1ff) << 18);
		put(out, VSP_WEIGHT(list, i) + 4,
		    (f->luma_offset[i] & 0xff) |
		    (f->chroma_offset[i][0] & 0xff) << 8 |
		    (u32)f->chroma_offset[i][1] << 16);
	}
}

/* NULL: flat */
static void put_scaling_list(struct vsp_list *out, u32 off, const u8 *list, int n)
{
	int i;

	for (i = 0; i < n; i += 4)
		put(out, off + i, list ? list[i] | list[i + 1] << 8 |
		    list[i + 2] << 16 | (u32)list[i + 3] << 24 : 0);
}

static void put_scaling(const struct vsp_h264_job *job, struct vsp_list *out)
{
	const struct v4l2_ctrl_h264_scaling_matrix *m = NULL;
	int i;

	/* V4L2 has intra before inter, the hardware the other way round */
	if (job->pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT)
		m = job->scaling;
	for (i = 0; i < 6; i++)
		put_scaling_list(out, VSP_SCALING_4X4(i),
				 m ? m->scaling_list_4x4[(i + 3) % 6] : NULL, 16);
	for (i = 0; i < 2; i++)
		put_scaling_list(out, VSP_SCALING_8X8(i),
				 m ? m->scaling_list_8x8[1 - i] : NULL, 64);
}

/*
 * Fill @out (VSP_MAX_REGS entries) with everything one slice needs, except the
 * CABAC contexts and the start sequence. Returns the number of entries, or
 * -EINVAL if the slice must not be given to the hardware: it has no memory
 * protection, so every address is checked here.
 */
int vsp_h264_build(const struct vsp_h264_job *job, struct vsp_reg *out)
{
	const struct v4l2_ctrl_h264_sps *sps = job->sps;
	const struct v4l2_ctrl_h264_pps *pps = job->pps;
	const struct v4l2_ctrl_h264_slice_params *sl = job->slice;
	struct vsp_list l = { .reg = out };
	u32 w = sps->pic_width_in_mbs_minus1 + 1;
	u32 h = sps->pic_height_in_map_units_minus1 + 1;
	bool p_slice = sl->slice_type == V4L2_H264_SLICE_TYPE_P;
	bool b_slice = sl->slice_type == V4L2_H264_SLICE_TYPE_B;
	bool explicit_weights, weighted;
	int qp = 26 + pps->pic_init_qp_minus26 + sl->slice_qp_delta;
	int active[2] = { 0, 0 };
	u8 ids[2][VSP_MAX_REFS];
	int i, ret;
	u32 denom = 0, short_term = 0;

	if (vsp_h264_check_sps(sps) || pps->num_slice_groups_minus1 ||
	    job->dec->flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC)
		return -EINVAL;
	if (!p_slice && !b_slice && sl->slice_type != V4L2_H264_SLICE_TYPE_I)
		return -EINVAL;
	if (sl->first_mb_in_slice >= w * h || qp < 0 || qp > 51 ||
	    sl->disable_deblocking_filter_idc > 2 || job->slice_num > 0x1ff ||
	    !job->nal_size || job->nal_size > 0xfffff)
		return -EINVAL;
	if (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT && !job->scaling)
		return -EINVAL;
	if (!pic_ok(&job->cur) || !job->table || job->table & 7)
		return -EINVAL;

	if (p_slice || b_slice)
		active[0] = sl->num_ref_idx_l0_active_minus1 + 1;
	if (b_slice)
		active[1] = sl->num_ref_idx_l1_active_minus1 + 1;
	if (active[0] > VSP_MAX_REFS || active[1] > VSP_MAX_REFS)
		return -EINVAL;

	explicit_weights = V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, sl);
	weighted = explicit_weights || (b_slice && pps->weighted_bipred_idc == 2);
	if (explicit_weights) {
		if (!job->weights || job->weights->luma_log2_weight_denom > 7 ||
		    job->weights->chroma_log2_weight_denom > 7)
			return -EINVAL;
		denom = job->weights->luma_log2_weight_denom |
			job->weights->chroma_log2_weight_denom << 8;
	} else if (weighted) {
		denom = 5 | 5 << 8;
	}

	put(&l, VSP_PIC_SIZE, h << 8 | w);
	put(&l, VSP_SLICE_INFO, BIT(31) | qp << 25 | job->slice_num << 16 |
	    w * h << 3 | (p_slice ? 1 : b_slice ? 2 : 0));
	put(&l, VSP_NAL_LEN, job->nal_size);
	put(&l, VSP_FIRST_MB, (sps->profile_idc != 66 ? BIT(31) : 0) |
	    (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT ? BIT(29) : 0) |
	    sl->first_mb_in_slice << 16 |
	    sl->first_mb_in_slice / w << 8 | sl->first_mb_in_slice % w);
	put(&l, VSP_PIC_FLAGS,
	    (sl->slice_alpha_c0_offset_div2 * 2 & 0x1f) |
	    (sl->slice_beta_offset_div2 * 2 & 0x1f) << 5 |
	    (pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED ? BIT(10) : 0) |
	    (b_slice && sl->flags & V4L2_H264_SLICE_FLAG_DIRECT_SPATIAL_MV_PRED ? BIT(11) : 0) |
	    (sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE ? BIT(12) : 0) |
	    (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE ? BIT(13) : 0) |
	    (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE ? BIT(14) : 0) |
	    (weighted ? BIT(15) : 0) |
	    (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED ? BIT(16) : 0) |
	    pps->weighted_bipred_idc << 17 |
	    sl->disable_deblocking_filter_idc << 19);
	put(&l, VSP_REF_INFO,
	    (pps->chroma_qp_index_offset & 0x1f) |
	    (pps->second_chroma_qp_index_offset & 0x1f) << 5 |
	    ((active[0] - 1) & 0x1f) << 10 | ((active[1] - 1) & 0x1f) << 15 |
	    active[0] << 20 | active[1] << 25);
	put(&l, VSP_CUR_POC, frame_poc(job->dec->top_field_order_cnt,
				       job->dec->bottom_field_order_cnt));
	put(&l, VSP_WEIGHT_DENOM, denom);

	put(&l, VSP_CUR_LUMA, job->cur.luma >> 3);
	put(&l, VSP_CUR_CHROMA, job->cur.chroma >> 3);
	put(&l, VSP_CUR_MV, job->cur.mv >> 3);
	put(&l, VSP_CAVLC_TABLE, job->table >> 3);
	for (i = 0; i < 2; i++) {
		ret = put_refs(job, &l, i, active[i], ids, &short_term);
		if (ret)
			return ret;
		if (explicit_weights)
			put_weights(job, &l, i, active[i]);
	}
	put(&l, VSP_REF_NOT_SHORT, ~short_term);
	add_list1_ids(ids, active);
	put_ref_ids(&l, 0, ids[0]);
	put_ref_ids(&l, 1, ids[1]);
	put_scaling(job, &l);
	return l.n;
}
