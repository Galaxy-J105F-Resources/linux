/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Spreadtrum VSP, H.264: from V4L2 controls to register values.
 *
 * Pure code without I/O. It also builds on a PC, where tools compare it with
 * recorded register writes.
 */
#ifndef _VSP_H264_REGS_H_
#define _VSP_H264_REGS_H_

#ifdef __KERNEL__
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <media/v4l2-ctrls.h>
#else
#include "vsp_host.h"
#endif

#define VSP_PIC_SIZE		0x1024
#define VSP_SLICE_INFO		0x103c
#define VSP_NAL_LEN		0x1040
#define VSP_FIRST_MB		0x1044
#define VSP_PIC_FLAGS		0x1048
#define VSP_REF_INFO		0x104c
#define VSP_CUR_POC		0x1050
#define VSP_REF_ID(l)		(0x1068 + 12 * (l))
#define VSP_REF_POC(l, i)	(0x1200 + 0x40 * (l) + 4 * (i))
#define VSP_REF_NOT_SHORT	0x1280	/* long-term or unused; list 1 << 16 */
#define VSP_WEIGHT_DENOM	0x1284
#define VSP_WEIGHT(l, i)	(0x1288 + 0x80 * (l) + 8 * (i))
#define VSP_SCALING_4X4(i)	(0x1400 + 0x10 * (i) + ((i) >= 3 ? 0x10 : 0))
#define VSP_SCALING_8X8(i)	(0x1480 + 0x80 * (i))
#define VSP_CUR_LUMA		0x1800
#define VSP_CUR_CHROMA		0x1804
#define VSP_CUR_MV		0x1808
#define VSP_CAVLC_TABLE		0x180c
#define VSP_REF_LUMA(l, i)	(0x1880 + 0x40 * (l) + 4 * (i))
#define VSP_REF_CHROMA(l, i)	(0x1900 + 0x40 * (l) + 4 * (i))
#define VSP_REF_MV(l, i)	(0x1980 + 0x40 * (l) + 4 * (i))

#define VSP_MAX_REFS		16	/* per list */
#define VSP_MAX_MBS		3600	/* 1280x720 */
#define VSP_MAX_SIDE_MBS	80
#define VSP_MV_BYTES_PER_MB	80
#define VSP_MAX_REGS		320

/*
 * Bus addresses, all multiples of 8. @id must stay the same for as long as the
 * picture exists: the hardware keeps it in the motion data.
 */
struct vsp_pic {
	u32 luma;
	u32 chroma;
	u32 mv;
	u8 id;
};

struct vsp_h264_job {
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	const struct v4l2_ctrl_h264_slice_params *slice;
	const struct v4l2_ctrl_h264_decode_params *dec;
	const struct v4l2_ctrl_h264_pred_weights *weights;
	const struct v4l2_ctrl_h264_scaling_matrix *scaling;
	struct vsp_pic cur;
	struct vsp_pic ref[V4L2_H264_NUM_DPB_ENTRIES];	/* luma 0: no picture */
	u32 nal_size;		/* without emulation prevention bytes */
	u32 slice_num;		/* counts up within a picture */
	u32 table;		/* bus address of the CAVLC table */
};

struct vsp_reg {
	u16 off;
	u32 val;
};

#define VSP_CABAC_TABLE		0x1a00
#define VSP_CABAC_WORDS		308
#define VSP_CAVLC_TABLE_SIZE	276

extern const u8 vsp_cavlc_table[VSP_CAVLC_TABLE_SIZE];
void vsp_h264_cabac_init(u32 *ctx, unsigned int table, int qp);

int vsp_h264_check_sps(const struct v4l2_ctrl_h264_sps *sps);
int vsp_h264_build(const struct vsp_h264_job *job, struct vsp_reg *out);

#endif
