// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum VSP: running one H.264 slice.
 *
 * There is no public manual. What the registers do was worked out by watching
 * which values lead to which result.
 */
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>

#include "vsp.h"

#define VSP_GLB_CTRL		0x0000
#define VSP_GLB_STATUS		0x0004
#define VSP_GLB_BUSY		GENMASK(1, 0)
#define VSP_ARM_INT_MASK	0x0014
#define VSP_ARM_INT_CLR		0x0018
#define VSP_ARM_INT		BIT(2)

#define VSP_INT_MASK		0x1004
#define VSP_INT_CLR		0x1008
#define VSP_INT_RAW		0x100c
#define VSP_INT_ALL		0xfff
#define VSP_INT_OVERFLOW	BIT(0)
#define VSP_INT_DONE		BIT(2)		/* also comes after an error */
#define VSP_INT_ERROR		BIT(4)
#define VSP_INT_TIMEOUT		BIT(5)
#define VSP_AXI_CTRL		0x1010
#define VSP_AXI_ORDER		0x30828		/* byte orders: NV12, big endian stream */
#define VSP_BUS_STATUS		0x101c
#define VSP_BUS_BUSY		GENMASK(2, 1)
#define VSP_MODE		0x1020
#define VSP_MODE_H264		0x4
#define VSP_MODE_CABAC		BIT(6)
#define VSP_RUN			0x1028
#define VSP_START		0x1030
#define VSP_START_CABAC		0xa
#define VSP_START_CAVLC		0xb
#define VSP_LOAD_TABLE		0x1034
#define VSP_LOAD_CAVLC		0x45		/* 276 / 4 */
#define VSP_STREAM_ADDR(i)	(0x1060 + 4 * (i))
#define VSP_LAST_MB		0x1100

/* Bitstream unit */
#define VSP_BSM_SIZE		0x8000
#define VSP_BSM_GO		BIT(31)
#define VSP_BSM_CTRL		0x8004
#define VSP_BSM_READ		(2U << 30)
#define VSP_BSM_SCAN		(3U << 30)
#define VSP_BSM_OP		0x8008
#define VSP_BSM_RESET		0x6
#define VSP_BSM_SKIP(n)		((u32)(n) << 24 | 1)
#define VSP_BSM_STATUS		0x8018
#define VSP_BSM_BUSY		BIT(27)
#define VSP_BSM_SCAN_STATUS	0x801c
#define VSP_BSM_SCAN_DONE	BIT(2)
#define VSP_BSM_READY		0x8020
#define VSP_BSM_NAL_SIZE	0x8038		/* without emulation prevention */

#define VSP_POLL_US		2
#define VSP_POLL_TIMEOUT_US	20000
#define VSP_QUIET_US		1000
#define VSP_QUIET_TIMEOUT_US	50000

static void vsp_write(struct vsp_dev *vsp, u32 off, u32 val)
{
	writel_relaxed(val, vsp->base + off);
}

static u32 vsp_read(struct vsp_dev *vsp, u32 off)
{
	return readl_relaxed(vsp->base + off);
}

static int vsp_wait(struct vsp_dev *vsp, u32 off, u32 mask, u32 want)
{
	u32 val;

	return readl_relaxed_poll_timeout(vsp->base + off, val, (val & mask) == want,
					  VSP_POLL_US, VSP_POLL_TIMEOUT_US);
}

/*
 * A slice that runs out of data does not stop the hardware: it goes on with the
 * picture for some milliseconds, reading and writing memory, and mostly does not
 * say when that is over. The bus looks idle now and then meanwhile (pauses of up
 * to 48 us were seen), so wait until nothing has moved for much longer than that.
 */
static int vsp_wait_quiet(struct vsp_dev *vsp)
{
	ktime_t start = ktime_get(), moved = start, now;
	u32 last = vsp_read(vsp, VSP_LAST_MB), mb;

	while (vsp->running) {
		usleep_range(VSP_POLL_US, 2 * VSP_POLL_US);
		now = ktime_get();	/* first: a delay after it does no harm */
		mb = vsp_read(vsp, VSP_LAST_MB);
		if (mb != last || vsp_read(vsp, VSP_BUS_STATUS) & VSP_BUS_BUSY) {
			last = mb;
			moved = now;
		} else if (ktime_us_delta(now, moved) >= VSP_QUIET_US) {
			vsp->running = false;
		}
		if (vsp->running && ktime_us_delta(now, start) >= VSP_QUIET_TIMEOUT_US)
			return -ETIMEDOUT;
	}
	return 0;
}

/*
 * Wait until the hardware leaves the memory alone. To reset it or to stop its
 * clock before that, as after a damaged slice, can stop the whole chip.
 */
int vsp_hw_settle(struct vsp_dev *vsp)
{
	int ret = vsp_wait_quiet(vsp);

	if (ret)
		goto out;
	/* First: the end of a slice may still be on its way to memory. */
	ret = vsp_wait(vsp, VSP_BUS_STATUS, VSP_BUS_BUSY, 0);
	vsp_write(vsp, VSP_RUN, 0);
	if (!ret)
		ret = vsp_wait(vsp, VSP_BSM_STATUS, VSP_BSM_BUSY, 0);
	if (!ret)
		ret = vsp_wait(vsp, VSP_GLB_STATUS, VSP_GLB_BUSY, 0);
out:
	if (ret)
		dev_warn_ratelimited(vsp->dev, "does not settle: bus %#x, stream %#x, global %#x\n",
				     vsp_read(vsp, VSP_BUS_STATUS), vsp_read(vsp, VSP_BSM_STATUS),
				     vsp_read(vsp, VSP_GLB_STATUS));
	return ret;
}

/* Point the bitstream unit at a slice, to scan it or to read it */
static int vsp_open_stream(struct vsp_dev *vsp, struct vsp_run *run, u32 mode, u32 size)
{
	int ret = vsp_wait(vsp, VSP_BSM_STATUS, VSP_BSM_BUSY, 0);

	if (ret)
		return ret;
	vsp_write(vsp, VSP_STREAM_ADDR(0), run->stream >> 3);
	vsp_write(vsp, VSP_STREAM_ADDR(1), run->stream >> 3);
	vsp_write(vsp, VSP_BSM_OP, VSP_BSM_RESET);
	vsp_write(vsp, VSP_BSM_CTRL, mode);
	vsp_write(vsp, VSP_BSM_SIZE, VSP_BSM_GO | size);
	return 0;
}

/* Have the hardware count the slice's bytes, then read up to its data */
static int vsp_load_stream(struct vsp_dev *vsp, struct vsp_run *run)
{
	u32 left = run->job.slice->header_bit_size;
	int ret;

	ret = vsp_open_stream(vsp, run, VSP_BSM_SCAN, run->size);
	if (!ret)
		ret = vsp_wait(vsp, VSP_BSM_SCAN_STATUS, VSP_BSM_SCAN_DONE, VSP_BSM_SCAN_DONE);
	if (ret)
		return ret;
	run->job.nal_size = vsp_read(vsp, VSP_BSM_NAL_SIZE);
	if (run->job.nal_size > run->size || left > run->job.nal_size * 8)
		return -EINVAL;
	ret = vsp_wait(vsp, VSP_BSM_STATUS, VSP_BSM_BUSY, 0);
	if (ret)
		return ret;
	vsp_write(vsp, VSP_BSM_CTRL, 0);

	ret = vsp_open_stream(vsp, run, VSP_BSM_READ, (run->size & ~3) + 128);
	while (!ret) {
		u32 n = min(left, 32);

		ret = vsp_wait(vsp, VSP_BSM_READY, BIT(0), BIT(0));
		if (ret || !n)
			break;
		vsp_write(vsp, VSP_BSM_OP, VSP_BSM_SKIP(n));
		left -= n;
	}
	return ret;
}

/*
 * Set the hardware up for a slice, or refuse it. All registers are written anew
 * each time, so slices of different videos may take turns.
 */
int vsp_hw_prepare(struct vsp_dev *vsp, struct vsp_run *run)
{
	const struct v4l2_ctrl_h264_slice_params *sl = run->job.slice;
	const struct v4l2_ctrl_h264_pps *pps = run->job.pps;
	const struct v4l2_ctrl_h264_sps *sps = run->job.sps;
	bool cabac = pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;
	int ret, i, n;

	ret = vsp_hw_settle(vsp);
	if (ret)
		return ret;
	/*
	 * Not within a picture: a slice that starts in the middle of a row needs
	 * what the hardware remembers of the block to the left, to smooth the edge.
	 */
	if (!run->more) {
		reset_control_reset(vsp->reset);
		udelay(10);
	}
	vsp_write(vsp, VSP_GLB_CTRL, 0);
	ret = vsp_wait(vsp, VSP_GLB_STATUS, VSP_GLB_BUSY, 0);
	if (ret)
		return ret;
	vsp_write(vsp, VSP_ARM_INT_MASK, 0);
	vsp_write(vsp, VSP_AXI_CTRL, VSP_AXI_ORDER);
	vsp_write(vsp, VSP_RUN, 0);
	vsp_write(vsp, VSP_MODE, VSP_MODE_H264);

	ret = vsp_load_stream(vsp, run);
	if (ret)
		return ret;

	n = vsp_h264_build(&run->job, vsp->regs);
	if (n < 0)
		return n;
	for (i = 0; i < n; i++)
		vsp_write(vsp, vsp->regs[i].off, vsp->regs[i].val);
	vsp_write(vsp, VSP_LOAD_TABLE, VSP_LOAD_CAVLC);
	if (cabac) {
		vsp_h264_cabac_init(vsp->cabac,
				    sl->slice_type == V4L2_H264_SLICE_TYPE_I ? 3 : sl->cabac_init_idc,
				    26 + pps->pic_init_qp_minus26 + sl->slice_qp_delta);
		vsp_write(vsp, VSP_MODE, VSP_MODE_H264 | VSP_MODE_CABAC);
		for (i = 0; i < VSP_CABAC_WORDS; i++)
			vsp_write(vsp, VSP_CABAC_TABLE + 4 * i, vsp->cabac[i]);
	}

	vsp->width_mbs = sps->pic_width_in_mbs_minus1 + 1;
	vsp->total_mbs = vsp->width_mbs * (sps->pic_height_in_map_units_minus1 + 1);
	vsp->first_mb = sl->first_mb_in_slice;
	vsp->cabac_slice = cabac;
	return 0;
}

/* Start what has been prepared. The interrupt follows, unless the hardware hangs. */
void vsp_hw_start(struct vsp_dev *vsp)
{
	WRITE_ONCE(vsp->irq_raw, 0);
	vsp->running = true;
	vsp_write(vsp, VSP_INT_CLR, VSP_INT_ALL);
	vsp_write(vsp, VSP_ARM_INT_CLR, VSP_ARM_INT);
	vsp_write(vsp, VSP_ARM_INT_MASK, VSP_ARM_INT);
	vsp_write(vsp, VSP_INT_MASK, VSP_INT_OVERFLOW | VSP_INT_DONE | VSP_INT_TIMEOUT);
	vsp_write(vsp, VSP_RUN, 1);
	/* The slice and the tables must be in memory before the hardware looks. */
	writel(vsp->cabac_slice ? VSP_START_CABAC : VSP_START_CAVLC, vsp->base + VSP_START);
}

irqreturn_t vsp_hw_irq(int irq, void *data)
{
	struct vsp_dev *vsp = data;
	u32 raw = readl(vsp->base + VSP_INT_RAW);

	vsp_write(vsp, VSP_INT_MASK, 0);
	vsp_write(vsp, VSP_INT_CLR, VSP_INT_ALL);
	vsp_write(vsp, VSP_ARM_INT_MASK, 0);
	writel(VSP_ARM_INT, vsp->base + VSP_ARM_INT_CLR);
	WRITE_ONCE(vsp->irq_raw, raw);
	return IRQ_WAKE_THREAD;
}

/* After the interrupt: 0 if the slice is good */
int vsp_hw_finish(struct vsp_dev *vsp)
{
	u32 raw = READ_ONCE(vsp->irq_raw);
	u32 last = vsp_read(vsp, VSP_LAST_MB);
	u32 last_mb = (last & 0xff) * vsp->width_mbs + (last >> 8 & 0xff);
	int ret;

	if (raw & VSP_INT_DONE)
		vsp->running = false;
	ret = vsp_hw_settle(vsp);
	dev_dbg(vsp->dev, "slice from %u to %u of %u: status %#x, bus %d\n",
		vsp->first_mb, last_mb, vsp->total_mbs, raw, ret);
	if (ret)
		return ret;
	if (!(raw & VSP_INT_DONE) ||
	    raw & (VSP_INT_ERROR | VSP_INT_TIMEOUT | VSP_INT_OVERFLOW))
		return -EIO;
	if (last_mb < vsp->first_mb || last_mb >= vsp->total_mbs)
		return -EIO;
	return 0;
}

/* Stop whatever runs. The next slice starts with a reset, too. */
void vsp_hw_abort(struct vsp_dev *vsp)
{
	vsp_write(vsp, VSP_INT_MASK, 0);
	vsp_write(vsp, VSP_ARM_INT_MASK, 0);
	if (!vsp_hw_settle(vsp))
		reset_control_reset(vsp->reset);
}
