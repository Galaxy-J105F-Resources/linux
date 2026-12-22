/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Picture processing for the HI544: exposure, white balance and RAW10 to YUYV.
 *
 * The sensor has none of its own and the SoC's ISP has no driver. Every 2x2 Bayer
 * cell (G B / R G) becomes one pixel, so no colour has to be interpolated.
 */
#ifndef _HI544_ISP_H
#define _HI544_ISP_H

#define HI544_BLACK		64
#define HI544_SAT		900	/* above this a pixel tells nothing about colour */

#define HI544_LINES_MIN		4
#define HI544_LINES_FULL	1980	/* longest exposure at 30.8 frames per second */
#define HI544_LINES_MAX		4000
#define HI544_LINES_FLICKER	611	/* 10 ms, one flash of a lamp on 50 Hz mains */
#define HI544_GAIN_MIN		16	/* 1x */
#define HI544_GAIN_MAX		256	/* 16x */

#define HI544_AE_TARGET		150	/* mean green, of 959 */
#define HI544_WB_ONE		256
#define HI544_WB_MIN		256
#define HI544_WB_MAX		576

struct hi544_stats {
	u32 green;		/* mean over the frame, black level removed */
	u32 wb_r, wb_g, wb_b;	/* sums over the cells that are fit for white balance */
	u32 wb_cells;
	u32 cells;
};

static inline u32 hi544_px(u16 raw)
{
	raw &= 1023;
	return raw > HI544_BLACK ? raw - HI544_BLACK : 0;
}

/* Look at one cell in 64: 4800 of a 1280x960 frame. */
static void hi544_measure(const u16 *raw, u32 width, u32 height, struct hi544_stats *st)
{
	u32 x, y, sum = 0;

	memset(st, 0, sizeof(*st));
	for (y = 0; y + 1 < height; y += 16) {
		const u16 *a = raw + y * width, *b = a + width;

		for (x = 0; x + 1 < width; x += 16) {
			u32 g = (hi544_px(a[x]) + hi544_px(b[x + 1])) / 2;
			u32 bl = hi544_px(a[x + 1]), r = hi544_px(b[x]);

			sum += g;
			st->cells++;
			if (g < 8 || g > HI544_SAT || r > HI544_SAT || bl > HI544_SAT)
				continue;
			st->wb_r += r;
			st->wb_g += g;
			st->wb_b += bl;
			st->wb_cells++;
		}
	}
	st->green = st->cells ? sum / st->cells : 0;
}

/*
 * One exposure step. Longer lines come first, then gain, and only then an exposure
 * that lowers the frame rate. Returns true if the sensor has to be changed.
 */
static bool hi544_auto_exposure(const struct hi544_stats *st, u32 *lines, u32 *gain)
{
	u32 mean = st->green ? st->green : 1;
	u32 old = *lines * *gain, want, l, g;

	if (mean * 8 >= HI544_AE_TARGET * 7 && mean * 8 <= HI544_AE_TARGET * 9)
		return false;

	/* At most four times brighter or darker in one step; no overflow: old < 2^20. */
	want = old / 16 * clamp(HI544_AE_TARGET * 64 / mean, 16u, 256u) / 4;
	want = clamp(want, HI544_LINES_MIN * HI544_GAIN_MIN + 0u,
		     HI544_LINES_MAX * HI544_GAIN_MAX + 0u);

	l = min(want / HI544_GAIN_MIN, HI544_LINES_FULL + 0u);
	if (want / HI544_GAIN_MAX > l)
		l = min(want / HI544_GAIN_MAX, HI544_LINES_MAX + 0u);
	if (l >= HI544_LINES_FLICKER)
		l -= l % HI544_LINES_FLICKER;
	g = clamp((want + l / 2) / l, HI544_GAIN_MIN + 0u, HI544_GAIN_MAX + 0u);

	if (l == *lines && g == *gain)
		return false;
	*lines = l;
	*gain = g;
	return true;
}

/* Grey world: assume that the scene has no colour on average, within limits. */
static void hi544_auto_white(const struct hi544_stats *st, bool jump, u32 *red, u32 *blue)
{
	u32 r, b;

	if (st->wb_cells < st->cells / 16)
		return;
	r = clamp(st->wb_g * 64 / max(st->wb_r / 4, 1u), HI544_WB_MIN + 0u, HI544_WB_MAX + 0u);
	b = clamp(st->wb_g * 64 / max(st->wb_b / 4, 1u), HI544_WB_MIN + 0u, HI544_WB_MAX + 0u);
	*red = jump ? r : (*red * 7 + r + 4) / 8;
	*blue = jump ? b : (*blue * 7 + b + 4) / 8;
}

/* sRGB curve at every 16th of 1024 steps */
static const u8 hi544_gamma[65] = {
	0, 34, 49, 61, 71, 79, 86, 93, 99, 105, 110, 115, 120,
	124, 129, 133, 137, 141, 145, 148, 152, 155, 158, 162, 165, 168,
	171, 174, 177, 179, 182, 185, 188, 190, 193, 195, 198, 200, 202,
	205, 207, 209, 212, 214, 216, 218, 220, 223, 225, 227, 229, 231,
	233, 235, 237, 239, 240, 242, 244, 246, 248, 250, 251, 253, 255,
};

/* Raw value to 8 bit: black level, white balance gain and gamma in one lookup. */
static void hi544_build_lut(u8 *lut, u32 gain)
{
	u32 i;

	for (i = 0; i < 1024; i++) {
		u32 v = min(hi544_px(i) * gain / HI544_WB_ONE * 1023 / (1023 - HI544_BLACK), 1023u);
		u32 lo = hi544_gamma[v / 16], hi = hi544_gamma[v / 16 + 1];

		lut[i] = lo + (hi - lo) * (v % 16) / 16;
	}
}

static inline u8 hi544_clamp8(s32 v)
{
	return clamp(v, 16, 240);
}

/*
 * Convert a RAW10 frame to YUYV of half the width and height, in the same memory.
 * The output is always behind the input: line y is written at y * width, and read
 * from y * width * 4.
 */
static void hi544_to_yuyv(void *frame, u32 width, u32 height,
			  const u8 *red, const u8 *green, const u8 *blue)
{
	u32 x, y;

	for (y = 0; y < height / 2; y++) {
		const u16 *a = (const u16 *)frame + y * 2 * width, *b = a + width;
		u8 *out = (u8 *)frame + y * width;

		for (x = 0; x < width; x += 4, out += 4) {
			s32 r0 = red[b[x] & 1023], r1 = red[b[x + 2] & 1023];
			s32 b0 = blue[a[x + 1] & 1023], b1 = blue[a[x + 3] & 1023];
			s32 g0 = (green[a[x] & 1023] + green[b[x + 1] & 1023]) / 2;
			s32 g1 = (green[a[x + 2] & 1023] + green[b[x + 3] & 1023]) / 2;
			s32 r = r0 + r1, g = g0 + g1, bl = b0 + b1;

			/* BT.601 with 1.3 times the chroma, as raw colours are pale */
			out[0] = ((66 * r0 + 129 * g0 + 25 * b0 + 128) >> 8) + 16;
			out[1] = hi544_clamp8(((-49 * r - 97 * g + 146 * bl + 256) >> 9) + 128);
			out[2] = ((66 * r1 + 129 * g1 + 25 * b1 + 128) >> 8) + 16;
			out[3] = hi544_clamp8(((146 * r - 122 * g - 24 * bl + 256) >> 9) + 128);
		}
	}
}

#endif
