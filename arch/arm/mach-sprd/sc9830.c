// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC9830 / SC8830 (SCX35L) DT machine support
 */

#include <asm/mach/arch.h>

static const char *const sc9830_dt_compat[] __initconst = {
	"sprd,sc9830",
	"sprd,sp8835eb",
	NULL,
};

DT_MACHINE_START(SPRD_SC9830_DT, "Spreadtrum SC9830 (Flattened Device Tree)")
	.dt_compat	= sc9830_dt_compat,
MACHINE_END
