/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/* Clocks of the SC9830 that this project uses. */
#ifndef _DT_BINDINGS_CLK_SC9830_H_
#define _DT_BINDINGS_CLK_SC9830_H_

#define CLK_APAHB_DMA_EB	0
#define CLK_APAHB_SDIO0_EB	1
#define CLK_APAHB_GATE_NUM	(CLK_APAHB_SDIO0_EB + 1)

/* multimedia AHB block */
#define CLK_MM_VSP_EB		0
#define CLK_MM_VSP_AXI		1
#define CLK_MM_GATE_NUM		(CLK_MM_VSP_AXI + 1)

/* multimedia clock block */
#define CLK_MM_VSP		0
#define CLK_MM_NUM		(CLK_MM_VSP + 1)

#endif
