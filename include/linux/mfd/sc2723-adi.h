/* SPDX-License-Identifier: GPL-2.0 */
/*
 * One locked way into the registers of the SC2723 PMIC, which sit behind the
 * SC9830 ADI bus. @reg is the physical address, e.g. 0x4003882c.
 */
#ifndef _LINUX_MFD_SC2723_ADI_H
#define _LINUX_MFD_SC2723_ADI_H

#include <linux/types.h>

/* Read @reg into @val. 0 or -errno. */
int sc2723_adi_read(u32 reg, u16 *val);

/* Store @val, for registers that do not read back what was written. */
int sc2723_adi_write(u32 reg, u16 val);

/* Change the bits in @mask to @bits, and check the register took them. */
int sc2723_adi_update(u32 reg, u16 mask, u16 bits);

#endif
