// SPDX-License-Identifier: GPL-2.0
/*
 * The SC9830 ADI bus, the way into the SC2723 PMIC (touch supply, audio
 * codec). Every access goes through one lock, so two users cannot mix up
 * each other's read port.
 */
#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/sc2723-adi.h>
#include <linux/module.h>
#include <linux/spinlock.h>

#define ADI_PHYS		0x40030000
#define ADI_SIZE		0x10000
#define ADI_RD_CMD		0x24
#define ADI_RD_DATA		0x28
#define ADI_FIFO_STS		0x2c
#define ADI_RD_BUSY		BIT(31)
#define ADI_RD_ADDR		GENMASK(30, 16)
#define ADI_FIFO_EMPTY		BIT(10)
#define ADI_FIFO_FULL		BIT(11)

static void __iomem *adi;
static DEFINE_RAW_SPINLOCK(adi_lock);

/* The port can answer for another register: check the address it echoes. */
static int adi_read(u32 reg, u16 *val)
{
	int tries;

	for (tries = 0; tries < 5; tries++) {
		u32 rd;

		writel(reg & 0xffff, adi + ADI_RD_CMD);
		if (readl_poll_timeout_atomic(adi + ADI_RD_DATA, rd,
					      !(rd & ADI_RD_BUSY), 1, 2000))
			continue;
		if (FIELD_GET(ADI_RD_ADDR, rd) != (reg & 0x7fff))
			continue;
		*val = rd;
		return 0;
	}
	return -EIO;
}

/* Returns once the value has left the queue for the PMIC. */
static int adi_write(u32 reg, u16 val)
{
	u32 sts;
	int ret;

	ret = readl_poll_timeout_atomic(adi + ADI_FIFO_STS, sts,
					!(sts & ADI_FIFO_FULL), 1, 2000);
	if (ret)
		return ret;
	writel(val, adi + (reg - ADI_PHYS));
	return readl_poll_timeout_atomic(adi + ADI_FIFO_STS, sts,
					 sts & ADI_FIFO_EMPTY, 1, 2000);
}

static int adi_update(u32 reg, u16 mask, u16 bits)
{
	u16 old, want, now;
	int ret;

	ret = adi_read(reg, &old);
	if (ret)
		return ret;
	want = (old & ~mask) | bits;
	if (want == old)
		return 0;
	ret = adi_write(reg, want);
	if (ret)
		return ret;
	ret = adi_read(reg, &now);
	if (ret)
		return ret;
	return now == want ? 0 : -EIO;
}

int sc2723_adi_read(u32 reg, u16 *val)
{
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&adi_lock, flags);
	ret = adi_read(reg, val);
	raw_spin_unlock_irqrestore(&adi_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(sc2723_adi_read);

int sc2723_adi_write(u32 reg, u16 val)
{
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&adi_lock, flags);
	ret = adi_write(reg, val);
	raw_spin_unlock_irqrestore(&adi_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(sc2723_adi_write);

int sc2723_adi_update(u32 reg, u16 mask, u16 bits)
{
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&adi_lock, flags);
	ret = adi_update(reg, mask, bits);
	raw_spin_unlock_irqrestore(&adi_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(sc2723_adi_update);

static int __init sc2723_adi_init(void)
{
	adi = ioremap(ADI_PHYS, ADI_SIZE);
	return adi ? 0 : -ENOMEM;
}
/* Before the built-in drivers that use it probe. */
subsys_initcall(sc2723_adi_init);

static void __exit sc2723_adi_exit(void)
{
	iounmap(adi);
}
module_exit(sc2723_adi_exit);

MODULE_DESCRIPTION("SC2723 PMIC access over the SC9830 ADI bus");
MODULE_LICENSE("GPL");
