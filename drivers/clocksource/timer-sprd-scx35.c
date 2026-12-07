// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SCX35 / SC8830 / SC9830 32-bit timer driver
 */

#include <linux/bitops.h>
#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/sched_clock.h>

#include "timer-of.h"

#define TIMER_LOAD		0x00
#define TIMER_VALUE		0x04
#define TIMER_CTL		0x08
#define TIMER_INT		0x0c
#define TIMER_CNT_RD		0x10

#define TIMER_CTL_PERIOD_MODE	BIT(6)
#define TIMER_CTL_ENABLE	BIT(7)
#define TIMER_CTL_NEW		BIT(8)

#define TIMER_INT_EN		BIT(0)
#define TIMER_INT_CLR		BIT(3)
#define TIMER_INT_BUSY		BIT(4)

static void __iomem *scx35_cs_base;

static inline void scx35_timer_wait_busy(void __iomem *base)
{
	int loops = 10000;

	while ((readl_relaxed(base + TIMER_INT) & TIMER_INT_BUSY) && --loops)
		cpu_relax();
}

static int scx35_timer_set_next_event(unsigned long cycles,
				      struct clock_event_device *ce)
{
	struct timer_of *to = to_timer_of(ce);
	void __iomem *base = timer_of_base(to);

	scx35_timer_wait_busy(base);
	writel_relaxed(0, base + TIMER_CTL);
	writel_relaxed(cycles, base + TIMER_LOAD);
	writel_relaxed(TIMER_CTL_ENABLE, base + TIMER_CTL);
	writel_relaxed(TIMER_INT_EN, base + TIMER_INT);
	return 0;
}

static int scx35_timer_shutdown(struct clock_event_device *ce)
{
	struct timer_of *to = to_timer_of(ce);
	void __iomem *base = timer_of_base(to);

	writel_relaxed(0, base + TIMER_CTL);
	writel_relaxed(TIMER_INT_CLR, base + TIMER_INT);
	return 0;
}

static int scx35_timer_set_periodic(struct clock_event_device *ce)
{
	struct timer_of *to = to_timer_of(ce);
	void __iomem *base = timer_of_base(to);

	scx35_timer_wait_busy(base);
	writel_relaxed(TIMER_CTL_PERIOD_MODE, base + TIMER_CTL);
	writel_relaxed(timer_of_period(to), base + TIMER_LOAD);
	writel_relaxed(TIMER_CTL_ENABLE | TIMER_CTL_PERIOD_MODE, base + TIMER_CTL);
	writel_relaxed(TIMER_INT_EN, base + TIMER_INT);
	return 0;
}

static irqreturn_t scx35_timer_interrupt(int irq, void *dev_id)
{
	struct clock_event_device *ce = dev_id;
	struct timer_of *to = to_timer_of(ce);
	void __iomem *base = timer_of_base(to);
	u32 val;

	val = readl_relaxed(base + TIMER_INT);
	writel_relaxed(val | TIMER_INT_CLR, base + TIMER_INT);

	if (ce->event_handler)
		ce->event_handler(ce);

	return IRQ_HANDLED;
}

static struct timer_of scx35_evt_to = {
	.flags = TIMER_OF_IRQ | TIMER_OF_BASE | TIMER_OF_CLOCK,
	.clkevt = {
		.name = "scx35-timer-evt",
		.rating = 300,
		.features = CLOCK_EVT_FEAT_PERIODIC | CLOCK_EVT_FEAT_ONESHOT,
		.set_next_event = scx35_timer_set_next_event,
		.set_state_shutdown = scx35_timer_shutdown,
		.set_state_periodic = scx35_timer_set_periodic,
		.set_state_oneshot = scx35_timer_shutdown,
		.tick_resume = scx35_timer_shutdown,
	},
	.of_irq = {
		.handler = scx35_timer_interrupt,
		.flags = IRQF_TIMER | IRQF_IRQPOLL,
	},
};

static int __init scx35_timer_evt_init(struct device_node *np)
{
	int ret;

	ret = timer_of_init(np, &scx35_evt_to);
	if (ret)
		return ret;

	scx35_timer_shutdown(&scx35_evt_to.clkevt);
	scx35_evt_to.clkevt.cpumask = cpu_possible_mask;
	clockevents_config_and_register(&scx35_evt_to.clkevt,
					timer_of_rate(&scx35_evt_to),
					2, ULONG_MAX);
	return 0;
}
TIMER_OF_DECLARE(scx35_timer_evt, "sprd,scx35-timer-evt", scx35_timer_evt_init);

static u64 notrace scx35_sched_clock_read(void)
{
	return ~readl_relaxed(scx35_cs_base + TIMER_CNT_RD);
}

static u64 scx35_cs_read(struct clocksource *cs)
{
	return ~readl_relaxed(scx35_cs_base + TIMER_CNT_RD);
}

static struct clocksource scx35_cs = {
	.name = "scx35-timer-src",
	.rating = 300,
	.read = scx35_cs_read,
	.mask = CLOCKSOURCE_MASK(32),
	.flags = CLOCK_SOURCE_IS_CONTINUOUS,
};

static struct timer_of scx35_src_to = {
	.flags = TIMER_OF_BASE | TIMER_OF_CLOCK,
};

static int __init scx35_timer_src_init(struct device_node *np)
{
	int ret;

	ret = timer_of_init(np, &scx35_src_to);
	if (ret)
		return ret;

	scx35_cs_base = timer_of_base(&scx35_src_to);
	writel_relaxed(0, scx35_cs_base + TIMER_INT);
	writel_relaxed(TIMER_CTL_PERIOD_MODE | TIMER_CTL_NEW, scx35_cs_base + TIMER_CTL);
	writel_relaxed(0xffffffff, scx35_cs_base + TIMER_LOAD);
	writel_relaxed(TIMER_CTL_ENABLE | TIMER_CTL_PERIOD_MODE | TIMER_CTL_NEW,
		       scx35_cs_base + TIMER_CTL);

	sched_clock_register(scx35_sched_clock_read, 32, timer_of_rate(&scx35_src_to));
	return clocksource_register_hz(&scx35_cs, timer_of_rate(&scx35_src_to));
}
TIMER_OF_DECLARE(scx35_timer_src, "sprd,scx35-timer-src", scx35_timer_src_init);
