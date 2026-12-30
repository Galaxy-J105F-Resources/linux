// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SCX35 / SC8830 / SC9830 32-bit timer driver
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/cpuhotplug.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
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

/* Clock gates in the always-on APB block */
#define AON_APB_EB0		0x0
#define AON_EB0_TIMERS		(BIT(10) | BIT(11) | BIT(12))
#define AON_APB_EB1		0x4
#define AON_EB1_TIMERS		(BIT(9) | BIT(10))

static void __iomem *scx35_cs_base;

static inline void scx35_timer_wait_busy(void __iomem *base)
{
	int loops = 10000;

	while ((readl_relaxed(base + TIMER_INT) & TIMER_INT_BUSY) && --loops)
		cpu_relax();
}

struct scx35_evt {
	struct clock_event_device ce;
	void __iomem *base;
	char name[16];
};

static DEFINE_PER_CPU(struct scx35_evt, scx35_evts);
static unsigned long scx35_evt_rate;

static inline struct scx35_evt *to_scx35_evt(struct clock_event_device *ce)
{
	return container_of(ce, struct scx35_evt, ce);
}

static int scx35_timer_set_next_event(unsigned long cycles,
				      struct clock_event_device *ce)
{
	void __iomem *base = to_scx35_evt(ce)->base;

	scx35_timer_wait_busy(base);
	writel_relaxed(0, base + TIMER_CTL);
	writel_relaxed(cycles, base + TIMER_LOAD);
	writel_relaxed(TIMER_CTL_ENABLE, base + TIMER_CTL);
	writel_relaxed(TIMER_INT_EN, base + TIMER_INT);
	return 0;
}

static int scx35_timer_shutdown(struct clock_event_device *ce)
{
	void __iomem *base = to_scx35_evt(ce)->base;

	writel_relaxed(0, base + TIMER_CTL);
	writel_relaxed(TIMER_INT_CLR, base + TIMER_INT);
	return 0;
}

static int scx35_timer_set_periodic(struct clock_event_device *ce)
{
	void __iomem *base = to_scx35_evt(ce)->base;

	scx35_timer_wait_busy(base);
	writel_relaxed(TIMER_CTL_PERIOD_MODE, base + TIMER_CTL);
	writel_relaxed(DIV_ROUND_CLOSEST(scx35_evt_rate, HZ), base + TIMER_LOAD);
	writel_relaxed(TIMER_CTL_ENABLE | TIMER_CTL_PERIOD_MODE, base + TIMER_CTL);
	writel_relaxed(TIMER_INT_EN, base + TIMER_INT);
	return 0;
}

static irqreturn_t scx35_timer_interrupt(int irq, void *dev_id)
{
	struct scx35_evt *evt = dev_id;
	u32 val;

	val = readl_relaxed(evt->base + TIMER_INT);
	writel_relaxed(val | TIMER_INT_CLR, evt->base + TIMER_INT);

	if (evt->ce.event_handler)
		evt->ce.event_handler(&evt->ce);

	return IRQ_HANDLED;
}

static int scx35_timer_starting_cpu(unsigned int cpu)
{
	struct scx35_evt *evt = per_cpu_ptr(&scx35_evts, cpu);

	scx35_timer_shutdown(&evt->ce);
	irq_force_affinity(evt->ce.irq, cpumask_of(cpu));
	enable_irq(evt->ce.irq);
	clockevents_config_and_register(&evt->ce, scx35_evt_rate, 4, 0xffffffff);
	return 0;
}

static int scx35_timer_dying_cpu(unsigned int cpu)
{
	struct scx35_evt *evt = per_cpu_ptr(&scx35_evts, cpu);

	scx35_timer_shutdown(&evt->ce);
	disable_irq_nosync(evt->ce.irq);
	return 0;
}

/* The node lists one register block and one interrupt per core, in order. */
static int __init scx35_timer_evt_init(struct device_node *np)
{
	struct regmap *aon;
	struct clk *clk;
	unsigned int cpu;
	int ret;

	clk = of_clk_get(np, 0);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	ret = clk_prepare_enable(clk);
	if (ret)
		return ret;
	scx35_evt_rate = clk_get_rate(clk);

	aon = syscon_regmap_lookup_by_phandle(np, "sprd,aon-apb");
	if (IS_ERR(aon))
		return PTR_ERR(aon);
	/* The boot loader leaves the other cores' timer blocks gated. */
	regmap_set_bits(aon, AON_APB_EB0, AON_EB0_TIMERS);
	regmap_set_bits(aon, AON_APB_EB1, AON_EB1_TIMERS);

	for_each_possible_cpu(cpu) {
		struct scx35_evt *evt = per_cpu_ptr(&scx35_evts, cpu);
		int irq = irq_of_parse_and_map(np, cpu);

		evt->base = of_iomap(np, cpu);
		if (!evt->base || !irq)
			return -EINVAL;

		snprintf(evt->name, sizeof(evt->name), "scx35-timer%u", cpu);
		evt->ce.name = evt->name;
		evt->ce.irq = irq;
		evt->ce.rating = 350;
		evt->ce.features = CLOCK_EVT_FEAT_PERIODIC | CLOCK_EVT_FEAT_ONESHOT;
		evt->ce.set_next_event = scx35_timer_set_next_event;
		evt->ce.set_state_shutdown = scx35_timer_shutdown;
		evt->ce.set_state_periodic = scx35_timer_set_periodic;
		evt->ce.set_state_oneshot = scx35_timer_shutdown;
		evt->ce.tick_resume = scx35_timer_shutdown;
		evt->ce.cpumask = cpumask_of(cpu);

		irq_set_status_flags(irq, IRQ_NOAUTOEN);
		ret = request_irq(irq, scx35_timer_interrupt,
				  IRQF_TIMER | IRQF_NOBALANCING, evt->name, evt);
		if (ret)
			return ret;
	}

	return cpuhp_setup_state(CPUHP_AP_SPRD_SCX35_TIMER_STARTING,
				 "clockevents/sprd/scx35:starting",
				 scx35_timer_starting_cpu, scx35_timer_dying_cpu);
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
	ret = clocksource_register_hz(&scx35_cs, timer_of_rate(&scx35_src_to));
	if (ret)
		return ret;

	/*
	 * A core can read the counter slightly behind the value another core
	 * has just stored as cycle_last. The timekeeping code ignores such a
	 * step back only if the delta exceeds max_cycles, which for a 32-bit
	 * counter comes out as the whole mask, so it never does: the time jumps
	 * ahead by one wrap (165 s) and that core spins in hrtimer_interrupt()
	 * until the real time catches up. Half the range makes the check work;
	 * max_idle_ns already keeps regular deltas below that.
	 */
	scx35_cs.max_cycles = scx35_cs.mask >> 1;
	return 0;
}
TIMER_OF_DECLARE(scx35_timer_src, "sprd,scx35-timer-src", scx35_timer_src_init);
