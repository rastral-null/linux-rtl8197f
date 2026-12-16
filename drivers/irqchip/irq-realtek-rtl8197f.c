// SPDX-License-Identifier: GPL-2.0-only
/*
 * Realtek RTL8197F interrupt controller
 *
 * The RTL8197F routes its 64 peripheral interrupt inputs to the MIPS CPU
 * interrupt lines through a single controller block.  Each input has a
 * four bit routing field selecting the CPU line it is connected to, with
 * zero meaning "disconnected".  The routing fields are packed eight to a
 * register, in input order, and are split over two register banks: one
 * for inputs 0..31 and one for inputs 32..63.
 *
 * Inputs that share a CPU line are all dispatched from the chained
 * handler of that line.
 *
 * Copyright (C) 2026 Rastral <221143537+rastral-null@users.noreply.github.com>
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <asm/irq.h>

#define RTL8197F_ICTL_NUM_INPUTS	64
#define RTL8197F_ICTL_MAX_OUTPUTS	8

/* Mask and status for inputs 0..31 */
#define RTL8197F_ICTL_MASK		0x00
#define RTL8197F_ICTL_STATUS		0x04
/* Routing registers for inputs 0..31 */
#define RTL8197F_ICTL_IRR		0x08
/* Mask and status for inputs 32..63 */
#define RTL8197F_ICTL_MASK_HI		0x20
#define RTL8197F_ICTL_STATUS_HI		0x24
/* Routing registers for inputs 32..63 */
#define RTL8197F_ICTL_IRR_HI		0x28

#define RTL8197F_ICTL_ROUTE_MASK	0xf

/*
 * The CP0 compare timer of the RTL8197F is not connected directly to the
 * CPU timer interrupt line.  Its signal enters this controller as input 47
 * and has to be routed to CPU line 7, which is where the clock event code
 * expects it (cp0_compare_irq is forced to 7 below).
 */
#define RTL8197F_ICTL_TIMER_INPUT	47
#define RTL8197F_ICTL_TIMER_LINE	7

struct rtl8197f_output {
	struct rtl8197f_ictl	*ic;
	unsigned int		index;
};

struct rtl8197f_ictl {
	void __iomem		*base;
	struct irq_domain	*domain;
	raw_spinlock_t		lock;

	unsigned int		num_outputs;
	unsigned int		output_hwirq[RTL8197F_ICTL_MAX_OUTPUTS];
	u64			output_mask[RTL8197F_ICTL_MAX_OUTPUTS];
	struct rtl8197f_output	output[RTL8197F_ICTL_MAX_OUTPUTS];

	u8			route[RTL8197F_ICTL_NUM_INPUTS];
};

static inline void __iomem *rtl8197f_ictl_reg(struct rtl8197f_ictl *ic,
					      unsigned int hwirq,
					      unsigned int bank, unsigned int hi)
{
	if (hwirq < 32)
		return ic->base + bank + 4 * (hwirq / 8);

	return ic->base + hi + 4 * ((hwirq - 32) / 8);
}

static void rtl8197f_ictl_set_route(struct rtl8197f_ictl *ic,
				    unsigned int hwirq, unsigned int value)
{
	unsigned int shift = (hwirq % 8) * 4;
	void __iomem *reg = rtl8197f_ictl_reg(ic, hwirq, RTL8197F_ICTL_IRR,
					      RTL8197F_ICTL_IRR_HI);
	u32 val = readl(reg);

	val &= ~(RTL8197F_ICTL_ROUTE_MASK << shift);
	val |= (value & RTL8197F_ICTL_ROUTE_MASK) << shift;
	writel(val, reg);
}

static void rtl8197f_ictl_update_mask(struct rtl8197f_ictl *ic,
				      unsigned int hwirq, bool enable)
{
	void __iomem *reg = ic->base + (hwirq < 32 ? RTL8197F_ICTL_MASK :
					RTL8197F_ICTL_MASK_HI);
	u32 val = readl(reg);

	if (enable)
		val |= BIT(hwirq % 32);
	else
		val &= ~BIT(hwirq % 32);

	writel(val, reg);
}

static u32 rtl8197f_ictl_pending(struct rtl8197f_ictl *ic, unsigned int hi)
{
	u32 mask = readl(ic->base + (hi ? RTL8197F_ICTL_MASK_HI :
				     RTL8197F_ICTL_MASK));
	u32 status = readl(ic->base + (hi ? RTL8197F_ICTL_STATUS_HI :
				       RTL8197F_ICTL_STATUS));

	return mask & status;
}

static void rtl8197f_ictl_mask(struct irq_data *d)
{
	struct rtl8197f_ictl *ic = irq_data_get_irq_chip_data(d);

	guard(raw_spinlock)(&ic->lock);
	rtl8197f_ictl_update_mask(ic, d->hwirq, false);
}

static void rtl8197f_ictl_unmask(struct irq_data *d)
{
	struct rtl8197f_ictl *ic = irq_data_get_irq_chip_data(d);

	guard(raw_spinlock)(&ic->lock);
	rtl8197f_ictl_update_mask(ic, d->hwirq, true);
}

static struct irq_chip rtl8197f_ictl_chip = {
	.name		= "RTL8197F-ICTL",
	.irq_mask	= rtl8197f_ictl_mask,
	.irq_unmask	= rtl8197f_ictl_unmask,
};

static void rtl8197f_ictl_dispatch(struct irq_desc *desc)
{
	struct rtl8197f_output *out = irq_desc_get_handler_data(desc);
	struct rtl8197f_ictl *ic = out->ic;
	struct irq_chip *chip = irq_desc_get_chip(desc);
	u64 mask = ic->output_mask[out->index];
	unsigned long pending_lo, pending_hi;
	unsigned int hwirq;

	chained_irq_enter(chip, desc);

	pending_lo = rtl8197f_ictl_pending(ic, 0) & (u32)mask;
	pending_hi = rtl8197f_ictl_pending(ic, 1) & (u32)(mask >> 32);

	if (unlikely(!pending_lo && !pending_hi)) {
		spurious_interrupt();
		goto out;
	}

	for_each_set_bit(hwirq, &pending_lo, 32)
		generic_handle_domain_irq(ic->domain, hwirq);

	for_each_set_bit(hwirq, &pending_hi, 32)
		generic_handle_domain_irq(ic->domain, hwirq + 32);

out:
	chained_irq_exit(chip, desc);
}

static int rtl8197f_ictl_map(struct irq_domain *d, unsigned int irq,
			     irq_hw_number_t hwirq)
{
	struct rtl8197f_ictl *ic = d->host_data;
	unsigned int index = ic->route[hwirq];
	unsigned int route = ic->output_hwirq[index];

	irq_set_chip_and_handler(irq, &rtl8197f_ictl_chip, handle_level_irq);
	irq_set_chip_data(irq, ic);

	guard(raw_spinlock)(&ic->lock);
	rtl8197f_ictl_set_route(ic, hwirq, route);
	ic->output_mask[index] |= BIT_ULL(hwirq);

	return 0;
}

static int rtl8197f_ictl_xlate(struct irq_domain *d, struct device_node *node,
			       const u32 *intspec, unsigned int intsize,
			       unsigned long *out_hwirq, unsigned int *out_type)
{
	struct rtl8197f_ictl *ic = d->host_data;

	if (intsize != 2)
		return -EINVAL;

	if (intspec[0] >= RTL8197F_ICTL_NUM_INPUTS)
		return -EINVAL;

	if (intspec[1] >= ic->num_outputs)
		return -EINVAL;

	ic->route[intspec[0]] = intspec[1];

	*out_hwirq = intspec[0];
	*out_type = IRQ_TYPE_LEVEL_HIGH;

	return 0;
}

static const struct irq_domain_ops rtl8197f_ictl_domain_ops = {
	.map		= rtl8197f_ictl_map,
	.xlate		= rtl8197f_ictl_xlate,
};

static void rtl8197f_ictl_init_hw(struct rtl8197f_ictl *ic)
{
	unsigned int hwirq;

	for (hwirq = 0; hwirq < RTL8197F_ICTL_NUM_INPUTS; hwirq++) {
		rtl8197f_ictl_update_mask(ic, hwirq, false);
		rtl8197f_ictl_set_route(ic, hwirq, 0);
	}
}

static int __init rtl8197f_ictl_of_init(struct device_node *node,
					struct device_node *parent)
{
	struct rtl8197f_ictl *ic;
	unsigned int i;
	int err;

	ic = kzalloc_obj(*ic);
	if (!ic)
		return -ENOMEM;

	raw_spin_lock_init(&ic->lock);

	ic->base = of_iomap(node, 0);
	if (!ic->base) {
		err = -ENXIO;
		goto err_free;
	}

	ic->num_outputs = of_irq_count(node);
	if (!ic->num_outputs || ic->num_outputs > RTL8197F_ICTL_MAX_OUTPUTS) {
		pr_err("%pOF: invalid number of parent interrupts\n", node);
		err = -EINVAL;
		goto err_unmap;
	}

	/*
	 * The CP0 timer of the RTL8197F is wired to CPU interrupt line 7,
	 * while IntCtl.IPTI reads back as 2.  The clock event code takes the
	 * line from cp0_compare_irq, so correct it here: this runs from
	 * arch_init_irq(), after per_cpu_trap_init() has sampled IntCtl and
	 * before time_init() installs the timer, and keeps line 2 free for
	 * this controller.
	 */
	cp0_compare_irq = 7;

	rtl8197f_ictl_init_hw(ic);

	/*
	 * Input 47 carries the CP0 compare timer.  init_hw() masked and
	 * unrouted every input, so route it to CPU line 7 and unmask it
	 * after that.  No Linux IRQ is mapped for it: CPU line 7 is
	 * owned by the R4K clock event handler.
	 */
	rtl8197f_ictl_set_route(ic, RTL8197F_ICTL_TIMER_INPUT,
				RTL8197F_ICTL_TIMER_LINE);
	rtl8197f_ictl_update_mask(ic, RTL8197F_ICTL_TIMER_INPUT, true);

	ic->domain = irq_domain_create_linear(of_fwnode_handle(node),
					      RTL8197F_ICTL_NUM_INPUTS,
					      &rtl8197f_ictl_domain_ops, ic);
	if (!ic->domain) {
		err = -ENOMEM;
		goto err_unmap;
	}

	for (i = 0; i < ic->num_outputs; i++) {
		struct irq_data *parent_data;
		unsigned int parent_irq;

		parent_irq = of_irq_get(node, i);
		if (parent_irq <= 0) {
			err = parent_irq ? parent_irq : -ENODEV;
			goto err_domain;
		}

		parent_data = irq_get_irq_data(parent_irq);
		if (!parent_data) {
			err = -EINVAL;
			goto err_domain;
		}

		ic->output_hwirq[i] = irqd_to_hwirq(parent_data);
		ic->output[i].ic = ic;
		ic->output[i].index = i;

		irq_set_chained_handler_and_data(parent_irq,
						 rtl8197f_ictl_dispatch,
						 &ic->output[i]);
	}

	return 0;

err_domain:
	while (i--)
		irq_set_chained_handler_and_data(of_irq_get(node, i), NULL, NULL);
	irq_domain_remove(ic->domain);
err_unmap:
	iounmap(ic->base);
err_free:
	kfree(ic);

	return err;
}

IRQCHIP_DECLARE(rtl8197f_intc, "realtek,rtl8197f-intc", rtl8197f_ictl_of_init);
