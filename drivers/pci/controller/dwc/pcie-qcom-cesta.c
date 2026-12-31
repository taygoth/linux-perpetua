// SPDX-License-Identifier: GPL-2.0
/* Qualcomm PCIe state manager (CESTA) */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/of_platform.h>
#include <linux/of_pci.h>
#include <linux/phy/pcie.h>
#include <linux/phy/phy.h>
#include <linux/pinctrl/qcom-wake.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/suspend.h>

#include "../pci-host-common.h"
#include "pcie-designware.h"
#include "pcie-qcom.h"
#include "pcie-qcom-cesta.h"
#include "pcie-qcom-crm.h"

#define PARF_L1SUB_AHB_CLK_MAX_TIMER		0x180
#define PARF_CESTA_CFG				0x2c48

/* PARF_L1SUB_AHB_CLK_MAX_TIMER register fields */
#define L1SUB_TIMER_RESET			BIT(31)
#define L1SUB_TIMER_COUNT			GENMASK(30, 0)

/* PARF_CESTA_CFG register fields */
#define CESTA_CLKREQ_SEL			BIT(0)
#define CESTA_L1SUB_TIMEOUT_EN			BIT(3)

/* PCIe state manager (pcie_sm) registers */
#define CESTA_SM_BRANCH				0x1000
#define CESTA_SM_PWR_CTRL			0x1040
#define CESTA_SM_PWR_MASK			0x1048
#define CESTA_SM_START				0x1090

/* PCIe PDC registers */
#define PCIE_PDC_IRQ_CFG(n)			(0x110 + 4 * (n))
#define PCIE_PDC_EDGE_FALLING			0x2
#define PCIE_PDC_IRQ_ENABLE			BIT(3)
#define PCIE_PDC_IRQ_SELECT			0x4800

/**
 * struct qcom_cesta_data - PCIe state manager (CESTA) program
 * @seq: sequencer instructions
 * @branch: branch table
 * @clkreq_pin: TLMM pin of the RC0 CLKREQ# line
 * @pdc_mux: PCIe PDC input the CLKREQ# pin is routed to
 * @pdc_irq: PCIe PDC interrupt the input raises
 * @l1ss_timeout_us: L1.2 residency after which CESTA leaves ST1
 * @max_link_speed: highest supported D0 link generation
 */
struct qcom_cesta_data {
	u32 seq[13];
	u32 branch[7];
	u32 clkreq_pin;
	u32 pdc_mux;
	u32 pdc_irq;
	u32 l1ss_timeout_us;
	u32 max_link_speed;
};

/* The SM lifetime is independent of the current GDSC vote. */
enum qcom_cesta_state {
	CESTA_INIT,
	CESTA_START_PENDING,
	CESTA_OFF_PENDING,
	CESTA_ACTIVE,
	CESTA_HELD,
	CESTA_OFF,
	CESTA_RELEASED,
	CESTA_BROKEN,
};

/* Last software vote operation, not a measurement of domain power. */
enum qcom_cesta_vote {
	CESTA_SW,
	CESTA_HW,
	CESTA_SW_REQUESTED,	/* setter not known to have succeeded */
	CESTA_SW_UNVERIFIED,	/* setter succeeded, ON not confirmed */
};

/**
 * struct qcom_cesta_handoff - steps to unwind on abort or reclaim
 * @routed: wake routing attempted
 * @mapped: L1SS map acknowledged
 * @clks_off: host clocks released
 * @bw_off: ST0 bandwidth withdrawn
 * @mem_off: memory path disable attempted
 * @cpu_off: CPU path disable attempted
 * @opp_off: OPP release attempted
 */
struct qcom_cesta_handoff {
	bool routed;
	bool mapped;
	bool clks_off;
	bool bw_off;
	bool mem_off;
	bool cpu_off;
	bool opp_off;
};

/**
 * struct qcom_cesta - PCIe state manager state
 * @data: SoC program
 * @sm: sequencer registers
 * @crm: resource manager voter
 * @pdc: PCIe PDC
 * @tlmm: pin controller of the CLKREQ# line
 * @perf: performance level CESTA runs the controller at while active
 * @state: INIT until startup, RELEASED once startup is permanently disabled
 * @bank: last acknowledged bank while the SM is running
 * @pending_bank: outstanding start or discharge bank, zero otherwise
 * @child: pinned downstream bus while config is blocked
 * @lnksta: link status offset saved before handoff
 * @vote: core vote tracked separately from the SM lifetime
 * @handoff: progress retained across system sleep
 */
struct qcom_cesta {
	const struct qcom_cesta_data *data;
	void __iomem *sm;
	struct crm_hw *crm;
	struct regmap *pdc;
	struct device *tlmm;
	u32 perf;
	enum qcom_cesta_state state;
	u32 bank;
	unsigned int pending_bank;
	struct pci_bus *child;
	u16 lnksta;
	enum qcom_cesta_vote vote;
	struct qcom_cesta_handoff handoff;
};

const struct qcom_cesta_data qcom_cesta_kaanapali = {
	.seq = {
		0x1c018081, 0x70074002, 0x50028000, 0x28007003, 0x80804002,
		0x70021c01, 0x18002802, 0x70005000, 0x10004000, 0x80814002,
		0x18001c01, 0x1c018080, 0x00001000,
	},
	.branch = { 0x04, 0x1c, 0x24, 0x2c },
	.clkreq_pin = 103,
	.pdc_mux = 63,
	.pdc_irq = 10,
	.l1ss_timeout_us = 5000,
	.max_link_speed = 3,
};

int qcom_cesta_probe(struct platform_device *pdev, struct qcom_pcie *pcie,
		     const struct qcom_cesta_data *data)
{
	struct device *dev = &pdev->dev;
	struct platform_device *tlmm;
	struct device_node *np;
	struct qcom_cesta *cesta;
	struct resource *res;
	int ret;

	if (!data)
		return 0;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pcie_sm");
	if (!res)
		return 0;

	cesta = devm_kzalloc(dev, sizeof(*cesta), GFP_KERNEL);
	if (!cesta)
		return -ENOMEM;
	cesta->data = data;

	if (resource_size(res) < CESTA_SM_START + 4)
		return -EINVAL;

	/* D0 can run faster than the Gen2 ceiling for DRV handoff. */
	ret = of_pci_get_max_link_speed(dev->of_node);
	if (ret < 0 || ret > data->max_link_speed)
		return -EOPNOTSUPP;

	/*
	 * In ST0 CESTA collapses the controller GDSC, which it can only do
	 * once the host has withdrawn its vote: the hand-off needs the HW
	 * mode of the domain. Check for it here rather than on each suspend,
	 * and start from SW mode, which is what the GDSC is in after probe.
	 */
	ret = dev_pm_genpd_set_hwmode(dev, false);
	if (ret)
		return ret;

	cesta->sm = devm_ioremap_resource(dev, res);
	if (IS_ERR(cesta->sm))
		return PTR_ERR(cesta->sm);

	np = of_parse_phandle(dev->of_node, "qcom,crm", 0);
	if (!np)
		return -EINVAL;
	cesta->crm = crm_hw_get(dev, np);
	of_node_put(np);
	if (IS_ERR(cesta->crm))
		return PTR_ERR(cesta->crm);

	cesta->pdc = syscon_regmap_lookup_by_phandle(dev->of_node, "qcom,pcie-pdc");
	if (IS_ERR(cesta->pdc))
		return PTR_ERR(cesta->pdc);

	np = of_parse_phandle(dev->of_node, "qcom,clkreq-tlmm", 0);
	if (!np)
		return -EINVAL;
	/* msm_pin_wake() takes the driver data of an MSM pin controller */
	if (!of_device_is_compatible(np, "qcom,kaanapali-tlmm")) {
		of_node_put(np);
		return -EINVAL;
	}
	tlmm = of_find_device_by_node(np);
	of_node_put(np);
	if (!tlmm)
		return -EPROBE_DEFER;
	if (device_link_add(dev, &tlmm->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		cesta->tlmm = &tlmm->dev;
	put_device(&tlmm->dev);
	if (!cesta->tlmm || !dev_get_drvdata(cesta->tlmm))
		return -EPROBE_DEFER;

	pcie->cesta = cesta;

	return 0;
}

/*
 * CESTA performance level for the fastest speed the link may train to: 2 for
 * Gen1 and one more per generation. The vendor driver votes it before link
 * training. Start with enough capacity for any permitted retrain.
 */
static u32 qcom_cesta_perf(struct qcom_pcie *pcie)
{
	return CRM_PERF_GEN(pcie->pci->max_link_speed);
}

static bool qcom_cesta_return_pending(const struct qcom_cesta *cesta)
{
	return cesta->vote == CESTA_SW_REQUESTED || cesta->vote == CESTA_SW_UNVERIFIED;
}

static bool qcom_cesta_hwmode(const struct qcom_cesta *cesta)
{
	return cesta->vote == CESTA_HW || cesta->vote == CESTA_SW_REQUESTED;
}

static bool qcom_cesta_pending(const struct qcom_cesta *cesta)
{
	return cesta->state == CESTA_START_PENDING || cesta->state == CESTA_OFF_PENDING;
}

/* BROKEN fences access but does not undo a completed SM start. */
static bool qcom_cesta_started(const struct qcom_cesta *cesta)
{
	return cesta->state == CESTA_ACTIVE || cesta->state == CESTA_HELD ||
	       cesta->state == CESTA_BROKEN;
}

/* Hand the controller resources to CESTA once the link is up */
static void qcom_cesta_start(struct qcom_pcie *pcie)
{
	struct qcom_cesta *cesta = pcie->cesta;
	const struct qcom_cesta_data *data = cesta->data;
	struct dw_pcie *pci = pcie->pci;
	struct crm_result result;
	unsigned int i;
	u32 val;
	int ret;

	cesta->perf = qcom_cesta_perf(pcie);

	ret = crm_hw_vote_result(cesta->crm, cesta->perf, cesta->perf, 0, &result);
	if (ret) {
		if (result.stage == CRM_REQUESTED) {
			cesta->pending_bank = result.target;
			cesta->state = CESTA_START_PENDING;
		} else {
			cesta->state = CESTA_RELEASED;
		}

		/*
		 * Endpoint drivers that probe from now on must not count on
		 * the link being kept through suspend.
		 */
		pci->pp.bridge->suspend_keeps_link = 0;
		pci->pp.bridge->suspend_keeps_link_always = 0;
		dev_warn(pci->dev, "CESTA not started: stage %u initial %#x/%#x target %#x busy %#x: %d\n",
			 result.stage, result.initial_update, result.initial_busy,
			 result.target, result.busy, ret);
		return;
	}

	cesta->bank = result.target;
	writel(0, cesta->sm + CESTA_SM_PWR_CTRL);
	writel(0, cesta->sm + CESTA_SM_PWR_MASK);
	for (i = 0; i < ARRAY_SIZE(data->seq); i++)
		writel(data->seq[i], cesta->sm + 4 * i);
	for (i = 0; i < ARRAY_SIZE(data->branch); i++)
		writel(data->branch[i], cesta->sm + CESTA_SM_BRANCH + 4 * i);
	writel(readl(cesta->sm + CESTA_SM_START) | BIT(0),
	       cesta->sm + CESTA_SM_START);

	val = readl(pcie->parf + PARF_CESTA_CFG);
	writel(val | CESTA_CLKREQ_SEL | CESTA_L1SUB_TIMEOUT_EN,
	       pcie->parf + PARF_CESTA_CFG);

	cesta->state = CESTA_ACTIVE;
}

/* Software still owns the RC. Drain both switches before any teardown. */
static int qcom_cesta_discharge(struct qcom_cesta *cesta)
{
	struct crm_result result;
	int ret;

	ret = crm_hw_confirm_bank(cesta->crm, cesta->pending_bank);
	if (ret)
		return ret;

	if (cesta->state == CESTA_START_PENDING) {
		ret = crm_hw_vote_result(cesta->crm, CRM_PERF_OFF, CRM_PERF_OFF,
					 cesta->pending_bank, &result);
		if (ret) {
			if (result.stage == CRM_REQUESTED) {
				cesta->pending_bank = result.target;
				cesta->state = CESTA_OFF_PENDING;
			}
			return ret;
		}
	}

	cesta->pending_bank = 0;
	cesta->state = CESTA_RELEASED;
	return 0;
}

int qcom_cesta_stop(struct qcom_pcie *pcie)
{
	struct crm_result result;
	struct qcom_cesta *cesta = pcie->cesta;
	int ret;

	if (!cesta)
		return 0;
	if (cesta->state == CESTA_BROKEN)
		return -EIO;
	if (qcom_cesta_pending(cesta))
		return qcom_cesta_discharge(cesta);
	if (!qcom_cesta_started(cesta))
		return 0;

	ret = crm_hw_vote_result(cesta->crm, CRM_PERF_OFF, CRM_PERF_OFF,
				 cesta->bank, &result);
	if (ret) {
		cesta->state = CESTA_BROKEN;
		dev_err(pcie->pci->dev, "CESTA release failed: stage %u target %#x: %d\n",
			result.stage, result.target, ret);
		return ret;
	}

	/*
	 * CESTA acknowledges the off vote but does not take the controller
	 * back afterwards: the link is no longer kept through suspend.
	 */
	cesta->bank = 0;
	cesta->state = CESTA_RELEASED;
	pcie->pci->pp.bridge->suspend_keeps_link = 0;
	pcie->pci->pp.bridge->suspend_keeps_link_always = 0;
	return 0;
}

/* End the keep-link session before any destructive host operation. */
int qcom_cesta_take_core(struct qcom_pcie *pcie)
{
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	int ret;

	if (!cesta)
		return 0;
	if (cesta->state == CESTA_BROKEN || cesta->state == CESTA_HELD || cesta->child)
		return -EBUSY;
	if (qcom_cesta_pending(cesta))
		return qcom_cesta_stop(pcie);
	if (cesta->vote == CESTA_SW)
		return 0;

	ret = crm_hw_check_d0(cesta->crm, cesta->bank, cesta->perf);
	if (ret)
		return ret;

	/* A retry after an ON check failed must not imply HW ownership. */
	if (cesta->vote == CESTA_HW)
		cesta->vote = CESTA_SW_REQUESTED;
	ret = dev_pm_genpd_set_hwmode(dev, false);
	if (ret)
		return ret;
	cesta->vote = CESTA_SW_UNVERIFIED;
	ret = dev_pm_genpd_check_hwmode_on(dev, false);
	if (!ret)
		cesta->vote = CESTA_SW;
	return ret;
}

/* CLKREQ# reaches CESTA through the PCIe PDC while the host sleeps */
static int qcom_cesta_route_wake(struct qcom_pcie *pcie, bool enable)
{
	struct qcom_cesta *cesta = pcie->cesta;
	const struct qcom_cesta_data *data = cesta->data;
	int ret;

	if (!enable) {
		int mux, pin;

		/* Mask first, then unwind both routes even on a partial failure. */
		ret = regmap_write(cesta->pdc, PCIE_PDC_IRQ_CFG(data->pdc_irq),
				   PCIE_PDC_EDGE_FALLING);
		mux = regmap_write(cesta->pdc, PCIE_PDC_IRQ_SELECT, 0);
		pin = msm_pin_wake(cesta->tlmm, data->clkreq_pin, false);
		return ret ?: mux ?: pin;
	}

	ret = msm_pin_wake(cesta->tlmm, data->clkreq_pin, true);
	if (ret)
		return ret;
	ret = regmap_write(cesta->pdc, PCIE_PDC_IRQ_SELECT, data->pdc_mux);
	if (ret)
		return ret;

	return regmap_write(cesta->pdc, PCIE_PDC_IRQ_CFG(data->pdc_irq),
			    PCIE_PDC_EDGE_FALLING | PCIE_PDC_IRQ_ENABLE);
}

static void qcom_cesta_set_l1ss_timer(struct qcom_pcie *pcie, bool enable)
{
	u32 ticks;

	if (!enable) {
		writel(0, pcie->parf + PARF_L1SUB_AHB_CLK_MAX_TIMER);
		return;
	}

	/* 20 ticks per microsecond, the count the vendor driver programs */
	ticks = pcie->cesta->data->l1ss_timeout_us * 20;
	writel(L1SUB_TIMER_RESET, pcie->parf + PARF_L1SUB_AHB_CLK_MAX_TIMER);
	writel(L1SUB_TIMER_RESET | FIELD_PREP(L1SUB_TIMER_COUNT, ticks),
	       pcie->parf + PARF_L1SUB_AHB_CLK_MAX_TIMER);
}

/* Only the single-port, externally routed MSI topology is supported. */
static int qcom_cesta_notify(struct qcom_pcie *pcie, enum phy_pcie_state state)
{
	union phy_notify notify = { .pcie_state = state };
	struct qcom_pcie_port *port;

	if (!list_is_singular(&pcie->ports))
		return -EOPNOTSUPP;
	port = list_first_entry(&pcie->ports, struct qcom_pcie_port, list);
	if (!port->phy || !port->phy->ops->notify_phystate)
		return -EOPNOTSUPP;

	return phy_notify_state(port->phy, notify);
}

static void __iomem *qcom_cesta_no_config(struct pci_bus *bus, unsigned int devfn,
					 int where)
{
	return NULL;
}

static struct pci_ops qcom_cesta_blocked_ops = {
	.map_bus = qcom_cesta_no_config,
	.read = pci_generic_config_read,
	.write = pci_generic_config_write,
};

/*
 * System noirq: the children and the threaded global IRQ are quiesced.
 * Drain config cycles and close both buses under the same PCI lock. Do not
 * replace another driver's ops or allow a switch below the Root Port.
 */
static int qcom_cesta_block_locked(struct qcom_pcie *pcie)
{
	struct dw_pcie_rp *pp = &pcie->pci->pp;
	struct pci_bus *root = pp->bridge->bus, *child;
	struct qcom_cesta *cesta = pcie->cesta;
	unsigned long flags;
	int ret = -EBUSY;

	if (IS_ENABLED(CONFIG_PCI_LOCKLESS_CONFIG) || pp->use_imsi_rx || pp->ecam_enabled)
		return -EOPNOTSUPP;

	lockdep_assert_held_read(&pci_bus_sem);
	if (!list_is_singular(&root->children))
		goto out;
	child = list_first_entry(&root->children, struct pci_bus, node);
	if (!list_empty(&child->children) || !list_is_singular(&child->devices))
		goto out;

	if (pcie->bw_ep && list_first_entry(&child->devices, struct pci_dev, bus_list) !=
	    pcie->bw_ep)
		goto out;

	raw_spin_lock_irqsave(&pci_lock, flags);
	if (root->ops == pp->bridge->ops && child->ops == pp->bridge->child_ops) {
		cesta->child = child;
		get_device(&child->dev);
		root->ops = &qcom_cesta_blocked_ops;
		child->ops = &qcom_cesta_blocked_ops;
		ret = 0;
	}
	raw_spin_unlock_irqrestore(&pci_lock, flags);
out:
	return ret;
}

static int qcom_cesta_block(struct qcom_pcie *pcie)
{
	int ret;

	down_read(&pci_bus_sem);
	ret = qcom_cesta_block_locked(pcie);
	up_read(&pci_bus_sem);
	return ret;
}

static int qcom_cesta_unblock(struct qcom_pcie *pcie)
{
	struct pci_host_bridge *bridge = pcie->pci->pp.bridge;
	struct pci_bus *root = bridge->bus, *child = pcie->cesta->child;
	unsigned long flags;
	int ret = -EBUSY;

	raw_spin_lock_irqsave(&pci_lock, flags);
	if (root->ops == &qcom_cesta_blocked_ops && child->ops == &qcom_cesta_blocked_ops) {
		root->ops = bridge->ops;
		child->ops = bridge->child_ops;
		ret = 0;
	}
	raw_spin_unlock_irqrestore(&pci_lock, flags);
	if (!ret) {
		pcie->cesta->child = NULL;
		put_device(&child->dev);
	}
	return ret;
}

static int qcom_cesta_fail(struct qcom_pcie *pcie, int error)
{
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;

	cesta->state = CESTA_BROKEN;
	if (cesta->child) {
		put_device(&cesta->child->dev);
		cesta->child = NULL;
	}
	if (pcie->global_irq)
		disable_irq_nosync(pcie->global_irq);
	if (cesta->handoff.routed && qcom_cesta_route_wake(pcie, false))
		dev_err(dev, "Failed to release CLKREQ wake route\n");
	dev_err(dev, "CESTA: host access not confirmed: %d\n", error);
	return error;
}

static int qcom_cesta_step(struct qcom_pcie *pcie, enum crm_step step,
			   enum crm_stage *stage)
{
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	struct crm_result result;
	int ret;

	ret = crm_hw_transition(cesta->crm, step, cesta->perf, cesta->bank, &result);
	if (result.stage == CRM_ACKED)
		cesta->bank = result.target;
	if (stage)
		*stage = result.stage;
	if (result.polls)
		dev_dbg(dev, "CRM guard: %u polls, %llu ns\n", result.polls, result.elapsed_ns);
	if (ret)
		dev_err(dev, "CRM step %u stage %u initial %#x/%#x target %#x busy %#x: %d\n",
			step, result.stage, result.initial_update, result.initial_busy,
			result.target, result.busy, ret);
	return ret;
}

static int qcom_cesta_wait_link(struct qcom_pcie *pcie, u16 *lnksta)
{
	struct dw_pcie *pci = pcie->pci;
	u16 mask = PCI_EXP_LNKSTA_DLLLA;
	u16 status;
	int ret;

	/* For a link vote, wait for training to finish even if DLLLA is set. */
	if (lnksta && pci->pp.bridge->change_link_speed) {
		if (pcie->reset_failed)
			return -EIO;
		mask |= PCI_EXP_LNKSTA_LT;
	}

	ret = readw_poll_timeout_atomic(pci->dbi_base + pcie->cesta->lnksta, status,
					status == 0xffff ||
					(status & mask) == PCI_EXP_LNKSTA_DLLLA,
					10, 10000);
	if (ret)
		return ret;
	if (status == 0xffff)
		return -EIO;

	if (lnksta)
		*lnksta = status;

	return 0;
}

static int qcom_cesta_confirm_perf(struct qcom_pcie *pcie, u32 perf)
{
	struct qcom_cesta *cesta = pcie->cesta;
	int ret;

	ret = crm_hw_check_d0(cesta->crm, cesta->bank, perf);
	if (ret)
		return ret;

	return dev_pm_genpd_check_hwmode_on(pcie->pci->dev, qcom_cesta_hwmode(cesta));
}

static int qcom_cesta_confirm(struct qcom_pcie *pcie)
{
	return qcom_cesta_confirm_perf(pcie, pcie->cesta->perf);
}

int qcom_cesta_check_retained(struct qcom_pcie *pcie, u16 speed)
{
	struct qcom_cesta *cesta = pcie->cesta;

	if (!cesta || cesta->state != CESTA_ACTIVE ||
	    cesta->perf != CRM_PERF_GEN(max_t(u16, speed, 2)))
		return -EIO;
	return qcom_cesta_confirm(pcie);
}

/* Config is fenced. Use only the powered Root Port and the successful poll. */
static int qcom_cesta_check_limit(struct qcom_pcie *pcie, u16 status)
{
	struct qcom_cesta *cesta = pcie->cesta;
	u16 speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, status);
	u16 width = FIELD_GET(PCI_EXP_LNKSTA_NLW, status);
	u16 ctl;

	if (!pcie->bw_ep || cesta->perf != CRM_PERF_GEN(2) ||
	    !(status & PCI_EXP_LNKSTA_DLLLA) || (status & PCI_EXP_LNKSTA_LT) ||
	    !speed || speed > 2 || !width || width > 2 || qcom_cesta_confirm(pcie))
		return -EIO;
	ctl = readw(pcie->pci->dbi_base + cesta->lnksta - PCI_EXP_LNKSTA + PCI_EXP_LNKCTL2);
	return FIELD_GET(PCI_EXP_LNKCTL2_TLS, ctl) == speed ? 0 : -EIO;
}

static int qcom_cesta_wait_limited(struct qcom_pcie *pcie)
{
	u16 status;
	int ret;

	ret = qcom_cesta_wait_link(pcie, &status);
	return ret ?: qcom_cesta_check_limit(pcie, status);
}

/* Restore only the resources that entry attempted to release. */
static int qcom_cesta_reclaim(struct qcom_pcie *pcie, bool abort)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	u16 status;
	int ret;

	if (cesta->handoff.opp_off) {
		ret = qcom_pcie_set_max_opp(dev);
		if (ret)
			goto fail;
		cesta->handoff.opp_off = false;
	}
	if (cesta->handoff.cpu_off) {
		ret = icc_enable(pcie->icc_cpu);
		if (ret)
			goto fail;
		cesta->handoff.cpu_off = false;
	}
	if (cesta->handoff.mem_off) {
		ret = icc_enable(pcie->icc_mem);
		if (ret)
			goto fail;
		cesta->handoff.mem_off = false;
	}
	if (cesta->handoff.bw_off) {
		ret = qcom_cesta_step(pcie, CRM_EXIT_BW, NULL);
		if (ret)
			goto fail;
		cesta->handoff.bw_off = false;
	}
	if (cesta->handoff.mapped) {
		ret = qcom_cesta_step(pcie, CRM_EXIT_D0, NULL);
		if (ret)
			goto fail;
		cesta->handoff.mapped = false;
	} else {
		ret = crm_hw_check_d0(cesta->crm, cesta->bank, cesta->perf);
		if (ret)
			goto fail;
	}
	ret = dev_pm_genpd_check_hwmode_on(dev, true);
	if (ret)
		goto fail;
	if (cesta->handoff.clks_off) {
		ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
		if (ret)
			goto fail;
		cesta->handoff.clks_off = false;
	}
	ret = qcom_cesta_notify(pcie, abort ? PHY_PCIE_CESTA_ABORT : PHY_PCIE_CESTA_EXIT);
	if (ret) {
		/* QMP tracks partial votes. Never replay a CRM request here. */
		dev_warn(dev, "PHY restore failed: %d, rechecking D0\n", ret);
		ret = qcom_cesta_confirm(pcie);
		if (ret)
			goto fail;
		ret = qcom_cesta_notify(pcie, abort ? PHY_PCIE_CESTA_ABORT : PHY_PCIE_CESTA_EXIT);
		if (ret)
			goto fail;
	}
	qcom_cesta_set_l1ss_timer(pcie, false);
	ret = qcom_cesta_route_wake(pcie, false);
	if (ret)
		goto fail;
	cesta->handoff.routed = false;
	ret = qcom_cesta_wait_link(pcie, &status);
	if (ret)
		goto fail;
	if (pcie->bw_ep) {
		ret = qcom_cesta_check_limit(pcie, status);
		if (ret)
			goto fail;
		ret = qcom_pcie_cover_retained(pcie);
	} else {
		ret = qcom_pcie_vote_from_status(pcie, status);
	}
	if (ret)
		goto fail;
	ret = qcom_cesta_unblock(pcie);
	if (ret)
		goto fail;
	cesta->state = CESTA_ACTIVE;
	return 0;
fail:
	return qcom_cesta_fail(pcie, ret);
}

static int qcom_cesta_suspend(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	enum crm_stage stage;
	int ret, err;

	if (pcie->bw_ep)
		ret = qcom_cesta_wait_limited(pcie);
	else
		ret = qcom_cesta_wait_link(pcie, NULL);
	if (ret)
		goto fail;
	ret = qcom_cesta_notify(pcie, PHY_PCIE_CESTA_PREPARE);
	if (ret) {
		err = qcom_cesta_unblock(pcie);
		return err ? qcom_cesta_fail(pcie, err) : ret;
	}

	qcom_cesta_set_l1ss_timer(pcie, true);
	cesta->handoff.routed = true;
	ret = qcom_cesta_route_wake(pcie, true);
	if (ret)
		goto abort;

	ret = qcom_cesta_step(pcie, CRM_ENTER_MAP, &stage);
	if (ret)
		goto entry_error;
	cesta->handoff.mapped = true;
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	cesta->handoff.clks_off = true;
	ret = qcom_cesta_notify(pcie, PHY_PCIE_CESTA_ENTER);
	if (ret)
		goto abort;
	ret = qcom_cesta_step(pcie, CRM_ENTER_BW, &stage);
	if (ret)
		goto entry_error;
	cesta->handoff.bw_off = true;

	/* ICC changes its enable flag even if applying bandwidth fails. */
	cesta->handoff.mem_off = true;
	ret = icc_disable(pcie->icc_mem);
	if (ret)
		goto abort;
	cesta->handoff.cpu_off = true;
	ret = icc_disable(pcie->icc_cpu);
	if (ret)
		goto abort;
	if (pcie->use_pm_opp) {
		cesta->handoff.opp_off = true;
		ret = dev_pm_opp_set_opp(dev, NULL);
		if (ret)
			goto abort;
	}
	cesta->state = CESTA_HELD;
	return 0;

entry_error:
	/* Never counter-vote a switch that could still complete. */
	if (stage != CRM_PRECHECK)
		goto fail;
abort:
	err = qcom_cesta_reclaim(pcie, true);
	if (err)
		dev_err(dev, "CESTA rollback failed: %d (entry %d)\n", err, ret);
	return ret;
fail:
	return qcom_cesta_fail(pcie, ret);
}

struct qcom_pcie_ep_scan {
	bool kept;
	bool dropped;
};

static int qcom_pcie_ep_scan_one(struct pci_dev *pdev, void *data)
{
	struct qcom_pcie_ep_scan *scan = data;

	if (pci_is_bridge(pdev))
		return 0;

	/*
	 * Outside s2idle the PCI core has already marked an endpoint that was
	 * left in D0 as PCI_UNKNOWN.
	 */
	if (pdev->dev.driver && (pdev->current_state == PCI_D0 ||
				 pdev->current_state == PCI_UNKNOWN))
		scan->kept = true;
	else
		scan->dropped = true;

	return 0;
}

static int qcom_cesta_link(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 cap, status;

	cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	if (!cap)
		return -ENODEV;
	pcie->cesta->lnksta = cap + PCI_EXP_LNKSTA;
	status = readw(pci->dbi_base + pcie->cesta->lnksta);
	if (status == 0xffff)
		return -EIO;

	return !!(status & PCI_EXP_LNKSTA_DLLLA);
}

static int qcom_cesta_begin(struct qcom_pcie *pcie)
{
	struct qcom_cesta *cesta = pcie->cesta;
	int ret;

	if (qcom_cesta_hwmode(cesta))
		return 0;

	ret = dev_pm_genpd_set_hwmode(pcie->pci->dev, true);
	if (ret)
		return ret;
	cesta->vote = CESTA_HW;

	/* Never force a software vote if the new owner cannot confirm D0. */
	return qcom_cesta_confirm(pcie);
}

/* RC0 only. The GCC status window remains accessible across collapse. */
#define RC0_GCC_VOTE		0x5214c
#define RC0_GCC_GDSCR		0x6b004
#define RC0_GCC_CFG		0x6b008

static int qcom_off_domain(struct device *dev, bool down)
{
	struct generic_pm_domain *pd;
	struct platform_device *gcc;
	struct regmap *map;
	u32 vote, power, cfg;
	int i, ret;

	if (!down) {
		ret = dev_pm_genpd_check_hwmode_on(dev, false);
		if (ret)
			return ret;
	}
	/* A prior successful provider check established the genpd attachment. */
	pd = pd_to_genpd(dev->pm_domain);
	if (pd->device_count != 1 || !list_empty(&pd->parent_links) ||
	    dev_pm_genpd_get_hwmode(dev) != down ||
	    !of_device_is_compatible(pd->dev.of_node, "qcom,kaanapali-gcc") ||
	    strcmp(pd->name, "gcc_pcie_0_gdsc"))
		return -EBUSY;
	gcc = of_find_device_by_node(pd->dev.of_node);
	if (!gcc)
		return -ENODEV;
	map = dev_get_regmap(&gcc->dev, NULL);
	put_device(&gcc->dev);
	/* The attached domain pins its provider throughout system sleep. */
	if (!map)
		return -ENODEV;
	ret = regmap_read(map, RC0_GCC_VOTE, &vote);
	if (ret || vote == U32_MAX || !!(vote & BIT(0)) != down)
		return ret ?: -EIO;
	for (i = 0; i < 100; i++) {
		ret = regmap_read(map, RC0_GCC_GDSCR, &power);
		if (ret || power == U32_MAX)
			return ret ?: -EIO;
		ret = regmap_read(map, RC0_GCC_CFG, &cfg);
		if (ret || cfg == U32_MAX)
			return ret ?: -EIO;
		if (!!(power & BIT(31)) != down && !!(cfg & BIT(16)) != down &&
		    !!(cfg & BIT(15)) == down)
			break;
		if (!down)
			return -EIO;
		udelay(10);
	}
	ret = regmap_read(map, RC0_GCC_VOTE, &vote);
	if (ret || vote == U32_MAX || !!(vote & BIT(0)) != down)
		return ret ?: -EIO;
	return i == 100 ? -ETIMEDOUT : 0;
}

/* PCI must not restore a saved Gen3 target under the Gen2 restart vote. */
static bool qcom_off_saved_gen2(struct pci_dev *port)
{
	struct pci_cap_saved_state *saved = pci_find_saved_cap(port, PCI_CAP_ID_EXP);
	u16 *words;

	/* pci_save_pcie_state() saves LNKCTL2 as the sixth word. */
	if (!saved || saved->cap.size < 6 * sizeof(u16))
		return false;
	words = (u16 *)saved->cap.data;
	return FIELD_GET(PCI_EXP_LNKCTL2_TLS, words[5]) == 2;
}

static int qcom_off_link(struct qcom_pcie *pcie)
{
	struct qcom_cesta *c = pcie->cesta;
	u16 status, ctl, width;
	int ret;

	ret = qcom_cesta_confirm(pcie);
	if (ret)
		return ret;
	ret = qcom_cesta_link(pcie);
	if (ret <= 0)
		return ret ?: -ENOLINK;
	ret = qcom_cesta_wait_link(pcie, &status);
	if (ret)
		return ret;
	ctl = readw(pcie->pci->dbi_base + c->lnksta - PCI_EXP_LNKSTA + PCI_EXP_LNKCTL2);
	width = FIELD_GET(PCI_EXP_LNKSTA_NLW, status);
	if (!width || width > 2)
		return -EIO;
	if (FIELD_GET(PCI_EXP_LNKSTA_CLS, status) == 1 &&
	    FIELD_GET(PCI_EXP_LNKCTL2_TLS, ctl) == 1)
		return -ERANGE;
	if (FIELD_GET(PCI_EXP_LNKSTA_CLS, status) != 2 ||
	    FIELD_GET(PCI_EXP_LNKCTL2_TLS, ctl) != 2)
		return -EIO;
	return 0;
}

static int qcom_off_close(struct qcom_pcie *pcie)
{
	struct pci_bus *root = pcie->pci->pp.bridge->bus;
	struct pci_dev *port, *ep = pcie->off_ep;
	struct pci_bus *bus;
	u16 rp_pm, pm, cmd;
	int ret;

	lockdep_assert_held_read(&pci_bus_sem);
	if (!ep || !list_is_singular(&root->devices) || !list_is_singular(&root->children))
		return -EBUSY;
	bus = list_first_entry(&root->children, struct pci_bus, node);
	port = list_first_entry(&root->devices, struct pci_dev, bus_list);
	if (bus->self != port || !list_is_singular(&bus->devices) ||
	    !list_empty(&bus->children) ||
	    list_first_entry(&bus->devices, struct pci_dev, bus_list) != ep ||
	    !ep->dev.driver || pci_is_bridge(ep) || pci_channel_offline(ep) ||
	    pci_channel_offline(port) || !ep->pm_cap || !port->pm_cap ||
	    !ep->state_saved || !port->state_saved || !qcom_off_saved_gen2(port) ||
	    ep->current_state != PCI_D3hot || port->current_state != PCI_D3hot ||
	    device_may_wakeup(&ep->dev) || ep->no_d3cold || !ep->d3cold_allowed ||
	    port->no_d3cold || !port->d3cold_allowed)
		return -EBUSY;

	ret = qcom_cesta_confirm(pcie);
	if (!ret)
		ret = qcom_cesta_take_core(pcie);
	if (ret)
		goto isolate;
	ret = qcom_off_domain(pcie->pci->dev, false);
	if (ret)
		goto isolate;
	ret = qcom_off_link(pcie);
	if (ret == -ERANGE)
		return -EBUSY;
	if (ret)
		goto isolate;
	if (pci_read_config_word(port, port->pm_cap + PCI_PM_CTRL, &rp_pm) ||
	    rp_pm == 0xffff ||
	    pci_read_config_word(ep, ep->pm_cap + PCI_PM_CTRL, &pm) || pm == 0xffff ||
	    pci_read_config_word(ep, PCI_COMMAND, &cmd) || cmd == 0xffff) {
		ret = -EIO;
		goto isolate;
	}
	if ((rp_pm & PCI_PM_CTRL_STATE_MASK) != PCI_D3hot ||
	    (pm & PCI_PM_CTRL_STATE_MASK) != PCI_D3hot ||
	    (pm & PCI_PM_CTRL_PME_ENABLE) || (cmd & PCI_COMMAND_MASTER))
		return -EBUSY;
	return qcom_cesta_block_locked(pcie);

isolate:
	/* Even an aborted suspend is followed by child config restore. */
	if (qcom_cesta_block_locked(pcie))
		dev_err(pcie->pci->dev, "Failed to fence PCI config access\n");
	return qcom_cesta_fail(pcie, ret);
}

static int qcom_off_collapse(struct qcom_pcie *pcie)
{
	struct qcom_cesta *c = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	struct crm_result result;
	int ret;

	ret = qcom_pcie_off_stop(pcie);
	if (ret)
		return ret;
	ret = crm_hw_vote_result(c->crm, CRM_PERF_OFF, CRM_PERF_OFF, c->bank, &result);
	if (ret || result.stage != CRM_ACKED || result.target != 3 - c->bank)
		return ret ?: -EIO;
	ret = crm_hw_off_accepted(c->crm, result.target);
	if (!ret)
		ret = qcom_off_domain(dev, false);
	if (!ret)
		ret = dev_pm_genpd_set_hwmode(dev, true);
	if (ret)
		return ret;
	c->vote = CESTA_HW;
	ret = qcom_off_domain(dev, true);
	if (!ret)
		ret = crm_hw_off_status(c->crm, false);
	if (!ret)
		ret = qcom_off_domain(dev, true);
	if (ret)
		return ret;
	c->bank = result.target;
	c->state = CESTA_OFF;
	return 0;
}

static int qcom_cesta_off_suspend(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct qcom_cesta *c = pcie->cesta;
	struct dw_pcie *pci = pcie->pci;
	struct qcom_pcie_port *port;
	bool pme;
	int ret;

	if (!pcie->off_ep || !pcie->pm_transition || !pcie->speed_suspended ||
	    !pcie->speed_ready || !pcie->use_pm_opp || pcie->bw_ep || pcie->bw_lost ||
	    pcie->reset_failed || pcie->reset_unpowered || pcie->wake_armed ||
	    pcie->drv_active || pci->suspended || c->state != CESTA_ACTIVE ||
	    c->child || c->pending_bank || qcom_cesta_return_pending(c) ||
	    c->perf != CRM_PERF_GEN(2) || c->handoff.opp_off || c->handoff.mapped ||
	    c->handoff.routed || c->handoff.bw_off || c->handoff.clks_off ||
	    c->handoff.mem_off || c->handoff.cpu_off ||
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE || !qcom_pcie_off_supported(pcie) ||
	    !pci_host_common_d3cold_possible(pci->pp.bridge, &pme) || pme)
		return -EBUSY;

	down_read(&pci_bus_sem);
	mutex_lock(&pcie->reset_lock);
	ret = qcom_off_close(pcie);
	mutex_unlock(&pcie->reset_lock);
	up_read(&pci_bus_sem);
	if (ret)
		return ret;

	/* Once PME is sent, even a timeout may be followed by late L2. */
	ret = qcom_off_collapse(pcie);
	if (ret)
		goto fail;
	port = list_first_entry(&pcie->ports, struct qcom_pcie_port, list);
	ret = phy_power_off(port->phy);
	if (ret)
		goto fail;
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	ret = regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret)
		goto fail;
	pci->suspended = true;
	c->handoff.opp_off = true;
	ret = dev_pm_opp_set_opp(pci->dev, NULL);
	if (!ret)
		return 0;
fail:
	return qcom_cesta_fail(pcie, ret);
}

static int qcom_off_reclaim(struct qcom_pcie *pcie)
{
	struct qcom_cesta *c = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	int ret;

	ret = qcom_pcie_set_max_opp(dev);
	if (ret)
		return ret;
	c->handoff.opp_off = false;
	c->vote = CESTA_SW_REQUESTED;
	ret = dev_pm_genpd_set_hwmode(dev, false);
	if (ret)
		return ret;
	c->vote = CESTA_SW_UNVERIFIED;
	ret = qcom_off_domain(dev, false);
	if (ret)
		return ret;
	c->vote = CESTA_SW;
	ret = crm_hw_restart(c->crm, c->bank);
	if (ret)
		return ret;
	c->bank = 3 - c->bank;
	return qcom_pcie_off_start(pcie);
}

static int qcom_off_route(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct qcom_cesta *c = pcie->cesta;
	u32 mask = CESTA_CLKREQ_SEL | CESTA_L1SUB_TIMEOUT_EN;
	u32 val;
	u16 ctl;
	int ret;

	ret = qcom_off_link(pcie);
	if (ret)
		return ret;
	ctl = dw_pcie_readw_dbi(pci, c->lnksta - PCI_EXP_LNKSTA + PCI_EXP_LNKCTL);
	if ((ctl & PCI_EXP_LNKCTL_ASPMC) || dw_pcie_get_ltssm(pci) != DW_PCIE_LTSSM_L0)
		return -ENOLINK;
	ret = qcom_cesta_confirm(pcie);
	if (!ret)
		ret = crm_hw_confirm_bank(c->crm, c->bank);
	if (ret || dw_pcie_get_ltssm(pci) != DW_PCIE_LTSSM_L0)
		return ret ?: -ENOLINK;

	/* The SM survived. Restore routing only, not its program or D0 vote. */
	val = readl(pcie->parf + PARF_CESTA_CFG);
	if (val == U32_MAX)
		return -EIO;
	writel(val | mask, pcie->parf + PARF_CESTA_CFG);
	val = readl(pcie->parf + PARF_CESTA_CFG);
	if (val == U32_MAX || (val & mask) != mask)
		return -EIO;
	return qcom_pcie_off_irq(pcie);
}

static int qcom_cesta_off_resume(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct qcom_cesta *c = pcie->cesta;
	int ret;

	if (!pcie->off_ep || !pcie->pm_transition || !pcie->speed_suspended ||
	    pcie->speed_ready || !pci->suspended || !c->handoff.opp_off ||
	    !c->child || c->vote != CESTA_HW || (c->bank != 1 && c->bank != 2) ||
	    c->perf != CRM_PERF_GEN(2) || c->pending_bank || pcie->bw_ep ||
	    pcie->reset_failed || pcie->reset_unpowered || !qcom_pcie_off_supported(pcie) ||
	    pci->pp.bridge->bus->ops != &qcom_cesta_blocked_ops ||
	    c->child->ops != &qcom_cesta_blocked_ops)
		return qcom_cesta_fail(pcie, -EIO);

	ret = qcom_off_reclaim(pcie);
	if (!ret)
		ret = qcom_off_route(pcie);
	if (!ret)
		ret = qcom_off_link(pcie);
	if (!ret)
		ret = qcom_pcie_cover_retained(pcie);
	if (!ret)
		ret = qcom_off_link(pcie);
	if (!ret)
		ret = crm_hw_confirm_bank(c->crm, c->bank);
	if (!ret)
		ret = qcom_off_link(pcie);
	if (!ret)
		ret = qcom_cesta_unblock(pcie);
	if (ret)
		return qcom_cesta_fail(pcie, ret);
	pci->suspended = false;
	pcie->speed_ready = true;
	c->state = CESTA_ACTIVE;
	return 0;
}

/* An active SM needs explicit shutdown permission or a retained endpoint. */
int qcom_cesta_suspend_noirq(struct qcom_pcie *pcie)
{
	struct qcom_pcie_ep_scan scan = {};
	struct qcom_cesta *cesta = pcie->cesta;
	int ret;

	if (cesta->state == CESTA_BROKEN)
		return -EIO;
	if (pcie->off_ep)
		return pcie->off_committed ? qcom_cesta_off_suspend(pcie) : -EBUSY;
	if (cesta->state == CESTA_OFF || qcom_cesta_pending(cesta))
		return -EBUSY;
	if (qcom_cesta_return_pending(cesta)) {
		ret = qcom_cesta_take_core(pcie);
		if (ret)
			return ret;
	}

	pci_walk_bus(pcie->pci->pp.bridge->bus, qcom_pcie_ep_scan_one, &scan);
	if (pcie->bw_lost || (pcie->bw_ep && !scan.kept))
		return -EBUSY;
	if (!scan.kept)
		return qcom_cesta_started(cesta) ? -EBUSY : 1;
	if (!qcom_cesta_started(cesta) || scan.dropped ||
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		return -EBUSY;
	if (pcie->pci->max_link_speed > 2 && !pcie->bw_ep)
		return -EBUSY;
	if (cesta->perf != CRM_PERF_GEN(2))
		return -EOPNOTSUPP;

	/* Quiesce config before changing ownership, with link IRQs suspended. */
	ret = qcom_cesta_block(pcie);
	if (ret)
		return ret;
	ret = qcom_cesta_confirm(pcie);
	if (ret)
		return qcom_cesta_fail(pcie, ret);
	ret = qcom_cesta_link(pcie);
	if (ret <= 0)
		return qcom_cesta_fail(pcie, ret ?: -ENOLINK);
	if (pcie->bw_ep) {
		ret = qcom_cesta_wait_limited(pcie);
		if (ret)
			return qcom_cesta_fail(pcie, ret);
	}
	ret = qcom_cesta_begin(pcie);
	if (ret)
		return qcom_cesta_fail(pcie, ret);

	return qcom_cesta_suspend(pcie);
}

int qcom_cesta_resume_noirq(struct qcom_pcie *pcie)
{
	if (pcie->cesta->state == CESTA_OFF)
		return qcom_cesta_off_resume(pcie);
	return qcom_cesta_reclaim(pcie, false);
}

void qcom_cesta_post_init(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	/*
	 * CESTA needs a running link: it takes over in the state the link
	 * is in, and the CRM vote does not complete before the PHY is up.
	 */
	if (pcie->cesta && pcie->cesta->state == CESTA_INIT && dw_pcie_link_up(pci))
		qcom_cesta_start(pcie);
}

bool qcom_cesta_keeps_link(const struct qcom_cesta *cesta)
{
	return cesta && (cesta->state == CESTA_INIT || qcom_cesta_started(cesta));
}

bool qcom_cesta_broken(const struct qcom_cesta *cesta)
{
	return cesta && cesta->state == CESTA_BROKEN;
}

bool qcom_cesta_irq_blocked(const struct qcom_cesta *cesta)
{
	return cesta && (cesta->state == CESTA_BROKEN || cesta->child);
}

bool qcom_cesta_held(const struct qcom_cesta *cesta)
{
	return cesta && (cesta->state == CESTA_HELD || cesta->state == CESTA_OFF);
}

bool qcom_cesta_speed_available(const struct qcom_cesta *cesta)
{
	return !cesta || !(qcom_cesta_broken(cesta) || qcom_cesta_held(cesta) ||
			   cesta->child || qcom_cesta_pending(cesta) ||
			   qcom_cesta_return_pending(cesta));
}

int qcom_cesta_check_speed(struct qcom_pcie *pcie)
{
	if (pcie->cesta && pcie->pci->max_link_speed == 3 &&
	    pcie->cesta->state != CESTA_ACTIVE)
		return -EOPNOTSUPP;
	if (pcie->cesta && qcom_cesta_started(pcie->cesta))
		return qcom_cesta_confirm(pcie);

	return 0;
}

/*
 * The host covers the link with OPP/ICC before raising the D0 vote and
 * verifies the lower link speed before reducing it. Never counter-vote a
 * request which could still complete. Only the host initiates a retrain.
 */
int qcom_cesta_set_perf(struct qcom_pcie *pcie, u32 gen)
{
	struct qcom_cesta *cesta = pcie->cesta;
	struct crm_result result;
	u32 perf = CRM_PERF_GEN(gen);
	int ret;

	lockdep_assert_held(&pcie->reset_lock);
	if (!cesta || gen < 2 || gen > 3 || gen > pcie->pci->max_link_speed)
		return -EOPNOTSUPP;
	if (cesta->state == CESTA_BROKEN)
		return -ENOTRECOVERABLE;
	if (cesta->state != CESTA_ACTIVE || !qcom_cesta_speed_available(cesta))
		return -EBUSY;

	ret = qcom_cesta_confirm(pcie);
	if (ret)
		goto fail;
	if (perf == cesta->perf)
		return 0;

	ret = crm_hw_vote_result(cesta->crm, perf, perf, cesta->bank, &result);
	if (ret) {
		dev_err(pcie->pci->dev, "D0 change failed at stage %u, bank %#x -> %#x: %d\n",
			result.stage, result.initial_update, result.target, ret);
		if (result.stage == CRM_PRECHECK && !qcom_cesta_confirm(pcie))
			return ret;
		goto fail;
	}

	cesta->bank = result.target;
	ret = qcom_cesta_confirm_perf(pcie, perf);
	if (ret)
		goto fail;
	cesta->perf = perf;
	return 0;

fail:
	qcom_cesta_fail(pcie, ret);
	return -ENOTRECOVERABLE;
}
