/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PCIE_QCOM_CESTA_H
#define PCIE_QCOM_CESTA_H

#include <linux/errno.h>
#include <linux/types.h>

struct platform_device;
struct qcom_pcie;
struct qcom_cesta;
struct qcom_cesta_data;

#if IS_ENABLED(CONFIG_PCIE_QCOM_CESTA)
extern const struct qcom_cesta_data qcom_cesta_kaanapali;
int qcom_cesta_probe(struct platform_device *pdev, struct qcom_pcie *pcie,
		     const struct qcom_cesta_data *data);
void qcom_cesta_post_init(struct qcom_pcie *pcie);
int qcom_cesta_take_core(struct qcom_pcie *pcie);
int qcom_cesta_stop(struct qcom_pcie *pcie);
bool qcom_cesta_keeps_link(const struct qcom_cesta *cesta);
bool qcom_cesta_broken(const struct qcom_cesta *cesta);
bool qcom_cesta_irq_blocked(const struct qcom_cesta *cesta);
bool qcom_cesta_held(const struct qcom_cesta *cesta);
bool qcom_cesta_speed_available(const struct qcom_cesta *cesta);
int qcom_cesta_check_speed(struct qcom_pcie *pcie);
int qcom_cesta_check_retained(struct qcom_pcie *pcie, u16 speed);
int qcom_cesta_set_perf(struct qcom_pcie *pcie, u32 gen);
int qcom_cesta_suspend_noirq(struct qcom_pcie *pcie);
int qcom_cesta_resume_noirq(struct qcom_pcie *pcie);
#else
static inline int qcom_cesta_probe(struct platform_device *pdev, struct qcom_pcie *pcie,
				   const struct qcom_cesta_data *data)
{
	return 0;
}

static inline void qcom_cesta_post_init(struct qcom_pcie *pcie)
{
}

static inline int qcom_cesta_take_core(struct qcom_pcie *pcie)
{
	return 0;
}

static inline int qcom_cesta_stop(struct qcom_pcie *pcie)
{
	return 0;
}

static inline bool qcom_cesta_keeps_link(const struct qcom_cesta *cesta)
{
	return false;
}

static inline bool qcom_cesta_broken(const struct qcom_cesta *cesta)
{
	return false;
}

static inline bool qcom_cesta_irq_blocked(const struct qcom_cesta *cesta)
{
	return false;
}

static inline bool qcom_cesta_held(const struct qcom_cesta *cesta)
{
	return false;
}

static inline bool qcom_cesta_speed_available(const struct qcom_cesta *cesta)
{
	return true;
}

static inline int qcom_cesta_check_speed(struct qcom_pcie *pcie)
{
	return 0;
}

static inline int qcom_cesta_check_retained(struct qcom_pcie *pcie, u16 speed)
{
	return -EOPNOTSUPP;
}

static inline int qcom_cesta_set_perf(struct qcom_pcie *pcie, u32 gen)
{
	return -EOPNOTSUPP;
}

static inline int qcom_cesta_suspend_noirq(struct qcom_pcie *pcie)
{
	return 1;
}

static inline int qcom_cesta_resume_noirq(struct qcom_pcie *pcie)
{
	return 0;
}
#endif

#endif
