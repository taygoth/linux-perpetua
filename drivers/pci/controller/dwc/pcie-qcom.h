/* SPDX-License-Identifier: GPL-2.0 */
#ifndef PCIE_QCOM_H
#define PCIE_QCOM_H

#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/types.h>

struct pci_dev;
struct dw_pcie_rp;

int dw_pcie_setup_rc_gen2(struct dw_pcie_rp *pp);

int qcom_pcie_off_prepare(struct pci_dev *ep);
int qcom_pcie_off_ready(struct pci_dev *ep);
bool qcom_pcie_off_access_ok(struct pci_dev *ep);

struct qcom_pcie_resources_1_0_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *core;
	struct regulator *vdda;
};

#define QCOM_PCIE_2_1_0_MAX_RESETS		6
#define QCOM_PCIE_2_1_0_MAX_SUPPLY		3
struct qcom_pcie_resources_2_1_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_1_0_MAX_RESETS];
	int num_resets;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_1_0_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_2_MAX_SUPPLY		2
struct qcom_pcie_resources_2_3_2 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_3_2_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_3_MAX_RESETS		7
struct qcom_pcie_resources_2_3_3 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data rst[QCOM_PCIE_2_3_3_MAX_RESETS];
};

#define QCOM_PCIE_2_4_0_MAX_RESETS		12
struct qcom_pcie_resources_2_4_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_4_0_MAX_RESETS];
	int num_resets;
};

#define QCOM_PCIE_2_7_0_MAX_SUPPLIES		2
struct qcom_pcie_resources_2_7_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_7_0_MAX_SUPPLIES];
	struct reset_control *rst;
};

struct qcom_pcie_resources_2_9_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst;
};

union qcom_pcie_resources {
	struct qcom_pcie_resources_1_0_0 v1_0_0;
	struct qcom_pcie_resources_2_1_0 v2_1_0;
	struct qcom_pcie_resources_2_3_2 v2_3_2;
	struct qcom_pcie_resources_2_3_3 v2_3_3;
	struct qcom_pcie_resources_2_4_0 v2_4_0;
	struct qcom_pcie_resources_2_7_0 v2_7_0;
	struct qcom_pcie_resources_2_9_0 v2_9_0;
};

struct qcom_pcie_port {
	struct list_head list;
	struct phy *phy;
	u32 l1ss_t_power_on;
	struct list_head perst;
};

struct qcom_pcie {
	struct dw_pcie *pci;
	void __iomem *parf;			/* DT parf */
	void __iomem *mhi;
	union qcom_pcie_resources res;
	struct icc_path *icc_mem;
	struct icc_path *icc_cpu;
	const struct qcom_pcie_cfg *cfg;
	struct dentry *debugfs;
	struct list_head ports;
	struct gpio_desc *reset;
	int global_irq;
	bool use_pm_opp;
	bool is_usb4;
	int drv_id;			/* PCIe DRV device id, <0 without */
	bool drv_active;
	int wake_irq;
	bool wake_armed;
	struct mutex reset_lock;
	/* One retained link, serialized by reset_lock. */
	struct pci_dev *off_ep;
	bool off_committed;
	bool off_hp_fenced;
	u8 off_hp_devfn;
	struct pci_dev *bw_ep;
	u64 bw_serial;
	u16 bw_speed;
	u8 bw_width;
	bool bw_lost;
	bool speed_ready;
	bool speed_suspended;
	bool reset_failed;
	bool reset_unpowered;
	bool pm_transition;
	struct qcom_cesta *cesta;
};

bool qcom_pcie_off_supported(struct qcom_pcie *pcie);
int qcom_pcie_off_stop(struct qcom_pcie *pcie);
int qcom_pcie_off_start(struct qcom_pcie *pcie);
int qcom_pcie_off_irq(struct qcom_pcie *pcie);
int qcom_pcie_set_max_opp(struct device *dev);
int qcom_pcie_cover_retained(struct qcom_pcie *pcie);
int qcom_pcie_vote_from_status(struct qcom_pcie *pcie, u16 status);

#endif
