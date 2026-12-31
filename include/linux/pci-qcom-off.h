/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_PCI_QCOM_OFF_H
#define _LINUX_PCI_QCOM_OFF_H

#include <linux/pci.h>

#if IS_REACHABLE(CONFIG_PCIE_QCOM) && IS_ENABLED(CONFIG_PCIE_QCOM_CESTA)
int qcom_pcie_off_prepare(struct pci_dev *ep);
int qcom_pcie_off_ready(struct pci_dev *ep);
bool qcom_pcie_off_access_ok(struct pci_dev *ep);
#else
static inline int qcom_pcie_off_prepare(struct pci_dev *ep)
{
	return -EOPNOTSUPP;
}

static inline int qcom_pcie_off_ready(struct pci_dev *ep)
{
	return -EOPNOTSUPP;
}

static inline bool qcom_pcie_off_access_ok(struct pci_dev *ep)
{
	return false;
}
#endif
#endif
