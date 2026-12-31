/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_PCI_QCOM_HP_H
#define _LINUX_PCI_QCOM_HP_H

#include <linux/kconfig.h>
#include <linux/types.h>

struct pci_dev;

#if IS_ENABLED(CONFIG_PCIE_QCOM_CESTA)
bool qcom_pcie_hp_blocked(struct pci_dev *port);
#else
static inline bool qcom_pcie_hp_blocked(struct pci_dev *port)
{
	return false;
}
#endif

#endif
