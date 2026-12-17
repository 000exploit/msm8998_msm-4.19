// SPDX-License-Identifier: GPL-2.0-only
#include <soc/qcom/mpm.h>

const struct mpm_pin mpm_msm8998_gic_chip_data[] = {
	{31, 212}, /* usb30_power_event_irq */
	{2, 216},  /* tsens1_upper_lower_int */
	{52, 275}, /* qmp_usb3_lfps_rxterm_irq_cx */
	{87, 358}, /* ee0_apps_hlos_spmi_periph_irq */
	{79, 379}, /* qusb2phy_intr dm */
	{81, 379}, /* qusb2phy_intr dp */
	{80, 384}, /* sp_rmb_sp2soc_irq */
	{-1},
};
