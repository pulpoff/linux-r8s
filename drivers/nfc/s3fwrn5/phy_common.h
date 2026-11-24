/* SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Link Layer for Samsung S3FWRN5 NCI based Driver
 *
 * Copyright (C) 2015 Samsung Electronics
 * Robert Baldyga <r.baldyga@samsung.com>
 * Copyright (C) 2020 Samsung Electronics
 * Bongsu Jeon <bongsu.jeon@samsung.com>
 */

#ifndef __NFC_S3FWRN5_PHY_COMMON_H
#define __NFC_S3FWRN5_PHY_COMMON_H

#include <linux/mutex.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>
#include <net/nfc/nci_core.h>

#include "s3fwrn5.h"

#define S3FWRN5_EN_WAIT_TIME 20
/* PVDD up before the chip leaves power-down (stock sec_nfc: 25 ms) */
#define S3FWRN5_PVDD_WAIT_TIME 25
/*
 * The S3NRN4V's hold in power-down and its settle time after leaving it.
 * Stock sec_nfc holds VEN off for SEC_NFC_VEN_WAIT_TIME (20 ms; 150 ms
 * with CONFIG_SEC_NFC_MARGINTIME) and waits half that after releasing
 * it, its HAL another 10 ms. Take the margin build's figure, both sides.
 */
#define S3NRN4V_EN_WAIT_TIME 150

struct phy_common {
	struct nci_dev *ndev;

	struct gpio_desc *gpio_en;
	struct gpio_desc *gpio_fw_wake;

	/* optional: switched with the chip, under mutex */
	struct regulator *pvdd;
	bool pvdd_on;

	struct mutex mutex;

	enum s3fwrn5_mode mode;

	/* power-down hold and settle time, ms; 0 = S3FWRN5_EN_WAIT_TIME */
	unsigned int en_wait_ms;
};

void s3fwrn5_phy_set_wake(void *phy_id, bool wake);
bool s3fwrn5_phy_power_ctrl(struct phy_common *phy, enum s3fwrn5_mode mode);
void s3fwrn5_phy_set_mode(void *phy_id, enum s3fwrn5_mode mode);
enum s3fwrn5_mode s3fwrn5_phy_get_mode(void *phy_id);

#endif /* __NFC_S3FWRN5_PHY_COMMON_H */
