/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HCI_QCA_INTERNAL_H
#define HCI_QCA_INTERNAL_H

#include <linux/bits.h>
#include <linux/stddef.h>
#include <linux/types.h>

#include "btqca.h"

struct hci_uart;

/* HCI_IBS protocol messages */
#define HCI_IBS_SLEEP_IND	0xFE
#define HCI_IBS_WAKE_IND	0xFD
#define HCI_IBS_WAKE_ACK	0xFC

enum qca_capabilities {
	QCA_CAP_WIDEBAND_SPEECH = BIT(0),
	QCA_CAP_VALID_LE_STATES = BIT(1),
	QCA_CAP_HFP_HW_OFFLOAD  = BIT(2),
};

struct sk_buff;

/*
 * Voltage regulator information required for configuring the
 * QCA Bluetooth chipset
 */
struct qca_vreg {
	const char *name;
	unsigned int load_uA;
};

struct qca_device_data {
	enum qca_btsoc_type soc_type;
	struct qca_vreg *vregs;
	size_t num_vregs;
	u32 capabilities;
};

int hci_qca_send_ibs_cmd(u8 cmd, struct hci_uart *hu);
void hci_qca_tx_queue(struct hci_uart *hu, struct sk_buff *skb);

#endif /* HCI_QCA_INTERNAL_H */
