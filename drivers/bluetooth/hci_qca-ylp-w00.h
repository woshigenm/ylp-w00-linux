/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Honor YLP-W00 WCN7861 (Peach) Bluetooth peripheral protocol and board data.
 */
#ifndef HCI_QCA_YLP_W00_H
#define HCI_QCA_YLP_W00_H

#include <linux/completion.h>
#include <linux/types.h>

#include "btqca-ylp-w00.h"
#include "hci_qca-internal.h"

/* Peripheral-controller protocol used before WCN7861 Bluetooth setup. */
#define HCI_QCA_YLP_W00_PERI_COMMAND_PKT	0x31
#define HCI_QCA_YLP_W00_PERI_EVENT_PKT		0x34
#define HCI_QCA_YLP_W00_PERI_EDL_OPCODE		0xfff0
#define HCI_QCA_YLP_W00_PERI_GENERAL_OPCODE	0xfff1
#define HCI_QCA_YLP_W00_PERI_SEGMENT_SIZE	243
#define HCI_QCA_YLP_W00_PERI_PATCHED		0x17

#define HCI_QCA_YLP_W00_FW_PERI_TLV	"qca/brhperifw20.tlv"
#define HCI_QCA_YLP_W00_FW_PERI_MBN	"qca/brhperifw20.mbn"
#define HCI_QCA_YLP_W00_FW_PERI_NVM	"qca/brhperinv20.bin"
#define HCI_QCA_YLP_W00_FW_PERI_TME	"qca/tmel_peach_20.elf"

enum hci_qca_ylp_w00_peri_state {
	HCI_QCA_YLP_W00_PERI_IDLE,
	HCI_QCA_YLP_W00_PERI_WAKE,
	HCI_QCA_YLP_W00_PERI_COMMAND,
};

enum hci_qca_ylp_w00_peri_notification {
	HCI_QCA_YLP_W00_PERI_NOTIFY_NONE,
	HCI_QCA_YLP_W00_PERI_NOTIFY_PATCH,
	HCI_QCA_YLP_W00_PERI_NOTIFY_ACTIVATE,
	HCI_QCA_YLP_W00_PERI_NOTIFY_TME,
};

enum hci_qca_ylp_w00_peri_firmware {
	HCI_QCA_YLP_W00_PERI_FIRMWARE,
	HCI_QCA_YLP_W00_PERI_NVM,
	HCI_QCA_YLP_W00_PERI_TME,
};

struct hci_qca_ylp_w00_peri {
	struct completion done;
	enum hci_qca_ylp_w00_peri_state state;
	u16 opcode;
	u8 subopcode;
	u8 status;
	u8 ssid;
	bool supported;
	enum hci_qca_ylp_w00_peri_notification notify;
	struct completion ready;
};

struct hci_dev;
struct sk_buff;

extern const struct qca_device_data hci_qca_ylp_w00_soc_data;

#define HCI_QCA_YLP_W00_OF_MATCH \
	{ .compatible = "qcom,wcn7861-bt", .data = &hci_qca_ylp_w00_soc_data }

static inline const char *
hci_qca_ylp_w00_soc_name(enum qca_btsoc_type soc_type)
{
	return btqca_ylp_w00_is_wcn7861(soc_type) ? "wcn7861" : NULL;
}

struct hci_qca_ylp_w00_peri *hci_qca_ylp_w00_get_peri(struct hci_uart *hu);
int hci_qca_ylp_w00_peripheral_setup(struct hci_uart *hu);
int hci_qca_ylp_w00_recv_peripheral(struct hci_dev *hdev, struct sk_buff *skb);
bool hci_qca_ylp_w00_wake_ack(struct hci_uart *hu);

#endif /* HCI_QCA_YLP_W00_H */
