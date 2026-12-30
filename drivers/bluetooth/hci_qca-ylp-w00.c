// SPDX-License-Identifier: GPL-2.0-only
/*
 * Honor YLP-W00 WCN7861 (Peach) Bluetooth peripheral protocol and board data.
 */
#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "hci_uart.h"
#include "hci_qca-internal.h"
#include "hci_qca-ylp-w00.h"

const struct qca_device_data hci_qca_ylp_w00_soc_data __maybe_unused = {
	.soc_type = QCA_WCN7861,
	.vregs = (struct qca_vreg []) {
		{ "vddio", 5000 },
		{ "vddaon", 26000 },
		{ "vdddig", 126000 },
		{ "vddrfa0p8", 102000 },
		{ "vddrfa1p2", 257000 },
		{ "vddrfa1p9", 302000 },
	},
	.num_vregs = 6,
	.capabilities = QCA_CAP_WIDEBAND_SPEECH | QCA_CAP_VALID_LE_STATES |
			QCA_CAP_HFP_HW_OFFLOAD,
};

bool hci_qca_ylp_w00_wake_ack(struct hci_uart *hu)
{
	struct hci_qca_ylp_w00_peri *peri = hci_qca_ylp_w00_get_peri(hu);

	if (peri->state != HCI_QCA_YLP_W00_PERI_WAKE)
		return false;

	complete(&peri->done);
	return true;
}

int hci_qca_ylp_w00_recv_peripheral(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct hci_uart *hu = hci_get_drvdata(hdev);
	struct hci_qca_ylp_w00_peri *peri = hci_qca_ylp_w00_get_peri(hu);
	const u8 *data = skb->data;

	/* H4 has removed the packet type: host ID, event, length, vendor ID. */
	if (skb->len < 7 || data[0] || data[1] != 0xff || data[3] != 0xf0)
		goto free;

	if ((peri->notify == HCI_QCA_YLP_W00_PERI_NOTIFY_PATCH &&
	     data[4] == 3 && data[5] == 0 && data[6] == 0) ||
	    (peri->notify == HCI_QCA_YLP_W00_PERI_NOTIFY_TME &&
	     data[4] == 3 && data[5] == 0 && data[6] == 3) ||
	    (peri->notify == HCI_QCA_YLP_W00_PERI_NOTIFY_ACTIVATE &&
	     data[4] == 2 && data[5] == 1 && data[6] == 1))
		complete(&peri->ready);

	if (peri->state != HCI_QCA_YLP_W00_PERI_COMMAND)
		goto free;

	/* Activate uses command status, followed by an async notification. */
	if (peri->opcode == HCI_QCA_YLP_W00_PERI_GENERAL_OPCODE &&
	    peri->subopcode == 0 && skb->len >= 9 && data[4] == 0 &&
	    get_unaligned_le16(data + 7) == HCI_QCA_YLP_W00_PERI_GENERAL_OPCODE) {
		peri->status = data[5];
		complete(&peri->done);
		goto free;
	}

	if (skb->len < 10 || data[4] != 1 ||
	    get_unaligned_le16(data + 6) != peri->opcode ||
	    data[9] != peri->subopcode)
		goto free;

	if (peri->opcode == HCI_QCA_YLP_W00_PERI_EDL_OPCODE) {
		if (skb->len < 11 || data[10] != peri->ssid)
			goto free;
		if (data[9] == 5)
			peri->supported = !data[8] && skb->len >= 24 &&
				get_unaligned_le32(data + 11) == 0x21 &&
				get_unaligned_le16(data + 17) == 0x200 &&
				get_unaligned_le32(data + 19) == 0x40210200;
	}
	peri->status = data[8];
	complete(&peri->done);
free:
	kfree_skb(skb);
	return 0;
}

static int hci_qca_ylp_w00_peri_request(struct hci_uart *hu, const u8 *cmd,
					size_t len, unsigned int speed,
					bool wait)
{
	struct hci_qca_ylp_w00_peri *peri = hci_qca_ylp_w00_get_peri(hu);
	struct sk_buff *skb;
	int ret;

	skb = bt_skb_alloc(len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	skb_put_data(skb, cmd, len);
	reinit_completion(&peri->done);
	peri->opcode = get_unaligned_le16(cmd + 2);
	peri->subopcode = cmd[5];
	peri->ssid = len > 6 ? cmd[6] : 0;
	peri->status = 0xff;
	peri->state = HCI_QCA_YLP_W00_PERI_COMMAND;
	if (speed)
		hci_uart_set_flow_control(hu, true);
	hci_qca_tx_queue(hu, skb);
	if (speed) {
		ret = hci_uart_wait_until_sent(hu);
		if (ret) {
			hci_uart_set_flow_control(hu, false);
			return ret;
		}
		serdev_device_wait_until_sent(hu->serdev, msecs_to_jiffies(100));
		msleep(20);
		ret = serdev_device_set_baudrate(hu->serdev, speed);
		hci_uart_set_flow_control(hu, false);
		if (ret != speed)
			return -EINVAL;
	}
	if (!wait)
		return 0;
	ret = wait_for_completion_timeout(&peri->done, msecs_to_jiffies(3000));
	peri->state = HCI_QCA_YLP_W00_PERI_IDLE;
	return ret ? peri->status : -ETIMEDOUT;
}

static int hci_qca_ylp_w00_peri_download(struct hci_uart *hu, const char *name,
					 enum hci_qca_ylp_w00_peri_firmware type)
{
	const struct firmware *fw;
	u8 cmd[HCI_QCA_YLP_W00_PERI_SEGMENT_SIZE + 8] = {
		HCI_QCA_YLP_W00_PERI_COMMAND_PKT, 0, 0xf0, 0xff, 0, 6, 0, 0
	};
	u8 *data;
	bool nvm = type == HCI_QCA_YLP_W00_PERI_NVM;
	bool tme = type == HCI_QCA_YLP_W00_PERI_TME;
	size_t offset, len;
	int ret;

	ret = request_firmware(&fw, name, &hu->serdev->dev);
	if (ret)
		return ret;
	if (fw->size < 24 || fw->size > 65536 ||
	    (tme ? (memcmp(fw->data, ELFMAG, SELFMAG) ||
		    fw->data[EI_CLASS] != ELFCLASS32 ||
		    fw->data[EI_DATA] != ELFDATA2LSB) :
	     (fw->data[0] != (nvm ? 2 : 1) ||
	      (get_unaligned_le32(fw->data) >> 8) != fw->size - 4 ||
	      (!nvm && (get_unaligned_le16(fw->data + 16) != 0x21 ||
			get_unaligned_le16(fw->data + 18) != 0x200 || fw->data[14] != 3))))) {
		ret = -EINVAL;
		goto release;
	}
	cmd[6] = tme ? 3 : 0;
	data = kmemdup(fw->data, fw->size, GFP_KERNEL);
	if (!data) {
		ret = -ENOMEM;
		goto release;
	}
	if (nvm) {
		for (offset = 4; offset < fw->size; offset += 12 + len) {
			u16 tag;

			if (fw->size - offset < 12) {
				ret = -EINVAL;
				goto free;
			}
			tag = get_unaligned_le16(data + offset);
			len = get_unaligned_le16(data + offset + 2);
			if (len > fw->size - offset - 12 ||
			    ((tag == 17 || tag == 27) && len < 2)) {
				ret = -EINVAL;
				goto free;
			}
			if (tag == 17)
				data[offset + 13] = BTQCA_YLP_W00_BAUDRATE_8000000;
			if (tag == 27)
				data[offset + 13] |= 1;
		}
	}
	for (offset = 0; offset < fw->size; offset += len) {
		len = min_t(size_t, HCI_QCA_YLP_W00_PERI_SEGMENT_SIZE,
			    fw->size - offset);
		cmd[4] = len + 3;
		cmd[7] = len;
		memcpy(cmd + 8, data + offset, len);
		ret = hci_qca_ylp_w00_peri_request(hu, cmd, len + 8, 0,
						   nvm || offset + len == fw->size);
		if (ret)
			break;
	}
free:
	kfree(data);
release:
	release_firmware(fw);
	return ret;
}

static int hci_qca_ylp_w00_peri_wake(struct hci_uart *hu)
{
	struct hci_qca_ylp_w00_peri *peri = hci_qca_ylp_w00_get_peri(hu);
	int ret;

	reinit_completion(&peri->done);
	peri->state = HCI_QCA_YLP_W00_PERI_WAKE;
	ret = hci_qca_send_ibs_cmd(HCI_IBS_WAKE_IND, hu);
	if (ret)
		return ret;
	hci_uart_tx_wakeup(hu);
	return wait_for_completion_timeout(&peri->done,
					   msecs_to_jiffies(100)) ? 0 : -ETIMEDOUT;
}

static int hci_qca_ylp_w00_peri_setup(struct hci_uart *hu)
{
	static const u8 version[] = { 0x31, 0x00, 0xf0, 0xff, 0x02, 0x05, 0x00 };
	static const u8 baud[] = { 0x31, 0x00, 0xf1, 0xff, 0x02, 0x02, 0x15 };
	static const u8 tme_version[] = { 0x31, 0, 0xf0, 0xff, 2, 5, 3 };
	static const u8 tme[] = { 0x31, 0, 0xf0, 0xff, 3, 8, 3, 0 };
	static const u8 activate[] = { 0x31, 0, 0xf1, 0xff, 3, 0, 1, 1 };
	static const u8 reset[] = { 0x31, 0, 0xf1, 0xff, 1, 3 };
	static const u8 arbitrate[] = { 0x31, 0x00, 0xf0, 0xff, 0x03, 0x08, 0x00, 0x00 };
	struct hci_qca_ylp_w00_peri *peri = hci_qca_ylp_w00_get_peri(hu);
	int ret;

	init_completion(&peri->done);
	init_completion(&peri->ready);
	ret = hci_qca_ylp_w00_peri_wake(hu);
	if (ret)
		return ret;
	ret = hci_qca_ylp_w00_peri_request(hu, version, sizeof(version), 0, true);
	if (ret)
		return ret;
	if (!peri->supported)
		return -ENODEV;
	ret = hci_qca_ylp_w00_peri_request(hu, baud, sizeof(baud), 8000000, true);
	if (ret != 1)
		return ret ? ret : -EIO;
	ret = hci_qca_ylp_w00_peri_request(hu, arbitrate, sizeof(arbitrate), 0, true);
	if (ret == HCI_QCA_YLP_W00_PERI_PATCHED)
		goto patched;
	if (ret)
		return ret;
	ret = hci_qca_ylp_w00_peri_download(hu, HCI_QCA_YLP_W00_FW_PERI_TLV,
					    HCI_QCA_YLP_W00_PERI_FIRMWARE);
	if (ret == -ENOENT)
		ret = hci_qca_ylp_w00_peri_download(hu, HCI_QCA_YLP_W00_FW_PERI_MBN,
						    HCI_QCA_YLP_W00_PERI_FIRMWARE);
	if (ret)
		return ret;
	ret = hci_qca_ylp_w00_peri_download(hu, HCI_QCA_YLP_W00_FW_PERI_NVM,
					    HCI_QCA_YLP_W00_PERI_NVM);
	if (ret)
		return ret;
	peri->notify = HCI_QCA_YLP_W00_PERI_NOTIFY_PATCH;
	ret = hci_qca_ylp_w00_peri_request(hu, reset, sizeof(reset), 0, true);
	if (ret)
		return ret;
	ret = wait_for_completion_timeout(&peri->ready, msecs_to_jiffies(3000));
	peri->notify = HCI_QCA_YLP_W00_PERI_NOTIFY_NONE;
	if (!ret)
		return -ETIMEDOUT;
patched:
	ret = hci_qca_ylp_w00_peri_wake(hu);
	if (ret)
		return ret;
	ret = hci_qca_ylp_w00_peri_request(hu, tme, sizeof(tme), 0, true);
	if (ret == 0 || ret == HCI_QCA_YLP_W00_PERI_PATCHED) {
		bool patched = ret == HCI_QCA_YLP_W00_PERI_PATCHED;

		peri->supported = false;
		ret = hci_qca_ylp_w00_peri_request(hu, tme_version,
						   sizeof(tme_version), 0, true);
		if (ret || !peri->supported)
			return ret < 0 ? ret : -ENODEV;
		if (!patched) {
			reinit_completion(&peri->ready);
			peri->notify = HCI_QCA_YLP_W00_PERI_NOTIFY_TME;
			ret = hci_qca_ylp_w00_peri_download(hu,
							    HCI_QCA_YLP_W00_FW_PERI_TME,
							    HCI_QCA_YLP_W00_PERI_TME);
			if (ret)
				return ret;
			ret = wait_for_completion_timeout(&peri->ready,
							  msecs_to_jiffies(3000));
			peri->notify = HCI_QCA_YLP_W00_PERI_NOTIFY_NONE;
			if (!ret)
				return -ETIMEDOUT;
		}
	} else if (ret != 5 && ret != 6) {
		return ret < 0 ? ret : -EOPNOTSUPP;
	}
	reinit_completion(&peri->ready);
	peri->notify = HCI_QCA_YLP_W00_PERI_NOTIFY_ACTIVATE;
	ret = hci_qca_ylp_w00_peri_request(hu, activate, sizeof(activate), 0, true);
	if (ret == HCI_QCA_YLP_W00_PERI_PATCHED)
		ret = 0;
	else if (!ret)
		ret = wait_for_completion_timeout(&peri->ready,
						  msecs_to_jiffies(3000)) ? 0 : -ETIMEDOUT;
	peri->notify = HCI_QCA_YLP_W00_PERI_NOTIFY_NONE;
	return ret;
}

int hci_qca_ylp_w00_peripheral_setup(struct hci_uart *hu)
{
	struct hci_qca_ylp_w00_peri *peri = hci_qca_ylp_w00_get_peri(hu);
	int ret;

	ret = hci_qca_ylp_w00_peri_setup(hu);
	peri->state = HCI_QCA_YLP_W00_PERI_IDLE;
	peri->notify = HCI_QCA_YLP_W00_PERI_NOTIFY_NONE;
	return ret;
}
