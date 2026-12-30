/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Downstream PMIC GLINK UCSI firmware compatibility.
 *
 * Some Qualcomm firmware returns a short read-buffer response while keeping
 * ret_code at the end of the fixed-size response struct.  Complete the read
 * waiter with the available prefix instead of timing out; generic UCSI
 * operations remain in ucsi_glink.c.
 */
#ifndef _UCSI_GLINK_QUIRK_H
#define _UCSI_GLINK_QUIRK_H

#include <linux/byteorder/generic.h>
#include <linux/completion.h>
#include <linux/compiler.h>
#include <linux/device.h>
#include <linux/minmax.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/string.h>
#include <linux/types.h>

#include "ucsi.h"

#define UCSI_BUF_V1_SIZE		(UCSI_MESSAGE_OUT + \
					 (UCSI_MESSAGE_OUT - UCSI_MESSAGE_IN))
#define UCSI_BUF_V2_SIZE		(UCSIv2_MESSAGE_OUT + \
					 (UCSIv2_MESSAGE_OUT - UCSI_MESSAGE_IN))

struct __packed ucsi_read_buf_resp_msg {
	struct pmic_glink_hdr	hdr;
	union {
		u8 v2_buf[UCSI_BUF_V2_SIZE];
		u8 v1_buf[UCSI_BUF_V1_SIZE];
	} buf;
	u32			ret_code;
};

static inline void ucsi_glink_quirk_read_ack(struct device *dev,
					     u8 *read_buf,
					     struct completion *read_ack,
					     const void *data, int len)
{
	struct ucsi_read_buf_resp_msg resp = {};
	size_t copy_len;

	if (len < sizeof(struct pmic_glink_hdr))
		return;

	/*
	 * Match the downstream qti_pmic_glink client: firmware may return a
	 * shorter (v1) or full (v2) buffer, and ret_code sits at the end of
	 * the fixed-size response struct.  Zero-fill the remainder and always
	 * complete the waiter, so a short response cannot turn into a 5 s
	 * timeout and a stuck PPM initialization.
	 */
	copy_len = min_t(size_t, len, sizeof(resp));
	memcpy(&resp, data, copy_len);
	if (resp.ret_code)
		dev_dbg(dev, "UCSI read response ret_code=%u\n",
			le32_to_cpu(resp.ret_code));

	memcpy(read_buf, resp.buf.v2_buf, UCSI_BUF_V2_SIZE);
	complete(read_ack);
}

#endif /* _UCSI_GLINK_QUIRK_H */
