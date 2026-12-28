// SPDX-License-Identifier: GPL-2.0-only
/* YLP-W00. Physical stream -> validated report -> HID keys and MT pointer.
 * Never feed accessory-provided descriptors into the kernel HID parser.
 */
#include <crypto/sha2.h>
#include <linux/delay.h>
#include <linux/crc-itu-t.h>
#include <linux/hid.h>
#include <linux/input/mt.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include "rx.h"

#define MAX_FRAME 1024
#define CONTACTS 3
#define X_LIMIT 3684
#define Y_LIMIT 2176
#include "layout.h"

enum kind { ACK, HELLO, AGAIN, LEGACY };

struct reply {
	enum kind kind;
	u16 echo;
};

struct pogo_rx {
	struct pogo_port *port;
	struct delayed_work tx;
	struct delayed_work fallback;
	struct reply jobs[32];
	unsigned int first, pending;
	int fault;
	u8 power_retries;
	bool greeted, identified, saw_descriptor, waiting, legacy;
	u16 host_seq;
	u64 ack_tx, hello_tx, legacy_tx;
	struct mutex lock;
	struct input_dev *pad;
	struct hid_device *keys;
	bool attached, ready, matched, seq_valid;
	u16 seq, used;
	u8 slot_id[CONTACTS];
	u8 frame[MAX_FRAME];
	u64 edges, frames, bad_crc, bad_format, duplicates, unknown;
	u64 descriptors, key_reports, pad_reports, releases;
	u64 rx_bytes, flag4, hello, info;
	u16 desc_len;
	unsigned int layout;
};

/* Independent standard keyboard array (six slots), eight modifiers and
 * a consumer usage array. No LED or vendor output reports.
 */
static const u8 key_descriptor[] = {
	0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x01,
	0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08,
	0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x81, 0x02,
	0x75, 0x08, 0x95, 0x01, 0x81, 0x01,
	0x95, 0x06, 0x26, 0xf7, 0x00, 0x19, 0x00, 0x29, 0xf7,
	0x81, 0x00, 0xc0,
	0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x02,
	0x15, 0x00, 0x26, 0xca, 0x02, 0x75, 0x10, 0x95, 0x02,
	0x19, 0x00, 0x2a, 0xca, 0x02, 0x81, 0x00, 0xc0
};

static int parse_keys(struct hid_device *h)
{
	return hid_parse_report(h, key_descriptor, sizeof(key_descriptor));
}

static int start_keys(struct hid_device *h)
{
	return 0;
}

static void stop_keys(struct hid_device *h)
{
	h->claimed = 0;
}

static void close_keys(struct hid_device *h)
{
	/* The enclosing serdev client owns the RX lifetime. */
}

static int no_request(struct hid_device *h, unsigned char id, u8 *buf,
		      size_t len, unsigned char type, int request)
{
	return -EOPNOTSUPP;
}

static const struct hid_ll_driver key_ops = {
	.parse = parse_keys,
	.start = start_keys,
	.open = start_keys,
	.close = close_keys,
	.stop = stop_keys,
	.raw_request = no_request,
};

static void send_keys(struct pogo_rx *r, const u8 *data, size_t len)
{
	u8 buf[16] = {};

	memcpy(buf, data, len);
	hid_safe_input_report(r->keys, HID_INPUT_REPORT, buf, sizeof(buf), len, 0);
}

static void release_all(struct pogo_rx *r)
{
	const u8 up[9] = { 1 }, media_up[5] = { 2 };

	send_keys(r, up, sizeof(up));
	send_keys(r, media_up, sizeof(media_up));
	input_report_key(r->pad, BTN_LEFT, 0);
	input_mt_sync_frame(r->pad);
	input_sync(r->pad);
	memset(r->slot_id, 0xff, sizeof(r->slot_id));
	r->releases++;
}

/* Fixed-size profile only. Each snapshot has three parallel finger records.
 * Scan time and contact count are independent fields, not additional axes.
 */
static bool pointer(struct pogo_rx *r, const u8 *data)
{
	unsigned int i, present = 0, released = 0;
	struct input_dev *pad = r->pad;

	for (i = 0; i < CONTACTS; i++) {
		const u8 *f = data + 1 + 5 * i;
		unsigned int id = f[0] >> 2;

		if (!(f[0] & BIT(1)))
			continue;
		if (id > 15 || (present & BIT(id)) ||
		    get_unaligned_le16(f + 1) > X_LIMIT ||
		    get_unaligned_le16(f + 3) > Y_LIMIT)
			return false;
		present |= BIT(id);
	}
	if (data[18] > CONTACTS || hweight32(present) > data[18])
		return false;

	for (i = 0; i < CONTACTS; i++) {
		u8 id = r->slot_id[i];

		if (id == 0xff || (present & BIT(id)))
			continue;
		input_mt_slot(pad, i);
		input_mt_report_slot_state(pad, MT_TOOL_FINGER, false);
		r->slot_id[i] = 0xff;
		released++;
	}
	/* libinput requires SYN_REPORT before a released slot is reused.
	 * Keep continuing contacts visible through the intermediate sync.
	 */
	if (released + hweight32(present) > CONTACTS) {
		for (i = 0; i < CONTACTS; i++) {
			if (r->slot_id[i] == 0xff)
				continue;
			input_mt_slot(pad, i);
			input_mt_report_slot_state(pad, MT_TOOL_FINGER, true);
		}
		input_mt_sync_frame(pad);
		input_sync(pad);
	}
	for (i = 0; i < CONTACTS; i++) {
		const u8 *f = data + 1 + 5 * i;
		u8 id = f[0] >> 2;
		int slot;

		if (!(f[0] & BIT(1)))
			continue;
		slot = input_mt_get_slot_by_key(pad, id);
		if (slot < 0)
			return false;
		r->slot_id[slot] = id;
		input_mt_slot(pad, slot);
		input_mt_report_slot_state(pad, MT_TOOL_FINGER, true);
		input_report_abs(pad, ABS_MT_POSITION_X, get_unaligned_le16(f + 1));
		input_report_abs(pad, ABS_MT_POSITION_Y, get_unaligned_le16(f + 3));
	}
	input_report_key(pad, BTN_LEFT, data[19] & 1);
	input_mt_sync_frame(pad);
	input_sync(pad);
	return true;
}

static bool matches(const u8 *payload, size_t size)
{
	/* SHA-256 of the 370-byte local fallback, never supplied as firmware. */
	static const u8 hash[] = {
		0xe2, 0x9a, 0x93, 0x3c, 0x43, 0x15, 0x51, 0xde,
		0xec, 0x10, 0x8d, 0xe7, 0xd3, 0x7b, 0xb8, 0x6f,
		0x7e, 0x59, 0x6a, 0x2c, 0xc0, 0x84, 0x29, 0x42,
		0x7f, 0x14, 0x63, 0xb2, 0x17, 0x90, 0x36, 0x57
	};
	u8 digest[SHA256_DIGEST_SIZE];

	if (size != 374 || get_unaligned_le16(payload + 2) != 370)
		return false;
	sha256(payload + 4, 370, digest);
	return !memcmp(hash, digest, sizeof(digest));
}

/* All changes to the link state and queue are under rx->lock. Serial TX
 * sleeps and is never run in the receive callback. No user TX interface.
 */
static void link_error(struct pogo_rx *r, int err)
{
	r->fault = err;
	if (r->port->power)
		r->port->power(r->port, false);
	r->ready = false;
	r->matched = false;
	r->pending = 0;
	release_all(r);
}

static int send_one(struct pogo_port *p, const struct reply *job)
{
	struct pogo_rx *r = p->rx;
	u8 frame[21] = { 0x5a, 0x5a, 0x5a, 0x5a };
	int ret, restore;
	unsigned int n, hold;
	ssize_t sent;

	switch (job->kind) {
	case ACK:
		memcpy(frame + 12, "ack", 3);
		n = 3;
		break;
	case HELLO:
	case AGAIN:
		memcpy(frame + 12, ((u8[]){ 0x3a, 0x0d, 1, 1, 2 }), 5);
		if (job->kind == AGAIN)
			frame[16] = 3;
		n = 5;
		break;
	case LEGACY:
		memcpy(frame + 12, ((u8[]){ 0x14, 5, 2, 4 }), 4);
		n = 4;
		break;
	default:
		return -EINVAL;
	}

	put_unaligned_le16(n + 8, frame + 4);
	frame[6] = job->kind == ACK ? 0x41 : 1;
	put_unaligned_le16(r->host_seq++, frame + 8);
	put_unaligned_le16(job->echo, frame + 10);
	put_unaligned_le16(crc_itu_t(0, frame + 4, n + 8), frame + n + 12);
	put_unaligned_le16(0x0d0a, frame + n + 14);
	n += 16;

	ret = p->direction(p, true);
	if (!ret) {
		usleep_range(1500, 1600);
		if (p->level(p) != 0 || !p->power_good(p)) {
			ret = -ENOLINK;
		} else {
			sent = serdev_device_write(p->uart, frame, n, msecs_to_jiffies(50));
			if (sent != n)
				ret = sent < 0 ? sent : -EIO;
			hold = n * 10000000U / 460800 + 400;
			usleep_range(hold, hold + 100);
			serdev_device_wait_until_sent(p->uart, msecs_to_jiffies(50));
		}
	}
	restore = p->direction(p, false);
	return ret ?: restore;
}

static bool complete_setup(struct pogo_rx *r)
{
	return r->greeted && r->identified && r->matched;
}

static void transmit(struct work_struct *work)
{
	struct pogo_rx *r = container_of(to_delayed_work(work), struct pogo_rx, tx);

	for (;;) {
		struct reply job;
		int ret, level;

		guard(mutex)(&r->lock);
		if (!r->ready || !r->pending)
			return;
		level = r->port->level(r->port);
		if (level < 0) {
			link_error(r, level);
			return;
		}
		if (level) {
			mod_delayed_work(system_wq, &r->tx, msecs_to_jiffies(20));
			return;
		}
		job = r->jobs[r->first++];
		r->first %= ARRAY_SIZE(r->jobs);
		r->pending--;
		ret = send_one(r->port, &job);
		if (ret) {
			link_error(r, ret);
			return;
		}
		if (job.kind == ACK) {
			r->ack_tx++;
		} else if (job.kind == LEGACY) {
			r->legacy_tx++;
			r->waiting = true;
			schedule_delayed_work(&r->fallback, msecs_to_jiffies(1000));
		} else {
			r->hello_tx++;
			r->greeted = true;
		}
	}
}

static void enqueue(struct pogo_rx *r, enum kind kind, u16 echo)
{
	unsigned int index;

	if (!r->port->power || !r->ready)
		return;
	if (r->pending == ARRAY_SIZE(r->jobs)) {
		link_error(r, -ENOBUFS);
		return;
	}
	index = (r->first + r->pending++) % ARRAY_SIZE(r->jobs);
	r->jobs[index] = (struct reply){ kind, echo };
	schedule_delayed_work(&r->tx, 0);
}

static void fallback(struct work_struct *work)
{
	struct pogo_rx *r = container_of(to_delayed_work(work), struct pogo_rx,
					fallback);

	guard(mutex)(&r->lock);
	if (!r->ready || complete_setup(r))
		return;
	if (!r->waiting && !r->saw_descriptor)
		enqueue(r, LEGACY, 0);
	else
		link_error(r, r->saw_descriptor && !r->matched ? -EPROTO : -ETIMEDOUT);
}

static void dispatch(struct pogo_rx *r, u16 length)
{
	const u8 *p = r->frame + 12;
	u16 seq = get_unaligned_le16(r->frame + 10);
	unsigned int n = length - 8;

	/* Stock schedules ACK before duplicate suppression. Skip test traffic. */
	if (n >= 2 && p[0] == 0x3a && p[1] == 0xff)
		return;
	if (r->frame[6] & BIT(4)) {
		r->flag4++;
		enqueue(r, ACK, seq);
	}
	if (r->seq_valid && seq == r->seq) {
		r->duplicates++;
		return;
	}
	r->seq = seq;
	r->seq_valid = true;
	if (n < 2)
		return;
	if (p[0] == 0x3a && p[1] == 0x0d) {
		r->hello++;
		enqueue(r, complete_setup(r) ? AGAIN : HELLO, 0);
		if (r->matched)
			release_all(r);
		return;
	}
	if (p[0] == 0x3a && p[1] == 8) {
		/* Count shape only. Never export identifiers or the name. */
		if (n >= 11 && n >= 11 + p[2]) {
			r->info++;
			r->identified = true;
		} else {
			r->bad_format++;
		}
		return;
	}
	if (p[0] == 0x3a && p[1] == 1) {
		if (r->matched)
			release_all(r);
		r->descriptors++;
		r->saw_descriptor = true;
		r->legacy = false;
		r->desc_len = n >= 4 ? get_unaligned_le16(p + 2) : 0;
		r->layout = 0;
		if (n >= 4 && r->desc_len == n - 4)
			r->layout = matches(p, n) ? POGO_ALL : compatible_layout(p + 4, n - 4);
		r->matched = !!(r->layout & (POGO_KEYS | POGO_PAD));
		return;
	}
	/* The legacy path must get the specific reply within its window.
	 * Never supersede a descriptor sent by the accessory.
	 */
	if (p[0] == 0x14 && p[1] == 5 && r->waiting && !r->saw_descriptor) {
		r->waiting = false;
		r->layout = POGO_ALL;
		r->legacy = r->greeted = r->identified = r->matched = true;
		return;
	}
	if ((p[0] != 0x3a && p[0] != 0x2e) ||
	    (p[1] != 3 && p[1] != 4))
		return;
	if (!r->matched || (r->port->power && !complete_setup(r))) {
		r->unknown++;
		return;
	}
	n -= 2;
	p += 2;
	if (n && (p[0] < 1 || p[0] > 3 || !(r->layout & BIT(p[0] - 1)))) {
		r->unknown++;
		return;
	}
	if (n == 3 && p[0] == 2 && (r->layout & POGO_SHORT)) {
		u8 report[5] = { 2, p[1], p[2] };

		send_keys(r, report, sizeof(report));
		r->key_reports++;
	} else if ((n == 9 && p[0] == 1) ||
		   (n == 5 && p[0] == 2 && !(r->layout & POGO_SHORT))) {
		send_keys(r, p, n);
		r->key_reports++;
	} else if (n == 20 && p[0] == 3 && pointer(r, p)) {
		r->pad_reports++;
	} else {
		r->bad_format++;
		release_all(r);
	}
}

static void ingest(struct pogo_rx *r, u8 byte)
{
	u8 *buf = r->frame;
	unsigned int length, total;

	if (r->used < 4 && byte != 0x5a) {
		r->used = 0;
		return;
	}
	buf[r->used++] = byte;
	if (r->used < 6)
		return;
	length = get_unaligned_le16(buf + 4);
	total = length + 8;
	if (length >= 8 && total <= MAX_FRAME) {
		if (r->used < total)
			return;
		if (get_unaligned_le16(buf + total - 2) == 0x0d0a) {
			if (crc_itu_t(0, buf + 4, length) ==
			    get_unaligned_le16(buf + total - 4)) {
				r->frames++;
				dispatch(r, length);
			} else {
				r->bad_crc++;
				if (r->matched)
					release_all(r);
			}
			r->used = 0;
			return;
		}
	}
	r->bad_format++;
	if (r->matched)
		release_all(r);
	r->used = 0;
}

static size_t pogo_receive(struct pogo_rx *r, const u8 *bytes, size_t len)
{
	size_t i;

	guard(mutex)(&r->lock);
	r->rx_bytes += len;
	if (r->attached && r->ready)
		for (i = 0; i < len && r->ready; i++)
			ingest(r, bytes[i]);
	return len;
}

static void pogo_state(struct pogo_rx *r, bool attached, bool ready)
{
	struct pogo_port *p = r->port;
	int ret;

	guard(mutex)(&r->lock);
	if (attached != r->attached)
		r->edges++;
	if (p && p->power) {
		if (attached && r->attached) {
			/* Supplier may become ready after the first edge; retry briefly. */
			if (!r->ready && r->power_retries < 20) {
				r->power_retries++;
				ret = p->power(p, true);
				if (!ret && p->power_good(p)) {
					r->fault = 0;
					r->ready = true;
					r->power_retries = 0;
					mod_delayed_work(system_wq, &r->fallback,
							 msecs_to_jiffies(9000));
				} else {
					r->fault = ret ?: -EIO;
					p->power(p, false);
					mod_delayed_work(system_wq, &p->settle,
							 msecs_to_jiffies(50));
				}
			}
			if (r->pending)
				schedule_delayed_work(&r->tx, 0);
			return;
		}
		if (!attached && r->attached) {
			cancel_delayed_work(&r->fallback);
			r->pending = 0;
			r->power_retries = 0;
			ret = p->power(p, false);
			if (ret)
				r->fault = ret;
		}
		if (attached) {
			r->fault = 0;
			r->power_retries = 0;
			r->host_seq = 0;
			r->greeted = r->identified = r->saw_descriptor = false;
			r->waiting = r->legacy = false;
			ret = p->power(p, true);
			ready = !ret && p->power_good(p);
			if (!ready) {
				r->fault = ret ?: -EIO;
				p->power(p, false);
				r->power_retries = 1;
				mod_delayed_work(system_wq, &p->settle,
						 msecs_to_jiffies(50));
			} else {
				mod_delayed_work(system_wq, &r->fallback, msecs_to_jiffies(9000));
			}
		}
	}
	if (r->attached && r->ready && (!attached || !ready))
		release_all(r);
	r->attached = attached;
	r->ready = attached && ready;
	if (!r->ready) {
		r->matched = false;
		r->seq_valid = false;
		r->desc_len = 0;
		r->layout = 0;
		r->legacy = false;
		memzero_explicit(r->frame, sizeof(r->frame));
		r->used = 0;
	}
}

ssize_t pogo_counts(struct pogo_rx *r, char *buf)
{
	guard(mutex)(&r->lock);
	return sysfs_emit(buf,
			  "attached=%u ready=%u profile=%u edges=%llu frames=%llu "
			  "bad_crc=%llu bad_format=%llu duplicates=%llu "
			  "unknown=%llu descriptors=%llu key_reports=%llu pad_reports=%llu releases=%llu "
			  "rx_bytes=%llu flag4=%llu hello=%llu info=%llu desc_len=%u "
			  "ack_tx=%llu hello_tx=%llu legacy_tx=%llu legacy=%d "
			  "setup=%d fault=%d layout=%u\n",
			  r->attached, r->ready, r->matched, r->edges, r->frames,
			  r->bad_crc, r->bad_format, r->duplicates, r->unknown,
			  r->descriptors, r->key_reports, r->pad_reports, r->releases, r->rx_bytes, r->flag4,
			  r->hello, r->info, r->desc_len, r->ack_tx, r->hello_tx,
			  r->legacy_tx, r->legacy, complete_setup(r), r->fault, r->layout);
}

struct pogo_rx *pogo_create(struct device *parent)
{
	struct pogo_rx *r;
	struct input_dev *pad;
	struct hid_device *keys;
	int ret;

	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return ERR_PTR(-ENOMEM);
	mutex_init(&r->lock);
	memset(r->slot_id, 0xff, sizeof(r->slot_id));
	pad = input_allocate_device();
	if (!pad) {
		ret = -ENOMEM;
		goto free;
	}
	r->pad = pad;
	pad->name = "YLP Pogo Touchpad";
	pad->id.bustype = BUS_RS232;
	pad->dev.parent = parent;
	input_set_capability(pad, EV_KEY, BTN_LEFT);
	input_set_abs_params(pad, ABS_MT_POSITION_X, 0, X_LIMIT, 0, 0);
	input_set_abs_params(pad, ABS_MT_POSITION_Y, 0, Y_LIMIT, 0, 0);
	input_abs_set_res(pad, ABS_MT_POSITION_X, 36);
	input_abs_set_res(pad, ABS_MT_POSITION_Y, 31);
	__set_bit(INPUT_PROP_BUTTONPAD, pad->propbit);
	ret = input_mt_init_slots(pad, CONTACTS, INPUT_MT_POINTER | INPUT_MT_DROP_UNUSED);
	if (ret)
		goto free_pad;
	keys = hid_allocate_device();
	if (IS_ERR(keys)) {
		ret = PTR_ERR(keys);
		goto free_pad;
	}
	r->keys = keys;
	keys->dev.parent = parent;
	keys->bus = BUS_RS232;
	keys->ll_driver = &key_ops;
	strscpy(keys->name, "YLP Pogo Keys");
	ret = hid_add_device(keys);
	if (ret)
		goto free_keys;
	ret = input_register_device(pad);
	if (!ret)
		return r;
free_keys:
	hid_destroy_device(keys);
free_pad:
	input_free_device(pad);
free:
	kfree(r);
	return ERR_PTR(ret);
}

void pogo_destroy(struct pogo_rx *r)
{
	pogo_state(r, false, false);
	input_unregister_device(r->pad);
	hid_destroy_device(r->keys);
	kfree_sensitive(r);
}

/* G13 is active low. A high pulse alone is not a confirmed unplug.
 * Stock 0x8900 arms 125 ticks at 250 Hz. Only the stable path is modeled.
 */
static void settle(struct work_struct *work)
{
	struct pogo_port *p = container_of(to_delayed_work(work),
					  struct pogo_port, settle);
	int level = p->level(p);

	if (!level)
		pogo_state(p->rx, true, p->power_good(p));
	else if (level < 0 || p->level(p) != 0)
		pogo_state(p->rx, false, false);
}

void pogo_port_init(struct pogo_port *p)
{
	p->rx->port = p;
	INIT_DELAYED_WORK(&p->rx->tx, transmit);
	INIT_DELAYED_WORK(&p->rx->fallback, fallback);
	INIT_DELAYED_WORK(&p->settle, settle);
}

/* Caller serializes edges. Active mode owns the enable GPIO. */
void pogo_edge(struct pogo_port *p)
{
	int level;
	bool good;

	cancel_delayed_work_sync(&p->settle);
	level = p->level(p);
	if (level < 0) {
		pogo_state(p->rx, false, false);
	} else if (level) {
		schedule_delayed_work(&p->settle, msecs_to_jiffies(500));
	} else {
		good = p->power || p->power_good(p);
		pogo_state(p->rx, true, good);
		if (!good)
			schedule_delayed_work(&p->settle, msecs_to_jiffies(10));
	}
}

void pogo_port_stop(struct pogo_port *p)
{
	cancel_delayed_work_sync(&p->settle);
	pogo_state(p->rx, false, false);
	cancel_delayed_work_sync(&p->rx->fallback);
	cancel_delayed_work_sync(&p->rx->tx);
}

static size_t receive(struct serdev_device *serdev, const u8 *bytes, size_t len)
{
	struct pogo_port *port = serdev_device_get_drvdata(serdev);
	struct pogo_rx *r = port->rx;

	/* A separate supplier can become ready after the first low edge. */
	mutex_lock(&r->lock);
	if (!port->power && r->attached && !r->ready && !port->level(port))
		r->ready = port->power_good(port);
	mutex_unlock(&r->lock);
	return pogo_receive(r, bytes, len);
}

const struct serdev_device_ops pogo_ops = {
	.receive_buf = receive,
	.write_wakeup = serdev_device_write_wakeup,
};
