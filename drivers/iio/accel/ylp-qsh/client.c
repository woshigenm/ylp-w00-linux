// SPDX-License-Identifier: GPL-2.0-only
/* Opt-in YLP QSH client. No AP-side bus ownership or input policy. */
#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/iio/sysfs.h>
#include <linux/module.h>
#include <linux/net.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/unaligned.h>
#include "wire.h"

#define QSH_SERVICE 0x190
#define QSH_REQ     0x20
#define QSH_REPORT  0x21
#define QSH_JUMBO   0x22
#define FRESH_NS    (250 * NSEC_PER_MSEC)

static unsigned int sensors;
module_param(sensors, uint, 0444);
MODULE_PARM_DESC(sensors, "Explicit subscription mask: accel=1 gyro=2 hall=4 ambient_light=8");

struct observation {
	struct mutex lock;
	struct sample value;
	enum producer kind;
	s64 arrived;
	bool stale;
	u64 count;
};

struct link {
	struct qmi_handle qmi;
	struct sockaddr_qrtr peer;
	enum producer kind;
	struct suid id;
	struct iio_dev *indio;
	u64 client;
	struct mutex lock;
	struct completion ack, first;
	u64 reports;
	int result;
	bool waiting, paused, restore, uncertain, refreshing;
	u16 seq;
	bool bound, requested, failed, client_known;
};

static struct link links[NUM_KINDS];
static const char * const labels[] = {
	"ylp-qsh-accel", "ylp-qsh-gyro", "ylp-qsh-hall", "ylp-qsh-light",
};

#define AXIS(t, a, i) { .type = t, .modified = 1, .channel2 = IIO_MOD_##a, \
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE), .scan_index = i, \
	.scan_type = { .sign = 's', .realbits = 32, .storagebits = 32 } }
#define TRIAD(t) { AXIS(t, X, 0), AXIS(t, Y, 1), AXIS(t, Z, 2), IIO_CHAN_SOFT_TIMESTAMP(3) }

static const struct iio_chan_spec accel[] = TRIAD(IIO_ACCEL);
static const struct iio_chan_spec gyro[] = TRIAD(IIO_ANGL_VEL);
static const struct iio_chan_spec hall = {
	.type = IIO_COUNT, .info_mask_separate = BIT(IIO_CHAN_INFO_RAW), .scan_index = -1,
};
static const struct iio_chan_spec als = {
	.type = IIO_LIGHT, .info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
						BIT(IIO_CHAN_INFO_SCALE), .scan_index = -1,
};
static const unsigned long all_axes[] = { 7, 0 };

static bool fresh(const struct observation *o)
{
	return !o->stale && o->count && (o->kind >= HALL ||
		ktime_get_boottime_ns() - o->arrived <= FRESH_NS);
}

static int read_raw(struct iio_dev *d, const struct iio_chan_spec *ch,
		    int *val, int *val2, long mask)
{
	struct observation *o = iio_priv(d);

	switch (mask) {
	case IIO_CHAN_INFO_RAW: {
		guard(mutex)(&o->lock);
		if (!fresh(o))
			return -ENODATA;
		*val = o->value.axis[ch->modified ? ch->scan_index : 0];
		return IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = o->kind == ALS ? 1000 : 1;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

/* Coherent snapshot. Device ticks are kept separate from host boottime. */
static ssize_t observation_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct observation *o = iio_priv(dev_to_iio_dev(dev));
	struct sample *s = &o->value;

	guard(mutex)(&o->lock);
	if (!fresh(o))
		return -ENODATA;
	return sysfs_emit(buf, "%llu %lld %llu %d %d %d %d\n", o->count,
			  o->arrived, s->tick, s->quality,
			  s->axis[0], s->axis[1], s->axis[2]);
}
static IIO_DEVICE_ATTR_RO(observation, 0);
static struct attribute *obs_attrs[] = { &iio_dev_attr_observation.dev_attr.attr, NULL };
static const struct attribute_group obs_group = { .attrs = obs_attrs };
static const struct iio_info info = { .read_raw = read_raw, .attrs = &obs_group };

static void withdraw(struct link *l)
{
	if (l->indio) {
		iio_device_unregister(l->indio);
		iio_device_free(l->indio);
		l->indio = NULL;
	}
}

static void fail(struct link *l, const char *stage, int rc)
{
	pr_warn("%s stop at %s (%d)\n", names[l->kind], stage, rc);
	l->failed = true;
	complete(&l->ack);
	complete(&l->first);
	withdraw(l);
}

static void publish(struct link *l, const struct sample *s)
{
	struct iio_dev *d = l->indio;
	struct observation *o;
	struct iio_buffer *fifo;
	struct {
		s32 v[3];
		s64 ts __aligned(8);
	} scan = {};
	int ret;

	if (!d) {
		d = iio_device_alloc(NULL, sizeof(*o));
		if (!d)
			return fail(l, "allocate", -ENOMEM);
		o = iio_priv(d);
		mutex_init(&o->lock);
		o->kind = l->kind;
		d->info = &info;
		d->name = labels[l->kind];
		d->modes = INDIO_DIRECT_MODE;
		if (l->kind <= GYRO) {
			d->channels = l->kind == ACCEL ? accel : gyro;
			d->num_channels = ARRAY_SIZE(accel);
			d->modes |= INDIO_BUFFER_SOFTWARE;
			d->available_scan_masks = all_axes;
			fifo = iio_kfifo_allocate();
			ret = -ENOMEM;
			if (!fifo)
				goto err;
			ret = iio_device_attach_buffer(d, fifo);
			iio_kfifo_free(fifo); /* attached buffer holds a reference */
			if (ret)
				goto err;
			ret = iio_device_set_clock(d, CLOCK_BOOTTIME);
			if (ret)
				goto err;
		} else {
			d->channels = l->kind == HALL ? &hall : &als;
			d->num_channels = 1;
		}
	}
	o = iio_priv(d);
	scoped_guard(mutex, &o->lock) {
		if (o->count && s->tick <= o->value.tick)
			return;
		o->value = *s;
		o->arrived = ktime_get_boottime_ns();
		o->count++;
		if (l->refreshing) {
			if (l->kind == ALS)
				o->stale = false;
			l->refreshing = false;
			complete(&l->first);
		}
	}
	if (!l->indio) {
		ret = iio_device_register(d);
		if (ret)
			goto err;
		l->indio = d;
		pr_info("%s first event, IIO registered\n", names[l->kind]);
	} else if (l->kind <= GYRO && iio_buffer_enabled(d)) {
		memcpy(scan.v, s->axis, sizeof(scan.v));
		if (iio_push_to_buffers_with_ts(d, &scan, sizeof(scan), iio_get_time_ns(d)))
			pr_warn_ratelimited("%s buffer full\n", names[l->kind]);
	}
	return;
err:
	iio_device_free(d);
	fail(l, "register", ret);
}

/* QMI callbacks run on this handle's ordered queue. Never wait on that queue.
 * msg_handler handles the replies; the encoder needs only the transaction ID.
 */
static int request(struct link *l, const struct suid *to, bool stop)
{
	struct {
		u8 data[MAX_REQ];
		u8 jumbo;
	} req = { .jumbo = 1 };
	size_t n = build_request(req.data, l->kind, to, stop);
	struct qmi_elem_info fields[] = {
		{ .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = n, .elem_size = 1,
		  .array_type = STATIC_ARRAY, .tlv_type = 1 },
		{ .data_type = QMI_UNSIGNED_1_BYTE, .elem_len = 1, .elem_size = 1,
		  .tlv_type = 16, .offset = MAX_REQ },
		{}
	};
	struct qmi_txn txn = { .id = ++l->seq };
	ssize_t ret;

	ret = qmi_send_request(&l->qmi, &l->peer, &txn, QSH_REQ, n + 7, fields, &req);
	if (ret < 0)
		return ret;
	return 0;
}

static void report(struct link *l, const u8 *data, size_t n)
{
	struct batch events, payload;
	struct suid from, id;
	u64 tick;
	u32 msg;
	int ret;

	if (open_report(data, n, &from, &events))
		goto bad;
	while ((ret = next_event(&events, &msg, &tick, &payload)) > 0) {
		struct sample s = { .tick = tick };

		if (is_lookup(from) && msg == 0x300) {
			ret = lookup_result(payload, l->kind, &id);
			if (ret == -ENOENT)
				continue;
			if (!l->requested && ret == -ENODATA) {
				pr_info_ratelimited("%s no unique default yet\n", names[l->kind]);
				continue;
			}
			if (ret || (l->requested && memcmp(&l->id, &id, sizeof(id))))
				return fail(l, "default changed", ret ?: -ESTALE);
			if (l->requested)
				continue;
			l->id = id;
			ret = request(l, &id, false);
			if (ret)
				return fail(l, "config", ret);
			l->requested = true;
		} else if (l->requested && !memcmp(&l->id, &from, sizeof(from))) {
			ret = decode_sample(payload, l->kind, msg, &s);
			if (ret == -ENOENT) {
				pr_info_ratelimited("%s other event %#x\n", names[l->kind], msg);
				continue;
			}
			if (ret)
				goto bad;
			l->reports++;
			if (!l->paused)
				publish(l, &s);
			if (l->failed)
				return;
		}
	}
	if (!ret)
		return;
bad:
	pr_warn_ratelimited("%s invalid event\n", names[l->kind]);
}

static void receive(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
		    const void *packet, size_t size)
{
	struct link *l = container_of(qmi, struct link, qmi);
	const struct qmi_header *h = packet;
	const u8 *p = packet + sizeof(*h), *body = NULL;
	int ack = -1, sns = 0;
	u16 msg, n = 0;
	bool response, has_client = false;
	u64 client = 0;

	guard(mutex)(&l->lock);
	if (!l->bound || l->failed || sq->sq_node != l->peer.sq_node ||
	    sq->sq_port != l->peer.sq_port || size < sizeof(*h))
		return;
	size -= sizeof(*h);
	msg = le16_to_cpu(h->msg_id);
	response = h->type == QMI_RESPONSE && msg == QSH_REQ;
	if (response && (!le16_to_cpu(h->txn_id) || le16_to_cpu(h->txn_id) > l->seq))
		return;
	if (response && l->seq > 2 && (!l->waiting || le16_to_cpu(h->txn_id) != l->seq))
		return;
	if (le16_to_cpu(h->msg_len) != size ||
	    (!response && (h->type != QMI_INDICATION ||
			   (msg != QSH_REPORT && msg != QSH_JUMBO))))
		return;
	while (size) {
		u16 len;
		u8 t;

		if (size < 3)
			return;
		t = *p++;
		len = get_unaligned_le16(p);
		p += 2;
		size -= 3;
		if (len > size)
			return;
		if (t == (response ? 16 : 1) && len == 8) {
			client = get_unaligned_le64(p);
			has_client = true;
		} else if (response && t == 2 && len == 4) {
			ack = get_unaligned_le16(p);
		} else if (response && t == 17 && len == 4 && get_unaligned_le32(p)) {
			sns = -EREMOTEIO;
		} else if (!response && t == 2 && len > 2 && get_unaligned_le16(p) == len - 2) {
			body = p + 2;
			n = len - 2;
		}
		size -= len;
		p += len;
	}
	if (has_client) {
		if (l->client_known && client != l->client)
			return;
		l->client = client;
		l->client_known = true;
	}
	if (response) {
		if (l->waiting) {
			l->waiting = false;
			l->result = ack || sns ? -EREMOTEIO : 0;
			if (!l->result) {
				l->paused = l->restore;
				l->refreshing = !l->paused;
			}
			complete(&l->ack);
			return;
		}
		if (ack || sns)
			return fail(l, "QMI result", ack ?: sns);
		pr_info("%s response txn=%u\n", names[l->kind], le16_to_cpu(h->txn_id));
	} else if (has_client && body) {
		report(l, body, n);
	}
}

static int discover(struct qmi_handle *qmi, struct qmi_service *svc)
{
	struct link *l = container_of(qmi, struct link, qmi);
	int ret;

	guard(mutex)(&l->lock);
	if (l->bound || l->failed || svc->service != QSH_SERVICE || svc->version != 1)
		return -ENODEV;
	l->peer = (struct sockaddr_qrtr){ AF_QIPCRTR, svc->node, svc->port };
	pr_info("%s service v1 instance=%u\n", names[l->kind], svc->instance);
	l->bound = true;
	ret = request(l, NULL, false);
	if (ret) {
		l->bound = false;
		fail(l, "lookup", ret);
	}
	return ret;
}

static void disconnect(struct qmi_handle *qmi, struct qmi_service *svc)
{
	struct link *l = container_of(qmi, struct link, qmi);

	guard(mutex)(&l->lock);
	l->bound = false;
	complete(&l->ack);
	complete(&l->first);
	l->failed = true; /* no automatic restart after service loss */
	withdraw(l);
	pr_info("%s offline\n", names[l->kind]);
}

static const struct qmi_ops ops = {
	.new_server = discover,
	.del_server = disconnect,
	.msg_handler = receive,
};

static void __exit ylp_exit(void)
{
	int i;

	for (i = 0; i < NUM_KINDS; i++)
		if (sensors & BIT(i))
			qmi_handle_release(&links[i].qmi);
}

static int __init ylp_init(void)
{
	int i, ret;

	if (!of_machine_is_compatible("honor,ylp-w00"))
		return -ENODEV;
	if (!sensors || sensors >= BIT(NUM_KINDS))
		return -EINVAL;
	for (i = 0; i < NUM_KINDS; i++) {
		struct link *l = &links[i];

		if (!(sensors & BIT(i)))
			continue;
		mutex_init(&l->lock);
		init_completion(&l->ack);
		init_completion(&l->first);
		l->kind = i;
		ret = qmi_handle_init(&l->qmi, 0xf240, &ops, NULL);
		if (ret)
			goto err;
		ret = qmi_add_lookup(&l->qmi, QSH_SERVICE, 0, 0);
		if (ret < 0) {
			qmi_handle_release(&l->qmi);
			goto err;
		}
	}
	pr_info("watching QSH v1, mask=%u\n", sensors);
	return 0;
err:
	while (i--)
		if (sensors & BIT(i))
			qmi_handle_release(&links[i].qmi);
	return ret;
}
module_init(ylp_init);
module_exit(ylp_exit);
MODULE_DESCRIPTION("YLP-W00 QSH receiver for IIO");
MODULE_LICENSE("GPL");
