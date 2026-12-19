// SPDX-License-Identifier: GPL-2.0-only
/* Minimal QSH protobuf subset. For provenance see audit/ylp-sensors1. */
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include "wire.h"

const char * const names[] = { "accel", "gyro", "hall", "ambient_light" };
#define LOOKUP_WORD 0xababababababababULL

bool is_lookup(struct suid id)
{
	return id.lo == LOOKUP_WORD && id.hi == LOOKUP_WORD;
}

size_t build_request(u8 request[MAX_REQ], enum producer k,
		     const struct suid *target, bool stop)
{
	static const struct suid lookup = { LOOKUP_WORD, LOOKUP_WORD };
	static const u8 suspend[] = { 0x1a, 4, 8, 1, 16, 0 };
	const struct suid *to = target ?: &lookup;
	u8 *p = request + 2, *len;

	*p++ = 10;
	*p++ = 18;
	*p++ = 9;
	put_unaligned_le64(to->lo, p);
	p += 8;
	*p++ = 17;
	put_unaligned_le64(to->hi, p);
	p += 8;
	*p++ = 21;
	put_unaligned_le32(!target ? 0x200 : stop ? 10 : k <= GYRO ? 0x201 : 0x202, p);
	p += 4;
	memcpy(p, suspend, sizeof(suspend));
	if (target)
		p[5] = 1; /* non-wakeup producer, unlike the discovery request */
	p += sizeof(suspend);
	*p++ = 34;
	if (stop) {
		/* sns_std_request with batch 0, max flush period, no payload. */
		static const u8 disable[] = {
			10, 10, 8, 8, 0, 16, 0xff, 0xff, 0xff, 0xff, 0x0f
		};

		memcpy(p, disable, sizeof(disable));
		p += sizeof(disable);
		goto finish;
	}
	len = p++;
	*p++ = 18;
	p++;
	if (!target) {
		size_t n = strlen(names[k]);

		*p++ = 10;
		*p++ = n;
		memcpy(p, names[k], n);
		p += n;
		*p++ = 16;
		*p++ = 1; /* register_updates */
		*p++ = 24;
		*p++ = 1; /* default_only */
	} else if (k <= GYRO) {
		*p++ = 13;
		put_unaligned_le32(0x42480000, p); /* float32 50 Hz */
		p += 4;
	}
	len[0] = p - len - 1;
	len[2] = len[0] - 2;
finish:
	*p++ = 56;
	*p++ = 1;
	put_unaligned_le16(p - request - 2, request);
	return p - request;
}

static int varint(struct batch *b, u64 *v)
{
	unsigned int i;

	*v = 0;
	for (i = 0; i <= 63 && b->n; i += 7) {
		u8 c = *b->p++;

		b->n--;
		if (i == 63 && c > 1)
			break;
		*v |= (u64)(c & 127) << i;
		if (!(c & 128))
			return 0;
	}
	return -EBADMSG;
}

/* Return the encoded tag, 0 at clean EOF, negative on incomplete fields. */
struct field {
	u64 val;
	struct batch bytes;
};

static int take(struct batch *b, struct field *f)
{
	u64 tag, len;

	if (!b->n)
		return 0;
	if (varint(b, &tag) || tag < 8 || tag > 0x7fffffff)
		return -EBADMSG;
	switch (tag & 7) {
	case 0:
		if (varint(b, &f->val))
			return -EBADMSG;
		return tag;
	case 1:
		len = 8;
		break;
	case 2:
		if (varint(b, &len))
			return -EBADMSG;
		break;
	case 5:
		len = 4;
		break;
	default:
		return -EBADMSG;
	}
	if (len > b->n)
		return -EBADMSG;
	f->bytes = (struct batch){ b->p, len };
	if ((tag & 7) == 1)
		f->val = get_unaligned_le64(b->p);
	if ((tag & 7) == 5)
		f->val = get_unaligned_le32(b->p);
	b->p += len;
	b->n -= len;
	return tag;
}

static int read_id(struct batch b, struct suid *id)
{
	struct field f;
	int tag, fields = 0;

	while ((tag = take(&b, &f)) > 0) {
		if (tag == 9) {
			id->lo = f.val;
			fields |= 1;
		} else if (tag == 17) {
			id->hi = f.val;
			fields |= 2;
		}
	}
	return tag || fields != 3 || !(id->lo | id->hi) ? -EBADMSG : 0;
}

int open_report(const void *p, size_t n, struct suid *from, struct batch *events)
{
	struct batch b = { p, n };
	struct field f;
	int tag;
	bool found = false;

	*events = b;
	while ((tag = take(&b, &f)) > 0) {
		if (tag != 10)
			continue;
		if (found || read_id(f.bytes, from))
			return -EBADMSG;
		found = true;
	}
	return found ? tag : -EBADMSG;
}

int next_event(struct batch *events, u32 *id, u64 *tick, struct batch *payload)
{
	struct batch b;
	struct field f;
	int tag, fields = 0;

	do {
		tag = take(events, &f);
		if (tag <= 0)
			return tag;
	} while (tag != 18);
	b = f.bytes;
	while ((tag = take(&b, &f)) > 0) {
		switch (tag) {
		case 13:
			*id = f.val;
			fields |= 1;
			break;
		case 17:
			*tick = f.val;
			fields |= 2;
			break;
		case 26:
			*payload = f.bytes;
			fields |= 4;
			break;
		}
	}
	return !tag && fields == 7 ? 1 : -EBADMSG;
}

int lookup_result(struct batch b, enum producer k, struct suid *out)
{
	struct field f;
	bool matches = false;
	int tag, n = 0;

	while ((tag = take(&b, &f)) > 0) {
		if (tag == 10)
			matches = f.bytes.n == strlen(names[k]) &&
				!memcmp(f.bytes.p, names[k], f.bytes.n);
		if (tag == 18) {
			if (read_id(f.bytes, out) || is_lookup(*out))
				return -EBADMSG;
			n++;
		}
	}
	if (tag)
		return tag;
	if (!matches)
		return -ENOENT;
	return n == 1 ? 0 : -ENODATA;
}

/* Convert binary32 to integer subunits without using kernel FP state. */
static int scaled(u32 bits, unsigned int factor, s32 *out)
{
	int exp = (bits >> 23) & 255;
	int shift = 150 - exp;
	u64 v;

	if (exp >= 150)
		return -ERANGE;
	v = (u64)((bits & 0x7fffff) | 0x800000) * factor;
	v = shift >= 63 ? 0 : (v + (1ULL << (shift - 1))) >> shift;
	if (v > 0x7fffffff)
		return -ERANGE;
	*out = (bits >> 31) ? -(s32)v : (s32)v;
	return 0;
}

int decode_sample(struct batch b, enum producer k, u32 id, struct sample *out)
{
	struct field f;
	int tag, n = 0;
	int want = k <= GYRO ? 3 : 1;
	unsigned int factor = k == HALL ? 1 : k == ALS ? 1000 : 1000000;

	out->quality = -1;
	if (id == 0x302 && k == HALL) {
		while ((tag = take(&b, &f)) > 0) {
			if (tag == 8) {
				out->axis[0] = f.val == 1;
				n++;
			}
		}
		return !tag && n == 1 ? 0 : -EBADMSG;
	}
	if (id != 0x401)
		return -ENOENT;
	while ((tag = take(&b, &f)) > 0) {
		if (tag == 16 && f.val <= 3)
			out->quality = f.val;
		if (tag != 13 && tag != 10)
			continue;
		if (f.bytes.n % 4)
			return -EBADMSG;
		while (f.bytes.n) {
			if (n < want && scaled(get_unaligned_le32(f.bytes.p),
					       factor, &out->axis[n]))
				return -ERANGE;
			n++;
			f.bytes.p += 4;
			f.bytes.n -= 4;
		}
	}
	if (tag || n < want || (k <= GYRO && n != want))
		return -EBADMSG;
	if (k >= HALL && out->axis[0] < 0)
		return -ERANGE;
	return 0;
}
