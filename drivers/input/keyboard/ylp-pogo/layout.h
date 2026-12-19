/* SPDX-License-Identifier: GPL-2.0-only */
/* Recognize known input fields independently. No raw HID descriptor is
 * registered, no variable allocations and no vendor reports are forwarded.
 */
#ifndef YLP_POGO_LAYOUT_H
#define YLP_POGO_LAYOUT_H

#define POGO_KEYS	BIT(0)
#define POGO_MEDIA	BIT(1)
#define POGO_PAD	BIT(2)
#define POGO_SHORT	BIT(3)
#define POGO_ALL	(POGO_KEYS | POGO_MEDIA | POGO_PAD)

struct pogo_field {
	u32 page, size, count, min, max, usage, second, lo, hi;
};

static bool expected_field(const struct pogo_field *f, int id, int index, u32 flags)
{
	bool variable = flags == 2;

	if (id == 1) {
		if (!index)
			return variable && f->page == 7 && f->lo == 224 && f->hi == 231 &&
			       f->size == 1 && f->count == 8;
		if (index == 1)
			return (flags & 1) && f->size == 8 && f->count == 1;
		return index == 2 && !flags && f->page == 7 && !f->lo &&
		       f->hi && f->hi <= 247 && f->size == 8 && f->count == 6;
	}
	if (id == 2)
		return index < 2 && !flags && f->page == 12 && f->size == 16 &&
		       f->count == 1 && f->max && f->max <= 714;
	if (index == 15)
		return (flags & 1) && f->size == 1 && f->count == 7;
	if (!variable || f->min)
		return false;
	if (index >= 12) {
		if (index == 12)
			return f->page == 13 && f->usage == 86 && f->size == 16 && f->count == 1;
		if (index == 13)
			return f->page == 13 && f->usage == 84 && f->size == 8 && f->count == 1;
		return index == 14 && f->page == 9 && f->usage == 1 &&
		       f->size == 1 && f->count == 1;
	}
	switch (index % 4) {
	case 0:
		return f->page == 13 && f->usage == 71 && f->second == 66 &&
		       f->size == 1 && f->count == 2;
	case 1:
		return f->page == 13 && f->usage == 81 && f->max == 15 &&
		       f->size == 6 && f->count == 1;
	case 2:
		return f->page == 1 && f->usage == 48 && f->max == X_LIMIT &&
		       f->size == 16 && f->count == 1;
	default:
		return f->page == 1 && f->usage == 49 && f->max == Y_LIMIT &&
		       f->size == 16 && f->count == 1;
	}
}

static unsigned int compatible_layout(const u8 *buf, size_t len)
{
	struct pogo_field f = {};
	unsigned int fields[4] = {}, mask = POGO_ALL;
	u32 id = 0;
	size_t pos = 0;

	while (pos < len) {
		u8 tag = buf[pos++];
		unsigned int i, n = tag & 3;
		u32 value = 0;

		if (n == 3)
			n = 4;
		if (tag == 0xfe || n > len - pos)
			return 0;
		for (i = 0; i < n; i++)
			value |= (u32)buf[pos++] << (i * 8);
		switch (tag & 0xfc) {
		case 0x04: f.page = value; break;
		case 0x14: f.min = value; break;
		case 0x24: f.max = value; break;
		case 0x74: f.size = value; break;
		case 0x84: id = value; break;
		case 0x94: f.count = value; break;
		case 0x08:
			if (!f.usage)
				f.usage = value;
			else
				f.second = value;
			break;
		case 0x18: f.lo = value; break;
		case 0x28: f.hi = value; break;
		case 0xa4: /* PUSH/POP are outside the pinned format. */
		case 0xb4:
			return 0;
		case 0x80:
			if (id && id <= 3 && !expected_field(&f, id, fields[id]++, value))
				mask &= ~BIT(id - 1);
			break;
		}
		if (!(tag & 12))
			f.usage = f.second = f.lo = f.hi = 0;
	}
	if (fields[1] != 3)
		mask &= ~POGO_KEYS;
	if (!fields[2])
		mask &= ~POGO_MEDIA;
	if (fields[3] != 16)
		mask &= ~POGO_PAD;
	if ((mask & POGO_MEDIA) && fields[2] == 1)
		mask |= POGO_SHORT;
	return mask;
}
#endif
