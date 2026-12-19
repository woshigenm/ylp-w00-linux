/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef YLP_WIRE_H
#define YLP_WIRE_H

#include <linux/types.h>

enum producer { ACCEL, GYRO, HALL, ALS, NUM_KINDS };
extern const char * const names[NUM_KINDS];
struct suid {
	u64 lo, hi;
};

struct batch {
	const u8 *p;
	size_t n;
};

struct sample {
	u64 tick;
	s32 axis[3];
	int quality;
};

/* request[0..1] carries the IDL count, followed by sns_client_request_msg. */
#define MAX_REQ 80
size_t build_request(u8 request[MAX_REQ], enum producer k,
		     const struct suid *target, bool stop);
int open_report(const void *p, size_t n, struct suid *from, struct batch *events);
bool is_lookup(struct suid id);
int next_event(struct batch *events, u32 *id, u64 *tick, struct batch *payload);
int lookup_result(struct batch payload, enum producer k, struct suid *out);
int decode_sample(struct batch payload, enum producer k, u32 id, struct sample *out);

#endif
