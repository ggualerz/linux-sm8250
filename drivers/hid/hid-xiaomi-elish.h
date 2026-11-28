/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HID_XIAOMI_ELISH_H
#define HID_XIAOMI_ELISH_H

#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/types.h>

/* Query and notification captures use the same 64-byte A2 envelope. */
static inline int elish_report_state(const u8 *data, size_t size, u8 report_id)
{
	u8 checksum = 0;
	unsigned int i;

	if (size != 64 || data[0] != report_id || data[1] != 0x31 ||
	    data[2] != 0x38 || data[3] != 0x80 || data[4] != 0xa2 ||
	    data[5] != 13)
		return -EPROTO;

	for (i = 0; i < 19; i++)
		checksum += data[i];
	if (checksum != data[19])
		return -EBADMSG;

	/* Protection, TRX and pogo faults must not authorize input devices. */
	if (data[18] || (data[9] & 3) == 1 ||
	    (data[9] & 0x63) == 0x43)
		return -EIO;
	if ((data[9] & 0x63) == 0x23)
		return 1;
	if (!(data[9] & 3))
		return 0;

	return -EAGAIN;
}

static inline int elish_connection_state(const u8 *data, size_t size)
{
	return elish_report_state(data, size, 0x24);
}

static inline int elish_notification_state(const u8 *data, size_t size)
{
	return elish_report_state(data, size, 0x26);
}

struct elish_gate {
	bool attached;
	bool detach_pending;
	unsigned long detach_since;
};

/* Require two valid disconnected queries separated by the debounce interval. */
static inline bool elish_gate_update(struct elish_gate *gate, int state,
				     unsigned long now, unsigned long debounce)
{
	bool before = gate->attached;

	if (state != 0) {
		gate->detach_pending = false;
		if (state == 1)
			gate->attached = true;
	} else if (gate->attached) {
		if (!gate->detach_pending) {
			gate->detach_pending = true;
			gate->detach_since = now;
		} else if (time_after_eq(now, gate->detach_since + debounce)) {
			gate->attached = false;
			gate->detach_pending = false;
		}
	}

	return gate->attached != before;
}

#endif
