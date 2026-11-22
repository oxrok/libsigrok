/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2014 Bert Vermeulen <bert@biot.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * The vendor tree (WeActStudio.U3LogicAnalyzer) changes libsigrok's
 * shared src/soft-trigger.c: soft_trigger_logic_new() takes a unit size
 * and an "arm when the pre-trigger window is full" flag, a
 * soft_trigger_logic_reset() is added, and the structure grows two
 * fields. Every other driver with a software trigger would run that
 * code too. So the vendor's soft-trigger.c lives in this directory
 * instead, and the names below map the driver's calls to it; the shared
 * one is left as it is.
 *
 * Include this after libsigrok-internal.h.
 */

#ifndef LIBSIGROK_HARDWARE_WCH_CH32H417_LIBUSB_SOFT_TRIGGER_H
#define LIBSIGROK_HARDWARE_WCH_CH32H417_LIBUSB_SOFT_TRIGGER_H

#define soft_trigger_logic ch32h417_libusb_soft_trigger_logic
#define soft_trigger_logic_new ch32h417_libusb_soft_trigger_logic_new
#define soft_trigger_logic_free ch32h417_libusb_soft_trigger_logic_free
#define soft_trigger_logic_reset ch32h417_libusb_soft_trigger_logic_reset
#define soft_trigger_logic_check ch32h417_libusb_soft_trigger_logic_check

struct soft_trigger_logic {
	const struct sr_dev_inst *sdi;
	const struct sr_trigger *trigger;
	int count;
	int unitsize;
	int cur_stage;
	uint8_t *prev_sample;
	uint8_t *pre_trigger_buffer;
	uint8_t *pre_trigger_head;
	int pre_trigger_size;
	int pre_trigger_fill;
	/* Samples still to be swallowed before matching may start; 0 = now. */
	uint64_t samples_until_armed;
	/* Value to reload samples_until_armed with on reset; 0 = never wait. */
	uint64_t arm_after_samples;
};

SR_PRIV struct soft_trigger_logic *soft_trigger_logic_new(
		const struct sr_dev_inst *sdi, struct sr_trigger *trigger,
		int pre_trigger_samples, int unitsize, gboolean arm_when_full);
SR_PRIV void soft_trigger_logic_free(struct soft_trigger_logic *st);
SR_PRIV void soft_trigger_logic_reset(struct soft_trigger_logic *st);
SR_PRIV int soft_trigger_logic_check(struct soft_trigger_logic *st, uint8_t *buf,
		int len, int *pre_trigger_samples);

#endif
