/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2026 Michael Walker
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

#ifndef LIBSIGROK_HARDWARE_LOGIC_BOOLE_16_PROTOCOL_H
#define LIBSIGROK_HARDWARE_LOGIC_BOOLE_16_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <libusb.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"

#define LOG_PREFIX "logic-boole-16"

/*
 * The board is an FX3 and a Spartan-6, and keeps nothing without power.
 * Plugged in, the FX3 runs the boot loader in its ROM. The host writes
 * the firmware into the FX3's RAM, and the firmware then shifts a design
 * into the FPGA. The requests, the registers and the stream are described
 * in docs/protocol.md of https://github.com/mgwalkerjr95/logic-boole-16
 */

/* The boot loader in the FX3's ROM has Infineon's ID. */
#define LB16_VID_BOOT		0x04b4
#define LB16_PID_BOOT		0x00f3
/* The firmware has the ID of the SDK's examples, and names itself. */
#define LB16_VID		0x04b4
#define LB16_PID		0x00f1
#define LB16_MANUFACTURER	"Logic Boole"
#define LB16_PRODUCT		"Logic Boole 16"

#define LB16_FIRMWARE		"logic-boole-16-firmware.img"
#define LB16_BITSTREAM		"logic-boole-16-gateware.bin"

#define LB16_USB_INTERFACE	0
#define LB16_EP_IN		0x81
#define LB16_USB_TIMEOUT_MS	5000

#define LB16_NUM_CHANNELS	16
#define LB16_NUM_PODS		2

/* The firmware this driver is written for, and the oldest it accepts. */
#define LB16_FW_VERSION_MIN	3
/* The oldest design of the FPGA that has the trigger. */
#define LB16_DESIGN_VERSION_MIN	4
/* The design from which register 2E (the Raspberry Pi's lines) exists. */
#define LB16_DESIGN_VERSION_PI	5

/* Vendor requests. */
#define LB16_REQ_BOOT_MEMORY	0xa0	/* The ROM's boot loader. */
#define LB16_REQ_STATUS		0xb0
#define LB16_REQ_FPGA_BEGIN	0xb3
#define LB16_REQ_FPGA_DATA	0xb4
#define LB16_REQ_FPGA_END	0xb5
#define LB16_REQ_TO_BOOT	0xb7
#define LB16_REQ_MARK		0xbb
#define LB16_REQ_PORT_START	0xc0
#define LB16_REQ_STREAM_START	0xc2
#define LB16_REQ_STREAM_STOP	0xc3
#define LB16_REQ_RUN		0xc4
#define LB16_REQ_STREAM_END	0xc5
#define LB16_REQ_REG_WRITE	0xd0
#define LB16_REQ_REG_READ	0xd1

#define LB16_STATUS_SIZE	64
#define LB16_STATUS_MAGIC	"LBC2"
/* Byte 7 of the status. */
#define LB16_FLAG_STREAM	(1 << 4)
#define LB16_FLAG_RUN		(1 << 5)
#define LB16_FLAG_FPGA_ANSWERS	(1 << 6)
/* The FPGA's DONE pin is the FX3's GPIO 27. */
#define LB16_PIN_DONE		27
/* The flags of the last load of the FPGA. */
#define LB16_CFG_READY		(1 << 2)
#define LB16_CFG_CRC_ERROR	(1 << 3)
#define LB16_CFG_DONE		(1 << 4)

/* The FPGA's registers. */
#define LB16_REG_ID		0x00
#define LB16_REG_VERSION	0x03
#define LB16_REG_CONTROL	0x04
#define LB16_REG_STATUS		0x05
#define LB16_REG_DIVIDER	0x08
#define LB16_REG_THRESHOLDS	0x0c
#define LB16_REG_LIMIT		0x10
#define LB16_REG_SAMPLES	0x18
#define LB16_REG_BURST		0x20
#define LB16_REG_WORDS		0x24
#define LB16_REG_FLAGS		0x2a
#define LB16_REG_FIFO_BITS	0x2b
#define LB16_REG_FASTEST	0x2c
#define LB16_REG_STAGES		0x2d
#define LB16_REG_PI_LINES	0x2e
#define LB16_REG_CLOCK		0x30
#define LB16_REG_STAGES_USED	0x31
#define LB16_REG_KEEP		0x32
#define LB16_REG_TRIGGER	0x34
#define LB16_REG_WORDS_BEFORE	0x36
#define LB16_REG_STAGE_MODE	0x38
#define LB16_REG_STAGE		0x40
#define LB16_REG_FILTERS	0x80
#define LB16_REG_COUNT		0x40	/* What one read of the registers gets. */

#define LB16_CONTROL_RLE	(1 << 0)
/* Register 05. */
#define LB16_ST_LOCKED		(1 << 0)
#define LB16_ST_DONE		(1 << 3)
#define LB16_ST_OVERFLOW	(1 << 4)
#define LB16_ST_WRITER(x)	((x) >> 5)
/* Register 34. */
#define LB16_TRG_TRIGGERED	(1 << 0)
#define LB16_TRG_SENT		(1 << 1)

#define LB16_MAX_STAGES		4
#define LB16_STAGE_SIZE		16

/* The FX3's buffers for the stream: their size in KB, and how many. */
#define LB16_BUFFER_KB		16
#define LB16_BUFFERS		8

/* The filter behind a threshold's PWM settles in 120 ms. */
#define LB16_SETTLE_MS		150
#define LB16_STATUS_POLL_MS	20
/* How long the host waits for the firmware to appear on USB. */
#define LB16_RENUM_GONE_MS	300
#define LB16_RENUM_WAIT_MS	10000

#define LB16_NUM_TRANSFERS	8
#define LB16_TRANSFER_SIZE_MIN	(16 * 1024)
#define LB16_TRANSFER_SIZE_MAX	(1024 * 1024)
/* Samples in one packet to the session. */
#define LB16_OUT_SAMPLES	(256 * 1024)

/* A revision of the board: the scale of its thresholds. */
struct lb16_revision {
	const char *name;
	uint8_t mark;		/* What request BB gives for it. */
	double full_scale;	/* Volts at the probe for a duty of 4096. */
	double thr_min, thr_max;
};

struct lb16_status {
	unsigned int fw_version;
	unsigned int speed;
	uint8_t flags;
	uint64_t pins;
	uint32_t cfg_bytes;
	uint16_t cfg_flags;
	uint32_t pib_errors;
	uint16_t pib_first;
	uint8_t fpga_version;
	uint8_t fpga_status;
};

enum lb16_state {
	LB16_IDLE,
	LB16_RUNNING,	/* RUN is high. */
	LB16_ENDING,	/* RUN is low; the last data and the empty packet. */
	LB16_STOPPING,	/* The reads still queued are being called off. */
};

struct dev_context {
	const struct lb16_revision *revision;
	unsigned int fw_version;
	unsigned int design_version;
	unsigned int num_stages;
	unsigned int fifo_words;
	uint64_t fastest;	/* Samples a second with the divider at 0. */

	uint64_t samplerate;
	uint64_t limit_samples;
	uint64_t limit_msec;
	uint64_t capture_ratio;
	double threshold[LB16_NUM_PODS];
	struct sr_channel_group *pods[LB16_NUM_PODS];

	enum lb16_state state;
	struct libusb_transfer **transfers;
	unsigned int num_transfers;
	unsigned int pending;
	size_t transfer_size;
	int packet_size;
	gboolean ended;		/* The empty packet after the last data came. */
	gboolean failed;	/* A read failed: nothing more is passed on. */
	gboolean stop_requested;
	gint64 started_us, last_data_us, last_poll_us, ending_us;

	uint8_t carry[4];	/* A word that a read ended in the middle of. */
	unsigned int carry_len;
	uint16_t *out;
	size_t out_fill;
	uint64_t words_received;
	uint64_t samples_sent;

	/*
	 * With a trigger, the FPGA keeps its newest words while it waits and
	 * sends them when the trigger comes. The words are held here until
	 * the FPGA has said which of them begins with the trigger sample.
	 */
	gboolean use_trigger;
	gboolean trigger_known;
	uint32_t words_before;	/* Words before the trigger sample's word. */
	GByteArray *held;
	uint64_t pre_samples;	/* How many samples before the trigger to keep. */
	uint64_t skip;		/* Samples at the stream's start to leave out. */
	uint64_t total_samples;	/* With a trigger: the capture's length. 0: any. */
	gboolean complete;	/* That many samples have been passed on. */
	gboolean mark_trigger;
	uint64_t trigger_pos;	/* The trigger sample's number in the stream. */
	uint64_t pos;		/* Samples of the stream seen so far. */
};

SR_PRIV const struct lb16_revision *lb16_revision_by_mark(uint8_t mark);
SR_PRIV const struct lb16_revision *lb16_revision_by_name(const char *name);

SR_PRIV int lb16_upload_firmware(struct sr_context *ctx, libusb_device *dev);
SR_PRIV int lb16_get_status(libusb_device_handle *hdl, struct lb16_status *st);
SR_PRIV int lb16_get_mark(libusb_device_handle *hdl, uint8_t *mark);
SR_PRIV int lb16_init_device(const struct sr_dev_inst *sdi);
SR_PRIV int lb16_set_thresholds(const struct sr_dev_inst *sdi);
SR_PRIV uint64_t lb16_nearest_samplerate(uint64_t fastest, uint64_t rate,
	uint32_t *divider);

SR_PRIV int lb16_acquisition_start(const struct sr_dev_inst *sdi);
SR_PRIV int lb16_acquisition_stop(const struct sr_dev_inst *sdi);
SR_PRIV int lb16_receive_data(int fd, int revents, void *cb_data);

/* The stream's words as samples: also what the tests call. */
SR_PRIV void lb16_stream_reset(struct dev_context *devc);
SR_PRIV void lb16_stream_bytes(const struct sr_dev_inst *sdi,
	const uint8_t *data, size_t length);
SR_PRIV void lb16_stream_trigger_known(const struct sr_dev_inst *sdi,
	uint32_t words_before);
SR_PRIV void lb16_stream_finish(const struct sr_dev_inst *sdi);

#endif
