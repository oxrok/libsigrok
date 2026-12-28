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

#include <config.h>
#include <math.h>
#include <string.h>
#include <glib.h>
#include <libusb.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"
#include "protocol.h"

/* The largest files the driver will read. */
#define FIRMWARE_SIZE_MAX	(1024 * 1024)
#define BITSTREAM_SIZE_MAX	(4 * 1024 * 1024)
/* The most that the boot loader and the firmware take in one request. */
#define CHUNK_SIZE		4096

/* The 2.495 V reference, a divider, and the probe's 866 k over 215 k. */
#define FULL_SCALE(divider)	(2.495 * (divider) * (866.0 + 215.0) / 215.0)

static const struct lb16_revision revisions[] = {
	{ "V1.0.0", 0, FULL_SCALE(0.2494), 0.3, 3.0 },
	{ "V1.0.1", 1, FULL_SCALE(0.5), 0.3, 6.0 },
};

SR_PRIV const struct lb16_revision *lb16_revision_by_mark(uint8_t mark)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(revisions); i++) {
		if (revisions[i].mark == mark)
			return &revisions[i];
	}

	return NULL;
}

SR_PRIV const struct lb16_revision *lb16_revision_by_name(const char *name)
{
	size_t i;

	if (!name)
		return &revisions[0];
	if (*name == 'v' || *name == 'V')
		name++;
	for (i = 0; i < ARRAY_SIZE(revisions); i++) {
		if (!g_ascii_strcasecmp(revisions[i].name + 1, name))
			return &revisions[i];
	}

	return NULL;
}

static uint32_t rl24(const uint8_t *p)
{
	return p[0] | (p[1] << 8) | ((uint32_t)p[2] << 16);
}

static uint64_t rl48(const uint8_t *p)
{
	return RL32(p) | ((uint64_t)RL16(p + 4) << 32);
}

static int ctrl_out(libusb_device_handle *hdl, uint8_t request,
	uint16_t value, uint16_t index, const uint8_t *data, size_t length)
{
	int ret;

	ret = libusb_control_transfer(hdl,
		LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_ENDPOINT_OUT, request,
		value, index, (unsigned char *)data, length,
		LB16_USB_TIMEOUT_MS);
	if (ret != (int)length) {
		sr_dbg("Request %02x out failed: %s.", request,
			ret < 0 ? libusb_error_name(ret) : "short");
		return SR_ERR;
	}

	return SR_OK;
}

static int ctrl_in(libusb_device_handle *hdl, uint8_t request,
	uint16_t value, uint16_t index, uint8_t *data, size_t length)
{
	int ret;

	ret = libusb_control_transfer(hdl,
		LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_ENDPOINT_IN, request,
		value, index, data, length, LB16_USB_TIMEOUT_MS);
	if (ret != (int)length) {
		sr_dbg("Request %02x in failed: %s.", request,
			ret < 0 ? libusb_error_name(ret) : "short");
		return SR_ERR;
	}

	return SR_OK;
}

static int reg_read(libusb_device_handle *hdl, unsigned int reg,
	uint8_t *data, size_t length)
{
	return ctrl_in(hdl, LB16_REQ_REG_READ, reg, 0, data, length);
}

static int reg_write(libusb_device_handle *hdl, unsigned int reg,
	const uint8_t *data, size_t length)
{
	return ctrl_out(hdl, LB16_REQ_REG_WRITE, reg, 0, data, length);
}

/* The FPGA's first 64 registers, if it runs the standard design. */
static int read_design(libusb_device_handle *hdl, uint8_t *regs)
{
	static const uint8_t id[] = { 0x4c, 0x42, 0x16 };

	if (reg_read(hdl, 0, regs, LB16_REG_COUNT) != SR_OK)
		return SR_ERR;
	if (memcmp(regs + LB16_REG_ID, id, sizeof(id)))
		return SR_ERR_NA;

	return SR_OK;
}

/*
 * A firmware image for the FX3: "CY", two flag bytes, then sections of
 * (length in 32-bit words, address, data), a length of zero with the entry
 * address, and the sum of all data words. With hdl, the sections are
 * written to the FX3's RAM through the boot loader in its ROM and read
 * back; without, the image is only checked.
 */
static int walk_image(libusb_device_handle *hdl, const uint8_t *img,
	size_t size, uint32_t *entry)
{
	uint8_t back[CHUNK_SIZE];
	uint32_t count, address, sum, at;
	size_t pos, length, done, n, i;
	gboolean in_ram, in_tcm;

	if (size < 4 || img[0] != 'C' || img[1] != 'Y') {
		sr_err("The firmware file is not an FX3 image.");
		return SR_ERR;
	}
	if ((img[2] & 1) || img[3] != 0xb0) {
		sr_err("The firmware file is not an image for the FX3's RAM.");
		return SR_ERR;
	}
	pos = 4;
	sum = 0;
	while (1) {
		if (pos + 8 > size)
			goto truncated;
		count = RL32(img + pos);
		address = RL32(img + pos + 4);
		pos += 8;
		if (!count)
			break;
		if (count > (size - pos) / 4)
			goto truncated;
		length = (size_t)count * 4;
		/* (so written that no sum can wrap around in 32 bits) */
		in_ram = address >= 0x40003000 && address < 0x40080000
			&& length <= 0x40080000 - address;
		in_tcm = address >= 0x100 && address < 0x4000
			&& length <= 0x4000 - address;
		if (!in_ram && !in_tcm) {
			sr_err("The firmware file has a section outside the "
				"FX3's memory, at %08x.", address);
			return SR_ERR;
		}
		for (i = 0; i < length; i += 4)
			sum += RL32(img + pos + i);
		for (done = 0; hdl && done < length; done += n) {
			n = MIN(length - done, CHUNK_SIZE);
			at = address + done;
			if (ctrl_out(hdl, LB16_REQ_BOOT_MEMORY, at & 0xffff,
					at >> 16, img + pos + done, n) != SR_OK
			    || ctrl_in(hdl, LB16_REQ_BOOT_MEMORY, at & 0xffff,
					at >> 16, back, n) != SR_OK
			    || memcmp(back, img + pos + done, n)) {
				sr_err("The firmware could not be written at "
					"%08x.", at);
				return SR_ERR;
			}
		}
		pos += length;
	}
	if (pos + 4 > size)
		goto truncated;
	if (RL32(img + pos) != sum) {
		sr_err("The firmware file's checksum is wrong.");
		return SR_ERR;
	}
	*entry = address;

	return SR_OK;

truncated:
	sr_err("The firmware file is cut short.");
	return SR_ERR;
}

/* Loads the firmware into an FX3 that runs the boot loader in its ROM. */
SR_PRIV int lb16_upload_firmware(struct sr_context *ctx, libusb_device *dev)
{
	libusb_device_handle *hdl;
	uint8_t *img;
	size_t size;
	uint32_t entry;
	int ret;

	img = sr_resource_load(ctx, SR_RESOURCE_FIRMWARE, LB16_FIRMWARE,
		&size, FIRMWARE_SIZE_MAX);
	if (!img)
		return SR_ERR;
	/* A bad file fails before the FX3 is touched. */
	if (walk_image(NULL, img, size, &entry) != SR_OK) {
		g_free(img);
		return SR_ERR;
	}
	if ((ret = libusb_open(dev, &hdl)) != 0) {
		sr_err("Failed to open the device: %s.", libusb_error_name(ret));
		g_free(img);
		return SR_ERR;
	}
	ret = walk_image(hdl, img, size, &entry);
	g_free(img);
	if (ret == SR_OK) {
		sr_info("Firmware written; starting it.");
		/* The FX3 leaves USB as it starts: there is no answer. */
		libusb_control_transfer(hdl,
			LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_ENDPOINT_OUT,
			LB16_REQ_BOOT_MEMORY, entry & 0xffff, entry >> 16,
			NULL, 0, 1000);
	}
	libusb_close(hdl);

	return ret;
}

SR_PRIV int lb16_get_status(libusb_device_handle *hdl, struct lb16_status *st)
{
	uint8_t raw[LB16_STATUS_SIZE];

	if (ctrl_in(hdl, LB16_REQ_STATUS, 0, 0, raw, sizeof(raw)) != SR_OK)
		return SR_ERR;
	if (memcmp(raw, LB16_STATUS_MAGIC, 4)) {
		sr_dbg("The device does not answer as the board's firmware.");
		return SR_ERR_NA;
	}
	st->fw_version = RL16(raw + 4);
	st->speed = raw[6];
	st->flags = raw[7];
	st->pins = RL32(raw + 24) | ((uint64_t)RL32(raw + 28) << 32);
	st->cfg_bytes = RL32(raw + 32);
	st->cfg_flags = RL16(raw + 36);
	st->pib_errors = RL32(raw + 48);
	st->pib_first = RL16(raw + 52);
	st->fpga_version = raw[62];
	st->fpga_status = raw[63];

	return SR_OK;
}

/* What the firmware read off the board to tell its revision. */
SR_PRIV int lb16_get_mark(libusb_device_handle *hdl, uint8_t *mark)
{
	uint8_t raw[4];

	if (ctrl_in(hdl, LB16_REQ_MARK, 0, 0, raw, sizeof(raw)) != SR_OK)
		return SR_ERR;
	*mark = raw[0];

	return SR_OK;
}

/* Ends a capture that a program left running: RUN low, the stream stopped. */
static void stop_stream(libusb_device_handle *hdl)
{
	ctrl_out(hdl, LB16_REQ_RUN, 0, 0, NULL, 0);
	ctrl_out(hdl, LB16_REQ_STREAM_STOP, 0, 0, NULL, 0);
}

static int load_fpga(const struct sr_dev_inst *sdi)
{
	static const uint8_t sync[] = { 0xaa, 0x99, 0x55, 0x66 };
	struct sr_usb_dev_inst *usb;
	struct drv_context *drvc;
	struct lb16_status st;
	uint8_t regs[LB16_REG_COUNT];
	uint8_t *bits;
	size_t size, pos, n;
	int ret;

	usb = sdi->conn;
	drvc = sdi->driver->context;

	bits = sr_resource_load(drvc->sr_ctx, SR_RESOURCE_FIRMWARE,
		LB16_BITSTREAM, &size, BITSTREAM_SIZE_MAX);
	if (!bits)
		return SR_ERR;
	/* A bitstream has its sync word within its first bytes. */
	for (pos = 0; pos + sizeof(sync) <= MIN(size, 256); pos++) {
		if (!memcmp(bits + pos, sync, sizeof(sync)))
			break;
	}
	if (pos + sizeof(sync) > MIN(size, 256)) {
		sr_err("%s is not an FPGA bitstream.", LB16_BITSTREAM);
		g_free(bits);
		return SR_ERR;
	}

	sr_info("Loading the FPGA with %s.", LB16_BITSTREAM);
	ret = ctrl_out(usb->devhdl, LB16_REQ_FPGA_BEGIN, 0, 0, NULL, 0);
	if (ret == SR_OK)
		ret = lb16_get_status(usb->devhdl, &st);
	if (ret != SR_OK || !(st.cfg_flags & LB16_CFG_READY)) {
		sr_err("The FPGA did not get ready for its configuration.");
		g_free(bits);
		return SR_ERR;
	}
	for (pos = 0; pos < size; pos += n) {
		n = MIN(size - pos, CHUNK_SIZE);
		if (ctrl_out(usb->devhdl, LB16_REQ_FPGA_DATA, 0, 0,
				bits + pos, n) != SR_OK) {
			sr_err("The bitstream could not be sent.");
			g_free(bits);
			return SR_ERR;
		}
	}
	g_free(bits);
	if (ctrl_out(usb->devhdl, LB16_REQ_FPGA_END, 0, 0, NULL, 0) != SR_OK
	    || lb16_get_status(usb->devhdl, &st) != SR_OK)
		return SR_ERR;
	if (st.cfg_flags & LB16_CFG_CRC_ERROR) {
		sr_err("The FPGA found a CRC error in the bitstream.");
		return SR_ERR;
	}
	if (st.cfg_bytes != size || !(st.cfg_flags & LB16_CFG_DONE)
	    || !((st.pins >> LB16_PIN_DONE) & 1)) {
		sr_err("The FPGA did not start after its configuration.");
		return SR_ERR;
	}
	g_usleep(50 * 1000);
	if (read_design(usb->devhdl, regs) != SR_OK) {
		sr_err("The FPGA is configured, but does not answer as the "
			"board's design.");
		return SR_ERR;
	}
	if (!(regs[LB16_REG_STATUS] & LB16_ST_LOCKED)) {
		sr_err("The FPGA is configured, but its clock did not start.");
		return SR_ERR;
	}

	return SR_OK;
}

SR_PRIV int lb16_set_thresholds(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	uint8_t want[4], regs[LB16_REG_COUNT];
	long duty;
	int i;

	devc = sdi->priv;
	usb = sdi->conn;

	for (i = 0; i < LB16_NUM_PODS; i++) {
		duty = lround(devc->threshold[i] / devc->revision->full_scale
			* 4096);
		duty = CLAMP(duty, 0, 4095);
		WL16(want + 2 * i, duty);
	}
	if (read_design(usb->devhdl, regs) != SR_OK)
		return SR_ERR;
	if (!memcmp(regs + LB16_REG_THRESHOLDS, want, sizeof(want)))
		return SR_OK;
	if (reg_write(usb->devhdl, LB16_REG_THRESHOLDS, want,
			sizeof(want)) != SR_OK)
		return SR_ERR;
	g_usleep(LB16_SETTLE_MS * 1000);
	if (read_design(usb->devhdl, regs) != SR_OK
	    || memcmp(regs + LB16_REG_THRESHOLDS, want, sizeof(want))) {
		sr_err("The FPGA did not take the thresholds.");
		return SR_ERR;
	}

	return SR_OK;
}

/* After the device was opened: the FPGA loaded, the thresholds set. */
SR_PRIV int lb16_init_device(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	struct lb16_status st;
	uint8_t regs[LB16_REG_COUNT];
	int ret;

	devc = sdi->priv;
	usb = sdi->conn;

	if ((ret = lb16_get_status(usb->devhdl, &st)) != SR_OK)
		return ret;
	devc->fw_version = st.fw_version;
	if (st.flags & (LB16_FLAG_STREAM | LB16_FLAG_RUN)) {
		/* This driver holds the interface, so that program has ended. */
		sr_info("Stopping a capture that was left running.");
		stop_stream(usb->devhdl);
	}

	ret = SR_ERR;
	if ((st.pins >> LB16_PIN_DONE) & 1)
		ret = read_design(usb->devhdl, regs);
	if (ret != SR_OK || regs[LB16_REG_VERSION] < LB16_DESIGN_VERSION_MIN) {
		if ((ret = load_fpga(sdi)) != SR_OK)
			return ret;
		if (read_design(usb->devhdl, regs) != SR_OK)
			return SR_ERR;
	}
	devc->design_version = regs[LB16_REG_VERSION];
	devc->num_stages = MIN(regs[LB16_REG_STAGES], LB16_MAX_STAGES);
	devc->fifo_words = 1U << MIN(regs[LB16_REG_FIFO_BITS], 20);
	devc->fastest = SR_MHZ(regs[LB16_REG_FASTEST] ? regs[LB16_REG_FASTEST] : 100);
	if (devc->design_version < LB16_DESIGN_VERSION_MIN) {
		sr_err("The FPGA's design is version %u, and this driver "
			"needs version %u or later: install a newer %s.",
			devc->design_version, LB16_DESIGN_VERSION_MIN,
			LB16_BITSTREAM);
		return SR_ERR;
	}
	devc->samplerate = lb16_nearest_samplerate(devc->fastest,
		devc->samplerate, NULL);
	sr_info("Firmware version %u, design version %u, board %s.",
		devc->fw_version, devc->design_version, devc->revision->name);

	return lb16_set_thresholds(sdi);
}

/* The rate the board has that is nearest: fastest / (divider + 1). */
SR_PRIV uint64_t lb16_nearest_samplerate(uint64_t fastest, uint64_t rate,
	uint32_t *divider)
{
	uint64_t n;

	if (!rate)
		rate = 1;
	n = (fastest + rate / 2) / rate;
	n = CLAMP(n, 1, 1 << 24);
	if (divider)
		*divider = n - 1;

	return fastest / n;
}

/* ---- The stream: 32-bit words, each a sample and how long it lasted. ---- */

SR_PRIV void lb16_stream_reset(struct dev_context *devc)
{
	devc->carry_len = 0;
	devc->out_fill = 0;
	devc->words_received = 0;
	devc->samples_sent = 0;
	devc->pos = 0;
	devc->skip = 0;
	devc->complete = FALSE;
	devc->mark_trigger = FALSE;
	devc->trigger_known = FALSE;
	devc->words_before = 0;
	if (devc->held)
		g_byte_array_free(devc->held, TRUE);
	devc->held = devc->use_trigger ? g_byte_array_new() : NULL;
}

static void flush_samples(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_datafeed_packet packet;
	struct sr_datafeed_logic logic;

	devc = sdi->priv;
	if (!devc->out_fill)
		return;
	logic.length = devc->out_fill * sizeof(uint16_t);
	logic.unitsize = sizeof(uint16_t);
	logic.data = devc->out;
	packet.type = SR_DF_LOGIC;
	packet.payload = &logic;
	sr_session_send(sdi, &packet);
	devc->samples_sent += devc->out_fill;
	devc->out_fill = 0;
}

static void emit_words(const struct sr_dev_inst *sdi, const uint8_t *p,
	size_t count)
{
	struct dev_context *devc;
	uint16_t value, *dst;
	uint64_t n, left;
	size_t k, i;

	devc = sdi->priv;
	for (; count; count--, p += 4) {
		if (devc->mark_trigger && devc->pos >= devc->trigger_pos) {
			flush_samples(sdi);
			std_session_send_df_trigger(sdi);
			devc->mark_trigger = FALSE;
		}
		/* The samples go to the session with their low byte first. */
		value = GUINT16_TO_LE(RL16(p));
		n = (uint64_t)RL16(p + 2) + 1;
		devc->pos += n;
		if (devc->skip) {
			if (devc->skip >= n) {
				devc->skip -= n;
				continue;
			}
			n -= devc->skip;
			devc->skip = 0;
		}
		/* The capture is as long as was asked for: see total_samples. */
		if (devc->total_samples) {
			left = devc->total_samples - devc->samples_sent
				- devc->out_fill;
			if (n >= left) {
				n = left;
				devc->complete = TRUE;
			}
		}
		while (n) {
			k = MIN(n, LB16_OUT_SAMPLES - devc->out_fill);
			dst = devc->out + devc->out_fill;
			for (i = 0; i < k; i++)
				dst[i] = value;
			devc->out_fill += k;
			n -= k;
			if (devc->out_fill == LB16_OUT_SAMPLES)
				flush_samples(sdi);
		}
	}
}

/* How many samples the first words of the held ones cover. */
static uint64_t held_samples(const struct dev_context *devc, size_t count)
{
	const uint8_t *p;
	uint64_t n;

	p = devc->held->data;
	for (n = 0; count; count--, p += 4)
		n += (uint64_t)RL16(p + 2) + 1;

	return n;
}

/*
 * Passes on the words held back for the trigger, without the samples
 * that are further before it than was asked for.
 */
static void release_held(const struct sr_dev_inst *sdi, gboolean triggered)
{
	struct dev_context *devc;
	GByteArray *held;
	uint64_t before;

	devc = sdi->priv;
	if (triggered) {
		before = held_samples(devc, devc->words_before);
		devc->trigger_pos = before;
		devc->mark_trigger = TRUE;
	} else {
		before = held_samples(devc, devc->held->len / 4);
	}
	devc->skip = before > devc->pre_samples ? before - devc->pre_samples : 0;
	held = devc->held;
	devc->held = NULL;
	emit_words(sdi, held->data, held->len / 4);
	g_byte_array_free(held, TRUE);
}

static void take_words(const struct sr_dev_inst *sdi, const uint8_t *p,
	size_t count)
{
	struct dev_context *devc;

	devc = sdi->priv;
	devc->words_received += count;
	if (!devc->held) {
		emit_words(sdi, p, count);
		return;
	}
	g_byte_array_append(devc->held, p, count * 4);
	if (devc->trigger_known && devc->held->len / 4 >= devc->words_before)
		release_held(sdi, TRUE);
}

SR_PRIV void lb16_stream_bytes(const struct sr_dev_inst *sdi,
	const uint8_t *data, size_t length)
{
	struct dev_context *devc;
	size_t count;

	devc = sdi->priv;
	while (devc->carry_len && devc->carry_len < 4 && length) {
		devc->carry[devc->carry_len++] = *data++;
		length--;
	}
	if (devc->carry_len == 4) {
		take_words(sdi, devc->carry, 1);
		devc->carry_len = 0;
	}
	count = length / 4;
	if (count)
		take_words(sdi, data, count);
	data += count * 4;
	length -= count * 4;
	while (length--)
		devc->carry[devc->carry_len++] = *data++;
}

/* The FPGA has said how many words came before the trigger sample's. */
SR_PRIV void lb16_stream_trigger_known(const struct sr_dev_inst *sdi,
	uint32_t words_before)
{
	struct dev_context *devc;

	devc = sdi->priv;
	if (!devc->held || devc->trigger_known)
		return;
	devc->trigger_known = TRUE;
	devc->words_before = words_before;
	if (devc->held->len / 4 >= words_before)
		release_held(sdi, TRUE);
}

SR_PRIV void lb16_stream_finish(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;
	/* Still held: the capture ended while it waited for its trigger. */
	if (devc->held)
		release_held(sdi, FALSE);
	flush_samples(sdi);
}

/* ---- A capture. ---- */

static int convert_trigger(const struct sr_dev_inst *sdi,
	uint8_t stages[LB16_MAX_STAGES][LB16_STAGE_SIZE], unsigned int *count)
{
	struct dev_context *devc;
	struct sr_trigger *trigger;
	struct sr_trigger_stage *stage;
	struct sr_trigger_match *match;
	GSList *l, *m;
	uint16_t mask, value, rise, fall, bit;
	unsigned int edges;

	devc = sdi->priv;
	*count = 0;
	if (!(trigger = sr_session_trigger_get(sdi->session)))
		return SR_OK;
	for (l = trigger->stages; l; l = l->next) {
		stage = l->data;
		mask = value = rise = fall = 0;
		edges = 0;
		for (m = stage->matches; m; m = m->next) {
			match = m->data;
			if (!match->channel->enabled)
				continue;
			bit = 1 << match->channel->index;
			switch (match->match) {
			case SR_TRIGGER_ZERO:
				mask |= bit;
				break;
			case SR_TRIGGER_ONE:
				mask |= bit;
				value |= bit;
				break;
			case SR_TRIGGER_RISING:
				rise |= bit;
				edges++;
				break;
			case SR_TRIGGER_FALLING:
				fall |= bit;
				edges++;
				break;
			case SR_TRIGGER_EDGE:
				rise |= bit;
				fall |= bit;
				edges++;
				break;
			default:
				return SR_ERR_NA;
			}
		}
		if (!mask && !edges)
			continue;
		/* Of several edges in a stage, the FPGA waits for any one. */
		if (edges > 1) {
			sr_err("A trigger stage takes one edge, with levels "
				"on other channels.");
			return SR_ERR_NA;
		}
		if (*count >= devc->num_stages) {
			sr_err("The board has %u trigger stages.",
				devc->num_stages);
			return SR_ERR_NA;
		}
		/* Mask, value, rise, fall; then the lengths, which are 0. */
		memset(stages[*count], 0, LB16_STAGE_SIZE);
		WL16(stages[*count] + 0, mask);
		WL16(stages[*count] + 2, value);
		WL16(stages[*count] + 4, rise);
		WL16(stages[*count] + 6, fall);
		(*count)++;
	}

	return SR_OK;
}

static void free_transfer(struct dev_context *devc,
	struct libusb_transfer *transfer)
{
	unsigned int i;

	for (i = 0; i < devc->num_transfers; i++) {
		if (devc->transfers[i] == transfer)
			devc->transfers[i] = NULL;
	}
	g_free(transfer->buffer);
	libusb_free_transfer(transfer);
	devc->pending--;
}

static void LIBUSB_CALL receive_transfer(struct libusb_transfer *transfer)
{
	const struct sr_dev_inst *sdi;
	struct dev_context *devc;
	int n;

	sdi = transfer->user_data;
	if (!sdi) {
		/* Given up by a capture that is over: see abandon_transfers(). */
		g_free(transfer->buffer);
		libusb_free_transfer(transfer);
		return;
	}
	devc = sdi->priv;

	switch (transfer->status) {
	case LIBUSB_TRANSFER_COMPLETED:
		n = transfer->actual_length;
		if (n > 0 && !devc->failed) {
			devc->last_data_us = g_get_monotonic_time();
			lb16_stream_bytes(sdi, transfer->buffer, n);
		}
		/*
		 * The end of the data is an empty packet. It ends the read
		 * it arrives in, which may hold the last data: so a read
		 * that is not full and holds a whole number of packets.
		 */
		if (devc->state == LB16_ENDING && n < transfer->length
		    && n % devc->packet_size == 0)
			devc->ended = TRUE;
		if (devc->state != LB16_STOPPING && !devc->ended
		    && !devc->failed) {
			if (libusb_submit_transfer(transfer) == 0)
				return;
			devc->failed = TRUE;
		}
		break;
	case LIBUSB_TRANSFER_CANCELLED:
		break;
	default:
		if (!devc->failed)
			sr_err("Reading from the board failed: %s.",
				libusb_error_name(transfer->status));
		devc->failed = TRUE;
		break;
	}
	free_transfer(devc, transfer);
}

static void cancel_transfers(struct dev_context *devc)
{
	unsigned int i;

	for (i = 0; i < devc->num_transfers; i++) {
		if (devc->transfers[i])
			libusb_cancel_transfer(devc->transfers[i]);
	}
}

/*
 * Reads that were called off and have not come back belong to libusb, and
 * cannot be freed yet. They are parted from the device here: whenever one
 * does come back, it frees itself and touches nothing else.
 */
static void abandon_transfers(struct dev_context *devc)
{
	unsigned int i;

	for (i = 0; i < devc->num_transfers; i++) {
		if (!devc->transfers[i])
			continue;
		devc->transfers[i]->user_data = NULL;
		devc->transfers[i] = NULL;
		devc->pending--;
	}
}

static void free_acquisition(struct dev_context *devc)
{
	g_free(devc->transfers);
	devc->transfers = NULL;
	devc->num_transfers = 0;
	g_free(devc->out);
	devc->out = NULL;
	if (devc->held)
		g_byte_array_free(devc->held, TRUE);
	devc->held = NULL;
	devc->state = LB16_IDLE;
}

SR_PRIV int lb16_acquisition_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct drv_context *drvc;
	struct sr_usb_dev_inst *usb;
	struct libusb_transfer *transfer;
	struct lb16_status st;
	struct timeval tv;
	uint8_t regs[LB16_REG_COUNT], back[LB16_STAGE_SIZE];
	uint8_t stages[LB16_MAX_STAGES][LB16_STAGE_SIZE];
	uint8_t settings[5], zeros[16], mode;
	uint32_t divider;
	uint64_t samples, by_time, pre, post, keep, rate;
	unsigned int num_stages, i;
	size_t size;
	gboolean header_sent;
	int ret;

	devc = sdi->priv;
	drvc = sdi->driver->context;
	usb = sdi->conn;
	header_sent = FALSE;

	if (devc->state != LB16_IDLE)
		return SR_ERR_BUG;
	if (lb16_get_status(usb->devhdl, &st) != SR_OK)
		return SR_ERR;
	if (st.flags & (LB16_FLAG_STREAM | LB16_FLAG_RUN))
		stop_stream(usb->devhdl);
	if (read_design(usb->devhdl, regs) != SR_OK) {
		sr_err("The FPGA does not answer: close the device and open "
			"it again.");
		return SR_ERR;
	}
	if (LB16_ST_WRITER(regs[LB16_REG_STATUS])) {
		sr_err("The board is still busy with its last capture.");
		return SR_ERR;
	}

	rate = lb16_nearest_samplerate(devc->fastest, devc->samplerate,
		&divider);
	devc->samplerate = rate;
	samples = devc->limit_samples;
	if (devc->limit_msec) {
		by_time = MAX(devc->limit_msec * rate / 1000, 1);
		samples = samples ? MIN(samples, by_time) : by_time;
	}
	if ((ret = convert_trigger(sdi, stages, &num_stages)) != SR_OK)
		return ret;
	devc->use_trigger = num_stages > 0;
	/*
	 * With a trigger the FPGA counts the limit from the trigger sample
	 * on. While it waits it keeps its newest words, at most the FIFO
	 * less 8, and a word holds one sample or more. So a trigger that
	 * comes early, or busy signals, leave fewer samples from before the
	 * trigger than were asked for. The capture is then made up to its
	 * length with samples after the trigger: the FPGA is asked for as
	 * many as that can take, and the capture is ended when it is whole.
	 */
	pre = keep = 0;
	post = samples;
	devc->total_samples = 0;
	if (devc->use_trigger && samples) {
		pre = MIN(samples * devc->capture_ratio / 100, samples - 1);
		keep = MIN(pre, devc->fifo_words - 8);
		devc->total_samples = samples;
	} else if (devc->use_trigger) {
		keep = (devc->fifo_words - 8) * devc->capture_ratio / 100;
		pre = UINT64_MAX;
	}
	devc->pre_samples = pre;
	if (post >= (1ULL << 40)) {
		sr_err("A capture has less than 2^40 samples.");
		return SR_ERR_ARG;
	}

	/* The registers are taken as RUN rises. Read back what was written. */
	ret = SR_OK;
	settings[0] = LB16_CONTROL_RLE;
	ret |= reg_write(usb->devhdl, LB16_REG_CONTROL, settings, 1);
	WL24(settings, divider);
	ret |= reg_write(usb->devhdl, LB16_REG_DIVIDER, settings, 3);
	WL32(settings, post & 0xffffffff);
	settings[4] = post >> 32;
	ret |= reg_write(usb->devhdl, LB16_REG_LIMIT, settings, 5);
	WL16(settings, LB16_BUFFER_KB * 256);
	ret |= reg_write(usb->devhdl, LB16_REG_BURST, settings, 2);
	/* No capture clock; the stages in use; the words kept while waiting. */
	settings[0] = 0;
	settings[1] = num_stages;
	WL16(settings + 2, keep);
	ret |= reg_write(usb->devhdl, LB16_REG_CLOCK, settings, 4);
	mode = 0;
	for (i = 0; i < num_stages; i++) {
		ret |= reg_write(usb->devhdl, LB16_REG_STAGE_MODE + i, &mode, 1);
		ret |= reg_write(usb->devhdl,
			LB16_REG_STAGE + LB16_STAGE_SIZE * i, stages[i],
			LB16_STAGE_SIZE);
	}
	/* The glitch filters and the Raspberry Pi's lines: off. */
	memset(zeros, 0, sizeof(zeros));
	ret |= reg_write(usb->devhdl, LB16_REG_FILTERS, zeros, 16);
	if (devc->design_version >= LB16_DESIGN_VERSION_PI)
		ret |= reg_write(usb->devhdl, LB16_REG_PI_LINES, zeros, 2);
	if (ret != SR_OK || read_design(usb->devhdl, regs) != SR_OK)
		return SR_ERR;
	ret = regs[LB16_REG_CONTROL] == LB16_CONTROL_RLE
		&& rl24(regs + LB16_REG_DIVIDER) == divider
		&& RL32(regs + LB16_REG_LIMIT) == (post & 0xffffffff)
		&& regs[LB16_REG_LIMIT + 4] == post >> 32
		&& RL16(regs + LB16_REG_BURST) == LB16_BUFFER_KB * 256
		&& regs[LB16_REG_CLOCK] == 0
		&& regs[LB16_REG_STAGES_USED] == num_stages
		&& RL16(regs + LB16_REG_KEEP) == keep;
	for (i = 0; ret && i < num_stages; i++) {
		ret = reg_read(usb->devhdl,
				LB16_REG_STAGE + LB16_STAGE_SIZE * i, back,
				LB16_STAGE_SIZE) == SR_OK
			&& !memcmp(back, stages[i], LB16_STAGE_SIZE)
			&& regs[LB16_REG_STAGE_MODE + i] == mode;
	}
	if (!ret) {
		sr_err("The FPGA did not take the capture's settings.");
		return SR_ERR;
	}

	if (ctrl_out(usb->devhdl, LB16_REQ_PORT_START, 0, 0, NULL, 0) != SR_OK
	    || ctrl_out(usb->devhdl, LB16_REQ_STREAM_STOP, 0, 0, NULL, 0) != SR_OK
	    || ctrl_out(usb->devhdl, LB16_REQ_STREAM_START, LB16_BUFFER_KB,
			LB16_BUFFERS, NULL, 0) != SR_OK) {
		sr_err("The board did not start its stream.");
		return SR_ERR;
	}

	/*
	 * The FPGA samples whether the host reads or not, so several reads
	 * are kept waiting. A read comes back when it is full: its size is
	 * what the fastest signal fills in a few of the status polls.
	 */
	size = rate * 4 * LB16_STATUS_POLL_MS / 1000;
	size = (size + LB16_TRANSFER_SIZE_MIN - 1)
		/ LB16_TRANSFER_SIZE_MIN * LB16_TRANSFER_SIZE_MIN;
	devc->transfer_size = CLAMP(size, LB16_TRANSFER_SIZE_MIN,
		LB16_TRANSFER_SIZE_MAX);
	devc->packet_size = libusb_get_max_packet_size(
		libusb_get_device(usb->devhdl), LB16_EP_IN);
	if (devc->packet_size <= 0)
		devc->packet_size = 1024;
	devc->out = g_malloc(LB16_OUT_SAMPLES * sizeof(uint16_t));
	devc->transfers = g_malloc0(LB16_NUM_TRANSFERS * sizeof(*devc->transfers));
	devc->num_transfers = LB16_NUM_TRANSFERS;
	devc->pending = 0;
	devc->ended = devc->failed = devc->stop_requested = FALSE;
	lb16_stream_reset(devc);
	devc->state = LB16_RUNNING;
	for (i = 0; i < devc->num_transfers; i++) {
		transfer = libusb_alloc_transfer(0);
		libusb_fill_bulk_transfer(transfer, usb->devhdl, LB16_EP_IN,
			g_malloc(devc->transfer_size), devc->transfer_size,
			receive_transfer, (void *)sdi, 0);
		if ((ret = libusb_submit_transfer(transfer)) != 0) {
			sr_err("Failed to submit a transfer: %s.",
				libusb_error_name(ret));
			g_free(transfer->buffer);
			libusb_free_transfer(transfer);
			goto fail;
		}
		devc->transfers[i] = transfer;
		devc->pending++;
	}

	/* The header goes first: data can come as soon as RUN is high. */
	std_session_send_df_header(sdi);
	usb_source_add(sdi->session, drvc->sr_ctx, LB16_STATUS_POLL_MS,
		lb16_receive_data, (void *)sdi);
	header_sent = TRUE;
	if (ctrl_out(usb->devhdl, LB16_REQ_RUN, 1, 0, NULL, 0) != SR_OK) {
		sr_err("The board did not start the capture.");
		goto fail;
	}
	devc->started_us = devc->last_data_us = devc->last_poll_us =
		g_get_monotonic_time();
	sr_dbg("Capture started: %" PRIu64 " samples at %" PRIu64 " Hz, "
		"%u trigger stages.", samples, rate, num_stages);

	return SR_OK;

fail:
	/*
	 * The reads that were queued are called off before they are freed.
	 * One that still brings data must not pass it on: the capture failed,
	 * and the session may not even have had its header.
	 */
	devc->failed = TRUE;
	devc->state = LB16_STOPPING;
	cancel_transfers(devc);
	for (i = 0; devc->pending && i < 100; i++) {
		tv.tv_sec = 0;
		tv.tv_usec = 10 * 1000;
		libusb_handle_events_timeout_completed(drvc->sr_ctx->libusb_ctx,
			&tv, NULL);
	}
	if (devc->pending) {
		sr_warn("%u reads did not come back after they were called "
			"off.", devc->pending);
		abandon_transfers(devc);
	}
	stop_stream(usb->devhdl);
	if (header_sent) {
		usb_source_remove(sdi->session, drvc->sr_ctx);
		std_session_send_df_end(sdi);
	}
	free_acquisition(devc);

	return SR_ERR;
}

SR_PRIV int lb16_acquisition_stop(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;
	/* The session's loop ends the capture: see lb16_receive_data(). */
	if (devc->state == LB16_RUNNING)
		devc->stop_requested = TRUE;

	return SR_OK;
}

/* RUN low, then the FX3's last buffer and an empty packet after it. */
static void begin_ending(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;

	devc = sdi->priv;
	usb = sdi->conn;

	devc->state = LB16_ENDING;
	devc->ending_us = devc->last_data_us = g_get_monotonic_time();
	if (ctrl_out(usb->devhdl, LB16_REQ_RUN, 0, 0, NULL, 0) != SR_OK
	    || ctrl_out(usb->devhdl, LB16_REQ_STREAM_END, 0, 0, NULL, 0) != SR_OK)
		devc->failed = TRUE;
}

static void begin_stopping(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;
	devc->state = LB16_STOPPING;
	cancel_transfers(devc);
}

/* The firmware's status, and with a trigger where the trigger sample is. */
static void poll_board(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	uint8_t raw[LB16_STATUS_SIZE], now[0x20];
	int ret;

	devc = sdi->priv;
	usb = sdi->conn;

	ret = libusb_control_transfer(usb->devhdl,
		LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_ENDPOINT_IN,
		LB16_REQ_STATUS, 0, 0, raw, sizeof(raw), 1000);
	if (ret == LIBUSB_ERROR_NO_DEVICE) {
		sr_err("The board left USB during the capture.");
		devc->failed = TRUE;
		return;
	}
	if (ret != sizeof(raw) || devc->state != LB16_RUNNING)
		return;
	/* Registers 18 to 37: the trigger's status is 34, its word 36. */
	if (devc->held && !devc->trigger_known
	    && reg_read(usb->devhdl, LB16_REG_SAMPLES, now, sizeof(now)) == SR_OK
	    && (now[LB16_REG_TRIGGER - LB16_REG_SAMPLES] & LB16_TRG_SENT))
		lb16_stream_trigger_known(sdi,
			RL16(now + LB16_REG_WORDS_BEFORE - LB16_REG_SAMPLES));
	/* Done: sampling has ended and every word has gone to the FX3. */
	if (devc->state == LB16_RUNNING && (raw[7] & LB16_FLAG_FPGA_ANSWERS)
	    && (raw[63] & LB16_ST_DONE))
		begin_ending(sdi);
}

static void finish_acquisition(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct drv_context *drvc;
	struct sr_usb_dev_inst *usb;
	struct lb16_status st;
	uint8_t regs[LB16_REG_COUNT];
	uint64_t words;

	devc = sdi->priv;
	drvc = sdi->driver->context;
	usb = sdi->conn;

	stop_stream(usb->devhdl);
	/* The FPGA's counts stay until the next capture starts. */
	if (lb16_get_status(usb->devhdl, &st) == SR_OK
	    && read_design(usb->devhdl, regs) == SR_OK) {
		if (regs[LB16_REG_TRIGGER] & LB16_TRG_SENT)
			lb16_stream_trigger_known(sdi,
				RL16(regs + LB16_REG_WORDS_BEFORE));
		words = rl48(regs + LB16_REG_WORDS);
		if (!devc->ended && !devc->failed)
			sr_warn("The end of the data did not arrive.");
		if (words != devc->words_received)
			sr_warn("%" PRIu64 " words arrived, the board sent %"
				PRIu64 ".", devc->words_received, words);
		if (st.pib_errors)
			sr_warn("The FX3 counted %u errors at its parallel "
				"port.", st.pib_errors);
		if (regs[LB16_REG_FLAGS] & 1)
			sr_warn("The FPGA threw away data that the FX3 did "
				"not take.");
		if (regs[LB16_REG_STATUS] & LB16_ST_OVERFLOW)
			sr_warn("The capture overflowed: the signals changed "
				"faster than the board passes on. It is "
				"shorter than asked for, and whole up to its "
				"last sample.");
	} else {
		sr_warn("The board did not answer after the capture: what "
			"arrived could not be checked.");
	}
	lb16_stream_finish(sdi);
	sr_dbg("Capture ended: %" PRIu64 " words, %" PRIu64 " samples.",
		devc->words_received, devc->samples_sent);

	usb_source_remove(sdi->session, drvc->sr_ctx);
	std_session_send_df_end(sdi);
	free_acquisition(devc);
}

SR_PRIV int lb16_receive_data(int fd, int revents, void *cb_data)
{
	const struct sr_dev_inst *sdi;
	struct dev_context *devc;
	struct drv_context *drvc;
	struct timeval tv;
	gint64 now;

	(void)fd;
	(void)revents;

	sdi = cb_data;
	devc = sdi->priv;
	drvc = sdi->driver->context;

	tv.tv_sec = tv.tv_usec = 0;
	libusb_handle_events_timeout_completed(drvc->sr_ctx->libusb_ctx, &tv,
		NULL);

	now = g_get_monotonic_time();
	switch (devc->state) {
	case LB16_RUNNING:
		if (devc->failed) {
			begin_stopping(sdi);
		} else if (devc->stop_requested || devc->complete) {
			begin_ending(sdi);
		} else if (now - devc->last_poll_us
				>= LB16_STATUS_POLL_MS * 1000) {
			devc->last_poll_us = now;
			poll_board(sdi);
		}
		break;
	case LB16_ENDING:
		/* The reads are left to end by themselves while data may come. */
		if (devc->ended || devc->failed
		    || now - devc->last_data_us > 1000 * 1000
		    || now - devc->ending_us > 5000 * 1000)
			begin_stopping(sdi);
		break;
	case LB16_STOPPING:
		if (!devc->pending)
			finish_acquisition(sdi);
		break;
	default:
		break;
	}

	return TRUE;
}
