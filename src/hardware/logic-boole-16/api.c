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
#include <stdlib.h>
#include <string.h>
#include <glib.h>
#include <libusb.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"
#include "protocol.h"

/* The environment's name for the board's revision, as the board's own
 * software has it: for a board whose mark the firmware cannot read. */
#define REVISION_ENV		"LOGICBOOLE_BOARD"

#define DEFAULT_SAMPLERATE	SR_MHZ(1)
#define DEFAULT_THRESHOLD	1.65

static const uint32_t scanopts[] = {
	SR_CONF_CONN,
};

static const uint32_t drvopts[] = {
	SR_CONF_LOGIC_ANALYZER,
};

static const uint32_t devopts[] = {
	SR_CONF_CONTINUOUS,
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_MSEC | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_CONN | SR_CONF_GET,
	SR_CONF_SAMPLERATE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_VOLTAGE_THRESHOLD | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_MATCH | SR_CONF_LIST,
	SR_CONF_CAPTURE_RATIO | SR_CONF_GET | SR_CONF_SET,
};

/* Each pod of eight inputs has a threshold of its own. */
static const uint32_t devopts_cg[] = {
	SR_CONF_VOLTAGE_THRESHOLD | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
};

static const int32_t trigger_matches[] = {
	SR_TRIGGER_ZERO,
	SR_TRIGGER_ONE,
	SR_TRIGGER_RISING,
	SR_TRIGGER_FALLING,
	SR_TRIGGER_EDGE,
};

static const char *channel_names[LB16_NUM_CHANNELS] = {
	"A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7",
	"B0", "B1", "B2", "B3", "B4", "B5", "B6", "B7",
};

static const char *pod_names[LB16_NUM_PODS] = {
	"A", "B",
};

/*
 * A threshold is half the logic voltage. The board takes any voltage in
 * its range; these are the ones a program offers in a list. Those above
 * 3 V are for the V1.0.1 board, whose range goes to 6 V.
 */
static const double thresholds[][2] = {
	{ 0.6, 0.6 },	/* 1.2 V logic */
	{ 0.9, 0.9 },	/* 1.8 V */
	{ 1.25, 1.25 },	/* 2.5 V */
	{ 1.4, 1.4 },	/* TTL */
	{ 1.65, 1.65 },	/* 3.3 V */
	{ 2.5, 2.5 },	/* 5 V */
	{ 4.0, 4.0 },
	{ 6.0, 6.0 },	/* 12 V */
};

/* The board samples at 200 MS/s divided by a whole number. */
static const uint64_t samplerates[] = {
	SR_HZ(100),
	SR_HZ(200),
	SR_HZ(500),
	SR_KHZ(1),
	SR_KHZ(2),
	SR_KHZ(5),
	SR_KHZ(10),
	SR_KHZ(20),
	SR_KHZ(50),
	SR_KHZ(100),
	SR_KHZ(200),
	SR_KHZ(500),
	SR_MHZ(1),
	SR_MHZ(2),
	SR_MHZ(5),
	SR_MHZ(10),
	SR_MHZ(20),
	SR_MHZ(25),
	SR_MHZ(40),
	SR_MHZ(50),
	SR_MHZ(100),
	SR_MHZ(200),
};

/*
 * A device that runs the board's firmware, as a device instance, or NULL
 * if it does not answer as that firmware or cannot be opened.
 */
static struct sr_dev_inst *probe_device(libusb_device *dev,
	const char *connection_id)
{
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	struct libusb_device_descriptor des;
	libusb_device_handle *hdl;
	const struct lb16_revision *revision;
	struct lb16_status st;
	const char *named;
	char serial[64];
	uint8_t mark;
	unsigned int i;
	int ret;

	if ((ret = libusb_open(dev, &hdl)) != 0) {
		sr_warn("A Logic Boole 16 is on USB, but cannot be opened: %s.",
			libusb_error_name(ret));
		return NULL;
	}
	/* Its first request also keeps the firmware from giving up. */
	if (lb16_get_status(hdl, &st) != SR_OK) {
		libusb_close(hdl);
		return NULL;
	}
	if (st.fw_version < LB16_FW_VERSION_MIN) {
		sr_err("The board runs firmware version %u, and this driver "
			"needs version %u or later: unplug the board and plug "
			"it in again.", st.fw_version, LB16_FW_VERSION_MIN);
		libusb_close(hdl);
		return NULL;
	}

	revision = NULL;
	if ((named = g_getenv(REVISION_ENV)) && *named) {
		if (!(revision = lb16_revision_by_name(named)))
			sr_warn("%s names no revision of the board that this "
				"driver knows.", REVISION_ENV);
	}
	if (!revision && lb16_get_mark(hdl, &mark) == SR_OK)
		revision = lb16_revision_by_mark(mark);
	if (!revision) {
		revision = lb16_revision_by_name(NULL);
		sr_warn("The board does not say which revision it is: taken "
			"for %s. Set %s if it is another.", revision->name,
			REVISION_ENV);
	}

	serial[0] = '\0';
	libusb_get_device_descriptor(dev, &des);
	if (des.iSerialNumber)
		libusb_get_string_descriptor_ascii(hdl, des.iSerialNumber,
			(unsigned char *)serial, sizeof(serial));
	libusb_close(hdl);

	sdi = g_malloc0(sizeof(*sdi));
	sdi->status = SR_ST_INACTIVE;
	sdi->vendor = g_strdup("Near Field Supply");
	sdi->model = g_strdup("Logic Boole 16");
	sdi->version = g_strdup(revision->name);
	if (serial[0])
		sdi->serial_num = g_strdup(serial);
	sdi->connection_id = g_strdup(connection_id);
	sdi->inst_type = SR_INST_USB;
	sdi->conn = sr_usb_dev_inst_new(libusb_get_bus_number(dev),
		libusb_get_device_address(dev), NULL);

	devc = g_malloc0(sizeof(*devc));
	sdi->priv = devc;
	devc->revision = revision;
	devc->fw_version = st.fw_version;
	devc->fastest = SR_MHZ(200);
	devc->samplerate = DEFAULT_SAMPLERATE;
	for (i = 0; i < LB16_NUM_PODS; i++) {
		devc->threshold[i] = DEFAULT_THRESHOLD;
		devc->pods[i] = sr_channel_group_new(sdi, pod_names[i], NULL);
	}
	for (i = 0; i < LB16_NUM_CHANNELS; i++) {
		devc->pods[i / 8]->channels = g_slist_append(
			devc->pods[i / 8]->channels,
			sr_channel_new(sdi, i, SR_CHANNEL_LOGIC, TRUE,
				channel_names[i]));
	}

	return sdi;
}

static gboolean is_device(const struct libusb_device_descriptor *des,
	uint16_t vid, uint16_t pid)
{
	return des->idVendor == vid && des->idProduct == pid;
}

/* A device's bus and address in one value, to tell devices apart. */
static gpointer usb_place(libusb_device *dev)
{
	return GUINT_TO_POINTER(((unsigned int)libusb_get_bus_number(dev) << 8)
		| libusb_get_device_address(dev) | 0x10000);
}

static GSList *scan(struct sr_dev_driver *di, GSList *options)
{
	struct drv_context *drvc;
	struct sr_dev_inst *sdi;
	struct sr_usb_dev_inst *usb;
	struct sr_config *src;
	struct libusb_device_descriptor des;
	libusb_device **devlist;
	GSList *l, *devices, *conn_devices, *seen;
	const char *conn;
	char connection_id[64];
	gint64 uploaded;
	gpointer where;
	unsigned int i, loading;
	ssize_t ret;

	drvc = di->context;

	conn = NULL;
	for (l = options; l; l = l->next) {
		src = l->data;
		if (src->key == SR_CONF_CONN)
			conn = g_variant_get_string(src->data, NULL);
	}
	conn_devices = conn ? sr_usb_find(drvc->sr_ctx->libusb_ctx, conn) : NULL;

	/*
	 * A board that runs its firmware is taken as it is. One that still
	 * runs the boot loader in the FX3's ROM is given the firmware: it
	 * then leaves USB and comes back under the firmware's ID.
	 */
	devices = NULL;
	seen = NULL;
	loading = 0;
	uploaded = 0;
	ret = libusb_get_device_list(drvc->sr_ctx->libusb_ctx, &devlist);
	if (ret < 0) {
		sr_err("The devices on USB could not be listed: %s.",
			libusb_error_name(ret));
		g_slist_free_full(conn_devices,
			(GDestroyNotify)sr_usb_dev_inst_free);
		return NULL;
	}
	for (i = 0; devlist[i]; i++) {
		if (conn) {
			for (l = conn_devices; l; l = l->next) {
				usb = l->data;
				if (usb->bus == libusb_get_bus_number(devlist[i])
				    && usb->address == libusb_get_device_address(devlist[i]))
					break;
			}
			if (!l)
				continue;
		}
		libusb_get_device_descriptor(devlist[i], &des);
		if (usb_get_port_path(devlist[i], connection_id,
				sizeof(connection_id)) < 0)
			continue;
		if (is_device(&des, LB16_VID, LB16_PID)) {
			seen = g_slist_prepend(seen, usb_place(devlist[i]));
			if (!usb_match_manuf_prod(devlist[i], LB16_MANUFACTURER,
					LB16_PRODUCT))
				continue;
			if ((sdi = probe_device(devlist[i], connection_id)))
				devices = g_slist_append(devices, sdi);
		} else if (is_device(&des, LB16_VID_BOOT, LB16_PID_BOOT)) {
			sr_info("An FX3 waits for firmware at %s: loading %s.",
				connection_id, LB16_FIRMWARE);
			if (lb16_upload_firmware(drvc->sr_ctx, devlist[i]) != SR_OK) {
				sr_err("The firmware could not be loaded: is "
					"%s installed?", LB16_FIRMWARE);
				continue;
			}
			loading++;
			uploaded = g_get_monotonic_time();
		}
	}
	libusb_free_device_list(devlist, 1);
	g_slist_free_full(conn_devices, (GDestroyNotify)sr_usb_dev_inst_free);

	/*
	 * The boards that were given the firmware come back, and not where
	 * they were: the boot loader is a USB 2 device, the firmware a USB 3
	 * one, and on Linux those are two buses. So a board that was not
	 * there before is one of them.
	 */
	if (loading)
		g_usleep(LB16_RENUM_GONE_MS * 1000);
	while (loading && g_get_monotonic_time() - uploaded
			< LB16_RENUM_WAIT_MS * 1000) {
		if (libusb_get_device_list(drvc->sr_ctx->libusb_ctx,
				&devlist) < 0) {
			/* The next round tries again. */
			g_usleep(100 * 1000);
			continue;
		}
		for (i = 0; devlist[i] && loading; i++) {
			libusb_get_device_descriptor(devlist[i], &des);
			if (!is_device(&des, LB16_VID, LB16_PID))
				continue;
			where = usb_place(devlist[i]);
			if (g_slist_find(seen, where))
				continue;
			/* (it may not be ready to be opened yet: then the
			 * next round tries again) */
			if (!usb_match_manuf_prod(devlist[i], LB16_MANUFACTURER,
					LB16_PRODUCT)
			    || usb_get_port_path(devlist[i], connection_id,
					sizeof(connection_id)) < 0
			    || !(sdi = probe_device(devlist[i], connection_id)))
				continue;
			devices = g_slist_append(devices, sdi);
			seen = g_slist_prepend(seen, where);
			loading--;
		}
		libusb_free_device_list(devlist, 1);
		if (loading)
			g_usleep(100 * 1000);
	}
	if (loading)
		sr_err("The firmware did not appear on USB: unplug the board "
			"and plug it in again.");
	g_slist_free(seen);

	return std_scan_complete(di, devices);
}

static int dev_open(struct sr_dev_inst *sdi)
{
	struct drv_context *drvc;
	struct sr_usb_dev_inst *usb;
	int ret;

	drvc = sdi->driver->context;
	usb = sdi->conn;

	if (sr_usb_open(drvc->sr_ctx->libusb_ctx, usb) != SR_OK)
		return SR_ERR;

	/*
	 * A program that uses the board holds its interface: the board's
	 * own software tells by that whether a capture is another program's.
	 */
	ret = libusb_claim_interface(usb->devhdl, LB16_USB_INTERFACE);
	if (ret != 0) {
		/*
		 * Linux answers "busy" when another program has the
		 * interface; macOS answers "access" (the device itself was
		 * opened just above, so this is not a matter of permissions).
		 */
		if (ret == LIBUSB_ERROR_BUSY || ret == LIBUSB_ERROR_ACCESS)
			sr_err("Another program is using the board.");
		else
			sr_err("Unable to claim the interface: %s.",
				libusb_error_name(ret));
		sr_usb_close(usb);
		return SR_ERR;
	}

	if (lb16_init_device(sdi) != SR_OK) {
		sr_err("The board could not be made ready.");
		libusb_release_interface(usb->devhdl, LB16_USB_INTERFACE);
		sr_usb_close(usb);
		return SR_ERR;
	}

	return SR_OK;
}

static int dev_close(struct sr_dev_inst *sdi)
{
	struct sr_usb_dev_inst *usb;

	usb = sdi->conn;

	if (!usb->devhdl)
		return SR_ERR_BUG;

	libusb_release_interface(usb->devhdl, LB16_USB_INTERFACE);
	sr_usb_close(usb);

	return SR_OK;
}

static int pod_index(const struct sr_dev_inst *sdi,
	const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	int i;

	devc = sdi->priv;
	for (i = 0; i < LB16_NUM_PODS; i++) {
		if (devc->pods[i] == cg)
			return i;
	}

	return -1;
}

static int config_get(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	int pod;

	if (!sdi)
		return SR_ERR_ARG;
	devc = sdi->priv;

	switch (key) {
	case SR_CONF_CONN:
		if (!sdi->conn)
			return SR_ERR_ARG;
		usb = sdi->conn;
		*data = g_variant_new_printf("%d.%d", usb->bus, usb->address);
		break;
	case SR_CONF_SAMPLERATE:
		*data = g_variant_new_uint64(devc->samplerate);
		break;
	case SR_CONF_LIMIT_SAMPLES:
		*data = g_variant_new_uint64(devc->limit_samples);
		break;
	case SR_CONF_LIMIT_MSEC:
		*data = g_variant_new_uint64(devc->limit_msec);
		break;
	case SR_CONF_CAPTURE_RATIO:
		*data = g_variant_new_uint64(devc->capture_ratio);
		break;
	case SR_CONF_VOLTAGE_THRESHOLD:
		/* For the device: pod A's, which is also pod B's unless
		 * the pods were set apart. */
		pod = cg ? pod_index(sdi, cg) : 0;
		if (pod < 0)
			return SR_ERR_CHANNEL_GROUP;
		*data = std_gvar_tuple_double(devc->threshold[pod],
			devc->threshold[pod]);
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_set(uint32_t key, GVariant *data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t value;
	double low, high;
	int pod, i;

	devc = sdi->priv;

	switch (key) {
	case SR_CONF_SAMPLERATE:
		value = g_variant_get_uint64(data);
		if (!value || value > devc->fastest)
			return SR_ERR_SAMPLERATE;
		devc->samplerate = lb16_nearest_samplerate(devc->fastest,
			value, NULL);
		break;
	case SR_CONF_LIMIT_SAMPLES:
		devc->limit_samples = g_variant_get_uint64(data);
		break;
	case SR_CONF_LIMIT_MSEC:
		devc->limit_msec = g_variant_get_uint64(data);
		break;
	case SR_CONF_CAPTURE_RATIO:
		value = g_variant_get_uint64(data);
		if (value > 100)
			return SR_ERR_ARG;
		devc->capture_ratio = value;
		break;
	case SR_CONF_VOLTAGE_THRESHOLD:
		pod = cg ? pod_index(sdi, cg) : -1;
		if (cg && pod < 0)
			return SR_ERR_CHANNEL_GROUP;
		/*
		 * sigrok gives a threshold as the highest voltage that is
		 * low and the lowest that is high. The board has one
		 * voltage for both: with two numbers, midway between them.
		 */
		g_variant_get(data, "(dd)", &low, &high);
		if (high < low)
			return SR_ERR_ARG;
		low = (low + high) / 2;
		if (low < devc->revision->thr_min
		    || low > devc->revision->thr_max) {
			sr_err("A threshold on this board (%s) is %g V to %g V.",
				devc->revision->name, devc->revision->thr_min,
				devc->revision->thr_max);
			return SR_ERR_ARG;
		}
		for (i = 0; i < LB16_NUM_PODS; i++) {
			if (pod < 0 || pod == i)
				devc->threshold[i] = low;
		}
		if (sdi->status == SR_ST_ACTIVE)
			return lb16_set_thresholds(sdi);
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_list(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	unsigned int n;

	switch (key) {
	case SR_CONF_SCAN_OPTIONS:
	case SR_CONF_DEVICE_OPTIONS:
		if (cg) {
			*data = std_gvar_array_u32(ARRAY_AND_SIZE(devopts_cg));
			break;
		}
		return STD_CONFIG_LIST(key, data, sdi, cg, scanopts, drvopts,
			devopts);
	case SR_CONF_SAMPLERATE:
		*data = std_gvar_samplerates(ARRAY_AND_SIZE(samplerates));
		break;
	case SR_CONF_VOLTAGE_THRESHOLD:
		/* Those that this board's revision takes. */
		devc = sdi ? sdi->priv : NULL;
		for (n = 0; n < ARRAY_SIZE(thresholds); n++) {
			if (devc && thresholds[n][0] > devc->revision->thr_max)
				break;
		}
		*data = std_gvar_thresholds(thresholds, n);
		break;
	case SR_CONF_TRIGGER_MATCH:
		*data = std_gvar_array_i32(ARRAY_AND_SIZE(trigger_matches));
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
	return lb16_acquisition_start(sdi);
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	return lb16_acquisition_stop(sdi);
}

static struct sr_dev_driver logic_boole_16_driver_info = {
	.name = "logic-boole-16",
	.longname = "Near Field Supply Logic Boole 16",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = std_dev_clear,
	.config_get = config_get,
	.config_set = config_set,
	.config_list = config_list,
	.dev_open = dev_open,
	.dev_close = dev_close,
	.dev_acquisition_start = dev_acquisition_start,
	.dev_acquisition_stop = dev_acquisition_stop,
	.context = NULL,
};
SR_REGISTER_DEV_DRIVER(logic_boole_16_driver_info);
