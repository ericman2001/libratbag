/*
 * Copyright © 2026 libratbag contributors
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

/*
 * Driver for the Alienware Pro Wireless Gaming Mouse (413c:2120 through its
 * 2.4 GHz dongle, 413c:211f when wired).
 *
 * The protocol was worked out from USB captures of Alienware Command Center.
 * The configuration interface uses the 0xff00 vendor usage page with 64-byte
 * unnumbered input/output reports:
 *
 *   byte 0: 0x40 (set) or 0xc0 (get)
 *   byte 1: command
 *   byte 2: payload length
 *   byte 3+: payload
 *
 * A set is acknowledged with "40 <cmd> 03 00 ec ac". The device also sends
 * unsolicited reports, which are skipped while waiting for a reply.
 *
 * Once the mouse has applied a settings write, it sends a "settings changed"
 * notification as a pair of "c0 07 0a" reports: the last payload byte is
 * 0x47 in the first and 0x00 in the second. It arrives after the write's ack
 * (seen for DPI and report rate writes, on the dongle and wired), and a SAVE
 * sent before it may be dropped and not persisted (seen with report rate
 * changes on the dongle), so the driver waits for the pair before SAVE.
 *
 * The settings block (GET_SETTINGS/SET_SETTINGS) is a reserved byte followed
 * by 0x11 bytes: the active DPI stage, an apply flag, five u16 DPI stages and
 * five report rate codes. The report rate is per DPI stage: each stage has
 * its own rate. libratbag only has one rate per profile, so the profile's rate
 * is the active stage's rate, and the other stages' rates are written back
 * unchanged.
 *
 * A settings write applies immediately. To persist it across a power cycle,
 * AWCC follows it with SAVE (0x60, echoing bytes 4-7 of the STATUS reply:
 * "00 20 21 01" on the dongle, "00 1f 21 01" wired) and three SYNCs (0x75).
 * The driver sends the same sequence. Verified on hardware: after this
 * sequence a changed DPI stage survived turning the mouse off and on.
 *
 * Only DPI stages, the active stage and the active stage's report rate are
 * supported for now. Button remapping (cmd 0x1a) is understood in part and
 * not exposed yet.
 */

#include "config.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "libratbag-private.h"
#include "libratbag-hidraw.h"

#define ALIENWARE_USAGE_PAGE		0xff00
#define ALIENWARE_REPORT_SIZE		64
#define ALIENWARE_PAYLOAD_MAX		(ALIENWARE_REPORT_SIZE - 3)

#define ALIENWARE_OP_SET		0x40
#define ALIENWARE_OP_GET		0xc0

#define ALIENWARE_CMD_STATUS		0x00
#define ALIENWARE_CMD_SET_SETTINGS	0x06
#define ALIENWARE_CMD_SETTINGS_CHANGED	0x07	/* notification, see above */
#define ALIENWARE_CMD_SAVE		0x60
#define ALIENWARE_CMD_GET_SETTINGS	0x73
#define ALIENWARE_CMD_SYNC		0x75

/* The "settings changed" notification: last payload byte of the 2nd report */
#define ALIENWARE_CHANGED_LAST		(3 + 9)
#define ALIENWARE_CHANGED_DONE		0x00
/* How many 1 s read timeouts to wait for it */
#define ALIENWARE_CHANGED_TRIES		3

/* AWCC sends SYNC this many times after a save */
#define ALIENWARE_SYNC_COUNT		3

/* Bytes of the STATUS reply payload that SAVE echoes back */
#define ALIENWARE_STATUS_SAVE_OFFSET	4
#define ALIENWARE_SAVE_LEN		4
#define ALIENWARE_STATUS_LEN		0x24

#define ALIENWARE_PID_DONGLE		0x2120
#define ALIENWARE_PID_WIRED		0x211f

#define ALIENWARE_NUM_PROFILES		1
#define ALIENWARE_NUM_RESOLUTIONS	5
#define ALIENWARE_NUM_BUTTONS		0
#define ALIENWARE_NUM_LEDS		0

#define ALIENWARE_DPI_UNIT		100
#define ALIENWARE_DPI_MIN		100
#define ALIENWARE_DPI_MAX		26000

/*
 * Settings block, as returned by GET_SETTINGS and written by SET_SETTINGS,
 * starting at byte 3 of the report. The length byte of both requests is
 * ALIENWARE_SETTINGS_LEN, which does not count the reserved byte at offset 0.
 */
#define ALIENWARE_SETTINGS_LEN		0x11
#define ALIENWARE_SETTINGS_BLOCK_LEN	(1 + ALIENWARE_SETTINGS_LEN)
#define ALIENWARE_SETTINGS_ACTIVE	1
#define ALIENWARE_SETTINGS_APPLY	2	/* 0x01 on write, 0x00 on read */
#define ALIENWARE_SETTINGS_DPI		3	/* 5 x u16 LE, units of 100 dpi */
#define ALIENWARE_SETTINGS_RATES	13	/* 5 x u8 rate code, one per DPI stage */

/* Requests as AWCC sends them */
static const uint8_t ALIENWARE_GET_SETTINGS_REQ[] = {
	ALIENWARE_OP_GET, ALIENWARE_CMD_GET_SETTINGS, ALIENWARE_SETTINGS_LEN
};
static const uint8_t ALIENWARE_STATUS_REQ[] = {
	ALIENWARE_OP_GET, ALIENWARE_CMD_STATUS, 0x04, 0x00, 0x18, 0x25, 0x51, 0x32
};
static const uint8_t ALIENWARE_SYNC_REQ[] = {
	ALIENWARE_OP_SET, ALIENWARE_CMD_SYNC, 0x01, 0x00, 0x01
};

/* Report rate codes: 0-3 = 1000/500/250/125, 4-6 = 8000/4000/2000 */
static const unsigned int ALIENWARE_RATES[] = { 1000, 500, 250, 125, 8000, 4000, 2000 };

/*
 * Rates that can be selected. A stage can store 8000 Hz while on the dongle,
 * but the mouse only polls at 8000 Hz when wired, so it is not offered there.
 */
static const unsigned int ALIENWARE_RATES_DONGLE[] = { 125, 250, 500, 1000, 2000, 4000 };
static const unsigned int ALIENWARE_RATES_WIRED[] = { 125, 250, 500, 1000, 2000, 4000, 8000 };

struct alienware_data {
	uint8_t settings[ALIENWARE_SETTINGS_BLOCK_LEN];
	/* the profile rate last read from or written to the device */
	unsigned int rate_hz;
	/* STATUS bytes 4-7, sent back with SAVE */
	uint8_t save_word[ALIENWARE_SAVE_LEN];
};

static uint8_t alienware_expected_op;
static uint8_t alienware_expected_cmd;

static bool
alienware_reply_filter(uint8_t *buf, size_t len)
{
	return len >= 3 &&
	       buf[0] == alienware_expected_op &&
	       buf[1] == alienware_expected_cmd;
}

static bool
alienware_changed_filter(uint8_t *buf, size_t len)
{
	return len > ALIENWARE_CHANGED_LAST &&
	       buf[0] == ALIENWARE_OP_GET &&
	       buf[1] == ALIENWARE_CMD_SETTINGS_CHANGED &&
	       buf[ALIENWARE_CHANGED_LAST] == ALIENWARE_CHANGED_DONE;
}

/*
 * Wait for the second report of the "settings changed" pair that follows a
 * settings write. Not finding it is logged but not an error: if the mouse
 * sent it before the write's ack, it has already been skipped.
 */
static void
alienware_wait_settings_changed(struct ratbag_device *device)
{
	uint8_t in[ALIENWARE_REPORT_SIZE + 1] = { 0 };
	int rc;

	for (int tries = 1; tries <= ALIENWARE_CHANGED_TRIES; tries++) {
		rc = ratbag_hidraw_read_input_report(device, in, ALIENWARE_REPORT_SIZE,
						     alienware_changed_filter);
		if (rc >= 0) {
			log_debug(device->ratbag, "alienware: settings changed\n");
			return;
		}
		if (rc != -ETIMEDOUT)
			break;
	}

	log_debug(device->ratbag, "alienware: no settings changed notification, saving anyway\n");
}

/*
 * Send a request and wait for its reply. req is the raw report, starting with
 * the op and command bytes; the remainder is zero-padded. The length byte is
 * not always the number of bytes that follow (e.g. "c0 73 11" asks for the
 * 0x11-byte settings block), so requests are passed exactly as AWCC sends
 * them. On success, the reply payload (up to reply_len bytes) is copied to
 * reply if given.
 */
static int
alienware_query(struct ratbag_device *device, const uint8_t *req, size_t req_len,
		uint8_t *reply, size_t reply_len)
{
	/* hidraw needs a leading 0x00 for devices without report IDs */
	uint8_t out[ALIENWARE_REPORT_SIZE + 1] = { 0 };
	uint8_t in[ALIENWARE_REPORT_SIZE + 1] = { 0 };
	uint8_t op, cmd;
	int rc;

	if (req_len < 3 || req_len > ALIENWARE_REPORT_SIZE || reply_len > ALIENWARE_PAYLOAD_MAX)
		return -EINVAL;

	op = req[0];
	cmd = req[1];
	memcpy(&out[1], req, req_len);

	rc = ratbag_hidraw_output_report(device, out, sizeof(out));
	if (rc < 0) {
		log_error(device->ratbag, "alienware: failed to send command 0x%02x: %s\n",
			  cmd, strerror(-rc));
		return rc;
	}

	alienware_expected_op = op;
	alienware_expected_cmd = cmd;
	rc = ratbag_hidraw_read_input_report(device, in, ALIENWARE_REPORT_SIZE,
					     alienware_reply_filter);
	if (rc < 0) {
		log_error(device->ratbag, "alienware: no reply to command 0x%02x: %s\n",
			  cmd, strerror(-rc));
		return rc;
	}

	if (op == ALIENWARE_OP_SET) {
		/* ack: 40 <cmd> 03 00 ec ac */
		if (in[2] < 1 || in[3] != 0x00) {
			log_error(device->ratbag, "alienware: command 0x%02x failed (status 0x%02x)\n",
				  cmd, in[3]);
			return -EIO;
		}
		return 0;
	}

	/*
	 * The length byte does not count the reserved byte at the start of the
	 * payload (e.g. "c0 73 11" is followed by 0x12 bytes of settings), so
	 * copy what the caller asked for: the report is always 64 bytes.
	 */
	if (reply)
		memcpy(reply, &in[3], reply_len);

	return 0;
}

static int
alienware_test_hidraw(struct ratbag_device *device)
{
	return ratbag_hidraw_get_usage_page(device, 0) == ALIENWARE_USAGE_PAGE;
}

static int
alienware_rate_to_code(unsigned int hz)
{
	for (size_t i = 0; i < ARRAY_LENGTH(ALIENWARE_RATES); i++) {
		if (ALIENWARE_RATES[i] == hz)
			return (int)i;
	}
	return -EINVAL;
}

static bool
alienware_rate_supported(const struct ratbag_device *device, unsigned int hz)
{
	const unsigned int *rates = ALIENWARE_RATES_DONGLE;
	size_t nrates = ARRAY_LENGTH(ALIENWARE_RATES_DONGLE);

	if (device->ids.product == ALIENWARE_PID_WIRED) {
		rates = ALIENWARE_RATES_WIRED;
		nrates = ARRAY_LENGTH(ALIENWARE_RATES_WIRED);
	}

	for (size_t i = 0; i < nrates; i++) {
		if (rates[i] == hz)
			return true;
	}
	return false;
}

/* Returns 0 if the stage's rate code is unknown */
static unsigned int
alienware_get_stage_rate(const struct alienware_data *drv_data, unsigned int stage)
{
	uint8_t code = drv_data->settings[ALIENWARE_SETTINGS_RATES + stage];

	if (code >= ARRAY_LENGTH(ALIENWARE_RATES))
		return 0;
	return ALIENWARE_RATES[code];
}

static unsigned int
alienware_get_stage_dpi(const struct alienware_data *drv_data, unsigned int stage)
{
	const uint8_t *p = &drv_data->settings[ALIENWARE_SETTINGS_DPI + stage * 2];

	return (p[0] | (p[1] << 8)) * ALIENWARE_DPI_UNIT;
}

static void
alienware_set_stage_dpi(struct alienware_data *drv_data, unsigned int stage, unsigned int dpi)
{
	uint8_t *p = &drv_data->settings[ALIENWARE_SETTINGS_DPI + stage * 2];
	unsigned int value = dpi / ALIENWARE_DPI_UNIT;

	p[0] = value & 0xff;
	p[1] = (value >> 8) & 0xff;
}

static int
alienware_read_state(struct ratbag_device *device, struct alienware_data *drv_data)
{
	uint8_t status[ALIENWARE_STATUS_LEN];
	int rc;

	rc = alienware_query(device, ALIENWARE_GET_SETTINGS_REQ,
			     ARRAY_LENGTH(ALIENWARE_GET_SETTINGS_REQ),
			     drv_data->settings, sizeof(drv_data->settings));
	if (rc)
		return rc;

	rc = alienware_query(device, ALIENWARE_STATUS_REQ,
			     ARRAY_LENGTH(ALIENWARE_STATUS_REQ),
			     status, sizeof(status));
	if (rc)
		return rc;

	memcpy(drv_data->save_word, &status[ALIENWARE_STATUS_SAVE_OFFSET],
	       ALIENWARE_SAVE_LEN);
	log_debug(device->ratbag, "alienware: save word %02x %02x %02x %02x\n",
		  drv_data->save_word[0], drv_data->save_word[1],
		  drv_data->save_word[2], drv_data->save_word[3]);

	if (drv_data->settings[ALIENWARE_SETTINGS_ACTIVE] >= ALIENWARE_NUM_RESOLUTIONS) {
		log_error(device->ratbag, "alienware: invalid active stage %u\n",
			  drv_data->settings[ALIENWARE_SETTINGS_ACTIVE]);
		return -EIO;
	}

	return 0;
}

static void
alienware_set_dpi_list(struct ratbag_resolution *resolution)
{
	unsigned int dpis[(ALIENWARE_DPI_MAX - ALIENWARE_DPI_MIN) / ALIENWARE_DPI_UNIT + 1];

	for (size_t i = 0; i < ARRAY_LENGTH(dpis); i++)
		dpis[i] = ALIENWARE_DPI_MIN + i * ALIENWARE_DPI_UNIT;

	ratbag_resolution_set_dpi_list(resolution, dpis, ARRAY_LENGTH(dpis));
}

static int
alienware_probe(struct ratbag_device *device)
{
	struct alienware_data *drv_data;
	struct ratbag_profile *profile;
	struct ratbag_resolution *resolution;
	unsigned int active;
	int rc;

	rc = ratbag_find_hidraw(device, alienware_test_hidraw);
	if (rc)
		return rc;

	drv_data = zalloc(sizeof(*drv_data));
	ratbag_set_drv_data(device, drv_data);

	rc = alienware_read_state(device, drv_data);
	if (rc)
		goto err;

	ratbag_device_init_profiles(device,
				    ALIENWARE_NUM_PROFILES,
				    ALIENWARE_NUM_RESOLUTIONS,
				    ALIENWARE_NUM_BUTTONS,
				    ALIENWARE_NUM_LEDS);

	active = drv_data->settings[ALIENWARE_SETTINGS_ACTIVE];

	ratbag_device_for_each_profile(device, profile) {
		profile->is_active = true;

		if (device->ids.product == ALIENWARE_PID_WIRED)
			ratbag_profile_set_report_rate_list(profile, ALIENWARE_RATES_WIRED,
							    ARRAY_LENGTH(ALIENWARE_RATES_WIRED));
		else
			ratbag_profile_set_report_rate_list(profile, ALIENWARE_RATES_DONGLE,
							    ARRAY_LENGTH(ALIENWARE_RATES_DONGLE));

		/* The profile's rate is the active stage's rate */
		drv_data->rate_hz = alienware_get_stage_rate(drv_data, active);
		if (drv_data->rate_hz)
			profile->hz = drv_data->rate_hz;
		else
			log_error(device->ratbag, "alienware: unknown report rate code 0x%02x for stage %u\n",
				  drv_data->settings[ALIENWARE_SETTINGS_RATES + active], active);

		ratbag_profile_for_each_resolution(profile, resolution) {
			unsigned int dpi = alienware_get_stage_dpi(drv_data, resolution->index);

			alienware_set_dpi_list(resolution);
			ratbag_resolution_set_resolution(resolution, dpi, dpi);
			resolution->is_active = (resolution->index == active);
			resolution->is_default = (resolution->index == active);
		}
	}

	return 0;

err:
	free(drv_data);
	ratbag_set_drv_data(device, NULL);
	ratbag_close_hidraw(device);
	return rc;
}

/*
 * Persist the settings just written, as AWCC's Save does:
 * "40 60 07 <save word>" followed by "40 75 01 00 01" three times.
 */
static int
alienware_save(struct ratbag_device *device, const struct alienware_data *drv_data)
{
	uint8_t req[3 + ALIENWARE_SAVE_LEN] = {
		ALIENWARE_OP_SET, ALIENWARE_CMD_SAVE, 0x07,
	};
	int rc;

	memcpy(&req[3], drv_data->save_word, ALIENWARE_SAVE_LEN);

	rc = alienware_query(device, req, sizeof(req), NULL, 0);
	if (rc)
		return rc;

	for (int i = 0; i < ALIENWARE_SYNC_COUNT; i++) {
		rc = alienware_query(device, ALIENWARE_SYNC_REQ,
				     ARRAY_LENGTH(ALIENWARE_SYNC_REQ), NULL, 0);
		if (rc)
			return rc;
	}

	return 0;
}

static int
alienware_commit(struct ratbag_device *device)
{
	struct alienware_data *drv_data = ratbag_get_drv_data(device);
	struct ratbag_profile *profile;
	struct ratbag_resolution *resolution;
	uint8_t req[3 + ALIENWARE_SETTINGS_BLOCK_LEN];
	uint8_t *settings = &req[3];
	bool rate_changed;
	unsigned int active;
	int code = -EINVAL;
	int rc;

	ratbag_device_for_each_profile(device, profile) {
		if (!profile->dirty)
			continue;

		/*
		 * Only touch a stage's rate if the profile's rate was changed:
		 * otherwise all five per-stage rates are written back as read,
		 * including an 8000 Hz stage while on the dongle.
		 */
		rate_changed = profile->hz != drv_data->rate_hz;
		if (rate_changed) {
			code = alienware_rate_to_code(profile->hz);
			if (code < 0 || !alienware_rate_supported(device, profile->hz)) {
				log_error(device->ratbag, "alienware: unsupported report rate %u\n",
					  profile->hz);
				return -EINVAL;
			}
		}

		ratbag_profile_for_each_resolution(profile, resolution) {
			if (resolution->dpi_x % ALIENWARE_DPI_UNIT ||
			    resolution->dpi_x < ALIENWARE_DPI_MIN ||
			    resolution->dpi_x > ALIENWARE_DPI_MAX) {
				log_error(device->ratbag, "alienware: unsupported resolution %u\n",
					  resolution->dpi_x);
				return -EINVAL;
			}
			alienware_set_stage_dpi(drv_data, resolution->index, resolution->dpi_x);
			if (resolution->is_active)
				drv_data->settings[ALIENWARE_SETTINGS_ACTIVE] = resolution->index;
		}

		active = drv_data->settings[ALIENWARE_SETTINGS_ACTIVE];
		if (rate_changed)
			drv_data->settings[ALIENWARE_SETTINGS_RATES + active] = code;

		req[0] = ALIENWARE_OP_SET;
		req[1] = ALIENWARE_CMD_SET_SETTINGS;
		req[2] = ALIENWARE_SETTINGS_LEN;
		memcpy(settings, drv_data->settings, ALIENWARE_SETTINGS_BLOCK_LEN);
		settings[ALIENWARE_SETTINGS_APPLY] = 0x01;

		rc = alienware_query(device, req, sizeof(req), NULL, 0);
		if (rc)
			return rc;

		/* SAVE is dropped if sent before the mouse has applied the write */
		alienware_wait_settings_changed(device);

		/*
		 * If the active stage changed, the profile's rate is now that
		 * stage's rate.
		 */
		drv_data->rate_hz = alienware_get_stage_rate(drv_data, active);
		if (drv_data->rate_hz)
			profile->hz = drv_data->rate_hz;
		else /* unknown code: don't treat the stale rate as a change next time */
			drv_data->rate_hz = profile->hz;

		/*
		 * The mouse has no separate default stage: it powers on in the
		 * saved active stage, so the default follows the active stage
		 * (as at probe).
		 */
		ratbag_profile_for_each_resolution(profile, resolution)
			resolution->is_default = (resolution->index == active);

		/* Persist it the way AWCC's Save does: SAVE, then SYNC x3 */
		rc = alienware_save(device, drv_data);
		if (rc)
			return rc;
	}

	return 0;
}

static void
alienware_remove(struct ratbag_device *device)
{
	ratbag_close_hidraw(device);
	free(ratbag_get_drv_data(device));
}

struct ratbag_driver alienware_driver = {
	.name = "Alienware",
	.id = "alienware",
	.probe = alienware_probe,
	.remove = alienware_remove,
	.commit = alienware_commit,
};
