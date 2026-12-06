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
 * unsolicited reports, which are skipped while waiting for a reply. Reports
 * that are already queued when a request is sent (notifications, or the late
 * reply to a request that timed out) are discarded first, so they cannot be
 * taken for the reply.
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
 * AWCC follows it with SAVE (0x60, echoing bytes 4-6 of the STATUS reply
 * then 0x01: "00 20 21 01" on the dongle, "00 1f 21 01" wired) and three
 * SYNCs (0x75).
 * The driver sends the same sequence. Verified on hardware: after this
 * sequence a changed DPI stage survived turning the mouse off and on.
 *
 * Buttons have IDs 1-5 (left, right, middle, back, forward) and 9 (the
 * button under the mouse, DPI stage cycle by default). Their mapping is read
 * from two tables:
 *   BUTTON_TYPES (0x02): byte <id> of the payload is the button's action
 *     type: 0xff = default, 0x40 = mouse button, 0x41 = onboard profile
 *     cycle, 0x44 = sniper (resolution alternate). 0x47 has been seen on
 *     button 9 and behaves like its default (DPI cycle); written to another
 *     button it does not cycle DPI stages.
 *   BUTTON_CODES (0x04): 3 bytes per button, starting at payload byte 1, the
 *     middle byte being the mouse button as a bitmask (0x01 left ... 0x10
 *     forward) for type 0x40, 0xff otherwise.
 * A button is remapped with "40 1a 07 00 <id> <type> 00 00 00 <button
 * number>" (number 1-5, not the bitmask) and persisted with SAVE using the
 * keymap flag ("<save word bytes 0-2> 00 00 01"). AWCC only remaps buttons 3,
 * 4, 5 and 9, so the driver leaves left and right click alone.
 *
 * Onboard profiles: the mouse has five slots, 1 being AWCC's live ("dynamic")
 * profile and 2-5 its stored presets. "40 03 01 00 <slot>" selects a slot
 * (the mouse then sends "c0 76 01 00 <slot>", as it does when the slot is
 * changed with a profile cycle button; STATUS byte 7 is the slot), and all the
 * reads and writes above then apply to the selected slot. "40 73 01 00
 * <slot>" resets a slot to factory contents. There is no enabled flag:
 * verified on hardware, the profile cycle button skips slots whose settings
 * and buttons are all factory defaults, and includes a slot as soon as either
 * differs. So a profile is enabled when its slot differs from the factory
 * contents, disabling one resets it, and enabling an unused one copies the
 * active profile into it (it would be skipped otherwise). Slot 1 is always
 * enabled. AWCC also writes preset names to memory pages (0x70); the mouse
 * does not need them and the driver leaves them alone.
 *
 * There is no command to read all the slots at once: like AWCC at startup,
 * the probe selects each slot in turn to read it. The selected slot survives
 * a power cycle without a SAVE, so the mouse stores every select: the driver
 * keeps track of the selected slot and does not send a select for the slot
 * the mouse is already on.
 */

#include "config.h"

#include <errno.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "libratbag-private.h"
#include "libratbag-hidraw.h"

#define ALIENWARE_USAGE_PAGE		0xff00
#define ALIENWARE_REPORT_SIZE		64
#define ALIENWARE_PAYLOAD_MAX		(ALIENWARE_REPORT_SIZE - 3)

#define ALIENWARE_OP_SET		0x40
#define ALIENWARE_OP_GET		0xc0

#define ALIENWARE_CMD_STATUS		0x00
#define ALIENWARE_CMD_BUTTON_TYPES	0x02
#define ALIENWARE_CMD_SELECT_SLOT	0x03
#define ALIENWARE_CMD_BUTTON_CODES	0x04
#define ALIENWARE_CMD_SET_SETTINGS	0x06
#define ALIENWARE_CMD_SET_BUTTON	0x1a
#define ALIENWARE_CMD_SETTINGS_CHANGED	0x07	/* notification, see above */
#define ALIENWARE_CMD_SAVE		0x60
#define ALIENWARE_CMD_GET_SETTINGS	0x73	/* as a get */
#define ALIENWARE_CMD_CLEAR_SLOT	0x73	/* as a set */
#define ALIENWARE_CMD_SYNC		0x75
/*
 * 0x76 reads the selected slot, but the mouse also sends it unsolicited
 * whenever the slot changes, so a read could return a stale notification.
 * The driver reads the slot from STATUS instead.
 */

/* How many 1 s read timeouts to wait for the mouse after clearing a slot */
#define ALIENWARE_READY_TRIES		5

/* The "settings changed" notification: last payload byte of the 2nd report */
#define ALIENWARE_CHANGED_LAST		(3 + 9)
#define ALIENWARE_CHANGED_DONE		0x00
/* How many 1 s read timeouts to wait for it */
#define ALIENWARE_CHANGED_TRIES		3

/*
 * How many times a request is sent before giving up. Replies get lost now
 * and then, mostly on the dongle; every request is safe to send twice.
 */
#define ALIENWARE_QUERY_TRIES		2

/* AWCC sends SYNC this many times after a save */
#define ALIENWARE_SYNC_COUNT		3

/*
 * SAVE echoes bytes 4-6 of the STATUS reply payload, then 0x01. Byte 7 is
 * the selected slot, not part of the save word: AWCC sends 0x01 whichever
 * slot is selected.
 */
#define ALIENWARE_STATUS_SAVE_OFFSET	4
#define ALIENWARE_STATUS_SLOT		7
#define ALIENWARE_SAVE_LEN		4
#define ALIENWARE_SAVE_SETTINGS		0x01
#define ALIENWARE_STATUS_LEN		0x24

#define ALIENWARE_PID_DONGLE		0x2120
#define ALIENWARE_PID_WIRED		0x211f

#define ALIENWARE_NUM_PROFILES		5
#define ALIENWARE_NUM_RESOLUTIONS	5
#define ALIENWARE_NUM_BUTTONS		6
#define ALIENWARE_NUM_LEDS		0

/* Button action types (BUTTON_TYPES table, SET_BUTTON) */
#define ALIENWARE_BTN_DEFAULT		0xff
#define ALIENWARE_BTN_MOUSE		0x40
#define ALIENWARE_BTN_PROFILE_CYCLE	0x41
#define ALIENWARE_BTN_SNIPER		0x44
#define ALIENWARE_BTN_NATIVE		0x47	/* seen on button 9: its default */

#define ALIENWARE_BTN_ID_DPI		9
/* payload bytes to read: the tables are 0x3c and 0x1e bytes long */
#define ALIENWARE_BUTTON_TYPES_LEN	(ALIENWARE_BTN_ID_DPI + 1)
#define ALIENWARE_BUTTON_CODES_LEN	(1 + 3 * ALIENWARE_BTN_ID_DPI)

/* Device button ID of each libratbag button index */
static const uint8_t ALIENWARE_BUTTON_IDS[ALIENWARE_NUM_BUTTONS] = { 1, 2, 3, 4, 5, 9 };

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
static const uint8_t ALIENWARE_BUTTON_TYPES_REQ[] = {
	ALIENWARE_OP_GET, ALIENWARE_CMD_BUTTON_TYPES, 0x00
};
static const uint8_t ALIENWARE_BUTTON_CODES_REQ[] = {
	ALIENWARE_OP_GET, ALIENWARE_CMD_BUTTON_CODES, 0x00
};

/*
 * A slot's settings as read after it was reset (and from slots that were
 * never used): stage 2 active, 400/800/1200/1600/2400 dpi, 1000 Hz.
 */
static const uint8_t ALIENWARE_FACTORY_SETTINGS[ALIENWARE_SETTINGS_BLOCK_LEN] = {
	0x00, 0x01, 0x00,
	0x04, 0x00, 0x08, 0x00, 0x0c, 0x00, 0x10, 0x00, 0x18, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00,
};

/* Report rate codes: 0-3 = 1000/500/250/125, 4-6 = 8000/4000/2000 */
static const unsigned int ALIENWARE_RATES[] = { 1000, 500, 250, 125, 8000, 4000, 2000 };

/*
 * Rates that can be selected. A stage can store 8000 Hz while on the dongle,
 * but the mouse only polls at 8000 Hz when wired, so it is not offered there.
 */
static const unsigned int ALIENWARE_RATES_DONGLE[] = { 125, 250, 500, 1000, 2000, 4000 };
static const unsigned int ALIENWARE_RATES_WIRED[] = { 125, 250, 500, 1000, 2000, 4000, 8000 };

/* What a slot holds on the device, as last read or written */
struct alienware_slot {
	uint8_t settings[ALIENWARE_SETTINGS_BLOCK_LEN];
	/* the profile rate: the active stage's rate */
	unsigned int rate_hz;
	/* BUTTON_TYPES table: action type by button ID */
	uint8_t types[ALIENWARE_BUTTON_TYPES_LEN];
	/* each button's action, by libratbag button index */
	struct ratbag_button_action actions[ALIENWARE_NUM_BUTTONS];
	/* differs from factory contents, so the mouse cycles through it */
	bool in_use;
	/* the profile's enabled state as the driver last reported it */
	bool enabled;
	/*
	 * A settings write failed (e.g. its ack was lost): the mouse may or
	 * may not hold the new settings, so the next commit writes them again
	 * even if they match what was last read.
	 */
	bool settings_unknown;
};

struct alienware_data {
	struct alienware_slot slots[ALIENWARE_NUM_PROFILES];
	/* sent with SAVE, see ALIENWARE_STATUS_SAVE_OFFSET */
	uint8_t save_word[ALIENWARE_SAVE_LEN];
	/* profile index of the slot the mouse is on, -1 if unknown */
	int selected;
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
 * Discard the input reports that are already queued, so that a request's
 * reply can only be a report that arrived after the request was sent.
 */
static void
alienware_drain(struct ratbag_device *device)
{
	uint8_t buf[ALIENWARE_REPORT_SIZE + 1];
	struct pollfd fds = { .fd = device->hidraw[0].fd, .events = POLLIN };
	int count = 0;

	/* the kernel queues at most 64 reports */
	while (count < 128 && poll(&fds, 1, 0) > 0 && (fds.revents & POLLIN)) {
		if (read(fds.fd, buf, sizeof(buf)) <= 0)
			break;
		count++;
	}

	if (count)
		log_debug(device->ratbag, "alienware: discarded %d queued report(s)\n", count);
}

/*
 * Send a request and wait for its reply. req is the raw report, starting with
 * the op and command bytes; the remainder is zero-padded. The length byte is
 * not always the number of bytes that follow (e.g. "c0 73 11" asks for the
 * 0x11-byte settings block), so requests are passed exactly as AWCC sends
 * them. On success, the reply payload (up to reply_len bytes) is copied to
 * reply if given. A request that gets no reply is sent again.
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

	for (int tries = 1; tries <= ALIENWARE_QUERY_TRIES; tries++) {
		/* this also drops the late reply to an earlier try */
		alienware_drain(device);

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
		if (rc != -ETIMEDOUT)
			break;
		if (tries < ALIENWARE_QUERY_TRIES)
			log_debug(device->ratbag, "alienware: no reply to command 0x%02x, sending it again\n",
				  cmd);
	}
	if (rc < 0) {
		log_error(device->ratbag, "alienware: no reply to command 0x%02x: %s\n",
			  cmd, strerror(-rc));
		return rc;
	}

	if (op == ALIENWARE_OP_SET) {
		/* ack: 40 <cmd> 03 00 ec ac */
		if (rc < 4 || in[2] < 1 || in[3] != 0x00) {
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
	if ((size_t)rc < 3 + reply_len) {
		log_error(device->ratbag, "alienware: short reply to command 0x%02x (%d bytes)\n",
			  cmd, rc);
		return -EIO;
	}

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
alienware_get_stage_rate(const uint8_t *settings, unsigned int stage)
{
	uint8_t code = settings[ALIENWARE_SETTINGS_RATES + stage];

	if (code >= ARRAY_LENGTH(ALIENWARE_RATES))
		return 0;
	return ALIENWARE_RATES[code];
}

static unsigned int
alienware_get_stage_dpi(const uint8_t *settings, unsigned int stage)
{
	const uint8_t *p = &settings[ALIENWARE_SETTINGS_DPI + stage * 2];

	return (p[0] | (p[1] << 8)) * ALIENWARE_DPI_UNIT;
}

static void
alienware_set_stage_dpi(uint8_t *settings, unsigned int stage, unsigned int dpi)
{
	uint8_t *p = &settings[ALIENWARE_SETTINGS_DPI + stage * 2];
	unsigned int value = dpi / ALIENWARE_DPI_UNIT;

	p[0] = value & 0xff;
	p[1] = (value >> 8) & 0xff;
}

/* Read the save word and the selected slot (as a profile index) */
static int
alienware_read_status(struct ratbag_device *device, struct alienware_data *drv_data,
		      unsigned int *index)
{
	uint8_t status[ALIENWARE_STATUS_LEN];
	uint8_t slot;
	int rc;

	rc = alienware_query(device, ALIENWARE_STATUS_REQ,
			     ARRAY_LENGTH(ALIENWARE_STATUS_REQ),
			     status, sizeof(status));
	if (rc)
		return rc;

	memcpy(drv_data->save_word, &status[ALIENWARE_STATUS_SAVE_OFFSET],
	       ALIENWARE_SAVE_LEN - 1);
	drv_data->save_word[ALIENWARE_SAVE_LEN - 1] = ALIENWARE_SAVE_SETTINGS;
	log_debug(device->ratbag, "alienware: save word %02x %02x %02x %02x\n",
		  drv_data->save_word[0], drv_data->save_word[1],
		  drv_data->save_word[2], drv_data->save_word[3]);

	slot = status[ALIENWARE_STATUS_SLOT];
	if (slot < 1 || slot > ALIENWARE_NUM_PROFILES) {
		log_error(device->ratbag, "alienware: invalid slot %u\n", slot);
		return -EIO;
	}
	*index = slot - 1;
	drv_data->selected = slot - 1;

	return 0;
}

/*
 * Select a slot, unless the mouse is already on it: the mouse stores the
 * selected slot, so a select is a write.
 */
static int
alienware_select_slot(struct ratbag_device *device, unsigned int index)
{
	struct alienware_data *drv_data = ratbag_get_drv_data(device);
	uint8_t req[] = {
		ALIENWARE_OP_SET, ALIENWARE_CMD_SELECT_SLOT, 0x01, 0x00, index + 1
	};
	int rc;

	if (drv_data->selected == (int)index)
		return 0;

	log_debug(device->ratbag, "alienware: selecting slot %u\n", index + 1);

	/* if this fails, the mouse may or may not have changed slot */
	drv_data->selected = -1;
	rc = alienware_query(device, req, sizeof(req), NULL, 0);
	if (rc)
		return rc;

	drv_data->selected = index;

	return 0;
}

/*
 * Whether the mouse treats the slot as used (see the top of the file).
 * Byte 0 of the settings is reserved and byte 2 is the apply flag.
 */
static bool
alienware_slot_differs_from_factory(const uint8_t *settings, const uint8_t *types)
{
	if (settings[ALIENWARE_SETTINGS_ACTIVE] !=
	    ALIENWARE_FACTORY_SETTINGS[ALIENWARE_SETTINGS_ACTIVE])
		return true;
	if (memcmp(&settings[ALIENWARE_SETTINGS_DPI],
		   &ALIENWARE_FACTORY_SETTINGS[ALIENWARE_SETTINGS_DPI],
		   ALIENWARE_SETTINGS_BLOCK_LEN - ALIENWARE_SETTINGS_DPI) != 0)
		return true;

	for (size_t i = 0; i < ARRAY_LENGTH(ALIENWARE_BUTTON_IDS); i++) {
		uint8_t id = ALIENWARE_BUTTON_IDS[i];

		if (types[id] == ALIENWARE_BTN_DEFAULT)
			continue;
		/* what a reset slot holds for button 9 */
		if (id == ALIENWARE_BTN_ID_DPI && types[id] == ALIENWARE_BTN_NATIVE)
			continue;
		return true;
	}

	return false;
}

/* Button 9's default is DPI stage cycle, the others are their own button */
static struct ratbag_button_action
alienware_default_action(uint8_t id)
{
	struct ratbag_button_action cycle =
		BUTTON_ACTION_SPECIAL(RATBAG_BUTTON_ACTION_SPECIAL_RESOLUTION_CYCLE_UP);
	struct ratbag_button_action button = BUTTON_ACTION_BUTTON(id);

	return id == ALIENWARE_BTN_ID_DPI ? cycle : button;
}

static bool
alienware_action_equal(const struct ratbag_button_action *a,
		       const struct ratbag_button_action *b)
{
	if (a->type != b->type)
		return false;
	if (a->type == RATBAG_BUTTON_ACTION_TYPE_BUTTON)
		return a->action.button == b->action.button;
	if (a->type == RATBAG_BUTTON_ACTION_TYPE_SPECIAL)
		return a->action.special == b->action.special;
	return false;
}

/*
 * Whether a button has to be written: libratbag marks a button dirty
 * whenever it is set, even to the action it already has.
 */
static bool
alienware_button_changed(const struct alienware_slot *slot,
			 const struct ratbag_button *button)
{
	return button->dirty &&
	       !alienware_action_equal(&button->action, &slot->actions[button->index]);
}

static struct ratbag_button_action
alienware_action_from_device(uint8_t id, uint8_t type, uint8_t code)
{
	struct ratbag_button_action unknown = BUTTON_ACTION_UNKNOWN;
	struct ratbag_button_action action = BUTTON_ACTION_UNKNOWN;

	switch (type) {
	case ALIENWARE_BTN_DEFAULT:
	case ALIENWARE_BTN_NATIVE:
		return alienware_default_action(id);
	case ALIENWARE_BTN_MOUSE:
		/* the code is a single-bit mask: 0x01 = button 1 ... 0x10 = 5 */
		for (unsigned int n = 1; n <= 5; n++) {
			if (code == (1 << (n - 1))) {
				action.type = RATBAG_BUTTON_ACTION_TYPE_BUTTON;
				action.action.button = n;
				return action;
			}
		}
		return unknown;
	case ALIENWARE_BTN_PROFILE_CYCLE:
		action.type = RATBAG_BUTTON_ACTION_TYPE_SPECIAL;
		action.action.special = RATBAG_BUTTON_ACTION_SPECIAL_PROFILE_CYCLE_UP;
		return action;
	case ALIENWARE_BTN_SNIPER:
		action.type = RATBAG_BUTTON_ACTION_TYPE_SPECIAL;
		action.action.special = RATBAG_BUTTON_ACTION_SPECIAL_RESOLUTION_ALTERNATE;
		return action;
	default:
		return unknown;
	}
}

/*
 * Encode an action for SET_BUTTON. Returns 0 and fills type/number, or
 * -EINVAL if the button cannot do this action.
 */
static int
alienware_action_to_device(uint8_t id, const struct ratbag_button_action *action,
			   uint8_t *type, uint8_t *number)
{
	struct ratbag_button_action def = alienware_default_action(id);

	*number = 0;

	if (alienware_action_equal(action, &def)) {
		*type = ALIENWARE_BTN_DEFAULT;
		return 0;
	}

	/* AWCC does not remap left or right click */
	if (id == 1 || id == 2)
		return -EINVAL;

	switch (action->type) {
	case RATBAG_BUTTON_ACTION_TYPE_BUTTON:
		if (action->action.button < 1 || action->action.button > 5)
			return -EINVAL;
		*type = ALIENWARE_BTN_MOUSE;
		*number = action->action.button;
		return 0;
	case RATBAG_BUTTON_ACTION_TYPE_SPECIAL:
		switch (action->action.special) {
		case RATBAG_BUTTON_ACTION_SPECIAL_PROFILE_CYCLE_UP:
			*type = ALIENWARE_BTN_PROFILE_CYCLE;
			return 0;
		case RATBAG_BUTTON_ACTION_SPECIAL_RESOLUTION_ALTERNATE:
			*type = ALIENWARE_BTN_SNIPER;
			return 0;
		default:
			/* DPI cycle only works as button 9's default */
			return -EINVAL;
		}
	default:
		return -EINVAL;
	}
}

/* Read the selected slot's buttons */
static int
alienware_read_buttons(struct ratbag_device *device, struct alienware_slot *slot,
		       struct ratbag_profile *profile)
{
	uint8_t *types = slot->types;
	uint8_t codes[ALIENWARE_BUTTON_CODES_LEN];
	struct ratbag_button *button;
	int rc;

	rc = alienware_query(device, ALIENWARE_BUTTON_TYPES_REQ,
			     ARRAY_LENGTH(ALIENWARE_BUTTON_TYPES_REQ),
			     types, sizeof(slot->types));
	if (rc)
		return rc;

	rc = alienware_query(device, ALIENWARE_BUTTON_CODES_REQ,
			     ARRAY_LENGTH(ALIENWARE_BUTTON_CODES_REQ),
			     codes, sizeof(codes));
	if (rc)
		return rc;

	ratbag_profile_for_each_button(profile, button) {
		uint8_t id = ALIENWARE_BUTTON_IDS[button->index];
		uint8_t code = codes[1 + 3 * (id - 1) + 1];
		struct ratbag_button_action action;

		action = alienware_action_from_device(id, types[id], code);
		if (action.type == RATBAG_BUTTON_ACTION_TYPE_UNKNOWN)
			log_debug(device->ratbag, "alienware: button %u: unknown type 0x%02x code 0x%02x\n",
				  id, types[id], code);

		ratbag_button_set_action(button, &action);
		slot->actions[button->index] = action;
		/*
		 * Left and right click cannot be remapped: with no action
		 * type enabled, libratbag refuses a change straight away
		 * instead of the driver failing the commit.
		 */
		if (id != 1 && id != 2) {
			ratbag_button_enable_action_type(button, RATBAG_BUTTON_ACTION_TYPE_BUTTON);
			ratbag_button_enable_action_type(button, RATBAG_BUTTON_ACTION_TYPE_SPECIAL);
		}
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

/*
 * Update the profile from what its slot holds: the resolutions, the rate
 * (the active stage's rate) and the active stage.
 */
static void
alienware_slot_to_profile(struct ratbag_device *device, struct alienware_slot *slot,
			  struct ratbag_profile *profile)
{
	struct ratbag_resolution *resolution;
	unsigned int active = slot->settings[ALIENWARE_SETTINGS_ACTIVE];

	slot->rate_hz = alienware_get_stage_rate(slot->settings, active);
	if (slot->rate_hz) {
		profile->hz = slot->rate_hz;
	} else {
		log_error(device->ratbag, "alienware: unknown report rate code 0x%02x for stage %u\n",
			  slot->settings[ALIENWARE_SETTINGS_RATES + active], active);
		/* don't treat the stale rate as a change on the next commit */
		slot->rate_hz = profile->hz;
	}

	ratbag_profile_for_each_resolution(profile, resolution) {
		unsigned int dpi = alienware_get_stage_dpi(slot->settings, resolution->index);

		ratbag_resolution_set_resolution(resolution, dpi, dpi);
		resolution->is_active = (resolution->index == active);
		/*
		 * The mouse has no separate default stage: it powers on in the
		 * saved active stage, so the default follows the active stage.
		 */
		resolution->is_default = (resolution->index == active);
	}
}

/* Select a slot and read it into the profile */
static int
alienware_read_slot(struct ratbag_device *device, struct alienware_data *drv_data,
		    struct ratbag_profile *profile)
{
	struct alienware_slot *slot = &drv_data->slots[profile->index];
	int rc;

	rc = alienware_select_slot(device, profile->index);
	if (rc)
		return rc;

	rc = alienware_query(device, ALIENWARE_GET_SETTINGS_REQ,
			     ARRAY_LENGTH(ALIENWARE_GET_SETTINGS_REQ),
			     slot->settings, sizeof(slot->settings));
	if (rc)
		return rc;

	if (slot->settings[ALIENWARE_SETTINGS_ACTIVE] >= ALIENWARE_NUM_RESOLUTIONS) {
		log_error(device->ratbag, "alienware: slot %u: invalid active stage %u\n",
			  profile->index + 1, slot->settings[ALIENWARE_SETTINGS_ACTIVE]);
		return -EIO;
	}

	slot->settings_unknown = false;

	rc = alienware_read_buttons(device, slot, profile);
	if (rc)
		return rc;

	alienware_slot_to_profile(device, slot, profile);
	slot->in_use = alienware_slot_differs_from_factory(slot->settings, slot->types);
	log_debug(device->ratbag, "alienware: slot %u is %s\n", profile->index + 1,
		  slot->in_use ? "in use" : "unused");

	return 0;
}

static int
alienware_probe(struct ratbag_device *device)
{
	struct alienware_data *drv_data;
	struct ratbag_profile *profile;
	unsigned int active;
	int rc;

	rc = ratbag_find_hidraw(device, alienware_test_hidraw);
	if (rc)
		return rc;

	drv_data = zalloc(sizeof(*drv_data));
	drv_data->selected = -1;
	ratbag_set_drv_data(device, drv_data);

	rc = alienware_read_status(device, drv_data, &active);
	if (rc)
		goto err;

	ratbag_device_init_profiles(device,
				    ALIENWARE_NUM_PROFILES,
				    ALIENWARE_NUM_RESOLUTIONS,
				    ALIENWARE_NUM_BUTTONS,
				    ALIENWARE_NUM_LEDS);

	ratbag_device_for_each_profile(device, profile) {
		struct ratbag_resolution *resolution;

		if (device->ids.product == ALIENWARE_PID_WIRED)
			ratbag_profile_set_report_rate_list(profile, ALIENWARE_RATES_WIRED,
							    ARRAY_LENGTH(ALIENWARE_RATES_WIRED));
		else
			ratbag_profile_set_report_rate_list(profile, ALIENWARE_RATES_DONGLE,
							    ARRAY_LENGTH(ALIENWARE_RATES_DONGLE));

		ratbag_profile_for_each_resolution(profile, resolution)
			alienware_set_dpi_list(resolution);

		rc = alienware_read_slot(device, drv_data, profile);
		if (rc)
			goto err_reselect;

		/* Slot 1 is AWCC's live profile: the mouse always cycles through it */
		if (profile->index > 0)
			ratbag_profile_set_cap(profile, RATBAG_PROFILE_CAP_DISABLE);
		profile->is_active = (profile->index == active);
		/* The mouse can be on an unused slot if it was selected by command */
		profile->is_enabled = profile->index == 0 ||
				      drv_data->slots[profile->index].in_use ||
				      profile->is_active;
		drv_data->slots[profile->index].enabled = profile->is_enabled;
	}

	/* Reading selected each slot in turn: go back to the one in use */
	rc = alienware_select_slot(device, active);
	if (rc)
		goto err;

	return 0;

err_reselect:
	alienware_select_slot(device, active);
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

/*
 * Check every button to write can be encoded. Returns the number of buttons
 * to write, or -EINVAL.
 */
static int
alienware_validate_buttons(struct ratbag_device *device, const struct alienware_slot *slot,
			   struct ratbag_profile *profile)
{
	struct ratbag_button *button;
	uint8_t type, number;
	int dirty = 0;

	ratbag_profile_for_each_button(profile, button) {
		uint8_t id = ALIENWARE_BUTTON_IDS[button->index];

		if (!alienware_button_changed(slot, button))
			continue;
		if (alienware_action_to_device(id, &button->action, &type, &number)) {
			log_error(device->ratbag, "alienware: button %u cannot be set to this action\n", id);
			return -EINVAL;
		}
		dirty++;
	}

	return dirty;
}

static int
alienware_validate_profile(struct ratbag_device *device, const struct alienware_slot *slot,
			   struct ratbag_profile *profile)
{
	struct ratbag_resolution *resolution;
	int rc;

	rc = alienware_validate_buttons(device, slot, profile);
	if (rc < 0)
		return rc;

	if (profile->hz != slot->rate_hz &&
	    (alienware_rate_to_code(profile->hz) < 0 ||
	     !alienware_rate_supported(device, profile->hz))) {
		log_error(device->ratbag, "alienware: unsupported report rate %u\n", profile->hz);
		return -EINVAL;
	}

	ratbag_profile_for_each_resolution(profile, resolution) {
		if (resolution->dpi_x % ALIENWARE_DPI_UNIT ||
		    resolution->dpi_x < ALIENWARE_DPI_MIN ||
		    resolution->dpi_x > ALIENWARE_DPI_MAX) {
			log_error(device->ratbag, "alienware: unsupported resolution %u\n",
				  resolution->dpi_x);
			return -EINVAL;
		}
	}

	return 0;
}

/*
 * Fill settings with what the profile asks for, starting from what its slot
 * holds. Returns whether they differ from the slot. The profile must have
 * been validated.
 */
static bool
alienware_build_settings(const struct alienware_slot *slot, struct ratbag_profile *profile,
			 uint8_t *settings)
{
	struct ratbag_resolution *resolution;

	memcpy(settings, slot->settings, ALIENWARE_SETTINGS_BLOCK_LEN);

	ratbag_profile_for_each_resolution(profile, resolution) {
		alienware_set_stage_dpi(settings, resolution->index, resolution->dpi_x);
		if (resolution->is_active)
			settings[ALIENWARE_SETTINGS_ACTIVE] = resolution->index;
	}

	/*
	 * Only touch a stage's rate if the profile's rate was changed:
	 * otherwise all five per-stage rates are written back as read,
	 * including an 8000 Hz stage while on the dongle.
	 */
	if (profile->hz != slot->rate_hz)
		settings[ALIENWARE_SETTINGS_RATES + settings[ALIENWARE_SETTINGS_ACTIVE]] =
			(uint8_t)alienware_rate_to_code(profile->hz);

	return memcmp(settings, slot->settings, ALIENWARE_SETTINGS_BLOCK_LEN) != 0;
}

/* The BUTTON_TYPES table the slot will hold once the changed buttons are written */
static void
alienware_build_types(const struct alienware_slot *slot, struct ratbag_profile *profile,
		      uint8_t *types)
{
	struct ratbag_button *button;
	uint8_t type, number;

	memcpy(types, slot->types, ALIENWARE_BUTTON_TYPES_LEN);

	ratbag_profile_for_each_button(profile, button) {
		uint8_t id = ALIENWARE_BUTTON_IDS[button->index];

		if (alienware_button_changed(slot, button) &&
		    alienware_action_to_device(id, &button->action, &type, &number) == 0)
			types[id] = type;
	}
}

/*
 * Start a profile as a copy of src: src's settings (with its pending
 * changes) go to settings, and the buttons that differ are set and marked
 * dirty. Buttons that cannot be encoded are left alone.
 */
static void
alienware_copy_profile(const struct alienware_data *drv_data, struct ratbag_profile *profile,
		       struct ratbag_profile *src, uint8_t *settings)
{
	struct ratbag_button *button, *src_button;
	uint8_t type, number;

	alienware_build_settings(&drv_data->slots[src->index], src, settings);

	ratbag_profile_for_each_button(profile, button) {
		uint8_t id = ALIENWARE_BUTTON_IDS[button->index];

		ratbag_profile_for_each_button(src, src_button) {
			if (src_button->index != button->index)
				continue;
			if (alienware_action_equal(&button->action, &src_button->action) ||
			    alienware_action_to_device(id, &src_button->action, &type, &number))
				break;
			ratbag_button_set_action(button, &src_button->action);
			button->dirty = true;
			break;
		}
	}
}

/*
 * Write the changed buttons to the selected slot: SYNC x2, SET_BUTTON for
 * each button, SAVE with the keymap flag, then SYNC. AWCC sends a SAVE after
 * every SET_BUTTON, but it only ever changes one button at a time; one SAVE
 * persists all the buttons set before it, which saves a write per extra
 * button. The buttons must have been validated with
 * alienware_validate_buttons().
 */
static int
alienware_write_buttons(struct ratbag_device *device,
			const struct alienware_data *drv_data,
			struct alienware_slot *slot,
			struct ratbag_profile *profile)
{
	struct ratbag_button *button;
	uint8_t save[3 + 6] = { ALIENWARE_OP_SET, ALIENWARE_CMD_SAVE, 0x07 };
	bool written[ALIENWARE_NUM_BUTTONS] = { false };
	uint8_t type, number;
	int rc;

	/* save word bytes 0-2, then the keymap flag instead of the settings flag */
	memcpy(&save[3], drv_data->save_word, 3);
	save[3 + 3] = 0x00;
	save[3 + 4] = 0x00;
	save[3 + 5] = 0x01;

	for (int i = 0; i < 2; i++) {
		rc = alienware_query(device, ALIENWARE_SYNC_REQ,
				     ARRAY_LENGTH(ALIENWARE_SYNC_REQ), NULL, 0);
		if (rc)
			return rc;
	}

	ratbag_profile_for_each_button(profile, button) {
		uint8_t id = ALIENWARE_BUTTON_IDS[button->index];
		uint8_t req[3 + 7] = { ALIENWARE_OP_SET, ALIENWARE_CMD_SET_BUTTON, 0x07 };

		if (!alienware_button_changed(slot, button))
			continue;
		if (alienware_action_to_device(id, &button->action, &type, &number))
			return -EINVAL;

		req[3] = 0x00;
		req[4] = id;
		req[5] = type;
		req[9] = number;

		/*
		 * If this fails (e.g. the ack is lost), the mouse may or may
		 * not have the new action: forget what the button holds, so
		 * that the next commit writes it whatever it is set to. It
		 * stays that way until the SAVE has gone through.
		 */
		slot->actions[button->index].type = RATBAG_BUTTON_ACTION_TYPE_UNKNOWN;

		rc = alienware_query(device, req, sizeof(req), NULL, 0);
		if (rc)
			return rc;
		slot->types[id] = type;
		written[button->index] = true;
	}

	rc = alienware_query(device, save, sizeof(save), NULL, 0);
	if (rc)
		return rc;

	ratbag_profile_for_each_button(profile, button) {
		if (written[button->index])
			slot->actions[button->index] = button->action;
	}

	return alienware_query(device, ALIENWARE_SYNC_REQ,
			       ARRAY_LENGTH(ALIENWARE_SYNC_REQ), NULL, 0);
}

/* Write a settings block to the selected slot and persist it */
static int
alienware_write_settings(struct ratbag_device *device, const struct alienware_data *drv_data,
			 struct alienware_slot *slot, const uint8_t *settings)
{
	uint8_t req[3 + ALIENWARE_SETTINGS_BLOCK_LEN] = {
		ALIENWARE_OP_SET, ALIENWARE_CMD_SET_SETTINGS, ALIENWARE_SETTINGS_LEN,
	};
	int rc;

	memcpy(&req[3], settings, ALIENWARE_SETTINGS_BLOCK_LEN);
	req[3 + ALIENWARE_SETTINGS_APPLY] = 0x01;

	slot->settings_unknown = true;
	rc = alienware_query(device, req, sizeof(req), NULL, 0);
	if (rc)
		return rc;

	/* SAVE is dropped if sent before the mouse has applied the write */
	alienware_wait_settings_changed(device);

	memcpy(slot->settings, settings, ALIENWARE_SETTINGS_BLOCK_LEN);
	slot->settings[ALIENWARE_SETTINGS_APPLY] = 0x00;

	/* Persist it the way AWCC's Save does: SAVE, then SYNC x3 */
	rc = alienware_save(device, drv_data);
	if (rc)
		return rc;

	slot->settings_unknown = false;

	return 0;
}

/*
 * Write a profile's changes to its slot. If the profile is being enabled
 * and its slot would still hold factory contents, the mouse would skip it,
 * so it starts as a copy of the active profile instead. This is only for a
 * profile the user enables: one that was only enabled because the mouse was
 * on its unused slot is left alone when the mouse moves off it.
 */
static int
alienware_write_profile(struct ratbag_device *device, struct alienware_data *drv_data,
			struct ratbag_profile *profile, struct ratbag_profile *active_profile)
{
	struct alienware_slot *slot = &drv_data->slots[profile->index];
	uint8_t settings[ALIENWARE_SETTINGS_BLOCK_LEN];
	uint8_t types[ALIENWARE_BUTTON_TYPES_LEN];
	bool settings_changed;
	int dirty_buttons;
	int rc;

	settings_changed = alienware_build_settings(slot, profile, settings) ||
			   slot->settings_unknown;
	alienware_build_types(slot, profile, types);

	if (profile->index > 0 && profile->is_enabled && !slot->enabled &&
	    profile != active_profile &&
	    !alienware_slot_differs_from_factory(settings, types)) {
		log_info(device->ratbag, "alienware: profile %u has factory settings, which the mouse skips: copying profile %u into it\n",
			 profile->index, active_profile->index);
		alienware_copy_profile(drv_data, profile, active_profile, settings);
		settings_changed = slot->settings_unknown ||
				   memcmp(settings, slot->settings,
					  ALIENWARE_SETTINGS_BLOCK_LEN) != 0;
	}

	dirty_buttons = alienware_validate_buttons(device, slot, profile);
	if (dirty_buttons < 0)
		return dirty_buttons;

	if (!settings_changed && dirty_buttons == 0)
		return 0;

	rc = alienware_select_slot(device, profile->index);
	if (rc)
		return rc;

	if (settings_changed) {
		rc = alienware_write_settings(device, drv_data, slot, settings);
		if (rc)
			return rc;
	}

	if (dirty_buttons > 0) {
		rc = alienware_write_buttons(device, drv_data, slot, profile);
		if (rc)
			return rc;
	}

	return 0;
}

/*
 * After a reset (and a save) the mouse can take a moment before it answers
 * again: poll STATUS until it does.
 */
static int
alienware_wait_ready(struct ratbag_device *device)
{
	uint8_t out[ALIENWARE_REPORT_SIZE + 1] = { 0 };
	uint8_t in[ALIENWARE_REPORT_SIZE + 1] = { 0 };
	int rc = -ETIMEDOUT;

	memcpy(&out[1], ALIENWARE_STATUS_REQ, ARRAY_LENGTH(ALIENWARE_STATUS_REQ));

	for (int tries = 1; tries <= ALIENWARE_READY_TRIES; tries++) {
		rc = ratbag_hidraw_output_report(device, out, sizeof(out));
		if (rc < 0)
			return rc;

		alienware_expected_op = ALIENWARE_OP_GET;
		alienware_expected_cmd = ALIENWARE_CMD_STATUS;
		rc = ratbag_hidraw_read_input_report(device, in, ALIENWARE_REPORT_SIZE,
						     alienware_reply_filter);
		if (rc >= 0)
			return 0;
		if (rc != -ETIMEDOUT)
			return rc;
		log_debug(device->ratbag, "alienware: waiting for the mouse\n");
	}

	log_error(device->ratbag, "alienware: the mouse stopped answering\n");
	return rc;
}

/*
 * Reset a profile's slot to factory contents, as AWCC does when a preset is
 * deleted, and read back what it now holds. The slot must not be selected.
 */
static int
alienware_clear_slot(struct ratbag_device *device, struct alienware_data *drv_data,
		     struct ratbag_profile *profile)
{
	uint8_t req[] = {
		ALIENWARE_OP_SET, ALIENWARE_CMD_CLEAR_SLOT, 0x01, 0x00, profile->index + 1
	};
	int rc;

	log_debug(device->ratbag, "alienware: resetting slot %u\n", profile->index + 1);

	rc = alienware_query(device, req, sizeof(req), NULL, 0);
	if (rc)
		return rc;

	rc = alienware_wait_ready(device);
	if (rc)
		return rc;

	return alienware_read_slot(device, drv_data, profile);
}

/*
 * Re-read the selected slot's settings before a commit: the DPI button
 * changes the active stage behind libratbag's back (its first press only
 * shows the current stage on the LED, further presses move to the next
 * stage; verified on hardware that GET_SETTINGS then returns the new active
 * stage), and writing the settings
 * as last read would put the mouse back on the old stage (and apply a rate
 * change to it). What the user has changed in the profile and not committed
 * yet is kept; everything else follows the mouse.
 */
static int
alienware_refresh_settings(struct ratbag_device *device, struct alienware_slot *slot,
			   struct ratbag_profile *profile)
{
	uint8_t settings[ALIENWARE_SETTINGS_BLOCK_LEN];
	struct ratbag_resolution *resolution;
	unsigned int old_active = slot->settings[ALIENWARE_SETTINGS_ACTIVE];
	unsigned int pending_active = old_active;
	unsigned int pending_dpi[ALIENWARE_NUM_RESOLUTIONS] = { 0 };
	unsigned int pending_hz = profile->hz;
	bool rate_pending = profile->hz != slot->rate_hz;
	bool active_pending;
	int rc;

	rc = alienware_query(device, ALIENWARE_GET_SETTINGS_REQ,
			     ARRAY_LENGTH(ALIENWARE_GET_SETTINGS_REQ),
			     settings, sizeof(settings));
	if (rc)
		return rc;

	if (settings[ALIENWARE_SETTINGS_ACTIVE] >= ALIENWARE_NUM_RESOLUTIONS) {
		log_error(device->ratbag, "alienware: slot %u: invalid active stage %u\n",
			  profile->index + 1, settings[ALIENWARE_SETTINGS_ACTIVE]);
		return -EIO;
	}

	/* this is what the mouse holds, whatever became of a failed write */
	slot->settings_unknown = false;

	if (memcmp(settings, slot->settings, sizeof(settings)) == 0)
		return 0;

	log_debug(device->ratbag, "alienware: slot %u was changed on the mouse (stage %u -> %u)\n",
		  profile->index + 1, old_active, settings[ALIENWARE_SETTINGS_ACTIVE]);

	ratbag_profile_for_each_resolution(profile, resolution) {
		if (resolution->dpi_x != alienware_get_stage_dpi(slot->settings, resolution->index))
			pending_dpi[resolution->index] = resolution->dpi_x;
		if (resolution->is_active)
			pending_active = resolution->index;
	}
	active_pending = pending_active != old_active;

	/* Take the profile from the mouse, then put the pending changes back */
	memcpy(slot->settings, settings, sizeof(settings));
	profile->hz = slot->rate_hz;
	alienware_slot_to_profile(device, slot, profile);
	slot->in_use = alienware_slot_differs_from_factory(slot->settings, slot->types);

	ratbag_profile_for_each_resolution(profile, resolution) {
		unsigned int dpi = pending_dpi[resolution->index];

		if (dpi)
			ratbag_resolution_set_resolution(resolution, dpi, dpi);
		if (active_pending) {
			resolution->is_active = (resolution->index == pending_active);
			resolution->is_default = resolution->is_active;
		}
	}
	if (rate_pending)
		profile->hz = pending_hz;

	return 0;
}

static int
alienware_commit(struct ratbag_device *device)
{
	struct alienware_data *drv_data = ratbag_get_drv_data(device);
	struct ratbag_profile *profile, *active_profile = NULL;
	bool active_changed = false;
	unsigned int selected;
	int rc;

	ratbag_device_for_each_profile(device, profile) {
		if (profile->is_active)
			active_profile = profile;
		if (profile->is_active_dirty)
			active_changed = true;
	}

	if (!active_profile)
		return -EINVAL;

	/*
	 * A profile cycle button changes the slot behind libratbag's back.
	 * Unless the active profile is being changed, stay on the slot the
	 * mouse is on (if that profile is still enabled).
	 */
	rc = alienware_read_status(device, drv_data, &selected);
	if (rc)
		return rc;

	if (!active_changed && selected != active_profile->index) {
		ratbag_device_for_each_profile(device, profile) {
			if (profile->index == selected && profile->is_enabled) {
				active_profile->is_active = false;
				profile->is_active = true;
				active_profile = profile;
				break;
			}
		}
	}

	/*
	 * Likewise the DPI button changes the active stage of the slot the
	 * mouse is on. Reading it costs no write; the other slots can only
	 * have changed if the mouse was cycled to them and back, and reading
	 * them would take a select each, so they are not re-read.
	 */
	ratbag_device_for_each_profile(device, profile) {
		if (profile->index != selected)
			continue;

		rc = alienware_refresh_settings(device, &drv_data->slots[selected], profile);
		if (rc)
			return rc;
	}

	/* Validate everything before writing anything */
	ratbag_device_for_each_profile(device, profile) {
		if (!profile->dirty)
			continue;

		rc = alienware_validate_profile(device, &drv_data->slots[profile->index], profile);
		if (rc)
			return rc;
	}

	ratbag_device_for_each_profile(device, profile) {
		struct alienware_slot *slot = &drv_data->slots[profile->index];

		if (!profile->dirty)
			continue;

		if (!profile->is_enabled && slot->in_use) {
			/* The active profile cannot be disabled, so this is another slot */
			rc = alienware_select_slot(device, active_profile->index);
			if (rc == 0)
				rc = alienware_clear_slot(device, drv_data, profile);
		} else {
			rc = alienware_write_profile(device, drv_data, profile, active_profile);
		}
		if (rc)
			goto err;

		alienware_slot_to_profile(device, slot, profile);
		slot->in_use = alienware_slot_differs_from_factory(slot->settings, slot->types);
	}

	/*
	 * Every profile, not only the dirty ones: a profile that was enabled
	 * only because the mouse was on its unused slot stops being so when a
	 * cycle button moves the mouse off it.
	 */
	ratbag_device_for_each_profile(device, profile) {
		struct alienware_slot *slot = &drv_data->slots[profile->index];
		bool enabled = profile->index == 0 || slot->in_use || profile->is_active;

		if (enabled != profile->is_enabled)
			log_info(device->ratbag, "alienware: profile %u is now %s: the mouse only uses profiles that differ from factory settings\n",
				 profile->index, enabled ? "enabled" : "disabled");
		profile->is_enabled = enabled;
		slot->enabled = enabled;
	}

	/* Leave the mouse on the active profile's slot */
	return alienware_select_slot(device, active_profile->index);

err:
	/* Don't leave the mouse on the slot of a profile that is not active */
	alienware_select_slot(device, active_profile->index);
	return rc;
}

static int
alienware_set_active_profile(struct ratbag_device *device, unsigned int index)
{
	return alienware_select_slot(device, index);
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
	.set_active_profile = alienware_set_active_profile,
};
