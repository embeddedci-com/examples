/*
 * BLE test target: GATT server.
 *
 * Test service efa50000-9a50-4f99-a09f-13e6a240255a, characteristics efa5000N-...:
 *   0001 echo      read, write, write without response (up to 244 bytes)
 *   0002 counter   read, notify: u32 LE, sent every notify period while subscribed
 *   0003 indicate  indicate: u32 LE counter, sent on the control command
 *   0004 control   write: commands in target.h
 *   0005 status    read: link and test state (layout in the README)
 *   0006 secret    read, encrypted link only
 * Plus Battery (180F) and Device Information (180A).
 */
#include <string.h>

#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "target.h"

#define UUID_TEST(n) BLE_UUID128_INIT(0x5a, 0x25, 0x40, 0xa2, 0xe6, 0x13, 0x9f, 0xa0, \
				      0x99, 0x4f, 0x50, 0x9a, (n) & 0xff, (n) >> 8, 0xa5, 0xef)

static const ble_uuid128_t svc_uuid = UUID_TEST(0x0000);
static const ble_uuid128_t echo_uuid = UUID_TEST(0x0001);
static const ble_uuid128_t counter_uuid = UUID_TEST(0x0002);
static const ble_uuid128_t indicate_uuid = UUID_TEST(0x0003);
static const ble_uuid128_t control_uuid = UUID_TEST(0x0004);
static const ble_uuid128_t status_uuid = UUID_TEST(0x0005);
static const ble_uuid128_t secret_uuid = UUID_TEST(0x0006);

#define ECHO_MAX 244

static uint8_t echo_buf[ECHO_MAX];
static uint16_t echo_len;
static const char secret[] = "benchpod-secret";
static uint8_t battery_level = 87;

uint16_t bpt_counter_handle, bpt_indicate_handle;

static int append(struct os_mbuf *om, const void *data, size_t len)
{
	return os_mbuf_append(om, data, len) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static void put16(uint8_t *p, uint16_t v)
{
	p[0] = v & 0xff;
	p[1] = v >> 8;
}

static void put32(uint8_t *p, uint32_t v)
{
	put16(p, v & 0xffff);
	put16(p + 2, v >> 16);
}

static int status_read(struct os_mbuf *om)
{
	uint8_t s[24];

	s[0] = 1; /* layout version */
	put16(&s[1], bpt.connections);
	s[3] = bpt.last_reason;
	put16(&s[4], bpt.interval);
	put16(&s[6], bpt.latency);
	put16(&s[8], bpt.timeout);
	s[10] = bpt.encrypted;
	s[11] = bpt.bonded;
	put16(&s[12], bpt.mtu);
	put16(&s[14], bpt.notify_period_ms);
	put32(&s[16], bpt.counter);
	put16(&s[20], bpt.echo_writes);
	put16(&s[22], bpt.adv_pause_ms);
	return append(om, s, sizeof(s));
}

static int test_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
	const ble_uuid_t *uuid = ctxt->chr->uuid;
	uint8_t buf[ECHO_MAX];
	uint16_t len = 0;

	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(arg);

	if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
		if (ble_uuid_cmp(uuid, &echo_uuid.u) == 0) {
			return append(ctxt->om, echo_buf, echo_len);
		}
		if (ble_uuid_cmp(uuid, &counter_uuid.u) == 0) {
			uint8_t v[4];

			put32(v, bpt.counter);
			return append(ctxt->om, v, sizeof(v));
		}
		if (ble_uuid_cmp(uuid, &status_uuid.u) == 0) {
			return status_read(ctxt->om);
		}
		if (ble_uuid_cmp(uuid, &secret_uuid.u) == 0) {
			bpt_event("SECRET_READ");
			return append(ctxt->om, secret, sizeof(secret) - 1);
		}
		return BLE_ATT_ERR_UNLIKELY;
	}

	if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
		if (OS_MBUF_PKTLEN(ctxt->om) > sizeof(buf)) {
			return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
		}
		if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0) {
			return BLE_ATT_ERR_UNLIKELY;
		}
		if (ble_uuid_cmp(uuid, &echo_uuid.u) == 0) {
			memcpy(echo_buf, buf, len);
			echo_len = len;
			bpt.echo_writes++;
			bpt_event("ECHO_WRITE len=%u", len);
			return 0;
		}
		if (ble_uuid_cmp(uuid, &control_uuid.u) == 0) {
			if (len == 0) {
				return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
			}
			bpt_control(buf, len);
			return 0;
		}
	}
	return BLE_ATT_ERR_UNLIKELY;
}

static int battery_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(arg);
	if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
		return BLE_ATT_ERR_UNLIKELY;
	}
	return append(ctxt->om, &battery_level, 1);
}

static int dis_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
	const char *s = arg;

	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
		return BLE_ATT_ERR_UNLIKELY;
	}
	return append(ctxt->om, s, strlen(s));
}

static const struct ble_gatt_svc_def services[] = {
	{
		.type = BLE_GATT_SVC_TYPE_PRIMARY,
		.uuid = &svc_uuid.u,
		.characteristics = (struct ble_gatt_chr_def[]){
			{
				.uuid = &echo_uuid.u,
				.access_cb = test_access,
				.flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE |
					 BLE_GATT_CHR_F_WRITE_NO_RSP,
			},
			{
				.uuid = &counter_uuid.u,
				.access_cb = test_access,
				.flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
				.val_handle = &bpt_counter_handle,
			},
			{
				.uuid = &indicate_uuid.u,
				.access_cb = test_access,
				.flags = BLE_GATT_CHR_F_INDICATE,
				.val_handle = &bpt_indicate_handle,
			},
			{
				.uuid = &control_uuid.u,
				.access_cb = test_access,
				.flags = BLE_GATT_CHR_F_WRITE,
			},
			{
				.uuid = &status_uuid.u,
				.access_cb = test_access,
				.flags = BLE_GATT_CHR_F_READ,
			},
			{
				.uuid = &secret_uuid.u,
				.access_cb = test_access,
				.flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
			},
			{0},
		},
	},
	{
		.type = BLE_GATT_SVC_TYPE_PRIMARY,
		.uuid = BLE_UUID16_DECLARE(0x180F),
		.characteristics = (struct ble_gatt_chr_def[]){
			{
				.uuid = BLE_UUID16_DECLARE(0x2A19),
				.access_cb = battery_access,
				.flags = BLE_GATT_CHR_F_READ,
			},
			{0},
		},
	},
	{
		.type = BLE_GATT_SVC_TYPE_PRIMARY,
		.uuid = BLE_UUID16_DECLARE(0x180A),
		.characteristics = (struct ble_gatt_chr_def[]){
			{
				.uuid = BLE_UUID16_DECLARE(0x2A29), /* manufacturer name */
				.access_cb = dis_access,
				.arg = (void *)"EmbeddedCI",
				.flags = BLE_GATT_CHR_F_READ,
			},
			{
				.uuid = BLE_UUID16_DECLARE(0x2A24), /* model number */
				.access_cb = dis_access,
				.arg = (void *)"ble-target-esp32",
				.flags = BLE_GATT_CHR_F_READ,
			},
			{
				.uuid = BLE_UUID16_DECLARE(0x2A26), /* firmware revision */
				.access_cb = dis_access,
				.arg = (void *)BPT_FW_VERSION,
				.flags = BLE_GATT_CHR_F_READ,
			},
			{0},
		},
	},
	{0},
};

void bpt_notify_counter(void)
{
	uint8_t v[4];
	struct os_mbuf *om;

	if (bpt.conn_handle == BLE_HS_CONN_HANDLE_NONE || !bpt.notify_on) {
		return;
	}
	bpt.counter++;
	put32(v, bpt.counter);
	om = ble_hs_mbuf_from_flat(v, sizeof(v));
	if (om != NULL && ble_gatts_notify_custom(bpt.conn_handle, bpt_counter_handle, om) == 0) {
		bpt_marker();
	}
}

int bpt_indicate_counter(void)
{
	uint8_t v[4];
	struct os_mbuf *om;

	if (bpt.conn_handle == BLE_HS_CONN_HANDLE_NONE) {
		return BLE_HS_ENOTCONN;
	}
	put32(v, bpt.counter);
	om = ble_hs_mbuf_from_flat(v, sizeof(v));
	if (om == NULL) {
		return BLE_HS_ENOMEM;
	}
	return ble_gatts_indicate_custom(bpt.conn_handle, bpt_indicate_handle, om);
}

void bpt_gatt_reset_link(void)
{
	bpt.notify_on = false;
}

int bpt_gatt_init(void)
{
	int rc;

	ble_svc_gap_init();
	ble_svc_gatt_init();
	rc = ble_gatts_count_cfg(services);
	if (rc == 0) {
		rc = ble_gatts_add_svcs(services);
	}
	return rc;
}
