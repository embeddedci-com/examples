/*
 * BLE test target for ESP32, ESP32-C3 and ESP32-S3 (ESP-IDF, NimBLE).
 *
 * A connectable peripheral with a known GATT database, for testing a BLE tester against a real
 * device: it advertises as "BPT-xxxxxx" (the last 3 address bytes), reports every link event on the
 * UART console as an "EVT ..." line, and pulses a marker GPIO on each event.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"
#include "services/gap/ble_svc_gap.h"

#include "target.h"

void ble_store_config_init(void);

struct bpt_state bpt = {
	.conn_handle = BLE_HS_CONN_HANDLE_NONE,
	.notify_period_ms = CONFIG_BPT_NOTIFY_PERIOD_MS,
	.mtu = 23,
};

static uint8_t own_addr_type;
static bool adv_enabled = true;
static char dev_name[16];
static esp_timer_handle_t notify_timer, disconnect_timer, adv_timer;

static void advertise(void);

/* -- output ----------------------------------------------------------------------------------- */

void bpt_event(const char *fmt, ...)
{
	char line[160];
	va_list ap;
	int n = snprintf(line, sizeof(line), "EVT ");

	va_start(ap, fmt);
	n += vsnprintf(line + n, sizeof(line) - n, fmt, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 2) {
		n = sizeof(line) - 2;
	}
	line[n++] = '\n';
	line[n] = '\0';
	fputs(line, stdout);
	fflush(stdout);
}

void bpt_marker(void)
{
#if CONFIG_BPT_MARKER_GPIO >= 0
	gpio_set_level(CONFIG_BPT_MARKER_GPIO, 1);
	esp_rom_delay_us(CONFIG_BPT_MARKER_PULSE_US);
	gpio_set_level(CONFIG_BPT_MARKER_GPIO, 0);
#endif
}

/* -- link state ------------------------------------------------------------------------------- */

static void read_link(uint16_t conn)
{
	struct ble_gap_conn_desc d;

	if (ble_gap_conn_find(conn, &d) != 0) {
		return;
	}
	bpt.interval = d.conn_itvl;
	bpt.latency = d.conn_latency;
	bpt.timeout = d.supervision_timeout;
	bpt.encrypted = d.sec_state.encrypted;
	bpt.bonded = d.sec_state.bonded;
}

static void addr_str(const ble_addr_t *a, char *out)
{
	sprintf(out, "%02X:%02X:%02X:%02X:%02X:%02X", a->val[5], a->val[4], a->val[3], a->val[2],
		a->val[1], a->val[0]);
}

static uint8_t hci_reason(int reason)
{
	/* NimBLE reports controller reasons as BLE_HS_ERR_HCI_BASE + the HCI code. */
	if (reason >= BLE_HS_ERR_HCI_BASE && reason < BLE_HS_ERR_HCI_BASE + 0x100) {
		return (uint8_t)(reason - BLE_HS_ERR_HCI_BASE);
	}
	return 0xFF;
}

static void notify_timer_start(void)
{
	esp_timer_stop(notify_timer);
	if (bpt.notify_on) {
		esp_timer_start_periodic(notify_timer, (uint64_t)bpt.notify_period_ms * 1000U);
	}
}

/* -- control characteristic ------------------------------------------------------------------- */

static uint16_t rd16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (p[1] << 8));
}

void bpt_control(const uint8_t *d, uint16_t len)
{
	switch (d[0]) {
	case BPT_CMD_NOTIFY_PERIOD:
		if (len >= 3 && rd16(&d[1]) >= 10) {
			bpt.notify_period_ms = rd16(&d[1]);
			notify_timer_start();
			bpt_event("NOTIFY_PERIOD ms=%u", bpt.notify_period_ms);
		}
		break;
	case BPT_CMD_DISCONNECT: {
		uint16_t ms = len >= 3 ? rd16(&d[1]) : 0;

		esp_timer_stop(disconnect_timer);
		esp_timer_start_once(disconnect_timer, (uint64_t)(ms ? ms : 1) * 1000U);
		bpt_event("DISCONNECT_REQ delay_ms=%u", ms);
		break;
	}
	case BPT_CMD_CONN_PARAMS:
		if (len >= 9 && bpt.conn_handle != BLE_HS_CONN_HANDLE_NONE) {
			struct ble_gap_upd_params p = {
				.itvl_min = rd16(&d[1]),
				.itvl_max = rd16(&d[3]),
				.latency = rd16(&d[5]),
				.supervision_timeout = rd16(&d[7]),
			};
			int rc = ble_gap_update_params(bpt.conn_handle, &p);

			bpt_event("PARAMS_REQ min=%u max=%u latency=%u timeout=%u rc=%d", p.itvl_min,
				  p.itvl_max, p.latency, p.supervision_timeout, rc);
		}
		break;
	case BPT_CMD_INDICATE:
		bpt_event("INDICATE_REQ rc=%d", bpt_indicate_counter());
		break;
	case BPT_CMD_RESET_COUNTER:
		bpt.counter = 0;
		bpt_event("COUNTER_RESET");
		break;
	case BPT_CMD_ADV_PAUSE:
		if (len >= 3) {
			bpt.adv_pause_ms = rd16(&d[1]);
			bpt_event("ADV_PAUSE ms=%u", bpt.adv_pause_ms);
		}
		break;
	default:
		bpt_event("CONTROL_UNKNOWN cmd=0x%02X", d[0]);
		break;
	}
}

static void notify_cb(void *arg)
{
	ARG_UNUSED(arg);
	bpt_notify_counter();
}

static void disconnect_cb(void *arg)
{
	ARG_UNUSED(arg);
	if (bpt.conn_handle != BLE_HS_CONN_HANDLE_NONE) {
		ble_gap_terminate(bpt.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
	}
}

static void adv_cb(void *arg)
{
	ARG_UNUSED(arg);
	advertise();
}

/* -- GAP -------------------------------------------------------------------------------------- */

static int gap_event(struct ble_gap_event *ev, void *arg)
{
	char a[18];

	ARG_UNUSED(arg);
	switch (ev->type) {
	case BLE_GAP_EVENT_CONNECT:
		if (ev->connect.status != 0) {
			bpt_event("CONNECT_FAILED status=%d", ev->connect.status);
			advertise();
			return 0;
		}
		bpt.conn_handle = ev->connect.conn_handle;
		bpt.connections++;
		bpt.mtu = 23;
		read_link(bpt.conn_handle);
		{
			struct ble_gap_conn_desc d;

			ble_gap_conn_find(bpt.conn_handle, &d);
			addr_str(&d.peer_id_addr, a);
		}
		bpt_marker();
		bpt_event("CONNECTED peer=%s interval=%u latency=%u timeout=%u count=%u", a, bpt.interval,
			  bpt.latency, bpt.timeout, bpt.connections);
		return 0;

	case BLE_GAP_EVENT_DISCONNECT:
		bpt_marker();
		bpt.last_reason = hci_reason(ev->disconnect.reason);
		bpt.conn_handle = BLE_HS_CONN_HANDLE_NONE;
		bpt.encrypted = false;
		bpt_gatt_reset_link();
		esp_timer_stop(notify_timer);
		esp_timer_stop(disconnect_timer);
		bpt_event("DISCONNECTED reason=0x%02X", bpt.last_reason);
		if (bpt.adv_pause_ms) {
			esp_timer_start_once(adv_timer, (uint64_t)bpt.adv_pause_ms * 1000U);
			bpt.adv_pause_ms = 0;
		} else {
			advertise();
		}
		return 0;

	case BLE_GAP_EVENT_CONN_UPDATE:
		read_link(ev->conn_update.conn_handle);
		bpt_event("PARAMS interval=%u latency=%u timeout=%u status=%d", bpt.interval, bpt.latency,
			  bpt.timeout, ev->conn_update.status);
		return 0;

	case BLE_GAP_EVENT_CONN_UPDATE_REQ:
		/* Accept what the central asks for. */
		return 0;

	case BLE_GAP_EVENT_ENC_CHANGE:
		read_link(ev->enc_change.conn_handle);
		bpt_event("SECURITY status=%d encrypted=%u bonded=%u", ev->enc_change.status,
			  bpt.encrypted, bpt.bonded);
		return 0;

	case BLE_GAP_EVENT_REPEAT_PAIRING: {
		/* The central lost its bond (for example after an unpair): forget ours and pair again. */
		struct ble_gap_conn_desc d;

		if (ble_gap_conn_find(ev->repeat_pairing.conn_handle, &d) == 0) {
			ble_store_util_delete_peer(&d.peer_id_addr);
		}
		bpt_event("REPEAT_PAIRING");
		return BLE_GAP_REPEAT_PAIRING_RETRY;
	}

	case BLE_GAP_EVENT_SUBSCRIBE:
		if (ev->subscribe.attr_handle == bpt_counter_handle) {
			bpt.notify_on = ev->subscribe.cur_notify;
			notify_timer_start();
		}
		bpt_marker();
		bpt_event("SUBSCRIBE handle=%u notify=%u indicate=%u", ev->subscribe.attr_handle,
			  ev->subscribe.cur_notify, ev->subscribe.cur_indicate);
		return 0;

	case BLE_GAP_EVENT_NOTIFY_TX:
		if (ev->notify_tx.indication && ev->notify_tx.status == BLE_HS_EDONE) {
			bpt_event("INDICATE_ACK");
		}
		return 0;

	case BLE_GAP_EVENT_MTU:
		bpt.mtu = ev->mtu.value;
		bpt_event("MTU value=%u", bpt.mtu);
		return 0;

	case BLE_GAP_EVENT_ADV_COMPLETE:
		advertise();
		return 0;

	default:
		return 0;
	}
}

static void advertise(void)
{
	struct ble_hs_adv_fields f = {0};
	struct ble_hs_adv_fields rsp = {0};
	struct ble_gap_adv_params p = {0};
	static const ble_uuid128_t svc = BLE_UUID128_INIT(0x5a, 0x25, 0x40, 0xa2, 0xe6, 0x13, 0x9f,
							  0xa0, 0x99, 0x4f, 0x50, 0x9a, 0x00, 0x00,
							  0xa5, 0xef);
	int rc;

	if (!adv_enabled || bpt.conn_handle != BLE_HS_CONN_HANDLE_NONE || ble_gap_adv_active()) {
		return;
	}

	/* Advertising data: flags + complete name. Scan response: the test service UUID. */
	f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
	f.name = (const uint8_t *)dev_name;
	f.name_len = strlen(dev_name);
	f.name_is_complete = 1;
	rc = ble_gap_adv_set_fields(&f);
	if (rc == 0) {
		rsp.uuids128 = &svc;
		rsp.num_uuids128 = 1;
		rsp.uuids128_is_complete = 1;
		rc = ble_gap_adv_rsp_set_fields(&rsp);
	}
	if (rc != 0) {
		bpt_event("ADV_ERROR rc=%d", rc);
		return;
	}

	p.conn_mode = BLE_GAP_CONN_MODE_UND;
	p.disc_mode = BLE_GAP_DISC_MODE_GEN;
	p.itvl_min = BLE_GAP_ADV_ITVL_MS(CONFIG_BPT_ADV_INTERVAL_MS);
	p.itvl_max = p.itvl_min;
	rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
	if (rc == 0) {
		bpt_event("ADVERTISING name=%s interval_ms=%d", dev_name, CONFIG_BPT_ADV_INTERVAL_MS);
	} else {
		bpt_event("ADV_ERROR rc=%d", rc);
	}
}

static void on_sync(void)
{
	uint8_t addr[6];
	char a[18];

	ble_hs_util_ensure_addr(0);
	ble_hs_id_infer_auto(0, &own_addr_type);
	ble_hs_id_copy_addr(own_addr_type, addr, NULL);
	snprintf(dev_name, sizeof(dev_name), "BPT-%02X%02X%02X", addr[2], addr[1], addr[0]);
	ble_svc_gap_device_name_set(dev_name);
	sprintf(a, "%02X:%02X:%02X:%02X:%02X:%02X", addr[5], addr[4], addr[3], addr[2], addr[1],
		addr[0]);
	/* Same marker as the other examples, so a CI step can wait for it. */
	printf("APP_OK ble-target-esp32 %s addr=%s type=%u name=%s\n", BPT_FW_VERSION, a, own_addr_type,
	       dev_name);
	advertise();
}

static void on_reset(int reason)
{
	bpt_event("HOST_RESET reason=%d", reason);
}

static void host_task(void *param)
{
	ARG_UNUSED(param);
	nimble_port_run();
	nimble_port_freertos_deinit();
}

/* -- console ---------------------------------------------------------------------------------- */

static void status_line(void)
{
	printf("STATUS connected=%u connections=%u last_reason=0x%02X interval=%u latency=%u "
	       "timeout=%u encrypted=%u bonded=%u mtu=%u notify=%u period_ms=%u counter=%lu "
	       "echo_writes=%u adv=%u\n",
	       bpt.conn_handle != BLE_HS_CONN_HANDLE_NONE, bpt.connections, bpt.last_reason,
	       bpt.interval, bpt.latency, bpt.timeout, bpt.encrypted, bpt.bonded, bpt.mtu,
	       bpt.notify_on, bpt.notify_period_ms, (unsigned long)bpt.counter, bpt.echo_writes,
	       adv_enabled);
}

static void console_cmd(char *line)
{
	if (strcmp(line, "status") == 0) {
		status_line();
	} else if (strcmp(line, "adv on") == 0) {
		adv_enabled = true;
		advertise();
		printf("OK\n");
	} else if (strcmp(line, "adv off") == 0) {
		adv_enabled = false;
		ble_gap_adv_stop();
		printf("OK\n");
	} else if (strcmp(line, "disconnect") == 0) {
		disconnect_cb(NULL);
		printf("OK\n");
	} else if (strcmp(line, "unpair") == 0) {
		printf(ble_store_clear() == 0 ? "OK\n" : "ERR\n");
	} else if (strcmp(line, "reboot") == 0) {
		printf("OK\n");
		fflush(stdout);
		esp_restart();
	} else if (strcmp(line, "help") == 0) {
		printf("commands: status, adv on, adv off, disconnect, unpair, reboot\n");
	} else if (line[0] != '\0') {
		printf("ERR unknown command\n");
	}
	fflush(stdout);
}

static void console_task(void *param)
{
	char line[64];
	size_t n = 0;
	uint8_t c;

	ARG_UNUSED(param);
	for (;;) {
		if (uart_read_bytes(CONFIG_ESP_CONSOLE_UART_NUM, &c, 1, portMAX_DELAY) != 1) {
			continue;
		}
		if (c == '\r' || c == '\n') {
			line[n] = '\0';
			console_cmd(line);
			n = 0;
		} else if (n < sizeof(line) - 1) {
			line[n++] = (char)c;
		}
	}
}

/* -- start ------------------------------------------------------------------------------------ */

void app_main(void)
{
	esp_err_t err = nvs_flash_init();

	if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_ERROR_CHECK(nvs_flash_erase());
		err = nvs_flash_init();
	}
	ESP_ERROR_CHECK(err);

#if CONFIG_BPT_MARKER_GPIO >= 0
	gpio_reset_pin(CONFIG_BPT_MARKER_GPIO);
	gpio_set_direction(CONFIG_BPT_MARKER_GPIO, GPIO_MODE_OUTPUT);
	gpio_set_level(CONFIG_BPT_MARKER_GPIO, 0);
#endif

	ESP_ERROR_CHECK(uart_driver_install(CONFIG_ESP_CONSOLE_UART_NUM, 256, 0, 0, NULL, 0));

	const esp_timer_create_args_t nt = {.callback = notify_cb, .name = "notify"};
	const esp_timer_create_args_t dt = {.callback = disconnect_cb, .name = "disc"};
	const esp_timer_create_args_t at = {.callback = adv_cb, .name = "adv"};

	ESP_ERROR_CHECK(esp_timer_create(&nt, &notify_timer));
	ESP_ERROR_CHECK(esp_timer_create(&dt, &disconnect_timer));
	ESP_ERROR_CHECK(esp_timer_create(&at, &adv_timer));

	ESP_ERROR_CHECK(nimble_port_init());
	ble_hs_cfg.sync_cb = on_sync;
	ble_hs_cfg.reset_cb = on_reset;
	ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
	ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO; /* Just Works */
	ble_hs_cfg.sm_bonding = 1;
	ble_hs_cfg.sm_mitm = 0;
	ble_hs_cfg.sm_sc = 1;
	ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
	ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
	ESP_ERROR_CHECK(bpt_gatt_init());
	ble_store_config_init();

	xTaskCreate(console_task, "console", 3072, NULL, 5, NULL);
	nimble_port_freertos_init(host_task);
}
