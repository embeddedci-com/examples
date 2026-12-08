/*
 * BLE test target: shared state between the GAP side (main.c) and the GATT server (gatt.c).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define BPT_FW_VERSION "0.1.0"

#define ARG_UNUSED(x) ((void)(x))

/* Control characteristic commands (first byte of a write). */
enum bpt_cmd {
	BPT_CMD_NOTIFY_PERIOD = 0x01, /* u16 ms */
	BPT_CMD_DISCONNECT = 0x02,    /* u16 delay ms */
	BPT_CMD_CONN_PARAMS = 0x03,   /* u16 interval min, max (1.25 ms), u16 latency, u16 timeout (10 ms) */
	BPT_CMD_INDICATE = 0x04,      /* sends one indication with the counter */
	BPT_CMD_RESET_COUNTER = 0x05,
	BPT_CMD_ADV_PAUSE = 0x06,     /* u16 ms: after the next disconnect, wait this long before advertising */
};

struct bpt_state {
	uint16_t conn_handle; /* BLE_HS_CONN_HANDLE_NONE when idle */
	uint16_t connections;
	uint8_t last_reason; /* HCI reason of the last disconnect, 0 = none yet */
	uint16_t interval, latency, timeout;
	bool encrypted, bonded;
	uint16_t mtu;
	uint16_t notify_period_ms;
	bool notify_on;
	uint32_t counter;
	uint16_t echo_writes;
	uint16_t adv_pause_ms;
};

extern struct bpt_state bpt;

/* gatt.c */
int bpt_gatt_init(void);
void bpt_gatt_reset_link(void);
void bpt_notify_counter(void);
int bpt_indicate_counter(void);
extern uint16_t bpt_counter_handle, bpt_indicate_handle;

/* main.c */
void bpt_marker(void);
void bpt_event(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void bpt_control(const uint8_t *data, uint16_t len);
