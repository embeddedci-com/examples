# ble-target-esp32

A BLE device under test with a known GATT database, for testing a BLE tester against a real
peripheral. It runs on the original ESP32, the ESP32-C3 and the ESP32-S3 (ESP-IDF with NimBLE), and
reports everything that happens on the link on its UART console, so a test can check the device's
side of each step.

- Advertises as `BPT-xxxxxx` (the last 3 bytes of its address), connectable, every 100 ms. The scan
  response carries the test service UUID.
- Just Works pairing with bonding; bonds are kept in flash.
- One connection at a time; advertising starts again after a disconnect.
- A marker GPIO pulses (100 us) on connect, disconnect, subscribe and every notification, to line
  BLE events up with a current trace or a logic analyzer capture.

## GATT database

Test service `efa50000-9a50-4f99-a09f-13e6a240255a`. Its characteristics are `efa5000N-9a50-4f99-a09f-13e6a240255a`:

| N | Name | Properties | Value |
|---|---|---|---|
| 1 | echo | read, write, write without response | Returns the last value written (up to 244 bytes) |
| 2 | counter | read, notify | u32 LE. While subscribed, it counts up and is notified every period (1 s by default) |
| 3 | indicate | indicate | u32 LE counter, sent once per `indicate` control command |
| 4 | control | write | Commands below |
| 5 | status | read | Link and test state, layout below |
| 6 | secret | read, encryption required | `benchpod-secret`. An unencrypted read fails with ATT error 0x0F |

Plus Battery (`180F`, level `2A19` = 87) and Device Information (`180A`: manufacturer `2A29`
`EmbeddedCI`, model `2A24` `ble-target-esp32`, firmware `2A26`).

### Control commands

The first byte is the command; numbers are little-endian.

| Byte | Command | Arguments |
|---|---|---|
| `01` | Notification period | u16 ms (at least 10) |
| `02` | Disconnect (the device ends the link, reason 0x13) | u16 delay ms |
| `03` | Ask for new connection parameters | u16 interval min, u16 interval max (1.25 ms units), u16 latency, u16 timeout (10 ms units) |
| `04` | Send one indication | none |
| `05` | Reset the counter | none |
| `06` | Pause advertising after the next disconnect | u16 ms |

### Status layout (24 bytes, little-endian)

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Layout version (1) |
| 1 | 2 | Connections since boot |
| 3 | 1 | HCI reason of the last disconnect (0 = none yet, `08` supervision timeout, `13` remote user, `16` local host) |
| 4 | 2 | Connection interval (1.25 ms units) |
| 6 | 2 | Peripheral latency |
| 8 | 2 | Supervision timeout (10 ms units) |
| 10 | 1 | Encrypted |
| 11 | 1 | Bonded |
| 12 | 2 | ATT MTU |
| 14 | 2 | Notification period (ms) |
| 16 | 4 | Counter |
| 20 | 2 | Echo writes since boot |
| 22 | 2 | Advertising pause armed (ms) |

## Console

UART0 at 115200 (the dev kit's USB port). At boot:

```
APP_OK ble-target-esp32 0.1.0 addr=24:0A:C4:12:34:56 type=0 name=BPT-123456
```

Then one `EVT` line per event, for example:

```
EVT ADVERTISING name=BPT-123456 interval_ms=100
EVT CONNECTED peer=F0:12:34:56:78:9A interval=24 latency=0 timeout=400 count=1
EVT SECURITY status=0 encrypted=1 bonded=1
EVT SUBSCRIBE handle=12 notify=1 indicate=0
EVT DISCONNECTED reason=0x08
```

The first link after a reset may show `PARAMS` and `MTU` lines too.

Commands (one per line): `status`, `adv on`, `adv off`, `disconnect`, `unpair` (forget all bonds),
`reboot`, `help`.

A test that drops the link without telling the device (a silent drop) should see
`DISCONNECTED reason=0x08` (supervision timeout) after the timeout. A normal disconnect from the
tester shows `0x13`.

## Build and flash

With ESP-IDF 6.1 (`. $IDF_PATH/export.sh`):

```bash
idf.py set-target esp32
```

```bash
idf.py build flash monitor
```

Use `esp32c3` or `esp32s3` for those chips. Settings (`idf.py menuconfig`, "BLE test target"):
the marker GPIO (default GPIO4; -1 turns it off), the pulse length, the advertising interval and the
default notification period.

The BenchPod can also flash the ESP32 over its UART ROM loader (`benchpod flash --target esp32`)
with the image from `build/`.

## Wiring to a BenchPod

| ESP32 dev kit | BenchPod |
|---|---|
| GND | GND |
| TX0 (GPIO1 on ESP32, GPIO21 on C3, GPIO43 on S3) | an LA channel as `uart_rx` |
| RX0 (GPIO3 on ESP32, GPIO20 on C3, GPIO44 on S3) | an LA channel as `uart_tx` |
| GPIO4 (marker) | an LA channel, for the timing marker |
| EN, GPIO0 (ESP32 and S3) or GPIO9 (C3) | `nreset` and `boot`, for flashing from the pod |

Power the dev kit from its USB port or from the pod's target rail (3.3 V), not both.
