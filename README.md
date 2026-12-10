# Tyt MD-9600 Multi-Interface Bridge (USB CDC / BLE / UART)

**English** | [Русский](README.ru.md)

| Supported Target | ESP32-S3 |
| ---------------- | -------- |

A firmware for the **ESP32-S3** that bridges several transparent serial
channels through a central message router (`msg_router`):

- a **USB CDC-ACM** device — the **Tyt MD-9600** DMR radio (`1FC9:0094`);
- a **Bluetooth Low Energy** link using the
  [Nordic UART Service (NUS)](https://developer.nordicsemi.com/nRF_Connect_SDK/doc/latest/nrf/libraries/bluetooth_services/services/nus.html),
  up to **9** simultaneous peers;
- a **UART Radio** — an AT device whose baud is **auto-detected** (9600 / 115200);
- a **UART Lora** — a fixed-baud serial link (default 9600).

By default every frame received on one interface is forwarded to **all the
others**; per-source routing rules can be set with a simple `switch` inside the
router (see [Routing](#routing)).

> The target is **ESP32-S3** specifically: it needs both a USB-OTG host port
> (to talk to the radio) **and** a BLE controller (the ESP32-S2 has no BLE).

## How it works

```
                 ┌──────────────────── ESP32-S3 ────────────────────┐
   USB CDC-ACM ─►│                  msg_router                      │◄─ BLE NUS ─► peers (≤9)
   Tyt MD-9600   │               (hub / switch task)                │   Nordic UART Service
   115200 8N1  ◄─┤                                                 │
                 │   default: each source → ALL other destinations  │
   UART Radio ─►│   (override per source in the `switch` in        │
   AT device     │    components/msg_router/src/msg_router.c)       │
   auto-baud   ◄─┤   probes 9600 then 115200 via an "AT" reply      │
                 │                                                 │
   UART Lora  ─►│                                                 │
   module        │                                                 │
   9600        ◄─┤   baud from menuconfig (default 9600)           │
                 └─────────────────────────────────────────────────┘
```

Four symmetric interfaces, each a source **and** a destination:

| Interface | Router id | Physical link |
|-----------|-----------|---------------|
| USB CDC   | `MSG_IF_USB_CDC`    | Tyt MD-9600 over USB CDC-ACM `1FC9:0094` @ 115200 8N1 |
| BLE NUS   | `MSG_IF_BLE`        | Nordic UART Service, up to 9 peers |
| UART Radio| `MSG_IF_UART_RADIO` | UART controller (default UART1), AT device, auto-baud 9600/115200 |
| UART Lora | `MSG_IF_UART_LORA`  | UART controller (default UART2), fixed baud (default 9600) |

| Direction | Behaviour |
|-----------|-----------|
| Any interface → all others | A frame received on any interface is, by default, delivered to **every** sink. Each sink skips its own originator: single-port interfaces (USB, UART Radio, UART Lora) don't echo back to the same wire; **BLE forwards to every peer *except* the sender** (the sender's `conn_handle` is carried as the frame origin and passed to `nordic_uart_send_except()`). |

The bridge is **binary-transparent** (no line buffering / CR-LF translation), so
it is suitable for the radio's CPS protocol as well as plain AT commands.

### Routing

Routing lives in a single place: the `switch` over the source id in
`route_message()` ([`components/msg_router/src/msg_router.c`](components/msg_router/src/msg_router.c)).
The default body of every case delivers the frame to all sinks, and each sink
self-excludes its originator (so the BLE sender never gets its own frame back —
see [No send-back to the BLE sender](#no-send-back-to-the-ble-sender)). To
restrict a source to a specific set of destinations, edit the matching case and
forward explicitly with `msg_router_send_to()`:

```c
static void route_message(const msg_origin_t *origin,
                          const uint8_t *data, size_t len)
{
    switch (origin->iface) {
    case MSG_IF_UART_LORA:
        // Lora -> BLE only
        msg_router_send_to(MSG_IF_BLE, origin, data, len);
        break;
    /* ...other cases keep the default hub behaviour... */
    }
}
```

#### No send-back to the BLE sender

Because BLE is multi-peer, a BLE-originated frame carries the sender's
`conn_handle` as its origin (`msg_origin_t.peer`). `main.c` submits it with
`msg_submit_from()`:

```c
msg_origin_t origin = { .iface = MSG_IF_BLE, .peer = item->conn_handle };
msg_submit_from(&origin, item->data, item->len);
```

and the BLE sink excludes that one peer:

```c
if (origin->iface == MSG_IF_BLE && origin->peer != MSG_PEER_NONE)
    nordic_uart_send_except(origin->peer, data, len);  // everyone except sender
else
    nordic_uart_send(data, len);                       // broadcast (e.g. radio reply)
```

So peer A's input reaches the radio, the UARTs, **and peers B/C/D — but not A**.
To fully isolate BLE clients from each other (no peer fan-out), drop the BLE
sink from the `MSG_IF_BLE` case (see the comment in `msg_router.c`).

### BLE service

Standard **Nordic UART Service**:

| Element | UUID |
|---------|------|
| Service        | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` |
| RX (peer → us, write)  | `6E400002-B5A3-F393-E0A9-E50E24DCCA9E` |
| TX (us → peer, notify) | `6E400003-B5A3-F393-E0A9-E50E24DCCA9E` |

Advertised device name: **`DMR-RADIO`** (set via *Component config → BLE Bridge* →
`CONFIG_BLE_DEVICE_NAME`).

## Hardware required

- 1 × **ESP32-S3** board with a USB-OTG port (e.g. ESP32-S3-DevKitC, USB host
  capable).
- 1 × **Tyt MD-9600** radio (presents itself as USB CDC-ACM `1FC9:0094`),
  connected by cable or via a USB-A breakout.
- (optional) an AT-commands serial **radio** module on a UART.
- (optional) a **Lora** module on a UART.

### USB CDC (radio) wiring

Connect the USB signals from the ESP32-S3 OTG port to the radio:

| ESP32-S3 (USB-OTG) | Radio USB |
|--------------------|-----------|
| D+  (GPIO20)       | D+        |
| D-  (GPIO19)       | D-        |
| GND                | GND       |
| +5V (VBUS)         | +5V       |

> Provide adequate power. The radio must be powered and switched on (or in
> programming mode) for its CDC interface to enumerate.

### UART Radio (AT, auto-baud) wiring

| ESP32-S3 pin (default) | AT radio module |
|------------------------|-----------------|
| `CONFIG_UART_RADIO_TX_GPIO` (GPIO17) →  | RX  |
| `CONFIG_UART_RADIO_RX_GPIO` (GPIO18) ←  | TX  |
| GND                                      | GND |

The driver sends `AT` and listens for an `OK` reply, trying 9600 first and then
115200, for up to `CONFIG_UART_RADIO_PROBE_ATTEMPTS` rounds — so a radio
connected a few seconds after boot is still detected. After that the bridge
gives up and stays disabled (reboot to retry). Cross connect TX↔RX and share a
common ground.

### UART Lora wiring

| ESP32-S3 pin (default) | Lora module |
|------------------------|-------------|
| `CONFIG_UART_LORA_TX_GPIO` (GPIO21) →  | RX  |
| `CONFIG_UART_LORA_RX_GPIO` (GPIO47) ←  | TX  |
| GND                                      | GND |

> Adjust every GPIO and the UART peripheral number to your board in
> `menuconfig` (see [Configuration](#configuration)). The two UART peripherals
> must be different (defaults: UART1 for Radio, UART2 for Lora).

## Configuration

BLE multi-connection limits live in [`sdkconfig.defaults`](sdkconfig.defaults)
and are baked into [`sdkconfig`](sdkconfig):

| Option | Value | Meaning |
|--------|-------|---------|
| `CONFIG_BT_NIMBLE_MAX_CONNECTIONS` | `9` | Max simultaneous BLE peers (ESP32-S3 hard ceiling) |
| `CONFIG_BT_CTRL_BLE_MAX_ACT` | `10` | Controller BLE activities = 9 connections + 1 advertising instance |
| `CONFIG_BT_NIMBLE_ROLE_CENTRAL` | *off* | Peripheral-only: a scan would steal one of the 10 activity slots |
| `CONFIG_BT_NIMBLE_MAX_BONDS` | `10` | Bonding slots |
| `CONFIG_BT_NIMBLE_MAX_CCCDS` | `16` | Persisted CCC descriptors (one per subscribed peer) |
| `CONFIG_BT_NIMBLE_GATT_MAX_PROCS` | `16` | Concurrent GATT procedures |
| `CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT` | `64` | NimBLE mbuf pool (atomic multi-chunk notify allocates a whole frame at once) |
| `CONFIG_NORDIC_UART_RX_BUFFER_SIZE` | `8192` | BLE → ring buffer size (bytes), shared by all peers |

UART interface pins/rates and the router buffer (*Component config → UART
Bridge* / *Message Router*):

| Option | Default | Meaning |
|--------|---------|---------|
| `CONFIG_UART_RADIO_NUM`         | `1` (UART1) | UART peripheral for the AT radio |
| `CONFIG_UART_RADIO_TX_GPIO`     | `17`        | TX → AT radio RX |
| `CONFIG_UART_RADIO_RX_GPIO`     | `18`        | RX ← AT radio TX |
| `CONFIG_UART_RADIO_BUF_SIZE`    | `512`       | Radio UART scratch buffer |
| `CONFIG_UART_RADIO_STARTUP_DELAY_MS` | `5000` | Delay before auto-baud starts (ms) |
| `CONFIG_UART_RADIO_PROBE_ATTEMPTS`   | `3`    | Auto-baud rounds, then it gives up |
| `CONFIG_UART_LORA_NUM`          | `2` (UART2) | UART peripheral for Lora (must differ from Radio) |
| `CONFIG_UART_LORA_TX_GPIO`      | `21`        | TX → Lora RX |
| `CONFIG_UART_LORA_RX_GPIO`      | `47`        | RX ← Lora TX |
| `CONFIG_UART_LORA_BAUDRATE`     | `9600`      | Fixed Lora baud rate |
| `CONFIG_UART_LORA_BUF_SIZE`     | `512`       | Lora UART scratch buffer |
| `CONFIG_MSG_ROUTER_BUF_SIZE`         | `12288`     | Central routing ring buffer (bytes) |
| `CONFIG_MSG_ROUTER_SINK_QUEUE_SIZE`  | `8192`      | Per-sink delivery ring buffer (bytes); drops newest on overflow |
| `CONFIG_MSG_ROUTER_SINK_TASK_STACK`  | `3072`      | Stack for each sink's dedicated delivery task |
| `CONFIG_MSG_ROUTER_STATS_PERIOD_MS` | `30000`     | Drop-counters log period (ms); `0` = off |

USB CDC parameters are set under *Component config → USB CDC* (`idf.py
menuconfig`): radio VID/PID (default `0x1FC9:0x0094`), line-coding baud rate
(default **115200 8N1**, DTR asserted, RTS deasserted) and the TX timeout. The
pinned values also live in [`sdkconfig.defaults`](sdkconfig.defaults).

To change any of the above, edit `sdkconfig.defaults` (or run `idf.py menuconfig`
→ *Component config* → *Bluetooth* / *USB CDC* / *UART Bridge* / *Message
Router*) and rebuild.

## Components

The firmware is split into three local components under
[`components/`](components):

| Component | Role |
|-----------|------|
| [`nordic_uart_multi`](components/nordic_uart_multi) | Multi-connection BLE Nordic UART Service peripheral (driver, router-free) |
| [`ble_bridge`](components/ble_bridge)                  | BLE<->router glue: starts NUS + BLE sink + `ble2rt` task (NUS RX -> router) |
| [`msg_router`](components/msg_router)              | Central routing queue + `msg_routing` task + per-sink async queues + per-source `switch` |
| [`usb_cdc`](components/usb_cdc)                    | USB CDC-ACM (Tyt MD-9600 radio): open/line-coding/auto-reconnect + TX sink |
| [`uart_bridge`](components/uart_bridge)            | UART Radio (auto-baud) + UART Lora (fixed baud) |

### `msg_router`

Asynchronous per-sink delivery (one private queue **and** one dedicated task
per sink):

1. Producers push frames into a single central ring buffer (`msg_submit()` /
   `msg_submit_from()`).
2. The `msg_routing` task drains that buffer and, for each frame, enqueues a
   copy into the **private queue** of every registered sink — non-blocking and
   **drop-on-full**. The routing policy is the `switch` over the source id in
   `route_message()` (see [Routing](#routing)).
3. Each sink owns a dedicated delivery task that drains its own queue and calls
   the real delivery function, which may block freely (USB tx, BLE notify,
   UART write) — only that one sink is affected; the router and every other
   sink keep running. An overflowing sink drops only its own newest frames.

Registering a sink with `msg_router_register_sink()` both creates its private
queue and spawns its delivery task, so all sinks must be registered **before**
`msg_router_start()`.

```c
#include "msg_router.h"

#define MSG_PEER_NONE 0xFFFFu

typedef enum {
    MSG_IF_USB_CDC, MSG_IF_BLE, MSG_IF_UART_RADIO, MSG_IF_UART_LORA, MSG_IF_COUNT,
} msg_iface_t;

typedef struct {
    msg_iface_t iface;   /* source interface                       */
    uint16_t    peer;    /* source peer (BLE conn_handle) or MSG_PEER_NONE */
} msg_origin_t;

typedef void (*msg_sink_fn_t)(const msg_origin_t *origin, const uint8_t *data, size_t len);

esp_err_t msg_router_init(void);
esp_err_t msg_router_register_sink(msg_iface_t dest, msg_sink_fn_t fn); /* plug an interface in */
esp_err_t msg_submit      (msg_iface_t src, const uint8_t *data, size_t len);          /* single-port source */
esp_err_t msg_submit_from (const msg_origin_t *origin, const uint8_t *data, size_t len); /* BLE (carries sender) */
esp_err_t msg_router_start(void);                                                     /* spawn the task */
void      msg_router_send_to(msg_iface_t dest, const msg_origin_t *origin,            /* explicit forward */
                             const uint8_t *data, size_t len);
```

### `uart_bridge`

Wraps the two UART links. Each one installs the UART driver, registers its sink
with the router, and runs an RX task that forwards received bytes into the
router.

- **UART Radio** (`uart_radio_init()`): after `CONFIG_UART_RADIO_STARTUP_DELAY_MS`
  (default 5 s) the auto-baud task probes 9600/115200 with an `AT`→`OK` handshake,
  then sends `AT+SYNCOVER` and expects `OK`; only then is the baud published and
  the RX task started (the bridge goes live). Before that, outbound frames to
  Radio are dropped (`b->baud` == 0). After `CONFIG_UART_RADIO_PROBE_ATTEMPTS`
  failed rounds the task gives up -- if the radio hasn't answered by then, its
  bridge stays disabled.
- **UART Lora** (`uart_lora_init()`): fixed baud from config, RX task always on.

### `nordic_uart_multi`

The BLE side: a multi-connection NUS peripheral exposing a small C API.

```c
#include "nordic_uart_multi.h"

/* Lifecycle */
esp_err_t nordic_uart_start(const char *device_name);   /* NULL name -> "Nordic UART" */
esp_err_t nordic_uart_stop(void);

/* Sending (router -> BLE). Binary-safe, chunked per peer's ATT MTU. */
esp_err_t nordic_uart_send        (const uint8_t *data, size_t len);            /* all peers         */
esp_err_t nordic_uart_send_to     (uint16_t conn_handle, const uint8_t *d, size_t len); /* one peer  */
esp_err_t nordic_uart_send_except (uint16_t conn_handle, const uint8_t *d, size_t len); /* all but 1 */

/* Convenience NUL-terminated-string variants of the above */
esp_err_t nordic_uart_send_str        (const char *str);
esp_err_t nordic_uart_send_str_to     (uint16_t conn_handle, const char *str);
esp_err_t nordic_uart_send_str_except (uint16_t conn_handle, const char *str);

/* Status */
uint8_t   nordic_uart_client_count(void);       /* connected peers   */
uint8_t   nordic_uart_subscribed_count(void);   /* peers with TX notify on */

/* Incoming data (BLE -> router). One frame per peer write, tagged with source. */
extern RingbufHandle_t nordic_uart_rx_buf_handle;

typedef struct {
    uint16_t conn_handle;   /* which peer sent this        */
    uint16_t len;           /* number of valid bytes       */
    uint8_t  data[];        /* raw payload                 */
} nordic_uart_rx_item_t;
```

`main.c` drains that buffer and calls `msg_submit(MSG_IF_BLE, ...)`.

### `dongle_diag` -- analytics, readable debug, console, status LED

A passive observer (the bridge stays binary-transparent). Everything is on the
board's **COM** connector (UART0, 115200 8N1), log and console share the port.
Operator-facing text is in Russian (see `README.ru.md` for a full example).

- **Summary** every `CONFIG_DIAG_SUMMARY_PERIOD_S` s (default 60) and on `stat`:
  uptime, reset reason, heap/PSRAM, USB link state (connects, failed
  enumerations with the failing stage, port power cycles, bytes/frames, TX
  errors), BLE peers (address, time connected, MTU, subscribed, bytes), drops.
- **Console**: `stat`, `usb`, `ble`, `events [N]` (journal, up to 500 entries in
  PSRAM), `trace on|off` (one line per frame), `log <level> [tag]`, `reset`,
  `reboot`, `version`.
- Per-frame INFO lines (`ble_sink`, `notify OK`, `RX write`, NimBLE
  `GATT procedure initiated: notify`) moved to DEBUG.
- **LED** (WS2812, `CONFIG_DIAG_LED_GPIO`, default 48): green = radio, blue =
  radio + BLE clients, orange fast blink = radio on the bus but not answering
  (recovering), cyan blink = clients but no radio, red blip = nothing, white
  flash = traffic.

### USB recovery (`CONFIG_USB_CDC_RECOVER`)

The ESP-IDF USB host enumerates a device once. If the radio does not answer
(`ENUM: [0:0] CHECK_SHORT_DEV_DESC FAILED`) the port stays dead until re-plug.
The bridge now power-cycles the root port (`usb_host_lib_set_root_port_power`)
with a backoff of 2 s doubling up to 30 s. Failures are counted from the USB
host log by `dongle_diag`; nothing happens while nothing is plugged in.

### Optional UART links, ESP32-S3-N16R8 example

UART Radio and UART Lora can now be switched off (`CONFIG_UART_RADIO_ENABLE`,
`CONFIG_UART_LORA_ENABLE`); both default to on, as before.

Tested on an S3-N16R8 board (16 MB flash, 8 MB octal PSRAM) with these extra
defaults: `CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`,
`CONFIG_PARTITION_TABLE_SINGLE_APP_LARGE=y`, `CONFIG_SPIRAM=y`,
`CONFIG_SPIRAM_MODE_OCT=y`, `CONFIG_SPIRAM_USE_MALLOC=y`,
`CONFIG_ESP_CONSOLE_SECONDARY_NONE=y` (the PHY belongs to the USB host),
`CONFIG_DIAG_EVENT_COUNT=500`.

`log debug <tag>` needs `CONFIG_LOG_MAXIMUM_LEVEL_DEBUG=y` in the build (set in
`sdkconfig.defaults`; the default level stays INFO). Without PSRAM keep
`CONFIG_DIAG_EVENT_COUNT` small (default 100 x 192 bytes).

## Build and flash

Requires **ESP-IDF v5.x** (developed against v5.5.4).

```bash
idf.py set-target esp32s3
idf.py -p PORT flash monitor
```

Replace `PORT` with your serial port (e.g. `/dev/ttyUSB0`). Exit the monitor
with `Ctrl-]`.

## Expected output

After flashing, connect the radio / UART devices and pair a BLE client to
`DMR-RADIO`. Typical log:

```
I (xxx) MSG_ROUTER: Initialized (buffer 8192 bytes)
I (xxx) USB_CDC: Installing USB Host
I (xxx) USB_CDC: Installing CDC-ACM driver
I (xxx) UART_RADIO: Driver installed (UART1 TX=GPIO17 RX=GPIO18), auto-baud in 5000 ms...
I (xxx) UART_LORA:  Driver installed (UART2 TX=GPIO21 RX=GPIO47 @9600 bps)
I (xxx) NORDIC_UART: Started (max 9 connections)
I (xxx) MSG_ROUTER: Routing task started
I (xxx) USB_CDC: Opening CDC ACM device 0x1FC9:0x0094...
I (xxx) USB_CDC: Line Get: Rate: 115200, Stop bits: 1, Parity: 0, Databits: 8
I (xxx) USB_CDC: Connected CDC ACM device 0x1FC9:0x0094
I (xxx) NORDIC_UART: Connected handle=0  total=1/4
I (xxx) NORDIC_UART: Subscribe handle=0 notify=1
I (xxx) UART_RADIO: Startup delay 5000 ms before probing
I (xxx) UART_RADIO: AT OK at 115200 bps, sending init
I (xxx) UART_RADIO: Initialized @ 115200 bps, bridge active
I (xxx) UART_RADIO: RX task started (115200 bps)
I (xxx) USB_CDC: radio -> 5 byte(s)
I (xxx) BLE_BRIDGE: peer=0 -> 9 byte(s)
```

## Notes / limitations

- **Hub model:** by default every received frame is forwarded to all other
  interfaces. To make a source deliver only to specific destinations, edit the
  `switch` in [`msg_router.c`](components/msg_router/src/msg_router.c) (see
  [Routing](#routing)).
- **UART Radio auto-baud:** after `CONFIG_UART_RADIO_STARTUP_DELAY_MS` the task
  sends `AT` (to detect 9600/115200) then `AT+SYNCOVER` (init); the bridge is
  activated only after `OK` to both. Until then, outbound frames to Radio are
  dropped. After `CONFIG_UART_RADIO_PROBE_ATTEMPTS` failed attempts the task
  gives up (radio not connected / not responding) -- there is no on-the-fly
  baud re-detection.
- Up to **9** BLE peers -- that is the ESP32-S3 ceiling, not a project choice:
  Kconfig caps `CONFIG_BT_NIMBLE_MAX_CONNECTIONS` at `1..9` on ESP32/C3/S3, and
  the controller activity pool `CONFIG_BT_CTRL_BLE_MAX_ACT` (hard limit 10) is
  shared by *connections + advertising + scanning*, so 9 peers + 1 advertising
  instance = 10. **10 clients is not possible on ESP32-S3** (it would need 11
  activities). For more peers use a SoC with the NimBLE controller
  (ESP32-C6/C5/H2/P4, up to 70) or a second bridge. Keep scanning unused, and
  raise the connection interval as the peer count grows.
- The USB radio must stay powered; on sudden USB disconnect the firmware reopens
  the CDC device automatically.
- **Frame drops are observable:** drop counters (central buffer per source +
  per-sink queues per destination) are logged every `CONFIG_MSG_ROUTER_STATS_PERIOD_MS`
  (default 30 s), only when changed; on demand via `msg_router_log_stats()`.
- **USB errors don't reboot the bridge:** line-coding / `cdc_acm_host_close`
  failures during radio connect/disconnect are logged and trigger an open retry
  instead of an abort.

## SAST Tools

[PVS-Studio](https://pvs-studio.com/pvs-studio/?utm_source=website&utm_medium=github&utm_campaign=open_source) - static code analyzer for Enterprise (C, C++, C#, Go, and Java) and Web (JS and TS) development.
