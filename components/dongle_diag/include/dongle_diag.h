/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * dongle_diag -- analytics, readable debug, console and status LED.
 *
 * Passive observer: the data path (msg_router and the interface components)
 * only calls the cheap diag_on_*() hooks below. Nothing here touches the bytes
 * being bridged -- the bridge stays binary-transparent (AGENT.md invariant 6).
 *
 * What it gives the operator (UART0 console, 115200):
 *   - a summary block every CONFIG_DIAG_SUMMARY_PERIOD_S seconds;
 *   - commands: stat, usb, ble, events, trace, log, reset, reboot, version;
 *   - an event journal (last CONFIG_DIAG_EVENT_COUNT events, kept in PSRAM);
 *   - the board's RGB LED showing the bridge state at a glance.
 *
 * Interface ids are plain ints that mirror msg_iface_t (USB=0, BLE=1,
 * UART Radio=2, UART Lora=3): this component must not depend on msg_router,
 * because msg_router calls into it.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DIAG_IF_COUNT 4          /* == MSG_IF_COUNT */
#define DIAG_PEER_NONE 0xFFFFu   /* == MSG_PEER_NONE */

/** State of the USB link to the radio. */
typedef enum {
    DIAG_USB_SEARCHING = 0,   /**< nothing enumerated -- radio not plugged in   */
    DIAG_USB_ENUM_FAILED,     /**< something is on the bus but did not answer   */
    DIAG_USB_RECOVERING,      /**< we are power-cycling the port to retry       */
    DIAG_USB_CONNECTED,       /**< CDC opened and configured -- data flows      */
} diag_usb_state_t;

/** Initialise counters, the event journal, the log hook and the LED.
 *  Call first thing in app_main (before any other component logs). */
esp_err_t diag_init(void);

/** Start the UART0 console and the periodic summary. Call last in app_main. */
esp_err_t diag_start(void);

/* ---------------------------------------------------------------- data path */

/** A frame entered the router from @p iface (peer = BLE conn handle or NONE). */
void diag_on_rx(int iface, uint16_t peer, const uint8_t *data, size_t len);
/** A frame was handed to the sink of @p iface (delivery attempted). */
void diag_on_tx(int iface, size_t len);
/** A frame was dropped: @p at_submit = central buffer (source iface), else the
 *  per-sink queue of the destination iface. */
void diag_on_drop(int iface, bool at_submit, size_t len);

/* ---------------------------------------------------------------- USB link */

void diag_usb_set_state(diag_usb_state_t st);
diag_usb_state_t diag_usb_get_state(void);
/** CDC opened; @p baud = what the radio applied (0 if unknown). */
void diag_usb_connected(uint32_t baud);
void diag_usb_disconnected(void);
void diag_usb_tx_error(int err);
/** Number of USB enumeration failures seen so far (parsed from the USB host
 *  log). usb_cdc uses it to decide when to power-cycle the port. */
uint32_t diag_usb_enum_failures(void);
/** The port was power-cycled by the recovery logic. */
void diag_usb_port_cycled(uint32_t backoff_ms);

/* ---------------------------------------------------------------- BLE */

/** BLE peer connected / disconnected (called from the NUS event callback). */
void diag_ble_connected(uint16_t conn, const uint8_t addr[6], uint8_t addr_type);
void diag_ble_disconnected(uint16_t conn, int reason);
void diag_ble_subscribed(uint16_t conn, bool on);
void diag_ble_mtu(uint16_t conn, uint16_t mtu);

/* ---------------------------------------------------------------- journal */

/** Add a line to the event journal (printf-style) and log it at INFO. */
void diag_event(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/** Print the full summary now (same block as the periodic one). */
void diag_print_summary(void);

/* ---------------------------------------------------------------- LED */

/** Short white blink on data activity (rate-limited inside). */
void diag_led_activity(void);

#ifdef __cplusplus
}
#endif
