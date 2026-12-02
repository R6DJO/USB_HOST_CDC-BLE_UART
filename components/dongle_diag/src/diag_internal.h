/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * dongle_diag internals shared between diag.c, diag_worker.c, diag_console.c
 * and diag_led.c. Not part of the public API.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "esp_err.h"
#include "dongle_diag.h"

extern const char *const DIAG_IF_NAME[DIAG_IF_COUNT];
extern const char *const DIAG_IF_HUMAN[DIAG_IF_COUNT];

int64_t diag_now_us(void);
void diag_fmt_duration(int64_t us, char *out, size_t n);
void diag_fmt_bytes(uint64_t b, char *out, size_t n);
const char *diag_usb_state_text(diag_usb_state_t st);
int diag_ble_client_count(void);

/* printing (console + summary) */
void diag_print_usb(void);
void diag_print_ble(void);
void diag_print_drops(void);
void diag_print_system(void);
void diag_print_version(void);
void diag_print_events(int max);
void diag_reset_counters(void);

/* worker task: deferred printing from timer / driver contexts */
esp_err_t diag_worker_init(void);
void diag_request_summary(void);
void diag_enum_fail_notify(void);

/* trace: hex/ASCII preview of every frame entering the router */
esp_err_t diag_trace_init(void);
void diag_trace_frame(int iface, uint16_t peer, const uint8_t *data, size_t len);
void diag_trace_set(bool on, int max_bytes);
bool diag_trace_get(int *max_bytes);

/* console */
esp_err_t diag_console_start(void);

/* LED */
esp_err_t diag_led_init(void);
