/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * dongle_diag worker task and frame trace.
 *
 * The periodic summary timer and the USB log hook run in contexts that must
 * not print long blocks (esp_timer task, USB driver tasks). They only set a
 * notification bit; this low-priority task does the printing.
 */
#include "diag_internal.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"

#define BIT_SUMMARY   (1u << 0)
#define BIT_ENUM_FAIL (1u << 1)

static TaskHandle_t s_task;

static void worker(void *arg)
{
    (void)arg;
    uint32_t last_reported = 0;
    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, UINT32_MAX, &bits, portMAX_DELAY);
        if (bits & BIT_ENUM_FAIL) {
            uint32_t n = diag_usb_enum_failures();
            /* First few failures one by one, then a line per 10 so a radio that
             * keeps refusing does not drown the console. */
            if (n != last_reported && (n <= 3 || n % 10 == 0)) {
                diag_event("Рация (USB): рация видна на шине, но НЕ ОТВЕЧАЕТ на запросы (срыв №%" PRIu32 ")", n);
                last_reported = n;
            }
        }
        if (bits & BIT_SUMMARY) {
            diag_print_summary();
        }
    }
}

esp_err_t diag_worker_init(void)
{
    if (xTaskCreate(worker, "diag", 4096, NULL, 2, &s_task) != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }
    return diag_trace_init();
}

void diag_request_summary(void)
{
    if (s_task) {
        xTaskNotify(s_task, BIT_SUMMARY, eSetBits);
    }
}

void diag_enum_fail_notify(void)
{
    if (s_task) {
        xTaskNotify(s_task, BIT_ENUM_FAIL, eSetBits);
    }
}

/* ------------------------------------------------------------------ trace */

#ifdef CONFIG_DIAG_TRACE_DEFAULT
static volatile bool s_trace = true;
#else
static volatile bool s_trace = false;
#endif
static volatile int  s_trace_max = CONFIG_DIAG_TRACE_MAX_BYTES;

void diag_trace_set(bool on, int max_bytes)
{
    s_trace = on;
    if (max_bytes > 0) {
        s_trace_max = max_bytes;
    }
}

bool diag_trace_get(int *max_bytes)
{
    if (max_bytes) {
        *max_bytes = s_trace_max;
    }
    return s_trace;
}

/*
 * The trace hook runs inside the PRODUCER task (ble2rt has a 2 KB stack,
 * the USB driver task is not ours either), so it must not format or print
 * there. It copies a short preview into a ring buffer and returns; the
 * diag_trace task does the formatting with its own stack. Full buffer ->
 * the preview is dropped and counted, the bridge is never slowed down.
 */
typedef struct {
    int8_t   iface;
    uint16_t peer;
    uint16_t len;      /* real frame length */
    uint16_t n;        /* bytes in preview  */
    uint8_t  data[];
} trace_item_t;

static RingbufHandle_t s_trace_rb;
static volatile uint32_t s_trace_lost;

void diag_trace_frame(int iface, uint16_t peer, const uint8_t *data, size_t len)
{
    if (!s_trace || s_trace_rb == NULL || iface < 0 || iface >= DIAG_IF_COUNT) {
        return;
    }
    size_t n = len;
    if (n > (size_t)s_trace_max) {
        n = (size_t)s_trace_max;
    }
    if (n > CONFIG_DIAG_TRACE_MAX_BYTES) {
        n = CONFIG_DIAG_TRACE_MAX_BYTES;
    }
    trace_item_t *it;
    if (xRingbufferSendAcquire(s_trace_rb, (void **)&it, sizeof(trace_item_t) + n, 0) != pdTRUE) {
        s_trace_lost++;
        return;
    }
    it->iface = (int8_t)iface;
    it->peer = peer;
    it->len = (uint16_t)(len > 0xFFFF ? 0xFFFF : len);
    it->n = (uint16_t)n;
    memcpy(it->data, data, n);
    xRingbufferSendComplete(s_trace_rb, it);
}

/* One line per frame:  "<< рация (USB), 14 Б: +RSSIIND:4\r\n"
 * Printable ASCII as is, CR/LF/TAB as \r \n \t, everything else as \xNN. */
static void trace_task(void *arg)
{
    (void)arg;
    static char out[CONFIG_DIAG_TRACE_MAX_BYTES * 4 + 8];
    uint32_t lost_shown = 0;
    for (;;) {
        size_t sz;
        trace_item_t *it = xRingbufferReceive(s_trace_rb, &sz, portMAX_DELAY);
        if (it == NULL) {
            continue;
        }
        size_t o = 0;
        for (size_t i = 0; i < it->n && o + 5 < sizeof out; i++) {
            uint8_t c = it->data[i];
            if (c == '\r') { out[o++] = '\\'; out[o++] = 'r'; }
            else if (c == '\n') { out[o++] = '\\'; out[o++] = 'n'; }
            else if (c == '\t') { out[o++] = '\\'; out[o++] = 't'; }
            else if (c >= 0x20 && c < 0x7f && c != '\\') { out[o++] = (char)c; }
            else { o += snprintf(out + o, sizeof out - o, "\\x%02X", c); }
        }
        out[o] = '\0';
        const char *more = it->len > it->n ? " ..." : "";
        if (it->iface == 1 && it->peer != DIAG_PEER_NONE) {
            printf("<< %s #%u, %u Б: %s%s\n", DIAG_IF_HUMAN[it->iface], it->peer,
                   (unsigned)it->len, out, more);
        } else {
            printf("<< %s, %u Б: %s%s\n", DIAG_IF_HUMAN[it->iface], (unsigned)it->len, out, more);
        }
        vRingbufferReturnItem(s_trace_rb, it);
        uint32_t lost = s_trace_lost;
        if (lost != lost_shown) {
            printf("<< (trace не успел показать %lu кадров -- данные при этом прошли)\n",
                   (unsigned long)(lost - lost_shown));
            lost_shown = lost;
        }
    }
}

esp_err_t diag_trace_init(void)
{
    s_trace_rb = xRingbufferCreate(4096, RINGBUF_TYPE_NOSPLIT);
    if (s_trace_rb == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(trace_task, "diag_trace", 3072, NULL, 1, NULL) != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
