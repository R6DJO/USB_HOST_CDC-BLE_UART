/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * dongle_diag core: counters, USB/BLE state, event journal, summary and the
 * log hook that turns the USB host's own error lines into analytics.
 *
 * Concurrency: the hooks are called from many tasks (producers, sinks, the
 * NimBLE host, the USB driver). Every shared field is guarded by one spinlock;
 * critical sections are a few increments or a memcpy, never a log call.
 */
#include "dongle_diag.h"
#include "diag_internal.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_app_desc.h"
#include "esp_idf_version.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "DIAG";

const char *const DIAG_IF_NAME[DIAG_IF_COUNT] = { "usb", "ble", "urad", "ulora" };
/* Human (Russian) names for the operator-facing output. */
const char *const DIAG_IF_HUMAN[DIAG_IF_COUNT] = { "рация (USB)", "Bluetooth", "UART-радио", "LoRa" };

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

/* ------------------------------------------------------------------ counters */

typedef struct {
    uint64_t rx_bytes, tx_bytes;
    uint32_t rx_frames, tx_frames;
    uint32_t drop_submit, drop_sink;
    uint64_t drop_bytes;
    int64_t  last_rx_us;
} if_stats_t;

static if_stats_t s_if[DIAG_IF_COUNT];

/* ------------------------------------------------------------------ USB */

typedef struct {
    diag_usb_state_t state;
    uint32_t connects, disconnects;
    uint32_t enum_failures;
    uint32_t port_cycles;
    uint32_t tx_errors;
    uint32_t baud;
    int64_t  state_since_us;
    int64_t  connected_since_us;
    char     last_fail_stage[32];
    int64_t  last_fail_us;
} usb_stats_t;

static usb_stats_t s_usb = { .state = DIAG_USB_SEARCHING };

/* ------------------------------------------------------------------ BLE */

#define DIAG_MAX_PEERS 16   /* conn handles are small ints; NimBLE uses 0..N */

typedef struct {
    bool     used;
    bool     subscribed;
    uint8_t  addr[6];
    uint8_t  addr_type;
    uint16_t mtu;
    int64_t  since_us;
    uint64_t rx_bytes;
    uint32_t rx_frames;
} peer_t;

static peer_t   s_peer[DIAG_MAX_PEERS];
static uint32_t s_ble_connects, s_ble_disconnects;
static int      s_ble_last_reason = -1;

/* ------------------------------------------------------------------ journal */

typedef struct {
    int64_t t_us;
    char    text[CONFIG_DIAG_EVENT_TEXT_LEN];
} event_t;

static event_t *s_ev;           /* ring, in PSRAM if available */
static uint32_t s_ev_head;      /* total events ever written   */

/* ------------------------------------------------------------------ helpers */

int64_t diag_now_us(void) { return esp_timer_get_time(); }

void diag_fmt_duration(int64_t us, char *out, size_t n)
{
    int64_t s = us / 1000000;
    if (s < 60) {
        snprintf(out, n, "%" PRId64 " с", s);
    } else if (s < 3600) {
        snprintf(out, n, "%" PRId64 " мин %02" PRId64 " с", s / 60, s % 60);
    } else if (s < 86400) {
        snprintf(out, n, "%" PRId64 " ч %02" PRId64 " мин", s / 3600, (s % 3600) / 60);
    } else {
        snprintf(out, n, "%" PRId64 " сут %" PRId64 " ч", s / 86400, (s % 86400) / 3600);
    }
}

void diag_fmt_bytes(uint64_t b, char *out, size_t n)
{
    if (b < 10 * 1024) {
        snprintf(out, n, "%" PRIu64 " Б", b);
    } else if (b < 10ULL * 1024 * 1024) {
        snprintf(out, n, "%.1f КБ", b / 1024.0);
    } else {
        snprintf(out, n, "%.1f МБ", b / (1024.0 * 1024.0));
    }
}

const char *diag_usb_state_text(diag_usb_state_t st)
{
    switch (st) {
    case DIAG_USB_SEARCHING:   return "нет рации (жду подключения)";
    case DIAG_USB_ENUM_FAILED: return "РАЦИЯ НЕ ОТВЕЧАЕТ (подключение сорвалось)";
    case DIAG_USB_RECOVERING:  return "перезапускаю порт USB";
    case DIAG_USB_CONNECTED:   return "ПОДКЛЮЧЕНА";
    }
    return "?";
}

static const char *reset_reason_text(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "включение питания";
    case ESP_RST_EXT:      return "кнопка RESET";
    case ESP_RST_SW:       return "программный перезапуск";
    case ESP_RST_PANIC:    return "СБОЙ ПРОГРАММЫ (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "СТОРОЖ (watchdog) -- зависание";
    case ESP_RST_BROWNOUT: return "ПРОСАДКА ПИТАНИЯ (brownout)";
    case ESP_RST_DEEPSLEEP:return "выход из сна";
    case ESP_RST_USB:      return "USB";
    default:               return "другая";
    }
}

/* ------------------------------------------------------------------ journal */

void diag_event(const char *fmt, ...)
{
    char text[CONFIG_DIAG_EVENT_TEXT_LEN];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);

    if (s_ev) {
        portENTER_CRITICAL(&s_lock);
        event_t *e = &s_ev[s_ev_head % CONFIG_DIAG_EVENT_COUNT];
        e->t_us = diag_now_us();
        memcpy(e->text, text, sizeof e->text);
        e->text[sizeof e->text - 1] = '\0';
        s_ev_head++;
        portEXIT_CRITICAL(&s_lock);
    }
    ESP_LOGI(TAG, "%s", text);
}

void diag_print_events(int max)
{
    if (!s_ev) {
        printf("Журнал событий недоступен (нет памяти)\n");
        return;
    }
    uint32_t head;
    portENTER_CRITICAL(&s_lock);
    head = s_ev_head;
    portEXIT_CRITICAL(&s_lock);

    uint32_t have = head < CONFIG_DIAG_EVENT_COUNT ? head : CONFIG_DIAG_EVENT_COUNT;
    uint32_t n = (max > 0 && (uint32_t)max < have) ? (uint32_t)max : have;
    printf("Последние события (%" PRIu32 " из %" PRIu32 ", время от включения):\n", n, head);
    for (uint32_t i = head - n; i < head; i++) {
        event_t e;
        portENTER_CRITICAL(&s_lock);
        e = s_ev[i % CONFIG_DIAG_EVENT_COUNT];
        portEXIT_CRITICAL(&s_lock);
        int64_t s = e.t_us / 1000000;
        printf("  %3" PRId64 ":%02" PRId64 ":%02" PRId64 "  %s\n",
               s / 3600, (s / 60) % 60, s % 60, e.text);
    }
}

/* ------------------------------------------------------------------ data path */

void diag_on_rx(int iface, uint16_t peer, const uint8_t *data, size_t len)
{
    if (iface < 0 || iface >= DIAG_IF_COUNT) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_if[iface].rx_bytes += len;
    s_if[iface].rx_frames++;
    s_if[iface].last_rx_us = diag_now_us();
    if (iface == 1 && peer < DIAG_MAX_PEERS && s_peer[peer].used) {
        s_peer[peer].rx_bytes += len;
        s_peer[peer].rx_frames++;
    }
    portEXIT_CRITICAL(&s_lock);

    diag_trace_frame(iface, peer, data, len);
    diag_led_activity();
}

void diag_on_tx(int iface, size_t len)
{
    if (iface < 0 || iface >= DIAG_IF_COUNT) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    s_if[iface].tx_bytes += len;
    s_if[iface].tx_frames++;
    portEXIT_CRITICAL(&s_lock);
}

void diag_on_drop(int iface, bool at_submit, size_t len)
{
    if (iface < 0 || iface >= DIAG_IF_COUNT) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    if (at_submit) {
        s_if[iface].drop_submit++;
    } else {
        s_if[iface].drop_sink++;
    }
    s_if[iface].drop_bytes += len;
    portEXIT_CRITICAL(&s_lock);
}

/* ------------------------------------------------------------------ USB */

void diag_usb_set_state(diag_usb_state_t st)
{
    portENTER_CRITICAL(&s_lock);
    if (s_usb.state != st) {
        s_usb.state = st;
        s_usb.state_since_us = diag_now_us();
    }
    portEXIT_CRITICAL(&s_lock);
}

diag_usb_state_t diag_usb_get_state(void)
{
    diag_usb_state_t st;
    portENTER_CRITICAL(&s_lock);
    st = s_usb.state;
    portEXIT_CRITICAL(&s_lock);
    return st;
}

void diag_usb_connected(uint32_t baud)
{
    uint32_t n;
    portENTER_CRITICAL(&s_lock);
    s_usb.state = DIAG_USB_CONNECTED;
    s_usb.state_since_us = s_usb.connected_since_us = diag_now_us();
    s_usb.baud = baud;
    n = ++s_usb.connects;
    portEXIT_CRITICAL(&s_lock);
    if (baud) {
        diag_event("Рация (USB): ПОДКЛЮЧЕНА, %" PRIu32 " бод (подключение №%" PRIu32 ")", baud, n);
    } else {
        diag_event("Рация (USB): ПОДКЛЮЧЕНА (подключение №%" PRIu32 ")", n);
    }
}

void diag_usb_disconnected(void)
{
    int64_t up;
    portENTER_CRITICAL(&s_lock);
    up = diag_now_us() - s_usb.connected_since_us;
    s_usb.disconnects++;
    s_usb.state = DIAG_USB_SEARCHING;
    s_usb.state_since_us = diag_now_us();
    portEXIT_CRITICAL(&s_lock);
    char d[32];
    diag_fmt_duration(up, d, sizeof d);
    diag_event("Рация (USB): ОТКЛЮЧЕНА (была на связи %s)", d);
}

void diag_usb_tx_error(int err)
{
    uint32_t n;
    portENTER_CRITICAL(&s_lock);
    n = ++s_usb.tx_errors;
    portEXIT_CRITICAL(&s_lock);
    /* Log only the first few and then every 100th, so a dead radio does not
     * flood the console. */
    if (n <= 3 || n % 100 == 0) {
        diag_event("Рация (USB): не удалось записать в рацию (%s), всего ошибок записи %" PRIu32,
                   esp_err_to_name(err), n);
    }
}

uint32_t diag_usb_enum_failures(void)
{
    uint32_t n;
    portENTER_CRITICAL(&s_lock);
    n = s_usb.enum_failures;
    portEXIT_CRITICAL(&s_lock);
    return n;
}

void diag_usb_port_cycled(uint32_t backoff_ms)
{
    uint32_t n;
    portENTER_CRITICAL(&s_lock);
    n = ++s_usb.port_cycles;
    portEXIT_CRITICAL(&s_lock);
    diag_event("Рация (USB): перезапуск порта №%" PRIu32 ", следующая попытка не раньше чем через %" PRIu32 " мс",
               n, backoff_ms);
}

/* Called from the log hook when the USB host reports a failed enumeration.
 * Runs in whatever task logged -- keep it tiny and never log from here. */
static void usb_enum_failed(const char *stage)
{
    portENTER_CRITICAL(&s_lock);
    s_usb.enum_failures++;
    s_usb.last_fail_us = diag_now_us();
    strlcpy(s_usb.last_fail_stage, stage, sizeof s_usb.last_fail_stage);
    if (s_usb.state != DIAG_USB_CONNECTED) {
        s_usb.state = DIAG_USB_ENUM_FAILED;
        s_usb.state_since_us = s_usb.last_fail_us;
    }
    portEXIT_CRITICAL(&s_lock);
    diag_enum_fail_notify();   /* defers the human-readable event to a task */
}

/* ------------------------------------------------------------------ BLE */

void diag_ble_connected(uint16_t conn, const uint8_t addr[6], uint8_t addr_type)
{
    uint32_t total;
    portENTER_CRITICAL(&s_lock);
    /* The driver may report the same link twice (it registers a peer early on
     * a subscribe/write that arrives before the connect event). Same handle +
     * same address = the same connection: keep it, don't count again. */
    if (conn < DIAG_MAX_PEERS && s_peer[conn].used && memcmp(s_peer[conn].addr, addr, 6) == 0) {
        portEXIT_CRITICAL(&s_lock);
        return;
    }
    if (conn < DIAG_MAX_PEERS) {
        peer_t *p = &s_peer[conn];
        memset(p, 0, sizeof *p);
        p->used = true;
        memcpy(p->addr, addr, 6);
        p->addr_type = addr_type;
        p->since_us = diag_now_us();
    }
    total = ++s_ble_connects;
    portEXIT_CRITICAL(&s_lock);
    /* NimBLE stores the address little-endian: print it the usual way round. */
    diag_event("Bluetooth: подключился клиент %02X:%02X:%02X:%02X:%02X:%02X (#%u, клиентов %d, всего подключений %" PRIu32 ")",
               addr[5], addr[4], addr[3], addr[2], addr[1], addr[0], conn,
               diag_ble_client_count(), total);
}

static const char *ble_reason_text(int reason)
{
    /* NimBLE reports HCI reasons as 0x200 + code. */
    switch (reason) {
    case 0x208: return "пропала связь (таймаут)";
    case 0x213: return "клиент отключился сам";
    case 0x216: return "отключил свисток";
    case 0x23e: return "не удалось установить связь";
    case 0x222: return "таймаут протокола LL";
    default:    return "другая причина";
    }
}

void diag_ble_disconnected(uint16_t conn, int reason)
{
    char d[32] = "?";
    uint8_t a[6] = {0};
    uint64_t rx = 0;
    int64_t up = -1;
    portENTER_CRITICAL(&s_lock);
    if (conn < DIAG_MAX_PEERS && s_peer[conn].used) {
        up = diag_now_us() - s_peer[conn].since_us;
        memcpy(a, s_peer[conn].addr, 6);
        rx = s_peer[conn].rx_bytes;
        s_peer[conn].used = false;
    }
    s_ble_disconnects++;
    s_ble_last_reason = reason;
    portEXIT_CRITICAL(&s_lock);
    if (up >= 0) {
        diag_fmt_duration(up, d, sizeof d);
    }
    char rxs[24];
    diag_fmt_bytes(rx, rxs, sizeof rxs);
    diag_event("Bluetooth: отключился %02X:%02X:%02X:%02X:%02X:%02X (#%u): %s (0x%x), был %s, прислал %s, клиентов %d",
               a[5], a[4], a[3], a[2], a[1], a[0], conn, ble_reason_text(reason), reason, d, rxs,
               diag_ble_client_count());
}

void diag_ble_subscribed(uint16_t conn, bool on)
{
    portENTER_CRITICAL(&s_lock);
    if (conn < DIAG_MAX_PEERS) {
        s_peer[conn].subscribed = on;
    }
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "Bluetooth: клиент #%u %s данные рации", conn,
             on ? "подписался на" : "отписался от");
}

void diag_ble_mtu(uint16_t conn, uint16_t mtu)
{
    portENTER_CRITICAL(&s_lock);
    if (conn < DIAG_MAX_PEERS) {
        s_peer[conn].mtu = mtu;
    }
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGD(TAG, "Bluetooth: клиент #%u MTU %u", conn, mtu);
}

int diag_ble_client_count(void)
{
    int n = 0;
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < DIAG_MAX_PEERS; i++) {
        n += s_peer[i].used;
    }
    portEXIT_CRITICAL(&s_lock);
    return n;
}

/* ------------------------------------------------------------------ printing */

void diag_print_usb(void)
{
    usb_stats_t u;
    if_stats_t  in;
    portENTER_CRITICAL(&s_lock);
    u = s_usb;
    in = s_if[0];
    portEXIT_CRITICAL(&s_lock);

    char since[32], rx[24], tx[24];
    diag_fmt_duration(diag_now_us() - u.state_since_us, since, sizeof since);
    diag_fmt_bytes(in.rx_bytes, rx, sizeof rx);
    diag_fmt_bytes(in.tx_bytes, tx, sizeof tx);
    printf("Рация (USB): %s, уже %s\n", diag_usb_state_text(u.state), since);
    if (u.state == DIAG_USB_CONNECTED && u.baud) {
        printf("  скорость %" PRIu32 " бод\n", u.baud);
    }
    printf("  подключений %" PRIu32 ", отключений %" PRIu32 ", сорванных подключений %" PRIu32
           ", перезапусков порта %" PRIu32 "\n",
           u.connects, u.disconnects, u.enum_failures, u.port_cycles);
    if (u.enum_failures) {
        char ago[32];
        diag_fmt_duration(diag_now_us() - u.last_fail_us, ago, sizeof ago);
        printf("  последний срыв: шаг %s, %s назад\n", u.last_fail_stage, ago);
        printf("    (CHECK_SHORT_DEV_DESC = рация не ответила на самый первый запрос --\n"
               "     помогает перезапуск порта; если не помогло -- выключить и включить рацию)\n");
    }
    printf("  от рации %s (%" PRIu32 " кадров), к рации %s (%" PRIu32 " кадров), ошибок записи %" PRIu32 "\n",
           rx, in.rx_frames, tx, in.tx_frames, u.tx_errors);
}

void diag_print_ble(void)
{
    peer_t p[DIAG_MAX_PEERS];
    uint32_t c, d;
    int reason;
    if_stats_t b;
    portENTER_CRITICAL(&s_lock);
    memcpy(p, s_peer, sizeof p);
    c = s_ble_connects;
    d = s_ble_disconnects;
    reason = s_ble_last_reason;
    b = s_if[1];
    portEXIT_CRITICAL(&s_lock);

    int n = 0, subs = 0;
    for (int i = 0; i < DIAG_MAX_PEERS; i++) {
        n += p[i].used;
        subs += p[i].used && p[i].subscribed;
    }
    char rx[24], tx[24];
    diag_fmt_bytes(b.rx_bytes, rx, sizeof rx);
    diag_fmt_bytes(b.tx_bytes, tx, sizeof tx);
    printf("Bluetooth \"%s\": клиентов %d из %d, получают данные %d; подключений всего %" PRIu32
           ", отключений %" PRIu32 "\n",
           CONFIG_BLE_DEVICE_NAME, n, CONFIG_BT_NIMBLE_MAX_CONNECTIONS, subs, c, d);
    if (reason >= 0) {
        printf("  последнее отключение: %s (0x%x)\n", ble_reason_text(reason), reason);
    }
    printf("  от клиентов %s, клиентам %s\n", rx, tx);
    for (int i = 0; i < DIAG_MAX_PEERS; i++) {
        if (!p[i].used) {
            continue;
        }
        char up[32], prx[24];
        diag_fmt_duration(diag_now_us() - p[i].since_us, up, sizeof up);
        diag_fmt_bytes(p[i].rx_bytes, prx, sizeof prx);
        printf("  #%d %02X:%02X:%02X:%02X:%02X:%02X  на связи %s, MTU %u, %s, прислал %s (%" PRIu32 " кадров)\n",
               i, p[i].addr[5], p[i].addr[4], p[i].addr[3], p[i].addr[2], p[i].addr[1], p[i].addr[0],
               up, p[i].mtu ? p[i].mtu : 23,
               p[i].subscribed ? "получает данные" : "НЕ ПОДПИСАН (данные не получает)",
               prx, p[i].rx_frames);
    }
}

void diag_print_drops(void)
{
    if_stats_t s[DIAG_IF_COUNT];
    portENTER_CRITICAL(&s_lock);
    memcpy(s, s_if, sizeof s);
    portEXIT_CRITICAL(&s_lock);
    bool any = false;
    for (int i = 0; i < DIAG_IF_COUNT; i++) {
        if (s[i].drop_submit || s[i].drop_sink) {
            if (!any) {
                printf("ПОТЕРИ данных (буфер переполнен):\n");
                any = true;
            }
            char b[24];
            diag_fmt_bytes(s[i].drop_bytes, b, sizeof b);
            printf("  %s: на входе %" PRIu32 ", на выходе %" PRIu32 " кадров (%s)\n",
                   DIAG_IF_HUMAN[i], s[i].drop_submit, s[i].drop_sink, b);
        }
    }
    if (!any) {
        printf("Потерь данных нет\n");
    }
}

void diag_print_system(void)
{
    char up[32];
    diag_fmt_duration(diag_now_us(), up, sizeof up);
    size_t free_int = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    size_t min_int  = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    size_t free_ps  = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    size_t tot_ps   = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    printf("Свисток: работает %s, причина старта: %s\n", up, reset_reason_text(esp_reset_reason()));
    printf("  память: свободно %u КБ (минимум был %u КБ)", (unsigned)(free_int / 1024),
           (unsigned)(min_int / 1024));
    if (tot_ps) {
        printf(", PSRAM %u из %u КБ свободно", (unsigned)(free_ps / 1024), (unsigned)(tot_ps / 1024));
    } else {
        printf(", PSRAM нет");
    }
    printf("\n");
}

void diag_print_version(void)
{
    const esp_app_desc_t *d = esp_app_get_description();
    printf("Прошивка %s, версия %s, собрана %s %s, ESP-IDF %s\n",
           d->project_name, d->version, d->date, d->time, esp_get_idf_version());
}

void diag_print_summary(void)
{
    printf("\n========== Свисток %s: сводка ==========\n", CONFIG_BLE_DEVICE_NAME);
    diag_print_system();
    diag_print_usb();
    diag_print_ble();
    diag_print_drops();
    printf("========================================\n\n");
    fflush(stdout);
}

void diag_reset_counters(void)
{
    portENTER_CRITICAL(&s_lock);
    memset(s_if, 0, sizeof s_if);
    s_usb.connects = s_usb.disconnects = s_usb.enum_failures = 0;
    s_usb.port_cycles = s_usb.tx_errors = 0;
    s_usb.last_fail_stage[0] = '\0';
    s_ble_connects = s_ble_disconnects = 0;
    s_ble_last_reason = -1;
    for (int i = 0; i < DIAG_MAX_PEERS; i++) {
        s_peer[i].rx_bytes = 0;
        s_peer[i].rx_frames = 0;
    }
    portEXIT_CRITICAL(&s_lock);
    diag_event("Счётчики сброшены командой reset");
}

/* ------------------------------------------------------------------ log hook */
/*
 * The USB host library reports a failed enumeration only in its own log, e.g.
 *   E (681) ENUM: [0:0] CHECK_SHORT_DEV_DESC FAILED
 * There is no public event for it, so we watch the log stream: every line is
 * formatted once more into a small stack buffer and scanned. The original
 * output is untouched.
 */
static vprintf_like_t s_orig_vprintf;

static void scan_line(const char *line)
{
    const char *e = strstr(line, "ENUM: ");
    if (e == NULL) {
        return;
    }
    const char *f = strstr(e, " FAILED");
    if (f == NULL) {
        return;
    }
    /* The stage name is the word just before " FAILED". */
    const char *s = f;
    while (s > e && s[-1] != ' ' && s[-1] != ']') {
        s--;
    }
    char stage[32];
    size_t n = (size_t)(f - s);
    if (n >= sizeof stage) {
        n = sizeof stage - 1;
    }
    memcpy(stage, s, n);
    stage[n] = '\0';
    usb_enum_failed(stage[0] ? stage : "?");
}

static int log_hook(const char *fmt, va_list ap)
{
    /* Runs in EVERY task that logs, some with small stacks: only lines whose
     * format string literally contains "FAILED" (the ENUM one does) are
     * formatted again and scanned. Everything else passes straight through. */
    if (fmt == NULL || strstr(fmt, "FAILED") == NULL) {
        return s_orig_vprintf(fmt, ap);
    }
    char buf[160];
    va_list cp;
    va_copy(cp, ap);
    int n = vsnprintf(buf, sizeof buf, fmt, cp);
    va_end(cp);
    if (n > 0) {
        scan_line(buf);
    }
    return s_orig_vprintf(fmt, ap);
}

/* ------------------------------------------------------------------ lifecycle */

static esp_timer_handle_t s_summary_timer;

static void summary_cb(void *arg)
{
    (void)arg;
    diag_request_summary();   /* print from the diag task, not the timer task */
}

esp_err_t diag_init(void)
{
    s_usb.state_since_us = diag_now_us();

    size_t bytes = sizeof(event_t) * CONFIG_DIAG_EVENT_COUNT;
    s_ev = heap_caps_calloc(1, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_ev == NULL) {
        s_ev = heap_caps_calloc(1, bytes, MALLOC_CAP_8BIT);
    }

    s_orig_vprintf = esp_log_set_vprintf(log_hook);

    esp_err_t err = diag_worker_init();
    if (err != ESP_OK) {
        return err;
    }
#if CONFIG_DIAG_LED
    diag_led_init();   /* failure is not fatal: the bridge works without LED */
#endif

    const esp_app_desc_t *d = esp_app_get_description();
    diag_event("Свисток запущен: %s %s (ESP-IDF %s), причина старта: %s",
               d->project_name, d->version, esp_get_idf_version(),
               reset_reason_text(esp_reset_reason()));
    return ESP_OK;
}

esp_err_t diag_start(void)
{
#if CONFIG_DIAG_CONSOLE
    esp_err_t err = diag_console_start();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "консоль не запущена: %s", esp_err_to_name(err));
    }
#endif
    if (CONFIG_DIAG_SUMMARY_PERIOD_S > 0) {
        const esp_timer_create_args_t args = { .callback = summary_cb, .name = "diag_sum" };
        if (esp_timer_create(&args, &s_summary_timer) == ESP_OK) {
            esp_timer_start_periodic(s_summary_timer, CONFIG_DIAG_SUMMARY_PERIOD_S * 1000000ULL);
        }
    }
    diag_request_summary();
    return ESP_OK;
}
