/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * Operator console on UART0 (the same cable as the log, 115200 8N1).
 * Type "help" for the list. Log lines and the prompt share the port, so a
 * summary may interleave with what you type -- just press Enter.
 */
#include "diag_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_console.h"
#include "esp_log.h"
#include "esp_system.h"

static const char *TAG = "DIAG";

static int cmd_stat(int argc, char **argv)
{
    (void)argc; (void)argv;
    diag_print_summary();
    return 0;
}

static int cmd_usb(int argc, char **argv)
{
    (void)argc; (void)argv;
    diag_print_usb();
    return 0;
}

static int cmd_ble(int argc, char **argv)
{
    (void)argc; (void)argv;
    diag_print_ble();
    return 0;
}

static int cmd_events(int argc, char **argv)
{
    int n = argc > 1 ? atoi(argv[1]) : 30;
    diag_print_events(n);
    return 0;
}

static int cmd_trace(int argc, char **argv)
{
    if (argc < 2) {
        int max;
        bool on = diag_trace_get(&max);
        printf("trace %s (первые %d байт кадра). Включить: trace on [байт], выключить: trace off\n",
               on ? "ВКЛ" : "выкл", max);
        return 0;
    }
    bool on = strcasecmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0;
    int max = argc > 2 ? atoi(argv[2]) : 0;
    diag_trace_set(on, max);
    printf("trace %s\n", on ? "ВКЛ: каждый кадр печатается строкой «<< откуда, сколько: данные»" : "выкл");
    return 0;
}

static int level_from(const char *s, esp_log_level_t *out)
{
    static const struct { const char *n; esp_log_level_t l; } map[] = {
        {"none", ESP_LOG_NONE}, {"error", ESP_LOG_ERROR}, {"warn", ESP_LOG_WARN},
        {"info", ESP_LOG_INFO}, {"debug", ESP_LOG_DEBUG}, {"verbose", ESP_LOG_VERBOSE},
    };
    for (size_t i = 0; i < sizeof map / sizeof map[0]; i++) {
        if (strcasecmp(s, map[i].n) == 0) {
            *out = map[i].l;
            return 0;
        }
    }
    return -1;
}

static int cmd_log(int argc, char **argv)
{
    if (argc < 2) {
        printf("log <уровень> [тег]   уровни: none error warn info debug verbose\n"
               "  log debug USB_CDC   -- подробно про USB\n"
               "  log debug NUS       -- подробно про Bluetooth (каждый кадр)\n"
               "  log debug ENUM      -- шаги подключения рации по USB\n"
               "  log info            -- вернуть обычный уровень всем\n");
        return 0;
    }
    esp_log_level_t lvl;
    if (level_from(argv[1], &lvl) != 0) {
        printf("Не знаю уровень «%s»\n", argv[1]);
        return 1;
    }
    const char *tag = argc > 2 ? argv[2] : "*";
    esp_log_level_set(tag, lvl);
    printf("Уровень журнала для %s: %s\n", tag, argv[1]);
    return 0;
}

static int cmd_reset(int argc, char **argv)
{
    (void)argc; (void)argv;
    diag_reset_counters();
    return 0;
}

static int cmd_reboot(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("Перезапуск...\n");
    fflush(stdout);
    esp_restart();
    return 0;
}

static int cmd_version(int argc, char **argv)
{
    (void)argc; (void)argv;
    diag_print_version();
    return 0;
}

static void reg(const char *name, const char *help, esp_console_cmd_func_t fn)
{
    const esp_console_cmd_t c = { .command = name, .help = help, .hint = NULL, .func = fn };
    esp_console_cmd_register(&c);
}

esp_err_t diag_console_start(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_cfg.prompt = "dongle> ";
    repl_cfg.max_cmdline_length = 128;
    repl_cfg.task_stack_size = 4096;

    esp_console_dev_uart_config_t hw = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    esp_err_t err = esp_console_new_repl_uart(&hw, &repl_cfg, &repl);
    if (err != ESP_OK) {
        return err;
    }

    esp_console_register_help_command();
    reg("stat",    "Сводка: рация, Bluetooth, потери, память", cmd_stat);
    reg("usb",     "Связь с рацией по USB: состояние, срывы, перезапуски порта", cmd_usb);
    reg("ble",     "Клиенты Bluetooth: адрес, сколько на связи, подписка, MTU", cmd_ble);
    reg("events",  "Журнал событий: events [сколько], по умолчанию 30", cmd_events);
    reg("trace",   "Печать каждого кадра: trace on [байт] / trace off", cmd_trace);
    reg("log",     "Уровень журнала: log <none|error|warn|info|debug|verbose> [тег]", cmd_log);
    reg("reset",   "Обнулить счётчики", cmd_reset);
    reg("reboot",  "Перезапустить свисток", cmd_reboot);
    reg("version", "Версия прошивки", cmd_version);

    err = esp_console_start_repl(repl);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Консоль готова: введите help (stat, usb, ble, events, trace, log)");
    }
    return err;
}
