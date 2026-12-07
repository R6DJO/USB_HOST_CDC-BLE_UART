/*
 * SPDX-FileCopyrightText: 2015-2023 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: CC0-1.0
 *
 * Tyt MD-9600 multi-interface bridge.
 *
 * Bridges up to four transparent byte channels through a central message
 * router (components/msg_router), with per-source routing policy implemented
 * as a switch in msg_router.c:
 *
 *   - USB CDC-ACM   : the radio (Tyt MD-9600, 0x1FC9:0x0094)
 *   - BLE Nordic UART Service (multi-connection, up to CONFIG_BT_NIMBLE_MAX_CONNECTIONS)
 *   - UART Radio    : AT device, auto-baud 9600/115200   (CONFIG_UART_RADIO_ENABLE)
 *   - UART Lora     : fixed baud (configurable)          (CONFIG_UART_LORA_ENABLE)
 *
 * dongle_diag (analytics, console, status LED) observes the bridge from the
 * side: it is initialised first so it sees every log line, and its console
 * is started last.
 */

#include "esp_log.h"
#include "esp_err.h"

#include "msg_router.h"
#include "usb_cdc.h"
#include "ble_bridge.h"
#include "uart_radio.h"
#include "uart_lora.h"
#include "dongle_diag.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    /* Diagnostics first: counters, event journal, USB log hook, LED. */
    ESP_ERROR_CHECK(diag_init());

    /* --- Message router: create queue, register sinks, start task -------- */
    ESP_ERROR_CHECK(msg_router_init());

    /* Each interface component self-registers its router sink. */
    ESP_ERROR_CHECK(usb_cdc_init());
#if CONFIG_UART_RADIO_ENABLE
    ESP_ERROR_CHECK(uart_radio_init());
#endif
#if CONFIG_UART_LORA_ENABLE
    ESP_ERROR_CHECK(uart_lora_init());
#endif
    ESP_ERROR_CHECK(ble_bridge_init());

    ESP_ERROR_CHECK(msg_router_start());

    ESP_LOGI(TAG, "===== Каналы =====");
    ESP_LOGI(TAG, "  Рация по USB : 0x%04X:0x%04X, %d бод (USB OTG ESP32-S3)",
             CONFIG_USB_CDC_DEVICE_VID, CONFIG_USB_CDC_DEVICE_PID, CONFIG_USB_CDC_BAUDRATE);
    ESP_LOGI(TAG, "  Bluetooth    : \"%s\", до %d клиентов", CONFIG_BLE_DEVICE_NAME,
             CONFIG_BT_NIMBLE_MAX_CONNECTIONS);
#if CONFIG_UART_RADIO_ENABLE
    ESP_LOGI(TAG, "  UART-радио   : TX = GPIO%d, RX = GPIO%d (UART%d)",
             CONFIG_UART_RADIO_TX_GPIO, CONFIG_UART_RADIO_RX_GPIO, CONFIG_UART_RADIO_NUM);
#else
    ESP_LOGI(TAG, "  UART-радио   : выключено");
#endif
#if CONFIG_UART_LORA_ENABLE
    ESP_LOGI(TAG, "  LoRa         : TX = GPIO%d, RX = GPIO%d (UART%d @%d bps)",
             CONFIG_UART_LORA_TX_GPIO, CONFIG_UART_LORA_RX_GPIO,
             CONFIG_UART_LORA_NUM, CONFIG_UART_LORA_BAUDRATE);
#else
    ESP_LOGI(TAG, "  LoRa         : выключено");
#endif
#if CONFIG_DIAG_LED
    ESP_LOGI(TAG, "  Светодиод    : GPIO%d (зелёный -- рация есть, синий -- рация и клиенты,",
             CONFIG_DIAG_LED_GPIO);
    ESP_LOGI(TAG, "                 оранжевый мигает -- рация не отвечает, красный -- рации нет)");
#endif
    ESP_LOGI(TAG, "==================");

    /* Console + periodic summary last, once everything is up. */
    ESP_ERROR_CHECK(diag_start());
}
