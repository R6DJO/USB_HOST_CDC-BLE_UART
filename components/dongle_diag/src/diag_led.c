/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * Status LED: the on-board addressable RGB LED (WS2812) of ESP32-S3 boards,
 * GPIO48 on DevKitC-1 v1.0 and most S3-N16R8 clones (GPIO38 on DevKitC-1 v1.1).
 *
 *   green, steady      radio connected, no Bluetooth clients
 *   blue, steady       radio connected and >= 1 Bluetooth client
 *   orange, fast blink radio is on the bus but does not answer (recovering)
 *   cyan, slow blink   Bluetooth client(s), but no radio
 *   red, slow blink    nothing: no radio, no clients
 *   white flash        data passing (rate-limited)
 */
#include "diag_internal.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if CONFIG_DIAG_LED
#include "led_strip.h"

static const char *TAG = "DIAG";

static led_strip_handle_t s_strip;
static volatile int64_t s_activity_us;

#define TICK_MS 50

static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    const uint32_t k = CONFIG_DIAG_LED_BRIGHTNESS;   /* 1..255 */
    led_strip_set_pixel(s_strip, 0, r * k / 255, g * k / 255, b * k / 255);
    led_strip_refresh(s_strip);
}

static void led_task(void *arg)
{
    (void)arg;
    uint32_t tick = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
        tick++;

        int64_t now = esp_timer_get_time();
        if (now - s_activity_us < 40000) {             /* 40 ms flash */
            set_rgb(255, 255, 255);
            continue;
        }

        diag_usb_state_t usb = diag_usb_get_state();
        int clients = diag_ble_client_count();
        uint32_t ms = tick * TICK_MS;

        if (usb == DIAG_USB_CONNECTED) {
            if (clients > 0) {
                set_rgb(0, 0, 255);
            } else {
                set_rgb(0, 255, 0);
            }
        } else if (usb == DIAG_USB_ENUM_FAILED || usb == DIAG_USB_RECOVERING) {
            bool on = (ms / 125) % 2 == 0;                  /* 4 Hz */
            on ? set_rgb(255, 80, 0) : set_rgb(0, 0, 0);
        } else if (clients > 0) {
            bool on = (ms % 1000) < 500;                    /* 1 Hz */
            on ? set_rgb(0, 200, 200) : set_rgb(0, 0, 0);
        } else {
            bool on = (ms % 2000) < 150;                    /* short blip / 2 s */
            on ? set_rgb(255, 0, 0) : set_rgb(0, 0, 0);
        }
    }
}

esp_err_t diag_led_init(void)
{
    led_strip_config_t strip_cfg = {
        .strip_gpio_num = CONFIG_DIAG_LED_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    led_strip_rmt_config_t rmt_cfg = {
        .resolution_hz = 10 * 1000 * 1000,
    };
    esp_err_t err = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "светодиод на GPIO%d не запущен: %s", CONFIG_DIAG_LED_GPIO, esp_err_to_name(err));
        s_strip = NULL;
        return err;
    }
    led_strip_clear(s_strip);
    if (xTaskCreate(led_task, "diag_led", 2560, NULL, 1, NULL) != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void diag_led_activity(void)
{
    s_activity_us = esp_timer_get_time();
}

#else  /* !CONFIG_DIAG_LED */

esp_err_t diag_led_init(void) { return ESP_OK; }
void diag_led_activity(void) {}

#endif
