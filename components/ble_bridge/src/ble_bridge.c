/*
 * SPDX-License-Identifier: CC0-1.0
 *
 * BLE bridge to the message router.
 *
 * Owns the two halves of the BLE <-> router path that used to live in main.c:
 *   - ble_sink         : router -> BLE (fan-out notify, excluding the sender)
 *   - ble_to_router_task: NUS RX ring buffer -> msg_submit_from(MSG_IF_BLE)
 * ble_bridge_init() also starts the NUS peripheral itself.
 */
#include "ble_bridge.h"

#include "esp_log.h"
#include "esp_err.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"

#include "nordic_uart_multi.h"
#include "msg_router.h"
#include "dongle_diag.h"

static const char *TAG = "BLE_BRIDGE";

/* NUS peer lifecycle -> diagnostics (readable events, peer table, LED). */
static void nus_observer(const nordic_uart_evt_t *e)
{
    switch (e->type) {
    case NUS_EVT_CONNECT:    diag_ble_connected(e->conn_handle, e->addr, e->addr_type); break;
    case NUS_EVT_DISCONNECT: diag_ble_disconnected(e->conn_handle, e->reason); break;
    case NUS_EVT_SUBSCRIBE:  diag_ble_subscribed(e->conn_handle, e->on); break;
    case NUS_EVT_MTU:        diag_ble_mtu(e->conn_handle, e->mtu); break;
    }
}

#define BLE2RT_TASK_STACK 3072   /* was 2048; + diag hooks on the submit path */
#define BLE2RT_TASK_PRIO  5

/* ----------------------------------------------------------- router sink (TX) */

/** Deliver a frame to BLE peers.
 *  - If the frame came from a BLE peer, send to every OTHER peer (the sender
 *    is excluded via nordic_uart_send_except) -- no send-back to sender.
 *  - Otherwise broadcast to all peers (e.g. a radio reply). */
static void ble_sink(const msg_origin_t *origin, const uint8_t *data, size_t len)
{
    /* Per-frame detail only at DEBUG ("log debug BLE_BRIDGE" in the console);
     * the readable picture is in dongle_diag ("ble", "stat", "trace on"). */
    if (esp_log_level_get(TAG) >= ESP_LOG_DEBUG) {
        ESP_LOGD(TAG, "ble_sink: from if=%d peer=%u len=%u  clients=%u subscribed=%u",
                 origin->iface, origin->peer, (unsigned)len,
                 nordic_uart_client_count(), nordic_uart_subscribed_count());
        nordic_uart_dump_peers();
    }

    esp_err_t err;
    if (origin->iface == MSG_IF_BLE && origin->peer != MSG_PEER_NONE) {
        err = nordic_uart_send_except(origin->peer, data, len);
    } else {
        err = nordic_uart_send(data, len);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "BLE send failed: %s", esp_err_to_name(err));
    }
}

/* ----------------------------------------------------------- BLE -> router */

/** Drain the Nordic UART RX ring buffer (data written by any BLE peer) and
 *  submit each frame to the router tagged with MSG_IF_BLE + the sender's
 *  conn_handle (so the BLE sink can exclude the sender). */
static void ble_to_router_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (nordic_uart_rx_buf_handle == NULL) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        size_t item_size = 0;
        const nordic_uart_rx_item_t *item =
            (const nordic_uart_rx_item_t *)xRingbufferReceive(
                nordic_uart_rx_buf_handle, &item_size, portMAX_DELAY);
        if (item == NULL) {
            continue;
        }

        ESP_LOGD(TAG, "peer=%u -> %u byte(s)", item->conn_handle, item->len);
        msg_origin_t origin = { .iface = MSG_IF_BLE, .peer = item->conn_handle };
        msg_submit_from(&origin, item->data, item->len);

        vRingbufferReturnItem(nordic_uart_rx_buf_handle, (void *)item);
    }
}

/* ----------------------------------------------------------- public API */

esp_err_t ble_bridge_init(void)
{
    /* Register the sink first so the router has a destination before the
     * peripheral starts accepting peers. */
    esp_err_t ret = msg_router_register_sink(MSG_IF_BLE, ble_sink);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register sink: %s", esp_err_to_name(ret));
        return ret;
    }

    /* NimBLE logs two INFO lines per notify ("GATT procedure initiated:
     * notify; att_handle=18") -- dozens per second while the radio talks.
     * Keep warnings; "log info NimBLE" in the console brings them back. */
    esp_log_level_set("NimBLE", ESP_LOG_WARN);

    nordic_uart_set_event_cb(nus_observer);
    ret = nordic_uart_start(CONFIG_BLE_DEVICE_NAME);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "nordic_uart_start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    BaseType_t ok = xTaskCreate(ble_to_router_task, "ble2rt", BLE2RT_TASK_STACK,
                                NULL, BLE2RT_TASK_PRIO, NULL);
    if (ok != pdTRUE) {
        ESP_LOGE(TAG, "Failed to create ble2rt task");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
