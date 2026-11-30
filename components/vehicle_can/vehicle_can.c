// Reads the car's CAN bus with the TWAI driver, in listen-only mode, and passes the decoded
// state to a callback. The decoding itself is in vehicle_can_decode.c.
//
// Threading: the TWAI ISR copies wanted frames to a queue. Only can_task decodes them and
// calls the state callback.

#include "vehicle_can.h"

#include <stdatomic.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

static const char *TAG = "VEHICLE_CAN";

#define CAN_BITRATE 500000 // the car's CAN bus speed
#define RX_QUEUE_LENGTH 32
#define TASK_STACK 4096
#define TASK_PRIORITY 5
#define TASK_CORE 0

static QueueHandle_t s_rx_queue;
static vehicle_can_config_t s_config;
static _Atomic(vehicle_can_state_cb_t) s_state_cb;
static bool s_started;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* -------------------------------------------------------------------------- */
/* TWAI ISR CALLBACK (Fires immediately when a CAN frame arrives)             */
/* -------------------------------------------------------------------------- */
static bool on_twai_rx_done(twai_node_handle_t node, const twai_rx_done_event_data_t *edata, void *user_ctx) {
    // The driver copies frame data into a buffer we provide (8 bytes = largest classic CAN frame)
    uint8_t rx_data[8];
    twai_frame_t rx_msg = {
        .buffer = rx_data,
        .buffer_len = sizeof(rx_data),
    };
    BaseType_t task_woken = pdFALSE;

    // The driver calls this once per received frame, so read it once.
    // (Calling receive again returns the same frame, so a loop here never ends.)
    // Keep only the standard-ID data frames we decode, and pass them to the task.
    if (twai_node_receive_from_isr(node, &rx_msg) == ESP_OK && !rx_msg.header.ide && !rx_msg.header.rtr &&
        vehicle_can_is_wanted_id(rx_msg.header.id)) {
        vehicle_can_frame_t frame = {
            .id = rx_msg.header.id,
            .dlc = rx_msg.header.dlc > 8 ? 8 : (uint8_t)rx_msg.header.dlc,
        };
        memcpy(frame.data, rx_data, frame.dlc);
        xQueueSendFromISR(s_rx_queue, &frame, &task_woken); // if the queue is full, the frame is dropped
    }

    // Tells FreeRTOS to context switch if the queue woke up a higher-priority task
    return task_woken == pdTRUE;
}

/* -------------------------------------------------------------------------- */
/* CAN TASK (Decodes frames and passes on the state)                          */
/* -------------------------------------------------------------------------- */
static void can_task(void *arg) {
    ESP_LOGI(TAG, "CAN task started");

    vehicle_can_decoder_t decoder;
    vehicle_can_decoder_init(&decoder, s_config.right_hand_drive);
    twai_node_handle_t node_hdl = NULL;

    // 1. Configure the TWAI driver for the car's bus speed, listen-only
    twai_onchip_node_config_t node_config = {
        .io_cfg.tx = s_config.tx_pin,
        .io_cfg.rx = s_config.rx_pin,
        .io_cfg.quanta_clk_out = GPIO_NUM_NC,    // Unused. Left at 0 it would drive GPIO0 (the BOOT pin)
        .io_cfg.bus_off_indicator = GPIO_NUM_NC, // Unused, as above
        .bit_timing.bitrate = CAN_BITRATE,
        .flags.enable_listen_only = true, // Safe read-only mode
    };

    // 2. Create the node
    if (twai_new_node_onchip(&node_config, &node_hdl) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create TWAI node");
        vTaskDelete(NULL);
        return;
    }

    // 3. Register the ISR callback
    twai_event_callbacks_t cbs = {
        .on_rx_done = on_twai_rx_done,
    };
    esp_err_t err = twai_node_register_event_callbacks(node_hdl, &cbs, NULL);

    // 4. Start the hardware
    if (err == ESP_OK) {
        err = twai_node_enable(node_hdl);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start TWAI node (%s)", esp_err_to_name(err));
        twai_node_delete(node_hdl); // frees the driver and its pins
        vTaskDelete(NULL);
        return;
    }

    vehicle_can_frame_t frame;
    while (1) {
        // Sleep until a CAN frame arrives, waking at least twice a second to time out stale drive data
        bool changed = xQueueReceive(s_rx_queue, &frame, pdMS_TO_TICKS(500)) == pdPASS;
        if (changed) {
            vehicle_can_decode(&decoder, &frame, now_ms());

            // Decode whatever else has arrived before passing the state on, so a burst of
            // frames costs one callback. Capped so a steady stream can't hold it back for long.
            for (int drained = 0; drained < RX_QUEUE_LENGTH && xQueueReceive(s_rx_queue, &frame, 0) == pdPASS;
                 drained++) {
                vehicle_can_decode(&decoder, &frame, now_ms());
            }
        }
        if (vehicle_can_expire(&decoder, now_ms())) {
            changed = true;
        }

        const vehicle_can_state_cb_t cb = atomic_load(&s_state_cb);
        if (changed && cb != NULL) {
            cb(&decoder.state);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* PUBLIC API                                                                 */
/* -------------------------------------------------------------------------- */
void vehicle_can_set_state_callback(vehicle_can_state_cb_t cb) { atomic_store(&s_state_cb, cb); }

esp_err_t vehicle_can_start(const vehicle_can_config_t *config) {
    if (config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_started) {
        return ESP_ERR_INVALID_STATE;
    }

    // Bridges the ISR and the task
    s_rx_queue = xQueueCreate(RX_QUEUE_LENGTH, sizeof(vehicle_can_frame_t));
    if (s_rx_queue == NULL) {
        ESP_LOGE(TAG, "Out of memory creating the CAN queue");
        return ESP_ERR_NO_MEM;
    }
    s_config = *config;

    if (xTaskCreatePinnedToCore(can_task, "Vehicle_CAN", TASK_STACK, NULL, TASK_PRIORITY, NULL, TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Out of memory creating the CAN task");
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_started = true;
    return ESP_OK;
}
