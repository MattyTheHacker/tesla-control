#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "vehicle_ble.h"

#if __has_include("vehicle_config.h")
#include "vehicle_config.h"
#else
#error "Copy main/vehicle_config.example.h to main/vehicle_config.h and set your car's VIN"
#endif
#ifndef TESLA_RIGHT_HAND_DRIVE
#error "Add TESLA_RIGHT_HAND_DRIVE to main/vehicle_config.h, as in main/vehicle_config.example.h"
#endif

#include "app_events.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"

static const char *TAG = "GENERIC_CORE";

QueueHandle_t command_queue;
QueueHandle_t twai_rx_queue;
VehicleState_t g_current_vehicle_state = {0};
SemaphoreHandle_t g_state_mutex;

/* -------------------------------------------------------------------------- */
/* TWAI ISR CALLBACK (Fires immediately when a CAN frame arrives)             */
/* -------------------------------------------------------------------------- */
bool on_twai_rx_done(twai_node_handle_t node, const twai_rx_done_event_data_t *edata, void *user_ctx) {
    // The driver copies frame data into a buffer we provide (8 bytes = largest classic CAN frame)
    uint8_t rx_data[8];
    twai_frame_t rx_msg = {
        .buffer = rx_data,
        .buffer_len = sizeof(rx_data),
    };
    BaseType_t task_woken = pdFALSE;

    // The driver calls this once per received frame, so read it once.
    // (Calling receive again returns the same frame, so a loop here never ends.)
    if (twai_node_receive_from_isr(node, &rx_msg) == ESP_OK) {

        // Example: Sniffing a hypothetical Speed CAN ID (e.g., 0x257)
        // Notice that dlc is now accessed via the .header struct!
        if (rx_msg.header.id == 0x257 && !rx_msg.header.rtr && rx_msg.header.dlc >= 4) {

            // Decode the payload
            uint16_t raw_speed = (rx_msg.buffer[3] << 8) | rx_msg.buffer[2];

            // Push it to the task queue. This is ISR-safe!
            xQueueSendFromISR(twai_rx_queue, &raw_speed, &task_woken);
        }
    }

    // Tells FreeRTOS to context switch if the queue woke up a higher-priority task
    return task_woken == pdTRUE;
}

/* -------------------------------------------------------------------------- */
/* TELEMETRY ENGINE (Updates the Global State via Hardware CAN)               */
/* -------------------------------------------------------------------------- */
void telemetry_engine_task(void *pvParameters) {
    ESP_LOGI(TAG, "Telemetry Engine Started (v6.0 TWAI Event-Driven)");

    // Initialize the queue that bridges the ISR and this Task
    twai_rx_queue = xQueueCreate(10, sizeof(uint16_t));
    twai_node_handle_t node_hdl = NULL;

    // 1. Configure the TWAI driver for 500 kbps (Tesla Powertrain speed)
    twai_onchip_node_config_t node_config = {
        .io_cfg.tx = CAN_TX_PIN,
        .io_cfg.rx = CAN_RX_PIN,
        .io_cfg.quanta_clk_out = GPIO_NUM_NC,    // Unused. Left at 0 it would drive GPIO0 (the BOOT pin)
        .io_cfg.bus_off_indicator = GPIO_NUM_NC, // Unused, as above
        .bit_timing.bitrate = 500000,
        .flags.enable_listen_only = true, // Safe read-only mode
    };

    // 2. Create the Node (New v6.0 API)
    if (twai_new_node_onchip(&node_config, &node_hdl) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create TWAI node");
        vTaskDelete(NULL);
        return;
    }

    // 3. Register the ISR callback
    twai_event_callbacks_t cbs = {
        .on_rx_done = on_twai_rx_done,
    };
    twai_node_register_event_callbacks(node_hdl, &cbs, NULL);

    // 4. Start the hardware
    if (twai_node_enable(node_hdl) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable TWAI node");
        vTaskDelete(NULL);
        return;
    }

    uint16_t incoming_speed;

    // 5. The optimized non-blocking RTOS loop
    while (1) {
        // The task sleeps completely until AT LEAST ONE CAN frame arrives
        if (xQueueReceive(twai_rx_queue, &incoming_speed, portMAX_DELAY) == pdPASS) {

            // Lock the mutex ONCE
            if (xSemaphoreTake(g_state_mutex, portMAX_DELAY) == pdTRUE) {

                // Update the state with the first message
                g_current_vehicle_state.speed_mph = incoming_speed;

                // DRAIN THE REST OF THE QUEUE INSTANTLY (0 ticks delay)
                // This prevents RTOS context thrashing during a 500kbps CAN flood
                while (xQueueReceive(twai_rx_queue, &incoming_speed, 0) == pdPASS) {
                    g_current_vehicle_state.speed_mph = incoming_speed;
                }

                // Release the mutex ONCE
                xSemaphoreGive(g_state_mutex);
            }
        }
    }
}

/* -------------------------------------------------------------------------- */
/* EXTERNAL INTERFACE (API for whatever hardware you plug in)                 */
/* -------------------------------------------------------------------------- */
void external_io_task(void *pvParameters) {
    ESP_LOGI(TAG, "External IO Interface Started");

    GenericCommand_t incoming_cmd;
    VehicleState_t local_state_copy;

    while (1) {
        // 1. GENERIC DATA RETRIEVAL (Read state to send to external device/screen)
        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            local_state_copy = g_current_vehicle_state;
            xSemaphoreGive(g_state_mutex);
            // TODO: Transmit local_state_copy over UART/I2C/Screen
        }

        // 2. GENERIC COMMAND RECEPTION (Listen for external triggers)
        // Simulated: External device asks to set the cabin to 21.5 C
        bool command_received_from_hardware = false;

        if (command_received_from_hardware) {
            incoming_cmd.system = TARGET_CLIMATE;
            incoming_cmd.action_id = CLIMATE_ACTION_SET_TEMP;
            incoming_cmd.payload = 215;

            // Route it to the BLE engine// Don't freeze the UI if the Bluetooth stack stalls
            if (xQueueSend(command_queue, &incoming_cmd, pdMS_TO_TICKS(100)) != pdTRUE) {
                ESP_LOGW(TAG, "Command Queue FULL! Dropping UI command to prevent deadlock.");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* -------------------------------------------------------------------------- */
/* COMMAND ROUTER (Translates Generic commands to car commands)               */
/* -------------------------------------------------------------------------- */
// For on/off style payloads: 1 picks if_one, 0 picks if_zero, anything else is rejected
static bool pick_by_payload(int32_t payload, vehicle_ble_cmd_t if_one, vehicle_ble_cmd_t if_zero,
                            vehicle_ble_cmd_t *cmd) {
    if (payload != 0 && payload != 1) {
        return false;
    }
    *cmd = payload ? if_one : if_zero;
    return true;
}

// Returns false if the command or its payload isn't supported. vehicle_ble_command()
// checks the ranges of the values it is passed.
static bool to_vehicle_command(const GenericCommand_t *in, vehicle_ble_cmd_t *cmd, int32_t *value) {
    *value = in->payload;
    switch (in->system) {
        case TARGET_CLIMATE:
            switch (in->action_id) {
                case CLIMATE_ACTION_POWER:
                    *cmd = VEHICLE_BLE_CMD_CLIMATE;
                    return true;
                case CLIMATE_ACTION_SET_TEMP:
                    *cmd = VEHICLE_BLE_CMD_CLIMATE_TEMP;
                    return true;
                case CLIMATE_ACTION_DEFROST:
                    *cmd = VEHICLE_BLE_CMD_DEFROST;
                    return true;
                case CLIMATE_ACTION_STEERING_WHEEL_HEAT:
                    *cmd = VEHICLE_BLE_CMD_STEERING_WHEEL_HEAT;
                    return true;
                case CLIMATE_ACTION_DRIVER_SEAT_HEAT:
                    *cmd = TESLA_RIGHT_HAND_DRIVE ? VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_RIGHT
                                                  : VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_LEFT;
                    return true;
                default:
                    return false;
            }

        case TARGET_CLOSURE:
            *value = 0; // these car commands take no value
            switch (in->action_id) {
                case CLOSURE_ACTION_LOCK:
                    *cmd = VEHICLE_BLE_CMD_LOCK;
                    return true;
                case CLOSURE_ACTION_UNLOCK:
                    *cmd = VEHICLE_BLE_CMD_UNLOCK;
                    return true;
                case CLOSURE_ACTION_OPEN_TRUNK:
                    *cmd = VEHICLE_BLE_CMD_OPEN_TRUNK;
                    return true;
                case CLOSURE_ACTION_OPEN_FRUNK:
                    *cmd = VEHICLE_BLE_CMD_OPEN_FRUNK;
                    return true;
                case CLOSURE_ACTION_CHARGE_PORT:
                    return pick_by_payload(in->payload, VEHICLE_BLE_CMD_OPEN_CHARGE_PORT,
                                           VEHICLE_BLE_CMD_CLOSE_CHARGE_PORT, cmd);
                case CLOSURE_ACTION_WINDOWS:
                    return pick_by_payload(in->payload, VEHICLE_BLE_CMD_VENT_WINDOWS, VEHICLE_BLE_CMD_CLOSE_WINDOWS,
                                           cmd);
                default:
                    return false;
            }

        case TARGET_MEDIA:
            *value = 0; // these car commands take no value
            switch (in->action_id) {
                case MEDIA_ACTION_PLAY_PAUSE:
                    *cmd = VEHICLE_BLE_CMD_MEDIA_PLAY_PAUSE;
                    return true;
                case MEDIA_ACTION_NEXT:
                    *cmd = VEHICLE_BLE_CMD_MEDIA_NEXT;
                    return true;
                case MEDIA_ACTION_PREVIOUS:
                    *cmd = VEHICLE_BLE_CMD_MEDIA_PREVIOUS;
                    return true;
                case MEDIA_ACTION_VOLUME:
                    if (in->payload == 0) {
                        return false;
                    }
                    *cmd = in->payload > 0 ? VEHICLE_BLE_CMD_VOLUME_UP : VEHICLE_BLE_CMD_VOLUME_DOWN;
                    return true;
                default:
                    return false;
            }

        default: // TARGET_DRIVE has no commands yet
            return false;
    }
}

void ble_router_task(void *pvParameters) {
    ESP_LOGI(TAG, "BLE Router Task Started");
    GenericCommand_t pending_cmd;

    while (1) {
        // Wait for ANY generic command to arrive
        if (xQueueReceive(command_queue, &pending_cmd, portMAX_DELAY) == pdPASS) {

            ESP_LOGI(TAG, "Routing Command -> System: %d, Action: %lu, Val: %ld", pending_cmd.system,
                     pending_cmd.action_id, pending_cmd.payload);

            vehicle_ble_cmd_t cmd;
            int32_t value;
            if (!to_vehicle_command(&pending_cmd, &cmd, &value)) {
                ESP_LOGW(TAG, "Unsupported command or payload, ignoring it");
                continue;
            }

            // The BLE task sends it and logs the result
            esp_err_t err = vehicle_ble_command(cmd, value);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Couldn't queue the command for the car: %s", esp_err_to_name(err));
            }
        }
    }
}

/* -------------------------------------------------------------------------- */
void app_main(void) {
    ESP_LOGI(TAG, "Booting S3XY Knob Clone...");

    // 1. Initialize NVS (Required for Wi-Fi, BLE, and saving ECC keys)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // Don't erase NVS automatically: the car key is stored there, so erasing would unpair the device.
        ESP_LOGE(TAG,
                 "NVS init failed (%s). Not erasing, as that would delete the car key. "
                 "To reset, run 'idf.py -p PORT erase-flash flash', then pair with the car again. Halting.",
                 esp_err_to_name(ret));
        return;
    }
    ESP_ERROR_CHECK(ret);

    // 2. Start the BLE link to the car (loads the car key, or pairs if there isn't one)
    if (vehicle_ble_start(TESLA_VIN) != ESP_OK) {
        ESP_LOGE(TAG, "Fatal Error: BLE link to the car failed to start. Halting.");
        return; // Halt boot if BLE fails
    }

    // Initialize the thread-safe mutex
    g_state_mutex = xSemaphoreCreateMutex();
    command_queue = xQueueCreate(20, sizeof(GenericCommand_t));

    // Spin up the engine
    xTaskCreatePinnedToCore(telemetry_engine_task, "Telemetry", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(external_io_task, "Ext_IO", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(ble_router_task, "BLE_Router", 8192, NULL, 4, NULL, 1);
}