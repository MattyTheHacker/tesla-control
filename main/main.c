#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "vehicle_ble.h"
#include "vehicle_can.h"

#if __has_include("vehicle_config.h")
#include "vehicle_config.h"
#else
#error "Copy main/vehicle_config.example.h to main/vehicle_config.h and set your car's VIN"
#endif
#ifndef TESLA_RIGHT_HAND_DRIVE
#error "Add TESLA_RIGHT_HAND_DRIVE to main/vehicle_config.h, as in main/vehicle_config.example.h"
#endif

#include "app_events.h"
#include "command_map.h"
#include "sdkconfig.h"
#include "serial_console.h"

static const char *TAG = "GENERIC_CORE";

QueueHandle_t command_queue;
VehicleState_t g_current_vehicle_state = {0};
SemaphoreHandle_t g_state_mutex;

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
            if (!command_map_to_vehicle(&pending_cmd, TESLA_RIGHT_HAND_DRIVE, &cmd, &value)) {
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
/* CAN STATE (Car data read from CAN; runs on the CAN task)                   */
/* -------------------------------------------------------------------------- */
static void on_can_state(const vehicle_can_state_t *s) {
    // Wait as long as needed, so no update is lost. Every holder of this mutex keeps it only briefly.
    if (xSemaphoreTake(g_state_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }
    VehicleState_t *v = &g_current_vehicle_state;
    v->speed_mph = s->speed_mph;
    v->speed_known = s->speed_known;
    v->gear = s->gear;
    v->soc_percent = s->soc_percent;
    v->charging = s->charging;
    v->charge_known = s->charge_known;
    v->driver_temp_setpoint = s->driver_temp_setpoint;
    v->hvac_is_on = s->hvac_is_on;
    v->climate_known = s->climate_known;
    v->inside_temp = s->inside_temp;
    v->outside_temp = s->outside_temp;
    v->temps_known = s->temps_known;
    xSemaphoreGive(g_state_mutex);
}

/* -------------------------------------------------------------------------- */
/* BLE STATE (Car data read over BLE; runs on the BLE task)                   */
/* -------------------------------------------------------------------------- */
static void on_ble_state(const vehicle_ble_state_t *s) {
    // Wait as long as needed: skipping an update could leave lock and sleep showing as
    // known after the link drops. Every holder of this mutex keeps it only briefly.
    if (xSemaphoreTake(g_state_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }
    VehicleState_t *v = &g_current_vehicle_state;
    v->sleep_known = s->sleep_known;
    v->asleep = s->asleep;
    v->lock_known = s->lock_known;
    v->locked = s->locked;
    xSemaphoreGive(g_state_mutex);
}

/* -------------------------------------------------------------------------- */
void app_main(void) {
    ESP_LOGI(TAG, "Booting tesla-control...");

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

    // Initialize the thread-safe mutex (before CAN and BLE start, as their state callbacks use it)
    g_state_mutex = xSemaphoreCreateMutex();
    command_queue = xQueueCreate(20, sizeof(GenericCommand_t));
    if (g_state_mutex == NULL || command_queue == NULL) {
        ESP_LOGE(TAG, "Out of memory creating the state mutex or command queue. Halting.");
        return;
    }

#if CONFIG_TESLA_CONTROL_SERIAL_CONSOLE
    // Serial console for bench testing. Off by default: it can unlock the car (see menuconfig).
    // Started before the car links, so it is still there to check the state if they fail.
    esp_err_t console_err = serial_console_start(command_queue);
    if (console_err != ESP_OK) {
        ESP_LOGE(TAG, "Serial console failed to start (%s)", esp_err_to_name(console_err));
    }
#endif

    // 2. Start reading the car's CAN bus. Started before BLE, so the CAN values still arrive if
    // BLE fails. Without CAN the car state lacks those values, but commands still work, so carry on.
    const vehicle_can_config_t can_config = {
        .tx_pin = CAN_TX_PIN,
        .rx_pin = CAN_RX_PIN,
        .right_hand_drive = TESLA_RIGHT_HAND_DRIVE,
    };
    vehicle_can_set_state_callback(on_can_state);
    esp_err_t can_err = vehicle_can_start(&can_config);
    if (can_err != ESP_OK) {
        ESP_LOGE(TAG, "CAN reading failed to start (%s). Carrying on without it.", esp_err_to_name(can_err));
    }

    // 3. Start the BLE link to the car (loads the car key, or pairs if there isn't one)
    vehicle_ble_set_state_callback(on_ble_state);
    if (vehicle_ble_start(TESLA_VIN) != ESP_OK) {
        // CAN reading (and the serial console, if on) keep running, but car commands can't be sent
        ESP_LOGE(TAG, "BLE link to the car failed to start, so car commands won't work. Stopping start-up here.");
        return;
    }

    // Spin up the engine
    xTaskCreatePinnedToCore(external_io_task, "Ext_IO", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(ble_router_task, "BLE_Router", 8192, NULL, 4, NULL, 1);
}
