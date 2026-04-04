#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#include "app_events.h"

static const char *TAG = "GENERIC_CORE";

QueueHandle_t command_queue;
VehicleState_t g_current_vehicle_state = {0};
SemaphoreHandle_t g_state_mutex;

/* -------------------------------------------------------------------------- */
/* TELEMETRY ENGINE (Updates the Global State)                                */
/* -------------------------------------------------------------------------- */
void telemetry_engine_task(void *pvParameters) {
    ESP_LOGI(TAG, "Telemetry Engine Started");
    
    while (1) {
        // TODO: Read raw CAN bus frame
        uint32_t can_id = 0x257; // Example
        uint16_t raw_speed = 65; // Example parsed data

        // Safely update the global dictionary
        if (xSemaphoreTake(g_state_mutex, portMAX_DELAY) == pdTRUE) {
            if (can_id == 0x257) {
                g_current_vehicle_state.speed_mph = raw_speed;
            }
            // Add other CAN ID parsing here...
            
            xSemaphoreGive(g_state_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(10)); 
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
        // Simulated: External device asks to change climate to 70
        bool command_received_from_hardware = false; 
        
        if (command_received_from_hardware) {
            incoming_cmd.system = TARGET_CLIMATE;
            incoming_cmd.action_id = 0x01; // e.g., Set Temp
            incoming_cmd.payload = 70;
            
            // Route it to the BLE engine
            xQueueSend(command_queue, &incoming_cmd, portMAX_DELAY);
        }

        vTaskDelay(pdMS_TO_TICKS(20)); 
    }
}

/* -------------------------------------------------------------------------- */
/* COMMAND ROUTER (Translates Generic commands to Tesla Protobufs)            */
/* -------------------------------------------------------------------------- */
void ble_router_task(void *pvParameters) {
    ESP_LOGI(TAG, "BLE Router Task Started");
    GenericCommand_t pending_cmd;

    while (1) {
        // Wait for ANY generic command to arrive
        if (xQueueReceive(command_queue, &pending_cmd, portMAX_DELAY) == pdPASS) {
            
            ESP_LOGI(TAG, "Routing Command -> System: %d, Action: %lu, Val: %ld", 
                     pending_cmd.system, pending_cmd.action_id, pending_cmd.payload);

            // Generic Switch-Case Router
            switch(pending_cmd.system) {
                case TARGET_CLIMATE:
                    // TODO: Build Climate Protobuf using pending_cmd.payload
                    break;
                case TARGET_CLOSURE:
                    // TODO: Build Closure Protobuf
                    break;
                default:
                    break;
            }
            
            // TODO: Encrypt and transmit via BLE
        }
    }
}

/* -------------------------------------------------------------------------- */
void app_main(void) {
    // Initialize the thread-safe mutex
    g_state_mutex = xSemaphoreCreateMutex();
    command_queue = xQueueCreate(20, sizeof(GenericCommand_t));

    // Spin up the engine
    xTaskCreatePinnedToCore(telemetry_engine_task, "Telemetry", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(external_io_task, "Ext_IO", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(ble_router_task, "BLE_Router", 8192, NULL, 4, NULL, 1);
}