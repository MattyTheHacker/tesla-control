#include <math.h>
#include <stdio.h>
#include <string.h>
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
/* CAN SIGNALS (Vehicle CAN bus, read-only)                                   */
/* -------------------------------------------------------------------------- */
// Layouts are from the community DBC joshwardell/model3dbc (MIT licence, last updated 2021,
// older Model 3/Y). Speed and gear also match comma.ai's opendbc tesla_model3_party.dbc
// (MIT), which openpilot uses on 2024-25 Model 3/Y. The others are UNCONFIRMED on newer
// cars (Model 3 Highland, Model Y Juniper): check them against a capture before trusting them.
#define CAN_ID_DRIVE_SYSTEM_STATUS 0x118 // DI_gear
#define CAN_ID_BMS_STATUS 0x212          // BMS_uiChargeStatus (unconfirmed on newer cars)
#define CAN_ID_VCRIGHT_HVAC_STATUS 0x243 // VCRIGHT_hvacCabinTempEst, VCRIGHT_hvacPowerState (unconfirmed)
#define CAN_ID_DI_SPEED 0x257            // DI_vehicleSpeed
#define CAN_ID_UI_HVAC_REQUEST 0x2F3     // UI_hvacReqTempSetpointLeft/Right (unconfirmed on newer cars)
#define CAN_ID_VCFRONT_SENSORS 0x321     // VCFRONT_tempAmbientFiltered (unconfirmed on newer cars)
#define CAN_ID_UI_RANGE_SOC 0x33A        // UI_SOC (unconfirmed on newer cars)

#define CAN_RX_QUEUE_LENGTH 32
// Speed and gear are sent many times a second while the drive system is on, so if they
// stop for this long (drive system asleep, or CAN disconnected) they're marked unknown
#define DRIVE_DATA_TIMEOUT_MS 2000

// A received CAN frame we want, passed from the ISR to the telemetry task
typedef struct {
    uint32_t id;
    uint8_t dlc; // data bytes, 0 to 8
    uint8_t data[8];
} CanFrame_t;

static bool is_wanted_can_id(uint32_t id) {
    switch (id) {
        case CAN_ID_DRIVE_SYSTEM_STATUS:
        case CAN_ID_BMS_STATUS:
        case CAN_ID_VCRIGHT_HVAC_STATUS:
        case CAN_ID_DI_SPEED:
        case CAN_ID_UI_HVAC_REQUEST:
        case CAN_ID_VCFRONT_SENSORS:
        case CAN_ID_UI_RANGE_SOC:
            return true;
        default:
            return false;
    }
}

// Reads an unsigned little-endian (Intel, "@1+" in the DBC) signal whose least significant
// bit is at start. Returns false if the frame is too short to hold it.
static bool read_signal(const CanFrame_t *f, unsigned start, unsigned len, uint32_t *out) {
    if (start + len > f->dlc * 8u) {
        return false;
    }
    uint64_t raw = 0;
    for (int i = f->dlc - 1; i >= 0; i--) {
        raw = (raw << 8) | f->data[i];
    }
    *out = (uint32_t)((raw >> start) & ((1ULL << len) - 1));
    return true;
}

// Which CAN values have been seen since boot, and when speed and gear last arrived
// (used only by the telemetry task)
static bool s_soc_seen, s_charge_status_seen, s_setpoint_seen, s_hvac_power_seen, s_cabin_temp_seen,
    s_ambient_temp_seen;
static TickType_t s_speed_tick, s_gear_tick;

// Decodes one frame into the state. Values outside the DBC's range are ignored.
static void apply_can_frame(const CanFrame_t *f, VehicleState_t *v) {
    uint32_t raw;
    uint32_t raw2;
    switch (f->id) {
        case CAN_ID_DI_SPEED: // DI_vehicleSpeed: 12|12, 0.08 kph per bit, offset -40 kph
            if (read_signal(f, 12, 12, &raw) && raw != 0xFFF) { // 4095 means "not available"
                const float kph = raw * 0.08f - 40.0f;
                v->speed_mph = (uint16_t)lroundf(fabsf(kph) * 0.621371f);
                v->speed_known = true;
                s_speed_tick = xTaskGetTickCount();
            }
            break;

        case CAN_ID_DRIVE_SYSTEM_STATUS: // DI_gear: 21|3, 1 P, 2 R, 3 N, 4 D (0 invalid, 7 not available)
            if (read_signal(f, 21, 3, &raw)) {
                v->gear = (raw >= 1 && raw <= 4) ? (uint8_t)raw : 0;
                s_gear_tick = xTaskGetTickCount();
            }
            break;

        case CAN_ID_UI_RANGE_SOC: // UI_SOC: 48|7, percent
            if (read_signal(f, 48, 7, &raw) && raw <= 100) {
                v->soc_percent = (int8_t)raw;
                s_soc_seen = true;
            }
            break;

        case CAN_ID_BMS_STATUS: // BMS_uiChargeStatus: 11|3, 3 = charging (0 to 5 valid)
            if (read_signal(f, 11, 3, &raw) && raw <= 5) {
                v->charging = raw == 3;
                s_charge_status_seen = true;
            }
            break;

        case CAN_ID_UI_HVAC_REQUEST: // UI_hvacReqTempSetpointLeft 0|5 / Right 8|5: 0.5 C per bit from 15 C
            if (read_signal(f, 0, 5, &raw) && read_signal(f, 8, 5, &raw2)) {
                const uint32_t driver = TESLA_RIGHT_HAND_DRIVE ? raw2 : raw;
                if (driver <= 26) { // 15.0 to 28.0 C; the DBC names 0 (15.0) "LO" and 26 (28.0) "HI"
                    v->driver_temp_setpoint = (int16_t)(150 + driver * 5);
                    s_setpoint_seen = true;
                }
            }
            break;

        case CAN_ID_VCRIGHT_HVAC_STATUS: // multiplexed by VCRIGHT_hvacStatusIndex (0|2); only index 0 is used
            if (!read_signal(f, 0, 2, &raw) || raw != 0) {
                break;
            }
            // VCRIGHT_hvacCabinTempEst: 30|11, 0.1 C per bit from -40 C (up to 164 C)
            if (read_signal(f, 30, 11, &raw) && raw <= 2040) {
                v->inside_temp = (int16_t)raw - 400;
                s_cabin_temp_seen = true;
            }
            // VCRIGHT_hvacPowerState: 51|3, 0 off, 1 on, 2 precondition, 3 and 4 overheat protection
            if (read_signal(f, 51, 3, &raw) && raw <= 4) {
                v->hvac_is_on = raw == 1 || raw == 2; // overheat protection isn't the user's climate
                s_hvac_power_seen = true;
            }
            break;

        // VCFRONT_tempAmbientFiltered: 40|8, 0.5 C per bit from -40 C (up to 80 C), 0 means "not
        // available". The DBC calls it "Outside Temperature": the filtered value, not the raw sensor.
        case CAN_ID_VCFRONT_SENSORS:
            if (read_signal(f, 40, 8, &raw) && raw != 0 && raw <= 240) {
                v->outside_temp = (int16_t)(raw * 5) - 400;
                s_ambient_temp_seen = true;
            }
            break;

        default:
            break;
    }
    v->charge_known = s_soc_seen && s_charge_status_seen;
    v->climate_known = s_setpoint_seen && s_hvac_power_seen;
    v->temps_known = s_cabin_temp_seen && s_ambient_temp_seen;
}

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
    // Keep only the standard-ID data frames we decode, and pass them to the task.
    if (twai_node_receive_from_isr(node, &rx_msg) == ESP_OK && !rx_msg.header.ide && !rx_msg.header.rtr &&
        is_wanted_can_id(rx_msg.header.id)) {
        CanFrame_t frame = {
            .id = rx_msg.header.id,
            .dlc = rx_msg.header.dlc > 8 ? 8 : (uint8_t)rx_msg.header.dlc,
        };
        memcpy(frame.data, rx_data, frame.dlc);
        xQueueSendFromISR(twai_rx_queue, &frame, &task_woken); // if the queue is full, the frame is dropped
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
    twai_rx_queue = xQueueCreate(CAN_RX_QUEUE_LENGTH, sizeof(CanFrame_t));
    if (twai_rx_queue == NULL) {
        ESP_LOGE(TAG, "Out of memory creating the CAN queue");
        vTaskDelete(NULL);
        return;
    }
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

    CanFrame_t frame;

    // 5. The optimized non-blocking RTOS loop
    while (1) {
        // Sleep until a CAN frame arrives, waking at least twice a second to time out stale drive data
        const bool got_frame = xQueueReceive(twai_rx_queue, &frame, pdMS_TO_TICKS(500)) == pdPASS;

        // Lock the mutex ONCE
        if (xSemaphoreTake(g_state_mutex, portMAX_DELAY) == pdTRUE) {
            VehicleState_t *v = &g_current_vehicle_state;
            if (got_frame) {
                // Update the state with the first message
                apply_can_frame(&frame, v);

                // DRAIN THE REST OF THE QUEUE INSTANTLY (0 ticks delay)
                // This prevents RTOS context thrashing during a 500kbps CAN flood.
                // Capped so a steady stream can't hold the mutex for long.
                for (int drained = 0;
                     drained < CAN_RX_QUEUE_LENGTH && xQueueReceive(twai_rx_queue, &frame, 0) == pdPASS; drained++) {
                    apply_can_frame(&frame, v);
                }
            }

            const TickType_t now = xTaskGetTickCount();
            if (v->speed_known && now - s_speed_tick > pdMS_TO_TICKS(DRIVE_DATA_TIMEOUT_MS)) {
                v->speed_known = false;
                v->speed_mph = 0;
            }
            if (v->gear != 0 && now - s_gear_tick > pdMS_TO_TICKS(DRIVE_DATA_TIMEOUT_MS)) {
                v->gear = 0;
            }

            // Release the mutex ONCE
            xSemaphoreGive(g_state_mutex);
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
/* BLE STATE (Car data read over BLE; runs on the BLE task)                   */
/* -------------------------------------------------------------------------- */
static void on_ble_state(const vehicle_ble_state_t *s) {
    // Wait as long as needed: skipping an update could leave lock and sleep showing as
    // known after the link drops. Every holder of this mutex keeps it only briefly
    // (the CAN task's drain loop is capped).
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

    // Initialize the thread-safe mutex (before BLE starts, as its state callback uses it)
    g_state_mutex = xSemaphoreCreateMutex();
    command_queue = xQueueCreate(20, sizeof(GenericCommand_t));
    if (g_state_mutex == NULL || command_queue == NULL) {
        ESP_LOGE(TAG, "Out of memory creating the state mutex or command queue. Halting.");
        return;
    }

    // 2. Start the BLE link to the car (loads the car key, or pairs if there isn't one)
    vehicle_ble_set_state_callback(on_ble_state);
    if (vehicle_ble_start(TESLA_VIN) != ESP_OK) {
        ESP_LOGE(TAG, "Fatal Error: BLE link to the car failed to start. Halting.");
        return; // Halt boot if BLE fails
    }

    // Spin up the engine
    xTaskCreatePinnedToCore(telemetry_engine_task, "Telemetry", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(external_io_task, "Ext_IO", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(ble_router_task, "BLE_Router", 8192, NULL, 4, NULL, 1);
}