#ifndef VEHICLE_BLE_H
#define VEHICLE_BLE_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Start finding and connecting to the car over BLE. Call once, after nvs_flash_init().
// If this device isn't paired with the car yet, pairing starts on the first
// connection: tap a key card on the centre console to approve it.
esp_err_t vehicle_ble_start(const char *vin);

// True while connected to the car and subscribed to its messages.
bool vehicle_ble_is_connected(void);

// Commands for vehicle_ble_command(). Commands with no value listed ignore it.
typedef enum {
    VEHICLE_BLE_CMD_LOCK,
    VEHICLE_BLE_CMD_UNLOCK,
    VEHICLE_BLE_CMD_OPEN_TRUNK, // the rear boot
    VEHICLE_BLE_CMD_OPEN_FRUNK,
    VEHICLE_BLE_CMD_OPEN_CHARGE_PORT,
    VEHICLE_BLE_CMD_CLOSE_CHARGE_PORT,
    VEHICLE_BLE_CMD_VENT_WINDOWS,
    VEHICLE_BLE_CMD_CLOSE_WINDOWS,
    VEHICLE_BLE_CMD_CLIMATE,               // value: 1 = on, 0 = off
    VEHICLE_BLE_CMD_CLIMATE_TEMP,          // value: tenths of a degree C, 150 to 280 (15.0 to 28.0 C)
    VEHICLE_BLE_CMD_DEFROST,               // value: 1 = on, 0 = off
    VEHICLE_BLE_CMD_STEERING_WHEEL_HEAT,   // value: 1 = on, 0 = off
    VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_LEFT,  // value: level 0 (off) to 3
    VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_RIGHT, // value: level 0 (off) to 3
    VEHICLE_BLE_CMD_MEDIA_PLAY_PAUSE,
    VEHICLE_BLE_CMD_MEDIA_NEXT,
    VEHICLE_BLE_CMD_MEDIA_PREVIOUS,
    VEHICLE_BLE_CMD_VOLUME_UP,
    VEHICLE_BLE_CMD_VOLUME_DOWN,
} vehicle_ble_cmd_t;

// Queue a command for the car. The result is logged. Returns ESP_ERR_INVALID_ARG for
// an unknown command or a value out of range, ESP_ERR_INVALID_STATE before
// vehicle_ble_start() or while not connected, or ESP_ERR_TIMEOUT if the queue stays
// full. A command queued just before the link drops is dropped with a warning.
esp_err_t vehicle_ble_command(vehicle_ble_cmd_t cmd, int32_t value);

#ifdef __cplusplus
}
#endif

#endif // VEHICLE_BLE_H
