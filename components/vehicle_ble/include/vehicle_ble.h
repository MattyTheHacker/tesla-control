#ifndef VEHICLE_BLE_H
#define VEHICLE_BLE_H

#include <stdbool.h>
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

// Queue a lock or unlock command. The result is logged.
esp_err_t vehicle_ble_lock(void);
esp_err_t vehicle_ble_unlock(void);

#ifdef __cplusplus
}
#endif

#endif // VEHICLE_BLE_H
