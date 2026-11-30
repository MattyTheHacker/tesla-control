// Reads the car's CAN bus in listen-only mode (it never sends) and passes on the car state.
#ifndef VEHICLE_CAN_H
#define VEHICLE_CAN_H

#include <stdbool.h>
#include "esp_err.h"
#include "hal/gpio_types.h"
#include "vehicle_can_decode.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    gpio_num_t tx_pin; // to the CAN transceiver; the driver needs it even though nothing is sent
    gpio_num_t rx_pin;
    bool right_hand_drive; // picks which front seat's temperature setpoint is the driver's
} vehicle_can_config_t;

// Called on the CAN task with all of the car state: after each batch of received frames, even if
// no value changed, and when speed or gear time out. Keep it short.
typedef void (*vehicle_can_state_cb_t)(const vehicle_can_state_t *state);

// Set this before vehicle_can_start(). NULL stops the calls.
void vehicle_can_set_state_callback(vehicle_can_state_cb_t cb);

// Start reading the CAN bus at 500 kbit/s on a task of its own. Call once. Returns
// ESP_ERR_INVALID_ARG for a NULL config, ESP_ERR_INVALID_STATE if already started, or
// ESP_ERR_NO_MEM. A CAN driver error is logged by the task, which then stops.
esp_err_t vehicle_can_start(const vehicle_can_config_t *config);

#ifdef __cplusplus
}
#endif

#endif // VEHICLE_CAN_H
