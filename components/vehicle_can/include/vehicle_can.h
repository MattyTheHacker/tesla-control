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

// Raw frame capture, for finding and checking signals (the serial console's can-ids and
// can-watch). While a capture is on, every standard-ID data frame on the bus is also copied to
// a capture queue of 128 frames. Frames that don't fit are dropped and counted. Decoding
// carries on as normal. Use these from one task only.

// Returns ESP_ERR_INVALID_STATE if CAN reading isn't running or a capture is already on, or
// ESP_ERR_NO_MEM.
esp_err_t vehicle_can_capture_start(void);

// Waits up to timeout_ms for the next captured frame. Returns false if none arrived.
bool vehicle_can_capture_read(vehicle_can_frame_t *frame, uint32_t timeout_ms);

// Stops the capture. Returns how many frames were dropped because the queue was full.
uint32_t vehicle_can_capture_stop(void);

#ifdef __cplusplus
}
#endif

#endif // VEHICLE_CAN_H
