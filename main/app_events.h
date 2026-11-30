#ifndef APP_EVENTS_H
#define APP_EVENTS_H

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define CAN_TX_PIN GPIO_NUM_4
#define CAN_RX_PIN GPIO_NUM_5

/* -------------------------------------------------------------------------- */
/* COMMAND RECEPTION (Hardware -> Tesla BLE)                                  */
/* -------------------------------------------------------------------------- */

// A generic list of target domains/systems
typedef enum {
    TARGET_CLIMATE,
    TARGET_CLOSURE,
    TARGET_MEDIA,
    TARGET_DRIVE
} TargetSystem_e;

// action_id values for each system, with the payload each one takes
typedef enum {
    CLIMATE_ACTION_POWER,               // payload: 1 = on, 0 = off
    CLIMATE_ACTION_SET_TEMP,            // payload: tenths of a degree C, 150 to 280 (215 = 21.5 C)
    CLIMATE_ACTION_DEFROST,             // payload: 1 = on, 0 = off
    CLIMATE_ACTION_STEERING_WHEEL_HEAT, // payload: 1 = on, 0 = off
    CLIMATE_ACTION_DRIVER_SEAT_HEAT     // payload: level 0 (off) to 3
} ClimateAction_e;

typedef enum {
    CLOSURE_ACTION_LOCK,        // no payload
    CLOSURE_ACTION_UNLOCK,      // no payload; a separate action so an unset payload can't unlock
    CLOSURE_ACTION_OPEN_TRUNK,  // the rear boot; no payload
    CLOSURE_ACTION_OPEN_FRUNK,  // no payload
    CLOSURE_ACTION_CHARGE_PORT, // payload: 1 = open, 0 = close
    CLOSURE_ACTION_WINDOWS      // payload: 1 = vent, 0 = close
} ClosureAction_e;

typedef enum {
    MEDIA_ACTION_PLAY_PAUSE, // no payload
    MEDIA_ACTION_NEXT,       // no payload
    MEDIA_ACTION_PREVIOUS,   // no payload
    MEDIA_ACTION_VOLUME      // payload: above 0 = one step up, below 0 = one step down
} MediaAction_e;

// A generic command packet
typedef struct {
    TargetSystem_e system;
    uint32_t action_id; // one of the *Action_e values for the system
    int32_t payload;    // see the action's comment
} GenericCommand_t;

/* -------------------------------------------------------------------------- */
/* DATA RETRIEVAL (Tesla CAN and BLE -> Hardware)                             */
/* -------------------------------------------------------------------------- */

// A comprehensive state dictionary. Most values come from CAN, which only carries data
// while the car is awake, so they hold the last reading while it sleeps. Lock and sleep
// come from BLE and are cleared when the BLE link drops.
typedef struct {
    // Drive Dynamics (CAN). Marked unknown 2 s after they stop arriving.
    uint16_t speed_mph; // valid while speed_known
    uint8_t gear;       // 1 P, 2 R, 3 N, 4 D, 0 unknown

    // Battery & Power (CAN)
    int8_t soc_percent;     // valid while charge_known
    int16_t battery_temp_c; // not read yet
    bool charging;          // valid while charge_known

    // Climate State (CAN)
    int16_t driver_temp_setpoint; // tenths of a degree C (150 = LO, 280 = HI), valid while climate_known
    bool hvac_is_on;              // valid while climate_known
    int16_t inside_temp;          // cabin estimate, tenths of a degree C, valid while temps_known
    int16_t outside_temp;         // tenths of a degree C, valid while temps_known

    // Car status (BLE)
    bool locked; // valid while lock_known
    bool asleep; // valid while sleep_known

    // Which values have been read
    bool speed_known;
    bool charge_known;
    bool climate_known;
    bool temps_known;
    bool lock_known;
    bool sleep_known;
} VehicleState_t;

// Externally accessible thread-safe state
extern VehicleState_t g_current_vehicle_state;
extern SemaphoreHandle_t g_state_mutex;

#endif // APP_EVENTS_H