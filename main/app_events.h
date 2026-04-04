#ifndef APP_EVENTS_H
#define APP_EVENTS_H

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define CAN_TX_PIN GPIO_NUM_21
#define CAN_RX_PIN GPIO_NUM_22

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

// A generic command packet
typedef struct {
    TargetSystem_e system;
    uint32_t action_id;    // e.g., 0x01 for Temp, 0x02 for Seat Heater
    int32_t payload;       // The value (e.g., 72 degrees, or 1 for 'On')
} GenericCommand_t;

/* -------------------------------------------------------------------------- */
/* DATA RETRIEVAL (Tesla CAN -> Hardware)                                     */
/* -------------------------------------------------------------------------- */

// A comprehensive state dictionary
typedef struct {
    // Drive Dynamics
    uint16_t speed_mph;
    uint8_t  gear;
    
    // Battery & Power
    int8_t   soc_percent;
    int16_t  battery_temp_c;

    // Climate State
    int8_t   driver_temp_setpoint;
    bool     hvac_is_on;
} VehicleState_t;

// Externally accessible thread-safe state
extern VehicleState_t g_current_vehicle_state;
extern SemaphoreHandle_t g_state_mutex;

#endif // APP_EVENTS_H