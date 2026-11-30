// Turns the generic commands from app_events.h into car commands. Kept in its own file so it
// can be tested on a PC (see test/host).
#ifndef COMMAND_MAP_H
#define COMMAND_MAP_H

#include <stdbool.h>
#include <stdint.h>
#include "app_events.h"
#include "vehicle_ble.h"

// Sets *cmd and *value for vehicle_ble_command(). right_hand_drive picks which front seat the
// driver's seat heater is. Returns false if the command or its payload isn't supported.
// vehicle_ble_command() checks the ranges of the values it is passed.
bool command_map_to_vehicle(const GenericCommand_t *in, bool right_hand_drive, vehicle_ble_cmd_t *cmd, int32_t *value);

#endif // COMMAND_MAP_H
