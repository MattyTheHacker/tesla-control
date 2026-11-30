#include "command_map.h"

// For on/off style payloads: 1 picks if_one, 0 picks if_zero, anything else is rejected
static bool pick_by_payload(int32_t payload, vehicle_ble_cmd_t if_one, vehicle_ble_cmd_t if_zero,
                            vehicle_ble_cmd_t *cmd) {
    if (payload != 0 && payload != 1) {
        return false;
    }
    *cmd = payload ? if_one : if_zero;
    return true;
}

bool command_map_to_vehicle(const GenericCommand_t *in, bool right_hand_drive, vehicle_ble_cmd_t *cmd, int32_t *value) {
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
                    *cmd =
                        right_hand_drive ? VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_RIGHT : VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_LEFT;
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
