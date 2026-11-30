#include "vehicle_can_decode.h"

#include <math.h>
#include <string.h>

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

void vehicle_can_decoder_init(vehicle_can_decoder_t *d, bool right_hand_drive) {
    memset(d, 0, sizeof(*d));
    d->right_hand_drive = right_hand_drive;
}

bool vehicle_can_is_wanted_id(uint32_t id) {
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

bool vehicle_can_read_signal(const vehicle_can_frame_t *f, unsigned start, unsigned len, uint32_t *out) {
    const unsigned dlc = f->dlc > 8 ? 8 : f->dlc;
    // Checked this way so a large start can't wrap around or shift by 64 bits or more
    if (len == 0 || len > 32 || start >= dlc * 8u || len > dlc * 8u - start) {
        return false;
    }
    uint64_t raw = 0;
    for (int i = (int)dlc - 1; i >= 0; i--) {
        raw = (raw << 8) | f->data[i];
    }
    *out = (uint32_t)((raw >> start) & ((1ULL << len) - 1));
    return true;
}

void vehicle_can_decode(vehicle_can_decoder_t *d, const vehicle_can_frame_t *f, uint32_t now_ms) {
    vehicle_can_state_t *v = &d->state;
    uint32_t raw;
    uint32_t raw2;
    switch (f->id) {
        case CAN_ID_DI_SPEED: // DI_vehicleSpeed: 12|12, 0.08 kph per bit, offset -40 kph
            if (vehicle_can_read_signal(f, 12, 12, &raw) && raw != 0xFFF) { // 4095 means "not available"
                const float kph = (float)raw * 0.08f - 40.0f;
                v->speed_mph = (uint16_t)lroundf(fabsf(kph) * 0.621371f);
                v->speed_known = true;
                d->speed_ms = now_ms;
            }
            break;

        case CAN_ID_DRIVE_SYSTEM_STATUS: // DI_gear: 21|3, 1 P, 2 R, 3 N, 4 D (0 invalid, 7 not available)
            if (vehicle_can_read_signal(f, 21, 3, &raw)) {
                v->gear = (raw >= 1 && raw <= 4) ? (uint8_t)raw : 0;
                d->gear_ms = now_ms;
            }
            break;

        case CAN_ID_UI_RANGE_SOC: // UI_SOC: 48|7, percent
            if (vehicle_can_read_signal(f, 48, 7, &raw) && raw <= 100) {
                v->soc_percent = (int8_t)raw;
                d->soc_seen = true;
            }
            break;

        case CAN_ID_BMS_STATUS: // BMS_uiChargeStatus: 11|3, 3 = charging (0 to 5 valid)
            if (vehicle_can_read_signal(f, 11, 3, &raw) && raw <= 5) {
                v->charging = raw == 3;
                d->charge_status_seen = true;
            }
            break;

        case CAN_ID_UI_HVAC_REQUEST: // UI_hvacReqTempSetpointLeft 0|5 / Right 8|5: 0.5 C per bit from 15 C
            if (vehicle_can_read_signal(f, 0, 5, &raw) && vehicle_can_read_signal(f, 8, 5, &raw2)) {
                const uint32_t driver = d->right_hand_drive ? raw2 : raw;
                if (driver <= 26) { // 15.0 to 28.0 C; the DBC names 0 (15.0) "LO" and 26 (28.0) "HI"
                    v->driver_temp_setpoint = (int16_t)(150 + driver * 5);
                    d->setpoint_seen = true;
                }
            }
            break;

        case CAN_ID_VCRIGHT_HVAC_STATUS: // multiplexed by VCRIGHT_hvacStatusIndex (0|2); only index 0 is used
            if (!vehicle_can_read_signal(f, 0, 2, &raw) || raw != 0) {
                break;
            }
            // VCRIGHT_hvacCabinTempEst: 30|11, 0.1 C per bit from -40 C (up to 164 C)
            if (vehicle_can_read_signal(f, 30, 11, &raw) && raw <= 2040) {
                v->inside_temp = (int16_t)((int32_t)raw - 400);
                d->cabin_temp_seen = true;
            }
            // VCRIGHT_hvacPowerState: 51|3, 0 off, 1 on, 2 precondition, 3 and 4 overheat protection
            if (vehicle_can_read_signal(f, 51, 3, &raw) && raw <= 4) {
                v->hvac_is_on = raw == 1 || raw == 2; // overheat protection isn't the user's climate
                d->hvac_power_seen = true;
            }
            break;

        // VCFRONT_tempAmbientFiltered: 40|8, 0.5 C per bit from -40 C (up to 80 C), 0 means "not
        // available". The DBC calls it "Outside Temperature": the filtered value, not the raw sensor.
        case CAN_ID_VCFRONT_SENSORS:
            if (vehicle_can_read_signal(f, 40, 8, &raw) && raw != 0 && raw <= 240) {
                v->outside_temp = (int16_t)((int32_t)raw * 5 - 400);
                d->ambient_temp_seen = true;
            }
            break;

        default:
            break;
    }
    v->charge_known = d->soc_seen && d->charge_status_seen;
    v->climate_known = d->setpoint_seen && d->hvac_power_seen;
    v->temps_known = d->cabin_temp_seen && d->ambient_temp_seen;
}

bool vehicle_can_expire(vehicle_can_decoder_t *d, uint32_t now_ms) {
    vehicle_can_state_t *v = &d->state;
    bool changed = false;
    // Unsigned subtraction gives the right age even when the clock wraps around
    if (v->speed_known && (uint32_t)(now_ms - d->speed_ms) > VEHICLE_CAN_DRIVE_DATA_TIMEOUT_MS) {
        v->speed_known = false;
        v->speed_mph = 0;
        changed = true;
    }
    if (v->gear != 0 && (uint32_t)(now_ms - d->gear_ms) > VEHICLE_CAN_DRIVE_DATA_TIMEOUT_MS) {
        v->gear = 0;
        changed = true;
    }
    return changed;
}
