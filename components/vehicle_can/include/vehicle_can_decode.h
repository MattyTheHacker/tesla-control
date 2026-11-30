// Turns the car's CAN frames into car state. Kept apart from the CAN driver code, with no
// FreeRTOS or hardware calls, so it can be tested on a PC (see test/host).
#ifndef VEHICLE_CAN_DECODE_H
#define VEHICLE_CAN_DECODE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Speed and gear are sent many times a second while the drive system is on, so if they
// stop for this long (drive system asleep, or CAN disconnected) they're marked unknown
#define VEHICLE_CAN_DRIVE_DATA_TIMEOUT_MS 2000

// Car state read from CAN. CAN only carries data while the car is awake, so the values other
// than speed and gear hold their last reading while it sleeps.
typedef struct {
    uint16_t speed_mph; // valid while speed_known
    bool speed_known;
    uint8_t gear; // 1 P, 2 R, 3 N, 4 D, 0 unknown

    int8_t soc_percent; // valid while charge_known
    bool charging;      // valid while charge_known
    bool charge_known;

    int16_t driver_temp_setpoint; // tenths of a degree C (150 = LO, 280 = HI), valid while climate_known
    bool hvac_is_on;              // valid while climate_known
    bool climate_known;

    int16_t inside_temp;  // cabin estimate, tenths of a degree C, valid while temps_known
    int16_t outside_temp; // tenths of a degree C, valid while temps_known
    bool temps_known;
} vehicle_can_state_t;

// A received CAN data frame with a standard (11-bit) ID
typedef struct {
    uint32_t id;
    uint8_t dlc; // data bytes, 0 to 8
    uint8_t data[8];
} vehicle_can_frame_t;

// The car state, plus what the decoder needs to build it. Set up with vehicle_can_decoder_init().
typedef struct {
    vehicle_can_state_t state;
    bool right_hand_drive; // picks which front seat's temperature setpoint is the driver's
    // Which values have arrived, and when speed and gear last did
    bool soc_seen, charge_status_seen, setpoint_seen, hvac_power_seen, cabin_temp_seen, ambient_temp_seen;
    uint32_t speed_ms, gear_ms;
} vehicle_can_decoder_t;

void vehicle_can_decoder_init(vehicle_can_decoder_t *d, bool right_hand_drive);

// True for the frame IDs that vehicle_can_decode() reads
bool vehicle_can_is_wanted_id(uint32_t id);

// Reads an unsigned little-endian (Intel, "@1+" in the DBC) signal of 1 to 32 bits whose least
// significant bit is at start. Returns false for any other length, or if the frame is too short to hold it.
bool vehicle_can_read_signal(const vehicle_can_frame_t *f, unsigned start, unsigned len, uint32_t *out);

// Decodes one frame into d->state. Values outside the DBC's range are ignored. now_ms is a
// millisecond clock; it may wrap around.
void vehicle_can_decode(vehicle_can_decoder_t *d, const vehicle_can_frame_t *f, uint32_t now_ms);

// Marks speed and gear unknown once they haven't arrived for VEHICLE_CAN_DRIVE_DATA_TIMEOUT_MS.
// Returns true if that changed the state.
bool vehicle_can_expire(vehicle_can_decoder_t *d, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif // VEHICLE_CAN_DECODE_H
