// Tests for components/vehicle_can/vehicle_can_decode.c
#include <string.h>
#include "unity.h"
#include "vehicle_can_decode.h"

#define LEFT_HAND_DRIVE false
#define RIGHT_HAND_DRIVE true

static vehicle_can_frame_t make_frame(uint32_t id) {
    vehicle_can_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = 8;
    return f;
}

// Writes an unsigned little-endian signal, bit by bit, as the car would
static void put_signal(vehicle_can_frame_t *f, unsigned start, unsigned len, uint32_t value) {
    for (unsigned i = 0; i < len; i++) {
        const unsigned bit = start + i;
        const uint8_t mask = (uint8_t)(1u << (bit % 8));
        if (value & (1u << i)) {
            f->data[bit / 8] |= mask;
        } else {
            f->data[bit / 8] &= (uint8_t)~mask;
        }
    }
}

static vehicle_can_decoder_t new_decoder(bool right_hand_drive) {
    vehicle_can_decoder_t d;
    vehicle_can_decoder_init(&d, right_hand_drive);
    return d;
}

// Decodes a frame with one signal set
static void decode_signal(vehicle_can_decoder_t *d, uint32_t id, unsigned start, unsigned len, uint32_t value,
                          uint32_t now_ms) {
    vehicle_can_frame_t f = make_frame(id);
    put_signal(&f, start, len, value);
    vehicle_can_decode(d, &f, now_ms);
}

/* -------------------------------------------------------------------------- */
/* vehicle_can_read_signal                                                    */
/* -------------------------------------------------------------------------- */
static void test_read_signal_is_little_endian(void) {
    vehicle_can_frame_t f = make_frame(0);
    f.data[0] = 0x34;
    f.data[1] = 0x12;
    uint32_t raw = 0;
    TEST_ASSERT_TRUE(vehicle_can_read_signal(&f, 0, 16, &raw));
    TEST_ASSERT_EQUAL_HEX32(0x1234, raw);
    TEST_ASSERT_TRUE(vehicle_can_read_signal(&f, 4, 8, &raw)); // crosses a byte boundary
    TEST_ASSERT_EQUAL_HEX32(0x23, raw);
}

static void test_read_signal_reads_32_bits(void) {
    vehicle_can_frame_t f = make_frame(0);
    f.data[0] = 0x78;
    f.data[1] = 0x56;
    f.data[2] = 0x34;
    f.data[3] = 0x12;
    f.data[4] = 0xFF; // past the signal, so must not appear in it
    uint32_t raw = 0;
    TEST_ASSERT_TRUE(vehicle_can_read_signal(&f, 0, 32, &raw));
    TEST_ASSERT_EQUAL_HEX32(0x12345678, raw);
}

static void test_read_signal_reads_last_bit(void) {
    vehicle_can_frame_t f = make_frame(0);
    f.data[7] = 0xA5;
    uint32_t raw = 0;
    TEST_ASSERT_TRUE(vehicle_can_read_signal(&f, 56, 8, &raw));
    TEST_ASSERT_EQUAL_HEX32(0xA5, raw);
}

static void test_read_signal_rejects_signal_past_frame_end(void) {
    vehicle_can_frame_t f = make_frame(0);
    uint32_t raw = 0x55;
    TEST_ASSERT_FALSE(vehicle_can_read_signal(&f, 57, 8, &raw));
    f.dlc = 2;
    TEST_ASSERT_FALSE(vehicle_can_read_signal(&f, 12, 12, &raw));
    TEST_ASSERT_TRUE(vehicle_can_read_signal(&f, 4, 12, &raw));
    f.dlc = 0;
    TEST_ASSERT_FALSE(vehicle_can_read_signal(&f, 0, 1, &raw));
}

static void test_read_signal_treats_dlc_over_8_as_8(void) {
    vehicle_can_frame_t f = make_frame(0);
    f.dlc = 15;
    f.data[7] = 0x80;
    uint32_t raw = 0;
    TEST_ASSERT_TRUE(vehicle_can_read_signal(&f, 63, 1, &raw));
    TEST_ASSERT_EQUAL_UINT32(1, raw);
    TEST_ASSERT_FALSE(vehicle_can_read_signal(&f, 64, 1, &raw));
}

static void test_read_signal_rejects_bad_lengths_and_starts(void) {
    vehicle_can_frame_t f = make_frame(0);
    uint32_t raw = 0;
    TEST_ASSERT_FALSE(vehicle_can_read_signal(&f, 0, 33, &raw));
    TEST_ASSERT_FALSE(vehicle_can_read_signal(&f, 0, 0, &raw));
    TEST_ASSERT_FALSE(vehicle_can_read_signal(&f, 64, 0, &raw));
    TEST_ASSERT_FALSE(vehicle_can_read_signal(&f, UINT32_MAX, 2, &raw)); // start + len would wrap to 1
}

/* -------------------------------------------------------------------------- */
/* Frame IDs                                                                  */
/* -------------------------------------------------------------------------- */
static void test_wanted_ids(void) {
    const uint32_t wanted[] = {0x118, 0x212, 0x243, 0x257, 0x2F3, 0x321, 0x33A};
    for (size_t i = 0; i < sizeof(wanted) / sizeof(wanted[0]); i++) {
        TEST_ASSERT_TRUE(vehicle_can_is_wanted_id(wanted[i]));
    }
    TEST_ASSERT_FALSE(vehicle_can_is_wanted_id(0x000));
    TEST_ASSERT_FALSE(vehicle_can_is_wanted_id(0x119));
    TEST_ASSERT_FALSE(vehicle_can_is_wanted_id(0x7FF));
}

static void test_unknown_id_changes_nothing(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    vehicle_can_decoder_t before;
    memcpy(&before, &d, sizeof(d)); // a byte copy, so padding compares equal too
    vehicle_can_frame_t f = make_frame(0x123);
    memset(f.data, 0xFF, sizeof(f.data));
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_EQUAL_MEMORY(&before, &d, sizeof(d));
}

/* -------------------------------------------------------------------------- */
/* Speed (0x257 DI_vehicleSpeed: 12|12, 0.08 kph per bit, offset -40 kph)     */
/* -------------------------------------------------------------------------- */
static void test_speed_from_raw_bytes(void) {
    // Raw 1750 (0x6D6) is 100 kph, which is 62.1 mph. Bits 12 to 23: low nibble 6 in the
    // top of byte 1, then 0x6D in byte 2. Built by hand to check the bit order.
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    vehicle_can_frame_t f = make_frame(0x257);
    f.data[1] = 0x60;
    f.data[2] = 0x6D;
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_TRUE(d.state.speed_known);
    TEST_ASSERT_EQUAL_UINT16(62, d.state.speed_mph);
}

static void test_speed_zero_and_reversing(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x257, 12, 12, 500, 1000); // 0 kph
    TEST_ASSERT_EQUAL_UINT16(0, d.state.speed_mph);
    decode_signal(&d, 0x257, 12, 12, 375, 1000); // -10 kph (reversing) is 6.2 mph
    TEST_ASSERT_EQUAL_UINT16(6, d.state.speed_mph);
    TEST_ASSERT_TRUE(d.state.speed_known);
}

static void test_speed_not_available_is_ignored(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x257, 12, 12, 0xFFF, 1000);
    TEST_ASSERT_FALSE(d.state.speed_known);

    decode_signal(&d, 0x257, 12, 12, 1750, 1000);
    decode_signal(&d, 0x257, 12, 12, 0xFFF, 1100);
    TEST_ASSERT_TRUE(d.state.speed_known);
    TEST_ASSERT_EQUAL_UINT16(62, d.state.speed_mph); // the last good reading stays
}

static void test_speed_short_frame_is_ignored(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    vehicle_can_frame_t f = make_frame(0x257);
    put_signal(&f, 12, 12, 1750);
    f.dlc = 2; // the signal ends in byte 2
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_FALSE(d.state.speed_known);
}

/* -------------------------------------------------------------------------- */
/* Gear (0x118 DI_gear: 21|3)                                                 */
/* -------------------------------------------------------------------------- */
static void test_gear_values(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    for (uint32_t raw = 1; raw <= 4; raw++) { // P, R, N, D
        decode_signal(&d, 0x118, 21, 3, raw, 1000);
        TEST_ASSERT_EQUAL_UINT8(raw, d.state.gear);
    }
    decode_signal(&d, 0x118, 21, 3, 7, 1000); // not available
    TEST_ASSERT_EQUAL_UINT8(0, d.state.gear);
    decode_signal(&d, 0x118, 21, 3, 4, 1000);
    decode_signal(&d, 0x118, 21, 3, 0, 1000); // invalid
    TEST_ASSERT_EQUAL_UINT8(0, d.state.gear);
}

/* -------------------------------------------------------------------------- */
/* Charge (0x33A UI_SOC: 48|7, 0x212 BMS_uiChargeStatus: 11|3)                */
/* -------------------------------------------------------------------------- */
static void test_charge_known_needs_both_frames(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x33A, 48, 7, 85, 1000);
    TEST_ASSERT_EQUAL_INT8(85, d.state.soc_percent);
    TEST_ASSERT_FALSE(d.state.charge_known);

    decode_signal(&d, 0x212, 11, 3, 3, 1000); // 3 = charging
    TEST_ASSERT_TRUE(d.state.charging);
    TEST_ASSERT_TRUE(d.state.charge_known);
}

static void test_charge_out_of_range_is_ignored(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x33A, 48, 7, 101, 1000);
    decode_signal(&d, 0x212, 11, 3, 6, 1000);
    TEST_ASSERT_FALSE(d.state.charge_known);

    decode_signal(&d, 0x33A, 48, 7, 100, 1000);
    decode_signal(&d, 0x212, 11, 3, 3, 1000);
    decode_signal(&d, 0x33A, 48, 7, 127, 1000);
    decode_signal(&d, 0x212, 11, 3, 7, 1000);
    TEST_ASSERT_EQUAL_INT8(100, d.state.soc_percent);
    TEST_ASSERT_TRUE(d.state.charging);
}

static void test_not_charging(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x212, 11, 3, 3, 1000);
    decode_signal(&d, 0x212, 11, 3, 2, 1000);
    TEST_ASSERT_FALSE(d.state.charging);
}

/* -------------------------------------------------------------------------- */
/* Climate (0x2F3 setpoints Left 0|5 / Right 8|5, 0x243 power 51|3)           */
/* -------------------------------------------------------------------------- */
static vehicle_can_frame_t setpoint_frame(uint32_t left, uint32_t right) {
    vehicle_can_frame_t f = make_frame(0x2F3);
    put_signal(&f, 0, 5, left);
    put_signal(&f, 8, 5, right);
    return f;
}

static void test_setpoint_uses_driver_side(void) {
    const vehicle_can_frame_t f = setpoint_frame(12, 2); // left 21.0 C, right 16.0 C

    vehicle_can_decoder_t lhd = new_decoder(LEFT_HAND_DRIVE);
    vehicle_can_decode(&lhd, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(210, lhd.state.driver_temp_setpoint);

    vehicle_can_decoder_t rhd = new_decoder(RIGHT_HAND_DRIVE);
    vehicle_can_decode(&rhd, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(160, rhd.state.driver_temp_setpoint);
}

static void test_setpoint_range(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    vehicle_can_frame_t f = setpoint_frame(0, 0); // LO
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(150, d.state.driver_temp_setpoint);
    f = setpoint_frame(26, 0); // HI
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(280, d.state.driver_temp_setpoint);
    f = setpoint_frame(27, 0); // out of range
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(280, d.state.driver_temp_setpoint);
}

// A 0x243 frame with mux index 0 and the given cabin temperature and power state
static vehicle_can_frame_t hvac_frame(uint32_t mux, uint32_t cabin_raw, uint32_t power) {
    vehicle_can_frame_t f = make_frame(0x243);
    put_signal(&f, 0, 2, mux);
    put_signal(&f, 30, 11, cabin_raw);
    put_signal(&f, 51, 3, power);
    return f;
}

static void test_hvac_power_states(void) {
    const struct {
        uint32_t raw;
        bool on;
    } cases[] = {{0, false}, {1, true}, {2, true}, {3, false}, {4, false}}; // off, on, precondition, overheat x2
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
        const vehicle_can_frame_t f = hvac_frame(0, 620, cases[i].raw);
        vehicle_can_decode(&d, &f, 1000);
        TEST_ASSERT_EQUAL(cases[i].on, d.state.hvac_is_on);
        TEST_ASSERT_TRUE(d.hvac_power_seen);
    }
}

static void test_hvac_power_out_of_range_is_ignored(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    vehicle_can_frame_t f = hvac_frame(0, 620, 1);
    vehicle_can_decode(&d, &f, 1000);
    f = hvac_frame(0, 620, 5);
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_TRUE(d.state.hvac_is_on);
}

static void test_climate_known_needs_both_frames(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    const vehicle_can_frame_t setpoint = setpoint_frame(12, 12);
    vehicle_can_decode(&d, &setpoint, 1000);
    TEST_ASSERT_FALSE(d.state.climate_known);
    const vehicle_can_frame_t hvac = hvac_frame(0, 620, 1);
    vehicle_can_decode(&d, &hvac, 1000);
    TEST_ASSERT_TRUE(d.state.climate_known);
}

/* -------------------------------------------------------------------------- */
/* Temperatures (0x243 cabin 30|11, 0x321 outside 40|8)                       */
/* -------------------------------------------------------------------------- */
static void test_cabin_temperature(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    vehicle_can_frame_t f = hvac_frame(0, 620, 0); // 0.1 C per bit from -40 C: 22.0 C
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(220, d.state.inside_temp);
    f = hvac_frame(0, 0, 0);
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(-400, d.state.inside_temp);
    f = hvac_frame(0, 2040, 0);
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(1640, d.state.inside_temp);
    f = hvac_frame(0, 2041, 0); // out of range
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_EQUAL_INT16(1640, d.state.inside_temp);
}

static void test_hvac_other_mux_index_is_ignored(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    for (uint32_t mux = 1; mux <= 3; mux++) {
        const vehicle_can_frame_t f = hvac_frame(mux, 620, 1);
        vehicle_can_decode(&d, &f, 1000);
    }
    TEST_ASSERT_FALSE(d.cabin_temp_seen);
    TEST_ASSERT_FALSE(d.hvac_power_seen);
}

static void test_outside_temperature(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x321, 40, 8, 100, 1000); // 0.5 C per bit from -40 C: 10.0 C
    TEST_ASSERT_EQUAL_INT16(100, d.state.outside_temp);
    decode_signal(&d, 0x321, 40, 8, 1, 1000);
    TEST_ASSERT_EQUAL_INT16(-395, d.state.outside_temp);
    decode_signal(&d, 0x321, 40, 8, 240, 1000);
    TEST_ASSERT_EQUAL_INT16(800, d.state.outside_temp);
    decode_signal(&d, 0x321, 40, 8, 0, 1000);   // not available
    decode_signal(&d, 0x321, 40, 8, 241, 1000); // out of range
    TEST_ASSERT_EQUAL_INT16(800, d.state.outside_temp);
}

static void test_temps_known_needs_both_frames(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x321, 40, 8, 100, 1000);
    TEST_ASSERT_FALSE(d.state.temps_known);
    const vehicle_can_frame_t f = hvac_frame(0, 620, 0);
    vehicle_can_decode(&d, &f, 1000);
    TEST_ASSERT_TRUE(d.state.temps_known);
}

/* -------------------------------------------------------------------------- */
/* Speed and gear time out                                                    */
/* -------------------------------------------------------------------------- */
static void test_speed_and_gear_expire_after_timeout(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x257, 12, 12, 1750, 1000);
    decode_signal(&d, 0x118, 21, 3, 4, 1000);

    TEST_ASSERT_FALSE(vehicle_can_expire(&d, 1000 + VEHICLE_CAN_DRIVE_DATA_TIMEOUT_MS));
    TEST_ASSERT_TRUE(d.state.speed_known);
    TEST_ASSERT_EQUAL_UINT8(4, d.state.gear);

    TEST_ASSERT_TRUE(vehicle_can_expire(&d, 1001 + VEHICLE_CAN_DRIVE_DATA_TIMEOUT_MS));
    TEST_ASSERT_FALSE(d.state.speed_known);
    TEST_ASSERT_EQUAL_UINT16(0, d.state.speed_mph);
    TEST_ASSERT_EQUAL_UINT8(0, d.state.gear);

    TEST_ASSERT_FALSE(vehicle_can_expire(&d, 5000)); // nothing left to change
}

static void test_fresh_data_stops_expiry(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x257, 12, 12, 1750, 1000);
    decode_signal(&d, 0x257, 12, 12, 1750, 2500);
    TEST_ASSERT_FALSE(vehicle_can_expire(&d, 3500));
    TEST_ASSERT_TRUE(d.state.speed_known);
}

static void test_only_stale_value_expires(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x257, 12, 12, 1750, 1000);
    decode_signal(&d, 0x118, 21, 3, 4, 2500);
    TEST_ASSERT_TRUE(vehicle_can_expire(&d, 3500));
    TEST_ASSERT_FALSE(d.state.speed_known);
    TEST_ASSERT_EQUAL_UINT8(4, d.state.gear);
}

static void test_expiry_across_clock_wrap(void) {
    const uint32_t then = 0xFFFFFF00u;
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x257, 12, 12, 1750, then);
    TEST_ASSERT_FALSE(vehicle_can_expire(&d, then + VEHICLE_CAN_DRIVE_DATA_TIMEOUT_MS)); // wraps past 0
    TEST_ASSERT_TRUE(d.state.speed_known);
    TEST_ASSERT_TRUE(vehicle_can_expire(&d, then + VEHICLE_CAN_DRIVE_DATA_TIMEOUT_MS + 1));
    TEST_ASSERT_FALSE(d.state.speed_known);
}

static void test_other_values_never_expire(void) {
    vehicle_can_decoder_t d = new_decoder(LEFT_HAND_DRIVE);
    decode_signal(&d, 0x33A, 48, 7, 85, 1000);
    decode_signal(&d, 0x212, 11, 3, 3, 1000);
    TEST_ASSERT_FALSE(vehicle_can_expire(&d, 1000000));
    TEST_ASSERT_TRUE(d.state.charge_known);
}

void run_can_decode_tests(void) {
    RUN_TEST(test_read_signal_is_little_endian);
    RUN_TEST(test_read_signal_reads_32_bits);
    RUN_TEST(test_read_signal_reads_last_bit);
    RUN_TEST(test_read_signal_rejects_signal_past_frame_end);
    RUN_TEST(test_read_signal_treats_dlc_over_8_as_8);
    RUN_TEST(test_read_signal_rejects_bad_lengths_and_starts);
    RUN_TEST(test_wanted_ids);
    RUN_TEST(test_unknown_id_changes_nothing);
    RUN_TEST(test_speed_from_raw_bytes);
    RUN_TEST(test_speed_zero_and_reversing);
    RUN_TEST(test_speed_not_available_is_ignored);
    RUN_TEST(test_speed_short_frame_is_ignored);
    RUN_TEST(test_gear_values);
    RUN_TEST(test_charge_known_needs_both_frames);
    RUN_TEST(test_charge_out_of_range_is_ignored);
    RUN_TEST(test_not_charging);
    RUN_TEST(test_setpoint_uses_driver_side);
    RUN_TEST(test_setpoint_range);
    RUN_TEST(test_hvac_power_states);
    RUN_TEST(test_hvac_power_out_of_range_is_ignored);
    RUN_TEST(test_climate_known_needs_both_frames);
    RUN_TEST(test_cabin_temperature);
    RUN_TEST(test_hvac_other_mux_index_is_ignored);
    RUN_TEST(test_outside_temperature);
    RUN_TEST(test_temps_known_needs_both_frames);
    RUN_TEST(test_speed_and_gear_expire_after_timeout);
    RUN_TEST(test_fresh_data_stops_expiry);
    RUN_TEST(test_only_stale_value_expires);
    RUN_TEST(test_expiry_across_clock_wrap);
    RUN_TEST(test_other_values_never_expire);
}
