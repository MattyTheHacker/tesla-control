// Tests for main/command_map.c
#include <stddef.h>
#include <stdint.h>
#include "unity.h"
#include "command_map.h"

#define LEFT_HAND_DRIVE false
#define RIGHT_HAND_DRIVE true

typedef struct {
    bool ok;
    vehicle_ble_cmd_t cmd;
    int32_t value;
} mapped_t;

static mapped_t map(TargetSystem_e system, uint32_t action_id, int32_t payload, bool right_hand_drive) {
    const GenericCommand_t in = {.system = system, .action_id = action_id, .payload = payload};
    mapped_t out = {.cmd = (vehicle_ble_cmd_t)-1, .value = -12345}; // markers to spot unset outputs
    out.ok = command_map_to_vehicle(&in, right_hand_drive, &out.cmd, &out.value);
    return out;
}

static void assert_maps_to(mapped_t got, vehicle_ble_cmd_t cmd, int32_t value) {
    TEST_ASSERT_TRUE(got.ok);
    TEST_ASSERT_EQUAL_INT(cmd, got.cmd);
    TEST_ASSERT_EQUAL_INT32(value, got.value);
}

/* -------------------------------------------------------------------------- */
/* Climate: the payload is passed on as the value                             */
/* -------------------------------------------------------------------------- */
static void test_climate_commands(void) {
    assert_maps_to(map(TARGET_CLIMATE, CLIMATE_ACTION_POWER, 1, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_CLIMATE, 1);
    assert_maps_to(map(TARGET_CLIMATE, CLIMATE_ACTION_POWER, 0, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_CLIMATE, 0);
    assert_maps_to(map(TARGET_CLIMATE, CLIMATE_ACTION_SET_TEMP, 215, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_CLIMATE_TEMP,
                   215);
    assert_maps_to(map(TARGET_CLIMATE, CLIMATE_ACTION_DEFROST, 1, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_DEFROST, 1);
    assert_maps_to(map(TARGET_CLIMATE, CLIMATE_ACTION_STEERING_WHEEL_HEAT, 1, LEFT_HAND_DRIVE),
                   VEHICLE_BLE_CMD_STEERING_WHEEL_HEAT, 1);
}

static void test_driver_seat_heat_follows_drive_side(void) {
    assert_maps_to(map(TARGET_CLIMATE, CLIMATE_ACTION_DRIVER_SEAT_HEAT, 3, LEFT_HAND_DRIVE),
                   VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_LEFT, 3);
    assert_maps_to(map(TARGET_CLIMATE, CLIMATE_ACTION_DRIVER_SEAT_HEAT, 2, RIGHT_HAND_DRIVE),
                   VEHICLE_BLE_CMD_SEAT_HEAT_FRONT_RIGHT, 2);
}

static void test_unknown_climate_action_is_rejected(void) {
    TEST_ASSERT_FALSE(map(TARGET_CLIMATE, CLIMATE_ACTION_DRIVER_SEAT_HEAT + 1, 1, LEFT_HAND_DRIVE).ok);
}

/* -------------------------------------------------------------------------- */
/* Closures: the value is always 0                                            */
/* -------------------------------------------------------------------------- */
static void test_closure_commands_ignore_payload(void) {
    assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_LOCK, 7, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_LOCK, 0);
    assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_UNLOCK, 7, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_UNLOCK, 0);
    assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_OPEN_TRUNK, 7, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_OPEN_TRUNK, 0);
    assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_OPEN_FRUNK, 7, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_OPEN_FRUNK, 0);
}

static void test_lock_payload_never_unlocks(void) {
    // UNLOCK is a separate action, so no payload sent with LOCK can unlock the car
    const int32_t payloads[] = {0, 1, -1, 2, INT32_MAX, INT32_MIN};
    for (size_t i = 0; i < sizeof(payloads) / sizeof(payloads[0]); i++) {
        assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_LOCK, payloads[i], LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_LOCK, 0);
    }
}

static void test_charge_port_and_windows(void) {
    assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_CHARGE_PORT, 1, LEFT_HAND_DRIVE),
                   VEHICLE_BLE_CMD_OPEN_CHARGE_PORT, 0);
    assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_CHARGE_PORT, 0, LEFT_HAND_DRIVE),
                   VEHICLE_BLE_CMD_CLOSE_CHARGE_PORT, 0);
    assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_WINDOWS, 1, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_VENT_WINDOWS, 0);
    assert_maps_to(map(TARGET_CLOSURE, CLOSURE_ACTION_WINDOWS, 0, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_CLOSE_WINDOWS, 0);
}

static void test_on_off_payload_must_be_0_or_1(void) {
    TEST_ASSERT_FALSE(map(TARGET_CLOSURE, CLOSURE_ACTION_CHARGE_PORT, 2, LEFT_HAND_DRIVE).ok);
    TEST_ASSERT_FALSE(map(TARGET_CLOSURE, CLOSURE_ACTION_CHARGE_PORT, -1, LEFT_HAND_DRIVE).ok);
    TEST_ASSERT_FALSE(map(TARGET_CLOSURE, CLOSURE_ACTION_WINDOWS, 2, LEFT_HAND_DRIVE).ok);
    TEST_ASSERT_FALSE(map(TARGET_CLOSURE, CLOSURE_ACTION_WINDOWS, -1, LEFT_HAND_DRIVE).ok);
}

static void test_unknown_closure_action_is_rejected(void) {
    TEST_ASSERT_FALSE(map(TARGET_CLOSURE, CLOSURE_ACTION_WINDOWS + 1, 0, LEFT_HAND_DRIVE).ok);
}

/* -------------------------------------------------------------------------- */
/* Media: the value is always 0                                               */
/* -------------------------------------------------------------------------- */
static void test_media_commands(void) {
    assert_maps_to(map(TARGET_MEDIA, MEDIA_ACTION_PLAY_PAUSE, 5, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_MEDIA_PLAY_PAUSE, 0);
    assert_maps_to(map(TARGET_MEDIA, MEDIA_ACTION_NEXT, 5, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_MEDIA_NEXT, 0);
    assert_maps_to(map(TARGET_MEDIA, MEDIA_ACTION_PREVIOUS, 5, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_MEDIA_PREVIOUS, 0);
}

static void test_volume_direction(void) {
    assert_maps_to(map(TARGET_MEDIA, MEDIA_ACTION_VOLUME, 1, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_VOLUME_UP, 0);
    assert_maps_to(map(TARGET_MEDIA, MEDIA_ACTION_VOLUME, 10, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_VOLUME_UP, 0);
    assert_maps_to(map(TARGET_MEDIA, MEDIA_ACTION_VOLUME, -1, LEFT_HAND_DRIVE), VEHICLE_BLE_CMD_VOLUME_DOWN, 0);
    TEST_ASSERT_FALSE(map(TARGET_MEDIA, MEDIA_ACTION_VOLUME, 0, LEFT_HAND_DRIVE).ok);
}

static void test_unknown_media_action_is_rejected(void) {
    TEST_ASSERT_FALSE(map(TARGET_MEDIA, MEDIA_ACTION_VOLUME + 1, 1, LEFT_HAND_DRIVE).ok);
}

/* -------------------------------------------------------------------------- */
/* Systems with no commands                                                   */
/* -------------------------------------------------------------------------- */
static void test_drive_and_unknown_systems_are_rejected(void) {
    TEST_ASSERT_FALSE(map(TARGET_DRIVE, 0, 0, LEFT_HAND_DRIVE).ok);
    TEST_ASSERT_FALSE(map((TargetSystem_e)(TARGET_DRIVE + 1), 0, 0, LEFT_HAND_DRIVE).ok);
}

void run_command_map_tests(void) {
    RUN_TEST(test_climate_commands);
    RUN_TEST(test_driver_seat_heat_follows_drive_side);
    RUN_TEST(test_unknown_climate_action_is_rejected);
    RUN_TEST(test_closure_commands_ignore_payload);
    RUN_TEST(test_lock_payload_never_unlocks);
    RUN_TEST(test_charge_port_and_windows);
    RUN_TEST(test_on_off_payload_must_be_0_or_1);
    RUN_TEST(test_unknown_closure_action_is_rejected);
    RUN_TEST(test_media_commands);
    RUN_TEST(test_volume_direction);
    RUN_TEST(test_unknown_media_action_is_rejected);
    RUN_TEST(test_drive_and_unknown_systems_are_rejected);
}
