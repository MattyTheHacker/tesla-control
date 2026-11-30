// Tests for main/console_commands.c
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "unity.h"
#include "command_map.h"
#include "console_commands.h"

// Parses a console line given as separate words. Up to 3 words.
static bool parse(GenericCommand_t *out, const char *w0, const char *w1, const char *w2) {
    char *argv[3] = {(char *)w0, (char *)w1, (char *)w2};
    const int argc = w2 != NULL ? 3 : w1 != NULL ? 2 : 1;
    return console_parse_car_command(argc, argv, out);
}

static void assert_parses_to(const char *w0, const char *w1, TargetSystem_e system, uint32_t action_id,
                             int32_t payload) {
    GenericCommand_t out;
    memset(&out, 0xAA, sizeof(out)); // so an unset field can't pass by chance
    TEST_ASSERT_TRUE_MESSAGE(parse(&out, w0, w1, NULL), w0);
    TEST_ASSERT_EQUAL_INT_MESSAGE(system, out.system, w0);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(action_id, out.action_id, w0);
    TEST_ASSERT_EQUAL_INT32_MESSAGE(payload, out.payload, w0);
}

static void assert_rejected(const char *w0, const char *w1, const char *w2) {
    GenericCommand_t out;
    TEST_ASSERT_FALSE(parse(&out, w0, w1, w2));
}

/* -------------------------------------------------------------------------- */
/* Each command                                                               */
/* -------------------------------------------------------------------------- */
static void test_commands_without_argument(void) {
    assert_parses_to("lock", NULL, TARGET_CLOSURE, CLOSURE_ACTION_LOCK, 0);
    assert_parses_to("unlock", NULL, TARGET_CLOSURE, CLOSURE_ACTION_UNLOCK, 0);
    assert_parses_to("trunk", NULL, TARGET_CLOSURE, CLOSURE_ACTION_OPEN_TRUNK, 0);
    assert_parses_to("frunk", NULL, TARGET_CLOSURE, CLOSURE_ACTION_OPEN_FRUNK, 0);
    assert_parses_to("play", NULL, TARGET_MEDIA, MEDIA_ACTION_PLAY_PAUSE, 0);
    assert_parses_to("next", NULL, TARGET_MEDIA, MEDIA_ACTION_NEXT, 0);
    assert_parses_to("prev", NULL, TARGET_MEDIA, MEDIA_ACTION_PREVIOUS, 0);
}

static void test_two_way_commands(void) {
    assert_parses_to("charge-port", "open", TARGET_CLOSURE, CLOSURE_ACTION_CHARGE_PORT, 1);
    assert_parses_to("charge-port", "close", TARGET_CLOSURE, CLOSURE_ACTION_CHARGE_PORT, 0);
    assert_parses_to("windows", "vent", TARGET_CLOSURE, CLOSURE_ACTION_WINDOWS, 1);
    assert_parses_to("windows", "close", TARGET_CLOSURE, CLOSURE_ACTION_WINDOWS, 0);
    assert_parses_to("climate", "on", TARGET_CLIMATE, CLIMATE_ACTION_POWER, 1);
    assert_parses_to("climate", "off", TARGET_CLIMATE, CLIMATE_ACTION_POWER, 0);
    assert_parses_to("defrost", "on", TARGET_CLIMATE, CLIMATE_ACTION_DEFROST, 1);
    assert_parses_to("defrost", "off", TARGET_CLIMATE, CLIMATE_ACTION_DEFROST, 0);
    assert_parses_to("wheel-heat", "on", TARGET_CLIMATE, CLIMATE_ACTION_STEERING_WHEEL_HEAT, 1);
    assert_parses_to("wheel-heat", "off", TARGET_CLIMATE, CLIMATE_ACTION_STEERING_WHEEL_HEAT, 0);
    assert_parses_to("volume", "up", TARGET_MEDIA, MEDIA_ACTION_VOLUME, 1);
    assert_parses_to("volume", "down", TARGET_MEDIA, MEDIA_ACTION_VOLUME, -1);
}

static void test_temperature(void) {
    assert_parses_to("temp", "21.5", TARGET_CLIMATE, CLIMATE_ACTION_SET_TEMP, 215);
    assert_parses_to("temp", "21", TARGET_CLIMATE, CLIMATE_ACTION_SET_TEMP, 210);
    assert_parses_to("temp", "15", TARGET_CLIMATE, CLIMATE_ACTION_SET_TEMP, 150);
    assert_parses_to("temp", "28.0", TARGET_CLIMATE, CLIMATE_ACTION_SET_TEMP, 280);
    assert_parses_to("temp", "015.5", TARGET_CLIMATE, CLIMATE_ACTION_SET_TEMP, 155);
}

static void test_temperature_rejects_bad_values(void) {
    const char *bad[] = {"14.9", "28.1", "0",     "100", "21.55", "21.",  ".5",  "-20",
                         "+21",  "21,5", "21.5C", "abc", "",      "1000", "9999"};
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        GenericCommand_t out;
        TEST_ASSERT_FALSE_MESSAGE(parse(&out, "temp", bad[i], NULL), bad[i]);
    }
}

static void test_seat_heat_levels(void) {
    for (int32_t level = 0; level <= 3; level++) {
        const char word[2] = {(char)('0' + level), '\0'};
        assert_parses_to("seat-heat", word, TARGET_CLIMATE, CLIMATE_ACTION_DRIVER_SEAT_HEAT, level);
    }
    assert_rejected("seat-heat", "4", NULL);
    assert_rejected("seat-heat", "-1", NULL);
    assert_rejected("seat-heat", "01", NULL);
    assert_rejected("seat-heat", "1.0", NULL);
    assert_rejected("seat-heat", "", NULL);
}

/* -------------------------------------------------------------------------- */
/* Bad lines                                                                  */
/* -------------------------------------------------------------------------- */
static void test_wrong_word_is_rejected(void) {
    assert_rejected("climate", "maybe", NULL);
    assert_rejected("climate", "ON", NULL); // words are lower case only
    assert_rejected("charge-port", "on", NULL);
    assert_rejected("windows", "open", NULL);
    assert_rejected("volume", "1", NULL);
}

static void test_missing_or_extra_argument_is_rejected(void) {
    assert_rejected("climate", NULL, NULL);
    assert_rejected("temp", NULL, NULL);
    assert_rejected("climate", "on", "now");
    assert_rejected("lock", "now", NULL);
    assert_rejected("unlock", "1", NULL);
}

static void test_unknown_command_is_rejected(void) {
    assert_rejected("open", NULL, NULL);
    assert_rejected("state", NULL, NULL); // the console's own command, not a car command
    assert_rejected("", NULL, NULL);
    GenericCommand_t out;
    TEST_ASSERT_FALSE(console_parse_car_command(0, NULL, &out));
}

/* -------------------------------------------------------------------------- */
/* The command table                                                          */
/* -------------------------------------------------------------------------- */
static void test_table_names_are_unique_and_findable(void) {
    for (size_t i = 0; i < CONSOLE_CAR_COMMAND_COUNT; i++) {
        const console_car_command_t *c = &CONSOLE_CAR_COMMANDS[i];
        TEST_ASSERT_EQUAL_PTR(c, console_find_car_command(c->name));
        TEST_ASSERT_NOT_NULL(c->help);
        TEST_ASSERT_NULL(strchr(c->name, ' ')); // the console splits on spaces
        TEST_ASSERT_EQUAL(c->arg == CONSOLE_ARG_NONE, c->hint == NULL);
    }
    TEST_ASSERT_NULL(console_find_car_command("nope"));
}

// Every console command, with a valid argument, must be one the command mapping accepts
static void test_every_command_reaches_the_car(void) {
    for (size_t i = 0; i < CONSOLE_CAR_COMMAND_COUNT; i++) {
        const console_car_command_t *c = &CONSOLE_CAR_COMMANDS[i];
        const char *arg = NULL;
        switch (c->arg) {
            case CONSOLE_ARG_NONE:
                break;
            case CONSOLE_ARG_ON_OFF:
                arg = "on";
                break;
            case CONSOLE_ARG_OPEN_CLOSE:
                arg = "open";
                break;
            case CONSOLE_ARG_VENT_CLOSE:
                arg = "vent";
                break;
            case CONSOLE_ARG_TEMP:
                arg = "21.5";
                break;
            case CONSOLE_ARG_LEVEL:
                arg = "2";
                break;
            case CONSOLE_ARG_UP_DOWN:
                arg = "down";
                break;
            default:
                TEST_FAIL_MESSAGE(c->name); // a new argument kind needs a case here
        }
        GenericCommand_t generic;
        TEST_ASSERT_TRUE_MESSAGE(parse(&generic, c->name, arg, NULL), c->name);
        vehicle_ble_cmd_t cmd;
        int32_t value;
        TEST_ASSERT_TRUE_MESSAGE(command_map_to_vehicle(&generic, false, &cmd, &value), c->name);
    }
}

/* -------------------------------------------------------------------------- */
/* console_format_tenths                                                      */
/* -------------------------------------------------------------------------- */
static void test_format_tenths(void) {
    const struct {
        int32_t tenths;
        const char *text;
    } cases[] = {{215, "21.5"},
                 {0, "0.0"},
                 {5, "0.5"},
                 {-5, "-0.5"},
                 {-400, "-40.0"},
                 {1640, "164.0"},
                 {INT32_MIN, "-214748364.8"}};
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        char buf[16];
        console_format_tenths(cases[i].tenths, buf, sizeof(buf));
        TEST_ASSERT_EQUAL_STRING(cases[i].text, buf);
    }
}

static void test_format_tenths_truncates_to_buffer(void) {
    char buf[4];
    console_format_tenths(-215, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("-21", buf);
}

void run_console_commands_tests(void) {
    RUN_TEST(test_commands_without_argument);
    RUN_TEST(test_two_way_commands);
    RUN_TEST(test_temperature);
    RUN_TEST(test_temperature_rejects_bad_values);
    RUN_TEST(test_seat_heat_levels);
    RUN_TEST(test_wrong_word_is_rejected);
    RUN_TEST(test_missing_or_extra_argument_is_rejected);
    RUN_TEST(test_unknown_command_is_rejected);
    RUN_TEST(test_table_names_are_unique_and_findable);
    RUN_TEST(test_every_command_reaches_the_car);
    RUN_TEST(test_format_tenths);
    RUN_TEST(test_format_tenths_truncates_to_buffer);
}
