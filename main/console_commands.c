#include "console_commands.h"

#include <stdio.h>
#include <string.h>

// The car's cabin temperature range, 15.0 to 28.0 C, in tenths of a degree
#define MIN_TEMP_TENTHS 150
#define MAX_TEMP_TENTHS 280
#define MAX_SEAT_HEAT_LEVEL 3

const console_car_command_t CONSOLE_CAR_COMMANDS[] = {
    {"lock", NULL, "Lock the car", TARGET_CLOSURE, CLOSURE_ACTION_LOCK, CONSOLE_ARG_NONE},
    {"unlock", NULL, "Unlock the car", TARGET_CLOSURE, CLOSURE_ACTION_UNLOCK, CONSOLE_ARG_NONE},
    {"trunk", NULL, "Open the boot", TARGET_CLOSURE, CLOSURE_ACTION_OPEN_TRUNK, CONSOLE_ARG_NONE},
    {"frunk", NULL, "Open the frunk", TARGET_CLOSURE, CLOSURE_ACTION_OPEN_FRUNK, CONSOLE_ARG_NONE},
    {"charge-port", "open|close", "Open or close the charge port", TARGET_CLOSURE, CLOSURE_ACTION_CHARGE_PORT,
     CONSOLE_ARG_OPEN_CLOSE},
    {"windows", "vent|close", "Vent or close the windows", TARGET_CLOSURE, CLOSURE_ACTION_WINDOWS,
     CONSOLE_ARG_VENT_CLOSE},
    {"climate", "on|off", "Turn the climate on or off", TARGET_CLIMATE, CLIMATE_ACTION_POWER, CONSOLE_ARG_ON_OFF},
    {"temp", "<15.0-28.0>", "Set the cabin temperature in degrees C", TARGET_CLIMATE, CLIMATE_ACTION_SET_TEMP,
     CONSOLE_ARG_TEMP},
    {"defrost", "on|off", "Turn defrost on or off", TARGET_CLIMATE, CLIMATE_ACTION_DEFROST, CONSOLE_ARG_ON_OFF},
    {"wheel-heat", "on|off", "Turn the steering wheel heater on or off", TARGET_CLIMATE,
     CLIMATE_ACTION_STEERING_WHEEL_HEAT, CONSOLE_ARG_ON_OFF},
    {"seat-heat", "<0-3>", "Set the driver's seat heater level (0 is off)", TARGET_CLIMATE,
     CLIMATE_ACTION_DRIVER_SEAT_HEAT, CONSOLE_ARG_LEVEL},
    {"play", NULL, "Play or pause the media", TARGET_MEDIA, MEDIA_ACTION_PLAY_PAUSE, CONSOLE_ARG_NONE},
    {"next", NULL, "Next track", TARGET_MEDIA, MEDIA_ACTION_NEXT, CONSOLE_ARG_NONE},
    {"prev", NULL, "Previous track", TARGET_MEDIA, MEDIA_ACTION_PREVIOUS, CONSOLE_ARG_NONE},
    {"volume", "up|down", "Turn the volume up or down one step", TARGET_MEDIA, MEDIA_ACTION_VOLUME,
     CONSOLE_ARG_UP_DOWN},
};
const size_t CONSOLE_CAR_COMMAND_COUNT = sizeof(CONSOLE_CAR_COMMANDS) / sizeof(CONSOLE_CAR_COMMANDS[0]);

const console_car_command_t *console_find_car_command(const char *name) {
    for (size_t i = 0; i < CONSOLE_CAR_COMMAND_COUNT; i++) {
        if (strcmp(CONSOLE_CAR_COMMANDS[i].name, name) == 0) {
            return &CONSOLE_CAR_COMMANDS[i];
        }
    }
    return NULL;
}

// Sets *out to 1 if word is one, 0 if it is zero. Returns false if it is neither.
static bool pick(const char *word, const char *one, const char *zero, int32_t *out) {
    if (strcmp(word, one) == 0) {
        *out = 1;
        return true;
    }
    if (strcmp(word, zero) == 0) {
        *out = 0;
        return true;
    }
    return false;
}

// Parses a whole number of degrees with up to one decimal place ("21", "21.5") into tenths.
// Anything else, including a sign, is rejected.
static bool parse_tenths(const char *s, int32_t *out) {
    int32_t whole = 0;
    int digits = 0;
    for (; *s >= '0' && *s <= '9'; s++) {
        if (++digits > 3) {
            return false;
        }
        whole = whole * 10 + (*s - '0');
    }
    if (digits == 0) {
        return false;
    }
    int32_t tenth = 0;
    if (*s == '.') {
        s++;
        if (*s < '0' || *s > '9') {
            return false;
        }
        tenth = *s - '0';
        s++;
    }
    if (*s != '\0') {
        return false;
    }
    *out = whole * 10 + tenth;
    return true;
}

bool console_parse_car_command(int argc, char *const argv[], GenericCommand_t *out) {
    if (argc < 1) {
        return false;
    }
    const console_car_command_t *c = console_find_car_command(argv[0]);
    if (c == NULL || argc != (c->arg == CONSOLE_ARG_NONE ? 1 : 2)) {
        return false;
    }

    int32_t payload = 0;
    switch (c->arg) {
        case CONSOLE_ARG_NONE:
            break;
        case CONSOLE_ARG_ON_OFF:
            if (!pick(argv[1], "on", "off", &payload)) {
                return false;
            }
            break;
        case CONSOLE_ARG_OPEN_CLOSE:
            if (!pick(argv[1], "open", "close", &payload)) {
                return false;
            }
            break;
        case CONSOLE_ARG_VENT_CLOSE:
            if (!pick(argv[1], "vent", "close", &payload)) {
                return false;
            }
            break;
        case CONSOLE_ARG_TEMP:
            if (!parse_tenths(argv[1], &payload) || payload < MIN_TEMP_TENTHS || payload > MAX_TEMP_TENTHS) {
                return false;
            }
            break;
        case CONSOLE_ARG_LEVEL:
            if (argv[1][0] < '0' || argv[1][0] > '0' + MAX_SEAT_HEAT_LEVEL || argv[1][1] != '\0') {
                return false;
            }
            payload = argv[1][0] - '0';
            break;
        case CONSOLE_ARG_UP_DOWN:
            if (strcmp(argv[1], "up") == 0) {
                payload = 1;
            } else if (strcmp(argv[1], "down") == 0) {
                payload = -1;
            } else {
                return false;
            }
            break;
        default:
            return false;
    }

    out->system = c->system;
    out->action_id = c->action_id;
    out->payload = payload;
    return true;
}

void console_format_tenths(int32_t tenths, char *buf, size_t len) {
    // Unsigned, so even INT32_MIN can't overflow
    const uint32_t magnitude = tenths < 0 ? 0u - (uint32_t)tenths : (uint32_t)tenths;
    snprintf(buf, len, "%s%lu.%lu", tenths < 0 ? "-" : "", (unsigned long)(magnitude / 10),
             (unsigned long)(magnitude % 10));
}
