// The serial console's car commands: names, help text and argument parsing. Kept apart from
// the console itself, with no ESP-IDF calls, so it can be tested on a PC (see test/host).
#ifndef CONSOLE_COMMANDS_H
#define CONSOLE_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_events.h"

// What a command's one argument can be, and the payload each value gives
typedef enum {
    CONSOLE_ARG_NONE,
    CONSOLE_ARG_ON_OFF,     // on = 1, off = 0
    CONSOLE_ARG_OPEN_CLOSE, // open = 1, close = 0
    CONSOLE_ARG_VENT_CLOSE, // vent = 1, close = 0
    CONSOLE_ARG_TEMP,       // degrees C, 15 to 28 with up to one decimal place = tenths of a degree
    CONSOLE_ARG_LEVEL,      // 0 to 3
    CONSOLE_ARG_UP_DOWN,    // up = 1, down = -1
} console_arg_t;

typedef struct {
    const char *name;
    const char *hint; // the argument as shown in help, NULL if there is none
    const char *help;
    TargetSystem_e system;
    uint32_t action_id;
    console_arg_t arg;
} console_car_command_t;

extern const console_car_command_t CONSOLE_CAR_COMMANDS[];
extern const size_t CONSOLE_CAR_COMMAND_COUNT;

// Returns the command with this name, or NULL
const console_car_command_t *console_find_car_command(const char *name);

// Turns a console line, split into words with argv[0] the command name, into a command for the
// command queue. Returns false for an unknown command or a missing, extra or invalid argument.
bool console_parse_car_command(int argc, char *const argv[], GenericCommand_t *out);

// Writes tenths of a degree as degrees with one decimal place, for example -5 as "-0.5"
void console_format_tenths(int32_t tenths, char *buf, size_t len);

#endif // CONSOLE_COMMANDS_H
