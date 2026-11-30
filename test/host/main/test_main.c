// Runs every host test, then exits with 0 if they all passed or 1 if any failed.
#include <stdlib.h>
#include "unity.h"

void run_can_decode_tests(void);
void run_command_map_tests(void);
void run_console_commands_tests(void);
void run_console_can_tests(void);

void app_main(void) {
    UNITY_BEGIN();
    run_can_decode_tests();
    run_command_map_tests();
    run_console_commands_tests();
    run_console_can_tests();
    exit(UNITY_END() == 0 ? EXIT_SUCCESS : EXIT_FAILURE);
}
