// Serial console for bench testing. It is always compiled, so CI checks it, but main.c only
// starts it when CONFIG_TESLA_CONTROL_SERIAL_CONSOLE is set. Otherwise nothing calls it and
// the linker leaves it, and the console component, out of the firmware.

#include "serial_console.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_console.h"
#include "app_events.h"
#include "console_commands.h"
#include "vehicle_ble.h"

static QueueHandle_t s_command_queue;

// Runs any of the car commands in CONSOLE_CAR_COMMANDS; argv[0] says which
static int car_command(int argc, char **argv) {
    GenericCommand_t cmd;
    if (!console_parse_car_command(argc, argv, &cmd)) {
        const console_car_command_t *c = console_find_car_command(argv[0]);
        const bool has_hint = c != NULL && c->hint != NULL;
        printf("Usage: %s%s%s\n", argv[0], has_hint ? " " : "", has_hint ? c->hint : "");
        return 1;
    }
    if (!vehicle_ble_is_connected()) {
        printf("Not connected to the car yet, so nothing was sent. The log shows the BLE link status.\n");
        return 1;
    }
    if (xQueueSend(s_command_queue, &cmd, pdMS_TO_TICKS(100)) != pdTRUE) {
        printf("The command queue is full, so nothing was sent. Try again.\n");
        return 1;
    }
    printf("Sent. The result appears in the log.\n");
    return 0;
}

static const char *yes_no(bool known, bool value) {
    if (!known) {
        return "unknown";
    }
    return value ? "yes" : "no";
}

static int state_command(int argc, char **argv) {
    (void)argc;
    (void)argv;
    VehicleState_t s;
    if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        printf("The car state is busy. Try again.\n");
        return 1;
    }
    s = g_current_vehicle_state;
    xSemaphoreGive(g_state_mutex);

    static const char *const GEARS[] = {"unknown", "P", "R", "N", "D"};
    char a[16];
    char b[16];
    printf("BLE link: %s\n", vehicle_ble_is_connected() ? "connected" : "not connected");
    printf("Locked:   %s\n", yes_no(s.lock_known, s.locked));
    printf("Asleep:   %s\n", yes_no(s.sleep_known, s.asleep));
    if (s.speed_known) {
        printf("Speed:    %u mph\n", (unsigned)s.speed_mph);
    } else {
        printf("Speed:    unknown\n");
    }
    printf("Gear:     %s\n", s.gear < sizeof(GEARS) / sizeof(GEARS[0]) ? GEARS[s.gear] : "unknown");
    if (s.charge_known) {
        printf("Battery:  %d%%, %s\n", s.soc_percent, s.charging ? "charging" : "not charging");
    } else {
        printf("Battery:  unknown\n");
    }
    if (s.climate_known) {
        console_format_tenths(s.driver_temp_setpoint, a, sizeof(a));
        printf("Climate:  %s, set to %s C\n", s.hvac_is_on ? "on" : "off", a);
    } else {
        printf("Climate:  unknown\n");
    }
    if (s.temps_known) {
        console_format_tenths(s.inside_temp, a, sizeof(a));
        console_format_tenths(s.outside_temp, b, sizeof(b));
        printf("Temps:    inside %s C, outside %s C\n", a, b);
    } else {
        printf("Temps:    unknown\n");
    }
    printf("(CAN values keep their last reading while the car sleeps)\n");
    return 0;
}

esp_err_t serial_console_start(QueueHandle_t command_queue) {
    if (command_queue == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_command_queue = command_queue;

    // Register the commands first, as ESP-IDF's console example does. ESP-IDF v6.1.1 allows that
    // before the console is set up, and creating the REPL below adds the "help" command.
    const esp_console_cmd_t state = {
        .command = "state",
        .help = "Show the car state",
        .func = state_command,
    };
    esp_err_t err = esp_console_cmd_register(&state);
    for (size_t i = 0; err == ESP_OK && i < CONSOLE_CAR_COMMAND_COUNT; i++) {
        const esp_console_cmd_t cmd = {
            .command = CONSOLE_CAR_COMMANDS[i].name,
            .help = CONSOLE_CAR_COMMANDS[i].help,
            .hint = CONSOLE_CAR_COMMANDS[i].hint,
            .func = car_command,
        };
        err = esp_console_cmd_register(&cmd);
    }
    if (err != ESP_OK) {
        return err;
    }

    // Uses whichever port the ESP-IDF console is set to (UART0 here)
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "tesla> ";
    esp_console_repl_t *repl = NULL;
    err = esp_console_new_repl_stdio(&repl_config, &repl);
    if (err != ESP_OK) {
        return err;
    }
    return esp_console_start_repl(repl);
}
