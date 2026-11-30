// Serial console for bench testing. It is always compiled, so CI checks it, but main.c only
// starts it when CONFIG_TESLA_CONTROL_SERIAL_CONSOLE is set. Otherwise nothing calls it and
// the linker leaves it, and the console component, out of the firmware.

#include "serial_console.h"

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_console.h"
#include "esp_timer.h"
#include "app_events.h"
#include "console_can.h"
#include "console_commands.h"
#include "vehicle_ble.h"
#include "vehicle_can.h"

#define STRINGIFY_(x) #x
#define STRINGIFY(x) STRINGIFY_(x)

#define CAN_IDS_HINT "[<seconds, up to " STRINGIFY(CONSOLE_CAN_IDS_MAX_SECONDS) ">]"
#define CAN_WATCH_HINT "[-t <seconds, up to " STRINGIFY(CONSOLE_CAN_WATCH_MAX_SECONDS) ">] <id> [<id>...]"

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

// Starts a CAN capture, printing why if it can't
static bool start_capture(void) {
    const esp_err_t err = vehicle_can_capture_start();
    if (err != ESP_OK) {
        printf("Can't capture CAN frames (%s). The log shows whether CAN reading started.\n", esp_err_to_name(err));
        return false;
    }
    return true;
}

static void print_dropped(uint32_t dropped) {
    if (dropped > 0) {
        printf("%lu frames were missed because the console couldn't keep up.\n", (unsigned long)dropped);
    }
}

// Lists every CAN ID seen over a few seconds, with its frame count, rate and last frame
static int can_ids_command(int argc, char **argv) {
    uint32_t seconds = CONSOLE_CAN_IDS_DEFAULT_SECONDS;
    if (argc > 2 || (argc == 2 && !console_parse_seconds(argv[1], CONSOLE_CAN_IDS_MAX_SECONDS, &seconds))) {
        printf("Usage: can-ids " CAN_IDS_HINT "\n");
        return 1;
    }
    console_can_list_t *list = calloc(1, sizeof(*list));
    if (list == NULL) {
        printf("Out of memory.\n");
        return 1;
    }
    if (!start_capture()) {
        free(list);
        return 1;
    }

    printf("Listening to the CAN bus for %lu s...\n", (unsigned long)seconds);
    const int64_t end_us = esp_timer_get_time() + (int64_t)seconds * 1000000;
    vehicle_can_frame_t frame;
    while (esp_timer_get_time() < end_us) {
        if (vehicle_can_capture_read(&frame, 100)) {
            console_can_list_add(list, &frame);
        }
    }
    const uint32_t dropped = vehicle_can_capture_stop();

    console_can_list_sort(list);
    char text[CONSOLE_CAN_FRAME_TEXT_LEN];
    char rate[16];
    for (size_t i = 0; i < list->count; i++) {
        console_format_can_frame(&list->ids[i].last, text, sizeof(text));
        console_format_tenths((int32_t)(list->ids[i].count * 10 / seconds), rate, sizeof(rate));
        printf("%-32s %6lu frames, %s/s\n", text, (unsigned long)list->ids[i].count, rate);
    }
    if (list->count == 0) {
        printf("No frames. Check the CAN wiring, and that the car is awake.\n");
    } else {
        printf("%u IDs (in hex), each with its last frame.\n", (unsigned)list->count);
    }
    if (list->unlisted_frames > 0) {
        printf("%lu more frames came from IDs past the first %d, which aren't listed.\n",
               (unsigned long)list->unlisted_frames, CONSOLE_CAN_LIST_MAX_IDS);
    }
    print_dropped(dropped);
    free(list);
    return 0;
}

// Puts console input into non-blocking mode, so key presses can be checked without waiting.
// Returns the flags to restore afterwards, or -1 if the port doesn't allow it.
static int input_nonblocking_begin(void) {
    const int fd = fileno(stdin);
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        return -1;
    }
    return flags;
}

static void input_nonblocking_end(int saved_flags) {
    if (saved_flags >= 0) {
        fcntl(fileno(stdin), F_SETFL, saved_flags);
    }
}

// True if Enter has been pressed. Other keys are read and ignored. Needs non-blocking input.
static bool enter_pressed(void) {
    bool pressed = false;
    char c;
    while (read(fileno(stdin), &c, 1) == 1) {
        pressed = pressed || c == '\r' || c == '\n';
    }
    return pressed;
}

// Prints a frame from each watched ID whenever its data changes
static int can_watch_command(int argc, char **argv) {
    console_can_watch_t watch;
    if (!console_parse_can_watch(argc, argv, &watch)) {
        printf("Usage: can-watch " CAN_WATCH_HINT "\n"
               "IDs are in hex, up to %d of them.\n",
               CONSOLE_CAN_WATCH_MAX_IDS);
        return 1;
    }
    if (!start_capture()) {
        return 1;
    }

    const int saved_flags = input_nonblocking_begin();
    printf("Watching for %lu s. A frame is shown when its data changes.%s\n", (unsigned long)watch.seconds,
           saved_flags >= 0 ? " Press Enter to stop." : "");
    const int64_t start_us = esp_timer_get_time();
    const int64_t end_us = start_us + (int64_t)watch.seconds * 1000000;
    int64_t next_key_check_us = start_us;
    bool stopped = false;
    vehicle_can_frame_t frame;
    char text[CONSOLE_CAN_FRAME_TEXT_LEN];
    for (int64_t now_us = start_us; !stopped && now_us < end_us; now_us = esp_timer_get_time()) {
        if (vehicle_can_capture_read(&frame, 100) && console_can_watch_update(&watch, &frame)) {
            const uint32_t ms = (uint32_t)((esp_timer_get_time() - start_us) / 1000);
            console_format_can_frame(&frame, text, sizeof(text));
            printf("%4lu.%03lu  %s\n", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000), text);
        }
        // Checked every 100 ms at most, as frames can arrive far faster
        if (saved_flags >= 0 && now_us >= next_key_check_us) {
            stopped = enter_pressed();
            next_key_check_us = now_us + 100000;
        }
    }
    const uint32_t dropped = vehicle_can_capture_stop();
    input_nonblocking_end(saved_flags);
    if (stopped) {
        printf("Stopped.\n");
    }

    for (size_t i = 0; i < watch.count; i++) {
        printf("%03lX: %lu frames\n", (unsigned long)watch.ids[i].last.id, (unsigned long)watch.ids[i].count);
    }
    print_dropped(dropped);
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
    const esp_console_cmd_t can_ids = {
        .command = "can-ids",
        .help = "List every CAN ID seen over a few seconds (default " STRINGIFY(
            CONSOLE_CAN_IDS_DEFAULT_SECONDS) " s), with its frame count, rate and last frame",
        .hint = CAN_IDS_HINT,
        .func = can_ids_command,
    };
    const esp_console_cmd_t can_watch = {
        .command = "can-watch",
        .help =
            "Show a frame from each CAN ID given (in hex) whenever its data changes, for a time (default " STRINGIFY(
                CONSOLE_CAN_WATCH_DEFAULT_SECONDS) " s). Press Enter to stop early.",
        .hint = CAN_WATCH_HINT,
        .func = can_watch_command,
    };
    esp_err_t err = esp_console_cmd_register(&state);
    if (err == ESP_OK) {
        err = esp_console_cmd_register(&can_ids);
    }
    if (err == ESP_OK) {
        err = esp_console_cmd_register(&can_watch);
    }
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
