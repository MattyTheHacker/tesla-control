// A command line on the ESP-IDF console port (the board's UART USB port) for bench testing:
// shows the car state and sends any car command, including unlock.
#ifndef SERIAL_CONSOLE_H
#define SERIAL_CONSOLE_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Starts the console on a task of its own. Car commands go on command_queue as GenericCommand_t,
// like commands from any other input. main.c calls this only when
// CONFIG_TESLA_CONTROL_SERIAL_CONSOLE is set; anyone with a cable to the port can use it.
esp_err_t serial_console_start(QueueHandle_t command_queue);

#endif // SERIAL_CONSOLE_H
