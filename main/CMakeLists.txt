# Register the main application component and link the custom components
# As you build out the ble, crypto, and hardware folders, you add them to REQUIRES
idf_component_register(SRCS "main.c" "command_map.c" "console_commands.c" "console_can.c" "serial_console.c"
                       INCLUDE_DIRS "."
                       REQUIRES nvs_flash freertos vehicle_ble vehicle_can console esp_timer)
