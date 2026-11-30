# command_map.c and console_commands.c are built from the project's main folder, as the project's
# main component can't be built for the linux target. Only the header of vehicle_ble is used.
idf_component_register(SRCS "test_main.c" "test_can_decode.c" "test_command_map.c" "test_console_commands.c"
                            "../../../main/command_map.c" "../../../main/console_commands.c"
                       PRIV_INCLUDE_DIRS "../../../main" "../../../components/vehicle_ble/include"
                       PRIV_REQUIRES unity vehicle_can)
