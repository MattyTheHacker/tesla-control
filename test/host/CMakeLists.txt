# Host tests: built for ESP-IDF's linux target and run on a Linux or macOS PC, not the board.
# They test the CAN decoding (components/vehicle_can) and the command mapping
# (main/command_map.c). See "Tests" in the README.
cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/vehicle_can")
set(COMPONENTS main) # build only main and what it needs, not every ESP-IDF component
project(tesla_control_host_test)
