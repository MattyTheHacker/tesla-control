# This tells CMake the minimum version required
cmake_minimum_required(VERSION 3.16)

# Include the core ESP-IDF build system
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Name your project
project(tesla_control)
