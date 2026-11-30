# Reads the car's CAN bus (listen-only). The linux target, used by the host tests in
# test/host, builds only the decoding, which has no hardware or FreeRTOS calls.
idf_build_get_property(target IDF_TARGET)

if(target STREQUAL "linux")
    idf_component_register(SRCS "vehicle_can_decode.c"
                           INCLUDE_DIRS "include")
    target_link_libraries(${COMPONENT_LIB} PRIVATE m) # lroundf; on chip targets the C library brings it
else()
    idf_component_register(SRCS "vehicle_can.c" "vehicle_can_decode.c"
                           INCLUDE_DIRS "include"
                           REQUIRES esp_hal_gpio
                           PRIV_REQUIRES esp_driver_twai esp_timer)
endif()
