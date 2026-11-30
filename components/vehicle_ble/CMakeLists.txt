# BLE link to the car (NimBLE) that runs the tesla-ble library
idf_component_register(SRCS "vehicle_ble.cpp"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES tesla_ble bt nvs_flash esp_timer)
