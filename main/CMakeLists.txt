# Register the main application component and link the custom components
# As you build out the ble, crypto, and hardware folders, you add them to REQUIRES
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES nvs_flash freertos tesla_crypto tesla_proto esp_driver_twai)
