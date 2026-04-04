idf_component_register(SRCS "crypto_manager.c"
                       INCLUDE_DIRS "."
                       REQUIRES mbedtls nvs_flash)
