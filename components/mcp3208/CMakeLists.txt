idf_component_register(SRCS "mcp3208.c"
                    REQUIRES esp_driver_spi esp_driver_gpio
                    PRIV_REQUIRES common_functions
                    INCLUDE_DIRS ".")
