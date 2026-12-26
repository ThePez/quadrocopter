idf_component_register(SRCS "epd.c"
                    PRIV_REQUIRES esp_driver_spi esp_driver_gpio common_functions
                    INCLUDE_DIRS ".")
