idf_component_register(SRCS "epd.c"
                    REQUIRES esp_driver_spi esp_driver_gpio
                    PRIV_REQUIRES common_functions
                    INCLUDE_DIRS ".")
