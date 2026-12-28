idf_component_register(SRCS "imu.cpp"
                    REQUIRES esp32_BNO08x esp_driver_gpio esp_driver_spi
                    INCLUDE_DIRS ".")