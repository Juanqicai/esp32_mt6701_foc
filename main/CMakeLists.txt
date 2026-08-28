idf_component_register(SRCS "main.cpp"
                            "open_loop_test.cpp"
                            "speed_autotune.cpp"
                            "../usr/motor/Motor.cpp"
                            "../usr/motor/motor.c"
                            "../usr/foc/esp32_s3_foc.c"
                            "../usr/mt6701/mt6701.c"
                    PRIV_REQUIRES esp_driver_gpio
                                  esp_driver_mcpwm
                                  esp_driver_spi
                                  esp_timer
                    INCLUDE_DIRS ""
                                  "../usr/motor"
                                  "../usr/foc"
                                  "../config"
                                  "../usr/mt6701")

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_20)
