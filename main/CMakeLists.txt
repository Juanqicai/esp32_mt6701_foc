idf_component_register(SRCS "main.c"
                            "../usr/foc/esp32_s3_foc.c"
                            "../usr/mt6701/mt6701.c"
                    PRIV_REQUIRES driver
                                  esp_driver_mcpwm
                                  esp_driver_pcnt
                    INCLUDE_DIRS ""
                                  "../usr/foc"
                                  "../usr/usr_config"
                                  "../usr/mt6701")
