idf_component_register(SRCS "motors/motor_control_source.c"
                            "drone_main.c"
                            "motors/dshot/dshot_esc_encoder.c"
                            "drone_source.c"
                            "receiver/RC_Controller_Source.c"
                            "receiver/nRF24L01_PLUS_driver/SPI/SPI_Driver_Source.c"
                            "receiver/nRF24L01_PLUS_driver/nRF24L01_PLUS_Source.c"
                    INCLUDE_DIRS ".")
