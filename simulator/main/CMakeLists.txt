idf_component_register(SRCS "main.c" "p1sim.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_uart esp_driver_gpio esp_timer)
