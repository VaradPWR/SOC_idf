idf_component_register(SRCS "main.cc" "soc_estimator.cc"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_i2c esp_timer)
