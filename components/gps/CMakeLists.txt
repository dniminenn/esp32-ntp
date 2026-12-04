idf_component_register(SRCS "gps.cpp" "tcxo.c" INCLUDE_DIRS "." REQUIRES driver esp_driver_gpio esp_driver_uart esp_timer config esp_driver_mcpwm nvs_flash)




