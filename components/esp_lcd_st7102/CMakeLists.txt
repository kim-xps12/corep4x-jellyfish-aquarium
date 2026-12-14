# Copied from M5CoreP4X-UserDemo (components/m5_corep4_component/third_party_component/esp_lcd_st7102),
# which is based on espressif/esp-iot-solution components/display/lcd/esp_lcd_st7102 (Apache-2.0).
# Modified: removed the espressif/cmake_utilities dependency (package_manager include).
idf_component_register(SRCS "esp_lcd_st7102.c" INCLUDE_DIRS "include" PRIV_REQUIRES "driver" "esp_driver_gpio" REQUIRES "esp_lcd")
