idf_component_register(
    SRCS "corep4x_board.c" "corep4x_display.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c esp_lcd
    PRIV_REQUIRES esp_lcd_st7102 esp_hw_support esp_mm log freertos
)
