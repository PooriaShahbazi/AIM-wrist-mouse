idf_component_register(
    SRCS "main.c" "mpu6050.c" "fusion.c" "pads.c" "ble_mouse.c" "battery.c" "status_led.c"
    INCLUDE_DIRS "."
    REQUIRES bt nvs_flash esp_driver_i2c esp_driver_gpio esp_adc esp_timer
)
