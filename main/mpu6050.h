/* Minimal MPU6050 driver (ESP-IDF i2c_master API) */
#pragma once

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    float acc[3];   /* g      */
    float gyro[3];  /* deg/s  */
} mpu6050_sample_t;

/* Set up the I2C bus and configure the sensor: 200 Hz, DLPF 44 Hz,
 * gyro +-500 deg/s, accel +-2 g. */
esp_err_t mpu6050_init(int sda, int scl, uint8_t addr, uint32_t freq_hz);

/* Read one accel + gyro sample. */
esp_err_t mpu6050_read(mpu6050_sample_t *out);
