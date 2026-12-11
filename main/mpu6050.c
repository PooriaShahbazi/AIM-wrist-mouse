#include "mpu6050.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

#define ACC_LSB_PER_G    16384.0f /* +-2 g      */
#define GYRO_LSB_PER_DPS 65.5f    /* +-500 dps  */
#define I2C_TIMEOUT_MS   20

static const char *TAG = "mpu6050";
static i2c_master_dev_handle_t s_dev;

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, I2C_TIMEOUT_MS);
}

esp_err_t mpu6050_init(int sda, int scl, uint8_t addr, uint32_t freq_hz)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,
        .sda_io_num = sda,
        .scl_io_num = scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true, /* most breakouts also have 4k7/10k */
    };
    i2c_master_bus_handle_t bus;
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus);
    if (err != ESP_OK) {
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = freq_hz,
    };
    err = i2c_master_bus_add_device(bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t who = 0;
    err = read_regs(REG_WHO_AM_I, &who, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "no answer at 0x%02X — check SDA/SCL wiring", addr);
        return err;
    }
    if (who != 0x68) {
        /* Clones (MPU6500/6050 knock-offs) report 0x70, 0x72, 0x98 ... */
        ESP_LOGW(TAG, "WHO_AM_I = 0x%02X (expected 0x68), continuing anyway", who);
    }

    err = write_reg(REG_PWR_MGMT_1, 0x80);              /* reset            */
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(100));
    err = write_reg(REG_PWR_MGMT_1, 0x01);              /* wake, PLL gyro X */
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(10));
    err = write_reg(REG_CONFIG, 0x03);                  /* DLPF 44 Hz, 1 kHz */
    if (err != ESP_OK) return err;
    err = write_reg(REG_SMPLRT_DIV, 4);                 /* 1 kHz / 5 = 200 Hz */
    if (err != ESP_OK) return err;
    err = write_reg(REG_GYRO_CONFIG, 0x08);             /* +-500 dps        */
    if (err != ESP_OK) return err;
    err = write_reg(REG_ACCEL_CONFIG, 0x00);            /* +-2 g            */
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "ready (WHO_AM_I 0x%02X)", who);
    return ESP_OK;
}

esp_err_t mpu6050_read(mpu6050_sample_t *out)
{
    uint8_t raw[14];
    esp_err_t err = read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }
    for (int i = 0; i < 3; i++) {
        int16_t a = (int16_t)((raw[2 * i] << 8) | raw[2 * i + 1]);
        int16_t g = (int16_t)((raw[8 + 2 * i] << 8) | raw[8 + 2 * i + 1]);
        out->acc[i] = a / ACC_LSB_PER_G;
        out->gyro[i] = g / GYRO_LSB_PER_DPS;
    }
    return ESP_OK;
}
