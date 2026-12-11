/*
 * A.I.M. — wearable air mouse
 * Seeed XIAO ESP32-C6 + MPU6050 + four finger pads, Bluetooth LE HID mouse.
 *
 *   thumb  = common contact (GND)
 *   index  touches thumb -> cursor moves with your hand
 *   middle touches thumb -> left click (hold = drag)
 *   ring   touches thumb -> right click
 */
#include <math.h>
#include <stdlib.h>

#include "aim_config.h"
#include "battery.h"
#include "ble_mouse.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "fusion.h"
#include "mpu6050.h"
#include "nvs_flash.h"
#include "pads.h"
#include "status_led.h"

static const char *TAG = "aim";

static float s_gyro_bias[3];

/* ------------------------------------------------------------------ */

static void antenna_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << AIM_PIN_RF_SWITCH_EN) | (1ULL << AIM_PIN_ANT_SELECT),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&cfg);
    gpio_set_level(AIM_PIN_RF_SWITCH_EN, 0);                 /* enable RF switch */
    gpio_set_level(AIM_PIN_ANT_SELECT, AIM_USE_EXTERNAL_ANTENNA ? 1 : 0);
}

/* Average the gyro while the hand is still to find its zero offset. */
static void calibrate_gyro(void)
{
    status_led_set(LED_CALIBRATING);
    ESP_LOGI(TAG, "calibrating gyro — keep your hand still");

    for (int attempt = 0; attempt < 5; attempt++) {
        float sum[3] = { 0 }, lo[3], hi[3];
        int n = 0;
        for (int i = 0; i < 3; i++) {
            lo[i] = 1e9f;
            hi[i] = -1e9f;
        }

        TickType_t wake = xTaskGetTickCount();
        while (n < AIM_CALIBRATION_SAMPLES) {
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / AIM_SAMPLE_RATE_HZ));
            mpu6050_sample_t s;
            if (mpu6050_read(&s) != ESP_OK) continue;
            for (int i = 0; i < 3; i++) {
                sum[i] += s.gyro[i];
                if (s.gyro[i] < lo[i]) lo[i] = s.gyro[i];
                if (s.gyro[i] > hi[i]) hi[i] = s.gyro[i];
            }
            n++;
        }

        bool still = true;
        for (int i = 0; i < 3; i++) {
            s_gyro_bias[i] = sum[i] / n;
            if (hi[i] - lo[i] > 2.0f * AIM_CALIBRATION_MAX_DPS) still = false;
        }
        if (still) {
            ESP_LOGI(TAG, "gyro bias %.2f %.2f %.2f dps",
                     s_gyro_bias[0], s_gyro_bias[1], s_gyro_bias[2]);
            return;
        }
        ESP_LOGW(TAG, "moved during calibration, retrying");
    }
    ESP_LOGW(TAG, "using best-effort gyro bias");
}

/* Apply a soft deadzone: rates below dz are zero, above it start from 0. */
static inline float deadzone(float v, float dz)
{
    if (v > dz) return v - dz;
    if (v < -dz) return v + dz;
    return 0.0f;
}

static inline int8_t take_counts(float *acc)
{
    float v = *acc;
    if (v > 127.0f) v = 127.0f;
    if (v < -127.0f) v = -127.0f;
    int8_t out = (int8_t)v; /* truncate, remainder stays in the accumulator */
    return out;
}

static void motion_task(void *arg)
{
    (void)arg;

    calibrate_gyro();
    status_led_set(LED_ADVERTISING);

    aim_fusion_t fusion;
    const float fwd[3] = { AIM_FORWARD_X, AIM_FORWARD_Y, AIM_FORWARD_Z };
    fusion_init(&fusion, fwd);

    const float dt_nominal = 1.0f / AIM_SAMPLE_RATE_HZ;
    const float sx = AIM_SENS_X * (AIM_INVERT_X ? 1.0f : -1.0f); /* yaw left -> cursor left */
    const float sy = AIM_SENS_Y * (AIM_INVERT_Y ? 1.0f : -1.0f); /* nose up  -> cursor up   */

    float yaw_f = 0, pitch_f = 0;   /* smoothed rates            */
    float acc_x = 0, acc_y = 0;     /* sub-count accumulators    */
    bool  was_moving = false;
    uint8_t buttons = 0, sent_buttons = 0;
    int64_t freeze_until = 0;
    int64_t last_us = esp_timer_get_time();
    int64_t still_since = last_us;
    int64_t last_batt = 0;
    int sample = 0;

    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / AIM_SAMPLE_RATE_HZ));

        int64_t now = esp_timer_get_time();
        float dt = (now - last_us) * 1e-6f;
        last_us = now;
        if (dt <= 0.0f || dt > 0.1f) dt = dt_nominal;

        mpu6050_sample_t s;
        if (mpu6050_read(&s) != ESP_OK) {
            continue;
        }
        float gyro[3];
        for (int i = 0; i < 3; i++) gyro[i] = s.gyro[i] - s_gyro_bias[i];

        float yaw, pitch;
        fusion_update(&fusion, s.acc, gyro, dt, &yaw, &pitch);

        /* ---- pads ---- */
        pads_update();
        bool moving = pads_is_down(PAD_INDEX);
        uint8_t new_buttons = 0;
        if (pads_is_down(PAD_MIDDLE)) new_buttons |= MOUSE_BTN_LEFT;
        if (pads_is_down(PAD_RING))   new_buttons |= MOUSE_BTN_RIGHT;
        if (new_buttons != buttons) {
            buttons = new_buttons;
            freeze_until = now + (int64_t)AIM_CLICK_FREEZE_MS * 1000;
        }

        /* ---- slow gyro drift tracking while idle and still ---- */
        float gmag = sqrtf(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);
        float amag = sqrtf(s.acc[0] * s.acc[0] + s.acc[1] * s.acc[1] + s.acc[2] * s.acc[2]);
        if (!moving && gmag < 2.0f && fabsf(amag - 1.0f) < 0.05f) {
            if (now - still_since > 1000000) {
                for (int i = 0; i < 3; i++) {
                    s_gyro_bias[i] += 0.002f * (s.gyro[i] - s_gyro_bias[i]);
                }
            }
        } else {
            still_since = now;
        }

        /* ---- motion -> counts ---- */
        if (moving && !was_moving) {
            /* Fresh start every time movement is enabled: no jump. */
            yaw_f = pitch_f = 0;
            acc_x = acc_y = 0;
        }
        was_moving = moving;

        if (moving && now >= freeze_until) {
            yaw = deadzone(yaw, AIM_DEADZONE_DPS);
            pitch = deadzone(pitch, AIM_DEADZONE_DPS);
            yaw_f += AIM_SMOOTHING * (yaw - yaw_f);
            pitch_f += AIM_SMOOTHING * (pitch - pitch_f);
            acc_x += sx * yaw_f * dt;
            acc_y += sy * pitch_f * dt;
        } else {
            yaw_f = pitch_f = 0;
            acc_x = acc_y = 0;
        }

        /* ---- send ---- */
        if (!ble_mouse_is_ready()) {
            acc_x = acc_y = 0;
            sent_buttons = 0;
        } else {
            bool report_slot = (++sample % AIM_REPORT_DIVIDER) == 0;
            int8_t dx = report_slot ? take_counts(&acc_x) : 0;
            int8_t dy = report_slot ? take_counts(&acc_y) : 0;
            if (dx != 0 || dy != 0 || buttons != sent_buttons) {
                if (ble_mouse_send(buttons, dx, dy, 0) == 0) {
                    acc_x -= dx;
                    acc_y -= dy;
                    sent_buttons = buttons;
                }
                /* on failure: keep the counts and retry next slot */
            }
        }

        /* ---- housekeeping ---- */
        status_led_set(ble_mouse_is_connected() ? LED_CONNECTED : LED_ADVERTISING);
        if (now - last_batt > 60LL * 1000000) {
            last_batt = now;
            ble_mouse_set_battery(battery_percent());
        }
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    antenna_init();
    status_led_init();
    pads_init();
    battery_init();

    err = mpu6050_init(AIM_PIN_I2C_SDA, AIM_PIN_I2C_SCL, AIM_MPU6050_ADDR, AIM_I2C_FREQ_HZ);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MPU6050 not found (%s)", esp_err_to_name(err));
        status_led_set(LED_ERROR);
        return; /* LED task keeps blinking the error */
    }

    ESP_ERROR_CHECK(ble_mouse_init(AIM_BLE_DEVICE_NAME));

    xTaskCreate(motion_task, "motion", 4096, NULL, 5, NULL);
}
