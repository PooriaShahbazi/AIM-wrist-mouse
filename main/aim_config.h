/*
 * A.I.M. — user configuration
 *
 * Everything you are likely to tweak lives in this file: pins, sensitivity,
 * smoothing, and how the sensor is mounted on the hand.
 *
 * Board: Seeed Studio XIAO ESP32-C6
 *   XIAO pin -> GPIO:  D0=0  D1=1  D2=2  D3=21  D4=22  D5=23
 *                      D6=16 D7=17 D8=19 D9=20  D10=18
 */
#pragma once

/* ------------------------------------------------------------------ */
/* Pins                                                               */
/* ------------------------------------------------------------------ */

/* MPU6050 on the XIAO's default I2C pins */
#define AIM_PIN_I2C_SDA          22   /* D4 */
#define AIM_PIN_I2C_SCL          23   /* D5 */
#define AIM_I2C_FREQ_HZ          400000
#define AIM_MPU6050_ADDR         0x68 /* 0x69 if AD0 is tied high */

/*
 * Finger pads. The THUMB pad is wired to GND. Each finger pad goes to a GPIO
 * with the internal pull-up enabled, so touching thumb to finger reads LOW.
 */
#define AIM_PIN_PAD_INDEX        1    /* D1 — hold to move the cursor  */
#define AIM_PIN_PAD_MIDDLE       2    /* D2 — left click               */
#define AIM_PIN_PAD_RING         21   /* D3 — right click              */

/* On-board user LED (yellow, active LOW) */
#define AIM_PIN_LED              15

/* XIAO ESP32-C6 RF switch: GPIO3 enables it, GPIO14 picks the antenna */
#define AIM_PIN_RF_SWITCH_EN     3
#define AIM_PIN_ANT_SELECT       14
#define AIM_USE_EXTERNAL_ANTENNA 0    /* 0 = on-board ceramic, 1 = U.FL */

/*
 * Battery level over BLE. The XIAO ESP32-C6 has no built-in battery divider,
 * so this needs two equal resistors (e.g. 2x 220k) from BAT+ to GND with the
 * middle going to A0. With it disabled the mouse reports 100 %.
 */
#define AIM_BATTERY_ADC_ENABLED  0
#define AIM_PIN_BATTERY_ADC      0    /* D0 / A0 */
#define AIM_BATTERY_DIVIDER      2.0f /* Vbat = Vpin * divider */

/* ------------------------------------------------------------------ */
/* Bluetooth                                                          */
/* ------------------------------------------------------------------ */

#define AIM_BLE_DEVICE_NAME      "A.I.M."

/* ------------------------------------------------------------------ */
/* Motion feel                                                        */
/* ------------------------------------------------------------------ */

/* Mouse counts per degree of hand rotation, per axis */
#define AIM_SENS_X               20.0f
#define AIM_SENS_Y               20.0f

/* Flip an axis if the cursor goes the wrong way for your mounting */
#define AIM_INVERT_X             0
#define AIM_INVERT_Y             0

/* Rotation below this rate (deg/s) is ignored — removes hand tremor */
#define AIM_DEADZONE_DPS         1.5f

/* Low-pass on the rotation rate, 0..1. 1 = raw, lower = smoother/laggier */
#define AIM_SMOOTHING            0.45f

/*
 * Cursor freeze after a click press/release, in ms. Touching a pad moves the
 * hand a little; this stops the cursor jumping off the thing you clicked.
 */
#define AIM_CLICK_FREEZE_MS      120

/*
 * Which sensor axis points along your fingers (toward the screen when you
 * point). Used by the sensor fusion so wrist roll doesn't skew the cursor.
 * Unit vector in the MPU6050's own X/Y/Z frame.
 */
#define AIM_FORWARD_X            1.0f
#define AIM_FORWARD_Y            0.0f
#define AIM_FORWARD_Z            0.0f

/* ------------------------------------------------------------------ */
/* Internals (rarely need changing)                                   */
/* ------------------------------------------------------------------ */

#define AIM_SAMPLE_RATE_HZ       200  /* IMU loop rate                   */
#define AIM_REPORT_DIVIDER       2    /* send motion every N samples     */
#define AIM_PAD_DEBOUNCE_SAMPLES 4    /* 4 samples @ 200 Hz = 20 ms      */
#define AIM_FUSION_GAIN          0.02f/* accel trust per sample          */
#define AIM_CALIBRATION_SAMPLES  400  /* 2 s of stillness at boot        */
#define AIM_CALIBRATION_MAX_DPS  4.0f /* "still enough" for calibration  */
