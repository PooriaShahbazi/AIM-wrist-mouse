# A.I.M. — Augmented Inertial Mouse

A Bluetooth mouse you wear on the back of your hand. Point to move the cursor,
tap your thumb against your fingers to click. No dongle or driver needed: it
pairs like any normal Bluetooth mouse with Windows, macOS, Linux, Android and iPadOS.

Firmware in C on **ESP-IDF**, running on a **Seeed Studio XIAO ESP32-C6** with
an **MPU6050** IMU.

## How it works

| Gesture                  | Action                         |
|--------------------------|--------------------------------|
| Thumb + **index**  (hold) | Cursor follows your hand       |
| Thumb + **middle**        | Left click (hold to drag)      |
| Thumb + **ring**          | Right click                    |
| Release index             | Cursor stops, hand can rest    |

- **Gravity-referenced pointing.** A complementary filter tracks which way is
  "up". Left/right is the rotation around the vertical axis, and up/down is the
  rotation around the horizontal axis across your pointing direction. That keeps
  the cursor straight even when your wrist or forearm is rolled.
- **Clutch with baseline reset.** The cursor only moves while index and thumb
  touch. Every new touch starts from zero, so there is no jump.
- **Click freeze.** The cursor holds still for 120 ms around each click, so
  pressing a pad doesn't nudge it off the target.
- **Drift handling.** The gyro is calibrated at boot and keeps re-calibrating
  slowly whenever the hand is still and the clutch is open.
- **Per-axis sensitivity, deadzone and smoothing** are set in `main/aim_config.h`.
- **Bonding.** The board stays paired across reboots.

## Hardware

| Part                     | Notes                                   |
|--------------------------|-----------------------------------------|
| Seeed XIAO ESP32-C6      | BLE 5, RISC-V, built-in LiPo charger    |
| MPU6050 breakout         | Gyro + accelerometer over I²C           |
| ~300 mAh LiPo            | Soldered to the XIAO's BAT pads         |
| 4 copper/conductive pads | Thumb, index, middle, ring (palm side)  |

### Wiring

```
MPU6050 VCC  -> 3V3
MPU6050 GND  -> GND
MPU6050 SDA  -> D4 (GPIO22)
MPU6050 SCL  -> D5 (GPIO23)

Thumb pad    -> GND
Index pad    -> D1 (GPIO1)    movement
Middle pad   -> D2 (GPIO2)    left click
Ring pad     -> D3 (GPIO21)   right click
```

The finger pads use the chip's internal pull-ups. Touching a pad to the thumb
pulls it to GND. To use other pins, change them in `main/aim_config.h`.

**Optional battery level:** put two equal resistors (for example 2 × 220 kΩ)
in series from BAT+ to GND, connect the midpoint to A0 (GPIO0), then set
`AIM_BATTERY_ADC_ENABLED 1`. Without this, the host sees 100 %.

## Build & flash

Needs ESP-IDF v5.3 or newer.

```bash
. $HOME/esp/esp-idf/export.sh
idf.py set-target esp32c6
idf.py build
idf.py -p /dev/cu.usbmodem* flash monitor     # macOS port name
```

If flashing doesn't start, hold **BOOT**, tap **RESET**, release BOOT, and try again.

## First use

1. Power on and **keep your hand still for ~2 s**. The LED blinks fast while
   the gyro calibrates.
2. The LED then blinks once a second: it is advertising. Pair **A.I.M.** from
   your computer's Bluetooth settings.
3. Once it connects, the LED turns off to save battery.

| LED                        | Meaning                              |
|----------------------------|--------------------------------------|
| Fast blink                 | Calibrating, hold still              |
| Short blink every second   | Waiting to pair/connect              |
| Off                        | Connected                            |
| Triple blink, repeating    | MPU6050 not found, check wiring      |

## Tuning (`main/aim_config.h`)

| Setting               | What it does                                         |
|-----------------------|------------------------------------------------------|
| `AIM_SENS_X/Y`        | Mouse counts per degree of hand rotation             |
| `AIM_INVERT_X/Y`      | Flip an axis                                         |
| `AIM_DEADZONE_DPS`    | Ignore tremor below this rotation rate               |
| `AIM_SMOOTHING`       | 1 = raw, lower = smoother but laggier                |
| `AIM_CLICK_FREEZE_MS` | Cursor hold time around a click                      |
| `AIM_FORWARD_X/Y/Z`   | Sensor axis that points along your fingers           |

If the cursor moves diagonally when you only turn left and right, the
`AIM_FORWARD` axis doesn't match how the MPU6050 sits on your hand.

## Code layout

```
main/
  main.c         app entry, 200 Hz motion loop, clutch/click logic
  aim_config.h   pins and tuning
  mpu6050.c/.h   I²C driver (ESP-IDF i2c_master)
  fusion.c/.h    gravity tracking + world-aligned yaw/pitch
  pads.c/.h      debounced finger pads
  ble_mouse.c/.h HID-over-GATT mouse on NimBLE (+ battery, device info)
  battery.c/.h   optional LiPo voltage -> percent
  status_led.c/.h
```

## Roadmap

- 3D-printed back-of-hand enclosure
- Scroll gesture
- Light sleep when idle to extend battery life

## License

MIT, see [LICENSE](LICENSE).
