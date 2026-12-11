/* Bluetooth LE HID mouse (HID over GATT) on NimBLE */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define MOUSE_BTN_LEFT   0x01
#define MOUSE_BTN_RIGHT  0x02
#define MOUSE_BTN_MIDDLE 0x04

/* Start the BLE stack and begin advertising as a mouse. */
esp_err_t ble_mouse_init(const char *name);

/* Connected, encrypted and the host has enabled input reports. */
bool ble_mouse_is_ready(void);

/* Connected at all (used for the LED). */
bool ble_mouse_is_connected(void);

/* Send one input report. Returns 0 on success, non-zero if it was not sent
 * (not connected yet, or the BLE buffers are full — just try again). */
int ble_mouse_send(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel);

/* Update the battery level (0..100) and notify the host if subscribed. */
void ble_mouse_set_battery(uint8_t percent);
