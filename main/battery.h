/* Battery percentage for the BLE Battery Service */
#pragma once

#include <stdint.h>

void battery_init(void);

/* 0..100. Returns 100 when battery sensing is disabled in aim_config.h. */
uint8_t battery_percent(void);
