/* Finger pads: thumb = GND, finger pads = GPIO with pull-up (touch = LOW) */
#pragma once

#include <stdbool.h>

typedef enum {
    PAD_INDEX = 0,  /* movement enable */
    PAD_MIDDLE,     /* left click      */
    PAD_RING,       /* right click     */
    PAD_COUNT
} pad_id_t;

void pads_init(void);

/* Sample all pads once; call at a fixed rate (the IMU loop). */
void pads_update(void);

/* Debounced state. */
bool pads_is_down(pad_id_t pad);
