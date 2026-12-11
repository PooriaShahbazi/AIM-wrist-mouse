#include "pads.h"

#include "aim_config.h"
#include "driver/gpio.h"

static const int s_pins[PAD_COUNT] = {
    AIM_PIN_PAD_INDEX,
    AIM_PIN_PAD_MIDDLE,
    AIM_PIN_PAD_RING,
};

static int  s_count[PAD_COUNT];  /* integrator: 0 .. DEBOUNCE */
static bool s_down[PAD_COUNT];

void pads_init(void)
{
    uint64_t mask = 0;
    for (int i = 0; i < PAD_COUNT; i++) {
        mask |= 1ULL << s_pins[i];
        s_count[i] = 0;
        s_down[i] = false;
    }
    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
}

void pads_update(void)
{
    for (int i = 0; i < PAD_COUNT; i++) {
        bool touching = gpio_get_level(s_pins[i]) == 0;
        if (touching) {
            if (s_count[i] < AIM_PAD_DEBOUNCE_SAMPLES) s_count[i]++;
        } else {
            if (s_count[i] > 0) s_count[i]--;
        }
        /* Hysteresis: only flip at the ends of the integrator. */
        if (s_count[i] == AIM_PAD_DEBOUNCE_SAMPLES) {
            s_down[i] = true;
        } else if (s_count[i] == 0) {
            s_down[i] = false;
        }
    }
}

bool pads_is_down(pad_id_t pad)
{
    return pad < PAD_COUNT && s_down[pad];
}
