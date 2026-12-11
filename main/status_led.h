/* On-board LED status patterns */
#pragma once

typedef enum {
    LED_CALIBRATING,  /* fast blink: keep your hand still     */
    LED_ADVERTISING,  /* short blink every second: pair me     */
    LED_CONNECTED,    /* off (saves battery)                   */
    LED_ERROR,        /* SOS-ish triple blink: sensor problem  */
} led_mode_t;

void status_led_init(void);
void status_led_set(led_mode_t mode);
