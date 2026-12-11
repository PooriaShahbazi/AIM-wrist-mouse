#include "status_led.h"

#include "aim_config.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static volatile led_mode_t s_mode = LED_ADVERTISING;

static void led(bool on)
{
    gpio_set_level(AIM_PIN_LED, on ? 0 : 1); /* active LOW */
}

static void led_task(void *arg)
{
    (void)arg;
    for (;;) {
        switch (s_mode) {
        case LED_CALIBRATING:
            led(true);  vTaskDelay(pdMS_TO_TICKS(60));
            led(false); vTaskDelay(pdMS_TO_TICKS(60));
            break;
        case LED_ADVERTISING:
            led(true);  vTaskDelay(pdMS_TO_TICKS(60));
            led(false); vTaskDelay(pdMS_TO_TICKS(940));
            break;
        case LED_ERROR:
            for (int i = 0; i < 3; i++) {
                led(true);  vTaskDelay(pdMS_TO_TICKS(150));
                led(false); vTaskDelay(pdMS_TO_TICKS(150));
            }
            vTaskDelay(pdMS_TO_TICKS(700));
            break;
        case LED_CONNECTED:
        default:
            led(false);
            vTaskDelay(pdMS_TO_TICKS(200));
            break;
        }
    }
}

void status_led_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << AIM_PIN_LED,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&cfg);
    led(false);
    xTaskCreate(led_task, "led", 2048, NULL, 1, NULL);
}

void status_led_set(led_mode_t mode)
{
    s_mode = mode;
}
