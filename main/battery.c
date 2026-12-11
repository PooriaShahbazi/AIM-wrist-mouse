#include "battery.h"

#include "aim_config.h"

#if AIM_BATTERY_ADC_ENABLED

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "battery";
static adc_oneshot_unit_handle_t s_unit;
static adc_cali_handle_t s_cali;
static adc_channel_t s_chan;
static bool s_ok;

void battery_init(void)
{
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(AIM_PIN_BATTERY_ADC, &unit, &s_chan) != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d is not an ADC pin", AIM_PIN_BATTERY_ADC);
        return;
    }
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = unit };
    if (adc_oneshot_new_unit(&unit_cfg, &s_unit) != ESP_OK) return;

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_oneshot_config_channel(s_unit, s_chan, &chan_cfg) != ESP_OK) return;

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = unit,
        .chan = s_chan,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    s_ok = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) == ESP_OK;
}

uint8_t battery_percent(void)
{
    if (!s_ok) return 100;

    int sum = 0, mv = 0;
    for (int i = 0; i < 8; i++) {
        if (adc_oneshot_get_calibrated_result(s_unit, s_cali, s_chan, &mv) != ESP_OK) {
            return 100;
        }
        sum += mv;
    }
    float vbat = (sum / 8) / 1000.0f * AIM_BATTERY_DIVIDER;

    /* Rough LiPo curve: 3.3 V = 0 %, 4.15 V = 100 % */
    float pct = (vbat - 3.30f) / (4.15f - 3.30f) * 100.0f;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    return (uint8_t)(pct + 0.5f);
}

#else

void battery_init(void) {}
uint8_t battery_percent(void) { return 100; }

#endif
