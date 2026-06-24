#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define ADC_UNIT           ADC_UNIT_1
#define ADC_CHANNEL        ADC_CHANNEL_3
#define ADC_ATTEN          ADC_ATTEN_DB_12
#define ADC_BITWIDTH       ADC_BITWIDTH_12
#define V_REF              3300.0f

static bool adc_calibration_init(adc_unit_t unit, adc_atten_t atten, adc_cali_handle_t *out_handle) {
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FIT_SUPPORTED
    if (!calibrated) {
        adc_cali_curve_fit_config_t cali_config = {
            .unit_id = unit,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH,
        };
        ret = adc_cali_create_scheme_curve_fit(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

    *out_handle = handle;
    return calibrated;
}

void app_main(void) {
    adc_oneshot_unit_handle_t adc1_handle;
    adc_oneshot_unit_init_cfg_t init_config1 = {
        .unit_id = ADC_UNIT,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH,
        .atten = ADC_ATTEN,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL, &config));

    adc_cali_handle_t adc1_cali_handle = NULL;
    bool do_cali = adc_calibration_init(ADC_UNIT, ADC_ATTEN, &adc1_cali_handle);

    printf("\n==============================================\n");
    printf("Налаштування АЦП:\n");
    printf("Опорна напруга (ефективна): %.1f mV\n", V_REF);
    printf("Атенюація: 12 dB (0 - 3.3V)\n");
    printf("Розрядність: 12 bits (0 - 4095)\n");
    printf("==============================================\n\n");
    
    printf("%-8s %-15s %-12s %-8s\n", "RAW", "U_manual(mV)", "U_cali(mV)", "Error(%)");
    printf("---------------------------------------------------------\n");

    while (1) {
        int raw_value = 0;
        int voltage_cali = 0;

        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL, &raw_value));

        float u_manual = ((float)raw_value * V_REF) / 4095.0f;

        if (do_cali) {
            ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_handle, raw_value, &voltage_cali));
        } else {
            voltage_cali = (int)u_manual;
        }

        float error_percent = 0.0f;
        if (voltage_cali > 0) {
            error_percent = (fabsf(u_manual - (float)voltage_cali) / (float)voltage_cali) * 100.0f;
        }

        printf("%-8d %-15.1f %-12d %-8.2f\n", raw_value, u_manual, voltage_cali, error_percent);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}