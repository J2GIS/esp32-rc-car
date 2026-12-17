#include "passthru.h"
#include "elrs.h"
#include "driver/ledc.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

static const char *TAG = "passthru";

#define LEDC_MODE     LEDC_LOW_SPEED_MODE
#define LEDC_TIMER    LEDC_TIMER_1
#define SERVO_FREQ    50
#define SERVO_RES     LEDC_TIMER_14_BIT
#define PERIOD_US     (1000000 / SERVO_FREQ)

static const int            s_gpio[PASSTHRU_NUM_OUTPUTS]    = { CONFIG_PASSTHRU_OUT1_GPIO, CONFIG_PASSTHRU_OUT2_GPIO };
static const ledc_channel_t s_ledc_ch[PASSTHRU_NUM_OUTPUTS] = { LEDC_CHANNEL_2, LEDC_CHANNEL_3 };
static int                  s_channel[PASSTHRU_NUM_OUTPUTS];
static int                  s_pulse_us[PASSTHRU_NUM_OUTPUTS];

// Same mapping as ELRS PWM receivers: 172..1811 -> 988..2012 us
static int crsf_to_us(uint16_t v)
{
    int us = 1500 + ((int)v - 992) * 5 / 8;
    if (us < 900)  us = 900;
    if (us > 2100) us = 2100;
    return us;
}

static void update_outputs(void)
{
    for (int i = 0; i < PASSTHRU_NUM_OUTPUTS; i++) {
        int us = s_channel[i] ? crsf_to_us(elrs_get_channel(s_channel[i] - 1)) : 0;
        s_pulse_us[i] = us;
        uint32_t duty = (uint32_t)us * (1U << SERVO_RES) / PERIOD_US;
        ledc_set_duty(LEDC_MODE, s_ledc_ch[i], duty);
        ledc_update_duty(LEDC_MODE, s_ledc_ch[i]);
    }
}

// Channels keep their last value on signal loss, so outputs hold position in failsafe
static void passthru_task(void *arg)
{
    while (1) {
        update_outputs();
        vTaskDelay(pdMS_TO_TICKS(PERIOD_US / 1000));
    }
}

esp_err_t passthru_init(void)
{
    ledc_timer_config_t tmr = {
        .speed_mode      = LEDC_MODE,
        .duty_resolution = SERVO_RES,
        .timer_num       = LEDC_TIMER,
        .freq_hz         = SERVO_FREQ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tmr), TAG, "ledc timer");

    nvs_handle_t nvs;
    if (nvs_open("passthru", NVS_READONLY, &nvs) == ESP_OK) {
        for (int i = 0; i < PASSTHRU_NUM_OUTPUTS; i++) {
            char key[16];
            uint8_t v = 0;
            snprintf(key, sizeof(key), "out%d_ch", i + 1);
            if (nvs_get_u8(nvs, key, &v) == ESP_OK && v <= CRSF_NUM_CHANNELS) s_channel[i] = v;
        }
        nvs_close(nvs);
    }

    for (int i = 0; i < PASSTHRU_NUM_OUTPUTS; i++) {
        ledc_channel_config_t ch = {
            .gpio_num   = s_gpio[i],
            .speed_mode = LEDC_MODE,
            .channel    = s_ledc_ch[i],
            .timer_sel  = LEDC_TIMER,
            .duty       = 0,
            .hpoint     = 0,
        };
        ESP_RETURN_ON_ERROR(ledc_channel_config(&ch), TAG, "ledc channel");
    }

    xTaskCreate(passthru_task, "passthru", 2048, NULL, 4, NULL);
    ESP_LOGI(TAG, "init OK  OUT1=GPIO%d<-CH%d  OUT2=GPIO%d<-CH%d  %d Hz",
             s_gpio[0], s_channel[0], s_gpio[1], s_channel[1], SERVO_FREQ);
    return ESP_OK;
}

void passthru_set_channel(int out, int ch)
{
    if (out < 0 || out >= PASSTHRU_NUM_OUTPUTS) return;
    s_channel[out] = (ch >= 1 && ch <= CRSF_NUM_CHANNELS) ? ch : 0;

    nvs_handle_t nvs;
    if (nvs_open("passthru", NVS_READWRITE, &nvs) == ESP_OK) {
        char key[16];
        snprintf(key, sizeof(key), "out%d_ch", out + 1);
        nvs_set_u8(nvs, key, (uint8_t)s_channel[out]);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
    ESP_LOGI(TAG, "OUT%d (GPIO%d) <- CH%d (saved)", out + 1, s_gpio[out], s_channel[out]);
}

int passthru_get_channel(int out)
{
    return (out >= 0 && out < PASSTHRU_NUM_OUTPUTS) ? s_channel[out] : 0;
}

int passthru_get_pulse_us(int out)
{
    return (out >= 0 && out < PASSTHRU_NUM_OUTPUTS) ? s_pulse_us[out] : 0;
}

int passthru_get_gpio(int out)
{
    return (out >= 0 && out < PASSTHRU_NUM_OUTPUTS) ? s_gpio[out] : -1;
}
