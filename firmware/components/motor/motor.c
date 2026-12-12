#include "motor.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_check.h"
#include <math.h>

static const char *TAG = "motor";

#define PWM_GPIO    CONFIG_MOTOR_A_PWM_GPIO
#define IN1_GPIO    CONFIG_MOTOR_A_IN1_GPIO
#define IN2_GPIO    CONFIG_MOTOR_A_IN2_GPIO
#define STBY_GPIO   CONFIG_MOTOR_STBY_GPIO
#define PWM_FREQ    CONFIG_MOTOR_PWM_FREQ_HZ
#define PWM_RES     CONFIG_MOTOR_PWM_RESOLUTION

#define LEDC_TIMER   LEDC_TIMER_0
#define LEDC_CHANNEL LEDC_CHANNEL_0
#define LEDC_MODE    LEDC_LOW_SPEED_MODE

static float       s_speed = 0.0f;
static const char *s_state = "init";

esp_err_t motor_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << IN1_GPIO) | (1ULL << IN2_GPIO) | (1ULL << STBY_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio config");

    gpio_set_level(STBY_GPIO, 0);
    gpio_set_level(IN1_GPIO, 0);
    gpio_set_level(IN2_GPIO, 0);

    ledc_timer_config_t tmr = {
        .speed_mode      = LEDC_MODE,
        .duty_resolution = PWM_RES,
        .timer_num       = LEDC_TIMER,
        .freq_hz         = PWM_FREQ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tmr), TAG, "ledc timer");

    ledc_channel_config_t ch = {
        .gpio_num   = PWM_GPIO,
        .speed_mode = LEDC_MODE,
        .channel    = LEDC_CHANNEL,
        .timer_sel  = LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch), TAG, "ledc channel");

    s_state = "standby";
    ESP_LOGI(TAG, "init OK  PWM=%d IN1=%d IN2=%d STBY=%d  %d Hz %d-bit",
             PWM_GPIO, IN1_GPIO, IN2_GPIO, STBY_GPIO, PWM_FREQ, PWM_RES);
    return ESP_OK;
}

esp_err_t motor_set_speed(float speed_pct)
{
    if (speed_pct < -100.0f) speed_pct = -100.0f;
    if (speed_pct >  100.0f) speed_pct =  100.0f;

    uint32_t max_duty = (1U << PWM_RES) - 1;
    uint32_t duty     = (uint32_t)(fabsf(speed_pct) / 100.0f * max_duty);

    if (speed_pct > 0.0f) {
        gpio_set_level(IN1_GPIO, 1);
        gpio_set_level(IN2_GPIO, 0);
        s_state = "forward";
    } else if (speed_pct < 0.0f) {
        gpio_set_level(IN1_GPIO, 0);
        gpio_set_level(IN2_GPIO, 1);
        s_state = "reverse";
    } else {
        gpio_set_level(IN1_GPIO, 0);
        gpio_set_level(IN2_GPIO, 0);
        s_state = "idle";
        duty = 0;
    }

    gpio_set_level(STBY_GPIO, 1);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);

    s_speed = speed_pct;
    ESP_LOGI(TAG, "%s  %.1f%%  duty %lu/%lu",
             s_state, speed_pct, (unsigned long)duty, (unsigned long)max_duty);
    return ESP_OK;
}

esp_err_t motor_brake(void)
{
    gpio_set_level(STBY_GPIO, 1);
    gpio_set_level(IN1_GPIO, 1);
    gpio_set_level(IN2_GPIO, 1);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, (1U << PWM_RES) - 1);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);

    s_speed = 0.0f;
    s_state = "brake";
    ESP_LOGI(TAG, "brake");
    return ESP_OK;
}

esp_err_t motor_coast(void)
{
    gpio_set_level(STBY_GPIO, 1);
    gpio_set_level(IN1_GPIO, 0);
    gpio_set_level(IN2_GPIO, 0);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);

    s_speed = 0.0f;
    s_state = "coast";
    ESP_LOGI(TAG, "coast");
    return ESP_OK;
}

esp_err_t motor_set_standby(bool standby)
{
    gpio_set_level(STBY_GPIO, standby ? 0 : 1);
    if (standby) {
        s_speed = 0.0f;
        s_state = "standby";
    }
    ESP_LOGI(TAG, "standby %s", standby ? "ON" : "OFF");
    return ESP_OK;
}

float motor_get_speed(void)
{
    return s_speed;
}

const char *motor_get_state(void)
{
    return s_state;
}
