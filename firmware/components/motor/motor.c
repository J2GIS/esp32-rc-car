#include "motor.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_check.h"
#include <math.h>

static const char *TAG = "motor";

#define PWMA_GPIO   CONFIG_MOTOR_A_PWM_GPIO
#define PWMB_GPIO   CONFIG_MOTOR_B_PWM_GPIO
#define IN1_GPIO    CONFIG_MOTOR_IN1_GPIO
#define IN2_GPIO    CONFIG_MOTOR_IN2_GPIO
#define STBY_GPIO   CONFIG_MOTOR_STBY_GPIO
#define PWM_FREQ    CONFIG_MOTOR_PWM_FREQ_HZ
#define PWM_RES     CONFIG_MOTOR_PWM_RESOLUTION

#define LEDC_TIMER   LEDC_TIMER_0
#define LEDC_MODE    LEDC_LOW_SPEED_MODE
#define CH_A         LEDC_CHANNEL_0
#define CH_B         LEDC_CHANNEL_1

static float       s_speed_a = 0.0f;
static float       s_speed_b = 0.0f;
static const char *s_state   = "init";

static uint32_t pct_to_duty(float pct)
{
    uint32_t max_duty = (1U << PWM_RES) - 1;
    return (uint32_t)(fabsf(pct) / 100.0f * max_duty);
}

static void set_direction(float speed)
{
    if (speed > 0.0f) {
        gpio_set_level(IN1_GPIO, 1);
        gpio_set_level(IN2_GPIO, 0);
    } else if (speed < 0.0f) {
        gpio_set_level(IN1_GPIO, 0);
        gpio_set_level(IN2_GPIO, 1);
    } else {
        gpio_set_level(IN1_GPIO, 0);
        gpio_set_level(IN2_GPIO, 0);
    }
}

static void apply_duty(ledc_channel_t ch, uint32_t duty)
{
    ledc_set_duty(LEDC_MODE, ch, duty);
    ledc_update_duty(LEDC_MODE, ch);
}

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

    ledc_channel_config_t ch_a = {
        .gpio_num   = PWMA_GPIO,
        .speed_mode = LEDC_MODE,
        .channel    = CH_A,
        .timer_sel  = LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch_a), TAG, "ledc ch A");

    ledc_channel_config_t ch_b = {
        .gpio_num   = PWMB_GPIO,
        .speed_mode = LEDC_MODE,
        .channel    = CH_B,
        .timer_sel  = LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch_b), TAG, "ledc ch B");

    s_state = "standby";
    ESP_LOGI(TAG, "init OK  PWMA=%d PWMB=%d IN1=%d IN2=%d STBY=%d  %d Hz %d-bit",
             PWMA_GPIO, PWMB_GPIO, IN1_GPIO, IN2_GPIO, STBY_GPIO, PWM_FREQ, PWM_RES);
    return ESP_OK;
}

esp_err_t motor_set_speed(float speed_pct)
{
    if (speed_pct < -100.0f) speed_pct = -100.0f;
    if (speed_pct >  100.0f) speed_pct =  100.0f;

    set_direction(speed_pct);
    gpio_set_level(STBY_GPIO, 1);

    uint32_t duty = pct_to_duty(speed_pct);
    apply_duty(CH_A, duty);
    apply_duty(CH_B, duty);

    s_speed_a = speed_pct;
    s_speed_b = speed_pct;
    s_state = speed_pct > 0 ? "forward" : speed_pct < 0 ? "reverse" : "idle";

    uint32_t max_duty = (1U << PWM_RES) - 1;
    ESP_LOGI(TAG, "%s  %.1f%%  duty %lu/%lu",
             s_state, speed_pct, (unsigned long)duty, (unsigned long)max_duty);
    return ESP_OK;
}

esp_err_t motor_drive(float throttle, float steering)
{
    if (throttle < -100.0f) throttle = -100.0f;
    if (throttle >  100.0f) throttle =  100.0f;
    if (steering < -100.0f) steering = -100.0f;
    if (steering >  100.0f) steering =  100.0f;

    set_direction(throttle);
    gpio_set_level(STBY_GPIO, 1);

    float mag = fabsf(throttle);
    float left  = mag + steering;
    float right = mag - steering;
    if (left  < 0.0f) left  = 0.0f;
    if (left  > 100.0f) left = 100.0f;
    if (right < 0.0f) right = 0.0f;
    if (right > 100.0f) right = 100.0f;

    apply_duty(CH_A, pct_to_duty(left));
    apply_duty(CH_B, pct_to_duty(right));

    float sign = throttle >= 0 ? 1.0f : -1.0f;
    s_speed_a = sign * left;
    s_speed_b = sign * right;
    s_state = throttle > 0 ? "forward" : throttle < 0 ? "reverse" : "idle";

    ESP_LOGI(TAG, "drive  T=%.0f S=%.0f  A=%.0f%% B=%.0f%%",
             throttle, steering, s_speed_a, s_speed_b);
    return ESP_OK;
}

esp_err_t motor_brake(void)
{
    gpio_set_level(STBY_GPIO, 1);
    gpio_set_level(IN1_GPIO, 1);
    gpio_set_level(IN2_GPIO, 1);
    uint32_t max_duty = (1U << PWM_RES) - 1;
    apply_duty(CH_A, max_duty);
    apply_duty(CH_B, max_duty);

    s_speed_a = 0.0f;
    s_speed_b = 0.0f;
    s_state = "brake";
    ESP_LOGI(TAG, "brake");
    return ESP_OK;
}

esp_err_t motor_coast(void)
{
    gpio_set_level(STBY_GPIO, 1);
    gpio_set_level(IN1_GPIO, 0);
    gpio_set_level(IN2_GPIO, 0);
    apply_duty(CH_A, 0);
    apply_duty(CH_B, 0);

    s_speed_a = 0.0f;
    s_speed_b = 0.0f;
    s_state = "coast";
    ESP_LOGI(TAG, "coast");
    return ESP_OK;
}

esp_err_t motor_set_standby(bool standby)
{
    gpio_set_level(STBY_GPIO, standby ? 0 : 1);
    if (standby) {
        s_speed_a = 0.0f;
        s_speed_b = 0.0f;
        s_state = "standby";
    }
    ESP_LOGI(TAG, "standby %s", standby ? "ON" : "OFF");
    return ESP_OK;
}

float motor_get_speed_a(void) { return s_speed_a; }
float motor_get_speed_b(void) { return s_speed_b; }
const char *motor_get_state(void) { return s_state; }
