#include "motor.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_check.h"
#include <math.h>

static const char *TAG = "motor";

#define PWMA_GPIO   CONFIG_MOTOR_A_PWM_GPIO
#define PWMB_GPIO   CONFIG_MOTOR_B_PWM_GPIO
#define AIN1_GPIO   CONFIG_MOTOR_AIN1_GPIO
#define AIN2_GPIO   CONFIG_MOTOR_AIN2_GPIO
#define BIN1_GPIO   CONFIG_MOTOR_BIN1_GPIO
#define BIN2_GPIO   CONFIG_MOTOR_BIN2_GPIO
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
static bool        s_reverse_a = false;
static bool        s_reverse_b = false;
static uint8_t     s_power_a   = 100;   /* сила мотора, % от команды */
static uint8_t     s_power_b   = 100;
static bool        s_enable_a  = true;  /* false = мотор выключен полностью (выход в coast) */
static bool        s_enable_b  = true;

static float scale_a(float pct) { return s_enable_a ? pct * s_power_a / 100.0f : 0.0f; }
static float scale_b(float pct) { return s_enable_b ? pct * s_power_b / 100.0f : 0.0f; }

static uint32_t pct_to_duty(float pct)
{
    uint32_t max_duty = (1U << PWM_RES) - 1;
    return (uint32_t)(fabsf(pct) / 100.0f * max_duty);
}

static void set_direction_a(float speed)
{
    float s = s_reverse_a ? -speed : speed;
    if (s > 0.0f) {
        gpio_set_level(AIN1_GPIO, 1);
        gpio_set_level(AIN2_GPIO, 0);
    } else if (s < 0.0f) {
        gpio_set_level(AIN1_GPIO, 0);
        gpio_set_level(AIN2_GPIO, 1);
    } else {
        gpio_set_level(AIN1_GPIO, 0);
        gpio_set_level(AIN2_GPIO, 0);
    }
}

static void set_direction_b(float speed)
{
    float s = s_reverse_b ? -speed : speed;
    if (s > 0.0f) {
        gpio_set_level(BIN1_GPIO, 1);
        gpio_set_level(BIN2_GPIO, 0);
    } else if (s < 0.0f) {
        gpio_set_level(BIN1_GPIO, 0);
        gpio_set_level(BIN2_GPIO, 1);
    } else {
        gpio_set_level(BIN1_GPIO, 0);
        gpio_set_level(BIN2_GPIO, 0);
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
        .pin_bit_mask = (1ULL << AIN1_GPIO) | (1ULL << AIN2_GPIO)
                      | (1ULL << BIN1_GPIO) | (1ULL << BIN2_GPIO)
                      | (1ULL << STBY_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio config");

    gpio_set_level(STBY_GPIO, 0);
    gpio_set_level(AIN1_GPIO, 0);
    gpio_set_level(AIN2_GPIO, 0);
    gpio_set_level(BIN1_GPIO, 0);
    gpio_set_level(BIN2_GPIO, 0);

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

    nvs_handle_t nvs;
    if (nvs_open("motor", NVS_READONLY, &nvs) == ESP_OK) {
        uint8_t v = 0;
        if (nvs_get_u8(nvs, "rev_a", &v) == ESP_OK) s_reverse_a = v;
        if (nvs_get_u8(nvs, "rev_b", &v) == ESP_OK) s_reverse_b = v;
        if (nvs_get_u8(nvs, "pwr_a", &v) == ESP_OK && v <= 100) s_power_a = v;
        if (nvs_get_u8(nvs, "pwr_b", &v) == ESP_OK && v <= 100) s_power_b = v;
        if (nvs_get_u8(nvs, "en_a", &v) == ESP_OK) s_enable_a = v;
        if (nvs_get_u8(nvs, "en_b", &v) == ESP_OK) s_enable_b = v;
        nvs_close(nvs);
    }

    s_state = "standby";
    ESP_LOGI(TAG, "init OK  PWMA=%d PWMB=%d AIN1=%d AIN2=%d BIN1=%d BIN2=%d STBY=%d  %d Hz %d-bit  revA=%d revB=%d  pwrA=%d%% pwrB=%d%%  enA=%d enB=%d",
             PWMA_GPIO, PWMB_GPIO, AIN1_GPIO, AIN2_GPIO, BIN1_GPIO, BIN2_GPIO, STBY_GPIO, PWM_FREQ, PWM_RES,
             s_reverse_a, s_reverse_b, s_power_a, s_power_b, s_enable_a, s_enable_b);
    return ESP_OK;
}

esp_err_t motor_set_speed(float speed_pct)
{
    if (speed_pct < -100.0f) speed_pct = -100.0f;
    if (speed_pct >  100.0f) speed_pct =  100.0f;

    float a = scale_a(speed_pct);
    float b = scale_b(speed_pct);

    set_direction_a(a);
    set_direction_b(b);
    gpio_set_level(STBY_GPIO, 1);

    apply_duty(CH_A, pct_to_duty(a));
    apply_duty(CH_B, pct_to_duty(b));

    s_speed_a = a;
    s_speed_b = b;
    s_state = speed_pct > 0 ? "forward" : speed_pct < 0 ? "reverse" : "idle";

    ESP_LOGI(TAG, "%s  %.1f%%  A=%.1f%% B=%.1f%%", s_state, speed_pct, a, b);
    return ESP_OK;
}

esp_err_t motor_drive(float throttle, float steering)
{
    if (throttle < -100.0f) throttle = -100.0f;
    if (throttle >  100.0f) throttle =  100.0f;
    if (steering < -100.0f) steering = -100.0f;
    if (steering >  100.0f) steering =  100.0f;

    float left  = throttle + steering;
    float right = throttle - steering;
    if (left  < -100.0f) left  = -100.0f;
    if (left  >  100.0f) left  =  100.0f;
    if (right < -100.0f) right = -100.0f;
    if (right >  100.0f) right =  100.0f;
    left  = scale_a(left);
    right = scale_b(right);

    set_direction_a(left);
    set_direction_b(right);
    gpio_set_level(STBY_GPIO, 1);

    apply_duty(CH_A, pct_to_duty(left));
    apply_duty(CH_B, pct_to_duty(right));

    s_speed_a = left;
    s_speed_b = right;
    s_state = (left > 0 && right > 0) ? "forward"
            : (left < 0 && right < 0) ? "reverse"
            : (left != 0 || right != 0) ? "turning" : "idle";

    ESP_LOGI(TAG, "drive  T=%.0f S=%.0f  A=%.0f%% B=%.0f%%",
             throttle, steering, s_speed_a, s_speed_b);
    return ESP_OK;
}

esp_err_t motor_brake(void)
{
    /* Выключенный мотор не тормозим — он остаётся в coast. */
    gpio_set_level(STBY_GPIO, 1);
    gpio_set_level(AIN1_GPIO, s_enable_a);
    gpio_set_level(AIN2_GPIO, s_enable_a);
    gpio_set_level(BIN1_GPIO, s_enable_b);
    gpio_set_level(BIN2_GPIO, s_enable_b);
    uint32_t max_duty = (1U << PWM_RES) - 1;
    apply_duty(CH_A, s_enable_a ? max_duty : 0);
    apply_duty(CH_B, s_enable_b ? max_duty : 0);

    s_speed_a = 0.0f;
    s_speed_b = 0.0f;
    s_state = "brake";
    ESP_LOGI(TAG, "brake");
    return ESP_OK;
}

esp_err_t motor_coast(void)
{
    gpio_set_level(STBY_GPIO, 1);
    gpio_set_level(AIN1_GPIO, 0);
    gpio_set_level(AIN2_GPIO, 0);
    gpio_set_level(BIN1_GPIO, 0);
    gpio_set_level(BIN2_GPIO, 0);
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

static void save_reverse(void)
{
    nvs_handle_t nvs;
    if (nvs_open("motor", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_u8(nvs, "rev_a", s_reverse_a);
        nvs_set_u8(nvs, "rev_b", s_reverse_b);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}

void motor_set_reverse_a(bool rev) { s_reverse_a = rev; save_reverse(); ESP_LOGI(TAG, "reverse A %s (saved)", rev ? "ON" : "OFF"); }
void motor_set_reverse_b(bool rev) { s_reverse_b = rev; save_reverse(); ESP_LOGI(TAG, "reverse B %s (saved)", rev ? "ON" : "OFF"); }
bool motor_get_reverse_a(void) { return s_reverse_a; }
bool motor_get_reverse_b(void) { return s_reverse_b; }

static uint8_t clamp_power(int pct) { return pct < 0 ? 0 : pct > 100 ? 100 : (uint8_t)pct; }

static void save_power(void)
{
    nvs_handle_t nvs;
    if (nvs_open("motor", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_u8(nvs, "pwr_a", s_power_a);
        nvs_set_u8(nvs, "pwr_b", s_power_b);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}

void motor_set_power_a(int pct) { s_power_a = clamp_power(pct); save_power(); ESP_LOGI(TAG, "power A %d%% (saved)", s_power_a); }
void motor_set_power_b(int pct) { s_power_b = clamp_power(pct); save_power(); ESP_LOGI(TAG, "power B %d%% (saved)", s_power_b); }
int  motor_get_power_a(void) { return s_power_a; }
int  motor_get_power_b(void) { return s_power_b; }

static void save_enable(void)
{
    nvs_handle_t nvs;
    if (nvs_open("motor", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_u8(nvs, "en_a", s_enable_a);
        nvs_set_u8(nvs, "en_b", s_enable_b);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
}

/* Выключение действует сразу: выход мотора переводится в coast (IN1=IN2=0, PWM=0). */
void motor_set_enable_a(bool en)
{
    s_enable_a = en;
    save_enable();
    if (!en) { set_direction_a(0.0f); apply_duty(CH_A, 0); s_speed_a = 0.0f; }
    ESP_LOGI(TAG, "motor A %s (saved)", en ? "ENABLED" : "DISABLED");
}

void motor_set_enable_b(bool en)
{
    s_enable_b = en;
    save_enable();
    if (!en) { set_direction_b(0.0f); apply_duty(CH_B, 0); s_speed_b = 0.0f; }
    ESP_LOGI(TAG, "motor B %s (saved)", en ? "ENABLED" : "DISABLED");
}

bool motor_get_enable_a(void) { return s_enable_a; }
bool motor_get_enable_b(void) { return s_enable_b; }
