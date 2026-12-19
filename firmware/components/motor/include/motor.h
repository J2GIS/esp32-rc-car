#pragma once

#include "esp_err.h"
#include <stdbool.h>

esp_err_t motor_init(void);

esp_err_t motor_set_speed(float speed_pct);
esp_err_t motor_drive(float throttle, float steering);
esp_err_t motor_brake(void);
esp_err_t motor_coast(void);
esp_err_t motor_set_standby(bool standby);

float       motor_get_speed_a(void);
float       motor_get_speed_b(void);
const char *motor_get_state(void);

void motor_set_reverse_a(bool rev);
void motor_set_reverse_b(bool rev);
bool motor_get_reverse_a(void);
bool motor_get_reverse_b(void);

/* Сила каждого мотора, 0..100 % от команды (по умолчанию 100). Хранится в NVS. */
void motor_set_power_a(int pct);
void motor_set_power_b(int pct);
int  motor_get_power_a(void);
int  motor_get_power_b(void);

/* Полное выключение мотора (по умолчанию включён). Выключенный мотор стоит в coast
 * при любых командах. Хранится в NVS. */
void motor_set_enable_a(bool en);
void motor_set_enable_b(bool en);
bool motor_get_enable_a(void);
bool motor_get_enable_b(void);
