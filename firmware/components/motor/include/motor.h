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
