#pragma once

#include "esp_err.h"
#include <stdbool.h>

esp_err_t motor_init(void);

// speed_pct: -100.0 … +100.0. Positive = forward, negative = reverse.
esp_err_t motor_set_speed(float speed_pct);

esp_err_t motor_brake(void);
esp_err_t motor_coast(void);
esp_err_t motor_set_standby(bool standby);

float       motor_get_speed(void);
const char *motor_get_state(void);
