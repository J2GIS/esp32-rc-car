#pragma once
#include "esp_err.h"

#define PASSTHRU_NUM_OUTPUTS 2

esp_err_t passthru_init(void);

// out: 0..PASSTHRU_NUM_OUTPUTS-1, ch: 1-16, 0 = off (no pulses)
void passthru_set_channel(int out, int ch);
int  passthru_get_channel(int out);
int  passthru_get_gpio(int out);
// Current pulse width in microseconds (period 20000 us), 0 when the output is off
int  passthru_get_pulse_us(int out);
