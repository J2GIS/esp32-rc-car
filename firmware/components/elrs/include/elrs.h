#pragma once
#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#define CRSF_NUM_CHANNELS 16

esp_err_t elrs_init(void);

uint16_t elrs_get_channel(int ch);
float    elrs_get_channel_pct(int ch);
bool     elrs_is_connected(void);

void elrs_set_rc_control(bool enable);
bool elrs_get_rc_control(void);
