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

void elrs_set_arm_channel(int ch);
int  elrs_get_arm_channel(void);
bool elrs_is_arm_blocked(void);

void elrs_set_main_channel(int ch);
int  elrs_get_main_channel(void);
void elrs_set_fine_max(int pct);
int  elrs_get_fine_max(void);
void elrs_set_main_max(int pct);
int  elrs_get_main_max(void);

/* Точный стик назад сильнее этого % — буст основного газа не учитывается. 0 = выкл. */
void elrs_set_rev_cut(int pct);
int  elrs_get_rev_cut(void);
void elrs_set_steer_lo(int pct);
int  elrs_get_steer_lo(void);
void elrs_set_steer_hi(int pct);
int  elrs_get_steer_hi(void);
