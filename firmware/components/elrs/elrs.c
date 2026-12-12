#include "elrs.h"
#include "motor.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <math.h>

static const char *TAG = "elrs";

#define ELRS_UART       UART_NUM_1
#define UART_BUF_SIZE   256

#define CRSF_SYNC       0xC8
#define CRSF_MAX_FRAME  64
#define CRSF_TYPE_RC    0x16

static uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a)
{
    crc ^= a;
    for (int i = 0; i < 8; i++)
        crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : crc << 1;
    return crc;
}

static uint16_t s_channels[CRSF_NUM_CHANNELS];
static int64_t  s_last_frame_us;
static bool     s_rc_control;
static float    s_last_throttle;
static float    s_last_steering;

static float channel_to_pct(uint16_t val)
{
    return (val - 992.0f) / 819.5f * 100.0f;
}

static void parse_rc_channels(const uint8_t *p)
{
    s_channels[0]  = ((p[0]       | p[1]  << 8)                   ) & 0x7FF;
    s_channels[1]  = ((p[1]  >> 3 | p[2]  << 5)                   ) & 0x7FF;
    s_channels[2]  = ((p[2]  >> 6 | p[3]  << 2 | p[4]  << 10)    ) & 0x7FF;
    s_channels[3]  = ((p[4]  >> 1 | p[5]  << 7)                   ) & 0x7FF;
    s_channels[4]  = ((p[5]  >> 4 | p[6]  << 4)                   ) & 0x7FF;
    s_channels[5]  = ((p[6]  >> 7 | p[7]  << 1 | p[8]  << 9)     ) & 0x7FF;
    s_channels[6]  = ((p[8]  >> 2 | p[9]  << 6)                   ) & 0x7FF;
    s_channels[7]  = ((p[9]  >> 5 | p[10] << 3)                   ) & 0x7FF;
    s_channels[8]  = ((p[11]      | p[12] << 8)                   ) & 0x7FF;
    s_channels[9]  = ((p[12] >> 3 | p[13] << 5)                   ) & 0x7FF;
    s_channels[10] = ((p[13] >> 6 | p[14] << 2 | p[15] << 10)    ) & 0x7FF;
    s_channels[11] = ((p[15] >> 1 | p[16] << 7)                   ) & 0x7FF;
    s_channels[12] = ((p[16] >> 4 | p[17] << 4)                   ) & 0x7FF;
    s_channels[13] = ((p[17] >> 7 | p[18] << 1 | p[19] << 9)     ) & 0x7FF;
    s_channels[14] = ((p[19] >> 2 | p[20] << 6)                   ) & 0x7FF;
    s_channels[15] = ((p[20] >> 5 | p[21] << 3)                   ) & 0x7FF;

    s_last_frame_us = esp_timer_get_time();
}

static void apply_rc(void)
{
    float throttle = channel_to_pct(s_channels[CONFIG_ELRS_CH_THROTTLE - 1]);
    float steering = channel_to_pct(s_channels[CONFIG_ELRS_CH_STEERING - 1]);

    if (fabsf(throttle) < 3.0f) throttle = 0;
    if (fabsf(steering) < 3.0f) steering = 0;

    bool changed = fabsf(throttle - s_last_throttle) > 1.0f ||
                   fabsf(steering - s_last_steering) > 1.0f;
    if (!changed) return;

    motor_drive(throttle, steering);
    s_last_throttle = throttle;
    s_last_steering = steering;
}

static void process_frame(const uint8_t *frame, int frame_len)
{
    uint8_t crc = 0;
    for (int i = 2; i < frame_len + 1; i++)
        crc = crc8_dvb_s2(crc, frame[i]);
    if (crc != frame[frame_len + 1]) return;

    if (frame[2] == CRSF_TYPE_RC) {
        parse_rc_channels(&frame[3]);
        if (s_rc_control) apply_rc();
    }
}

static void elrs_task(void *arg)
{
    uint8_t buf[UART_BUF_SIZE];
    uint8_t frame[CRSF_MAX_FRAME];
    int pos = 0, flen = 0;
    enum { WAIT_SYNC, GOT_LEN, READING } state = WAIT_SYNC;

    while (1) {
        int len = uart_read_bytes(ELRS_UART, buf, sizeof(buf), pdMS_TO_TICKS(100));

        if (s_rc_control && (esp_timer_get_time() - s_last_frame_us) > 500000) {
            motor_coast();
            s_last_throttle = 0;
            s_last_steering = 0;
            ESP_LOGW(TAG, "failsafe — no CRSF frames");
            s_last_frame_us = esp_timer_get_time();
        }

        for (int i = 0; i < len; i++) {
            uint8_t b = buf[i];
            switch (state) {
            case WAIT_SYNC:
                if (b == CRSF_SYNC) { frame[0] = b; pos = 1; state = GOT_LEN; }
                break;
            case GOT_LEN:
                flen = b;
                if (flen < 2 || flen > CRSF_MAX_FRAME - 2) { state = WAIT_SYNC; break; }
                frame[1] = b; pos = 2; state = READING;
                break;
            case READING:
                frame[pos++] = b;
                if (pos == flen + 2) { process_frame(frame, flen); state = WAIT_SYNC; }
                break;
            }
        }
    }
}

esp_err_t elrs_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = CONFIG_ELRS_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(ELRS_UART, UART_BUF_SIZE * 2, 0, 0, NULL, 0),
                        TAG, "uart install");
    ESP_RETURN_ON_ERROR(uart_param_config(ELRS_UART, &cfg), TAG, "uart config");
    ESP_RETURN_ON_ERROR(uart_set_pin(ELRS_UART, CONFIG_ELRS_UART_TX_GPIO,
                                     CONFIG_ELRS_UART_RX_GPIO, -1, -1), TAG, "uart pins");

    for (int i = 0; i < CRSF_NUM_CHANNELS; i++) s_channels[i] = 992;

    xTaskCreate(elrs_task, "elrs", 3072, NULL, 5, NULL);
    ESP_LOGI(TAG, "init OK  RX=%d TX=%d  %d baud  throttle=CH%d steering=CH%d",
             CONFIG_ELRS_UART_RX_GPIO, CONFIG_ELRS_UART_TX_GPIO, CONFIG_ELRS_UART_BAUD,
             CONFIG_ELRS_CH_THROTTLE, CONFIG_ELRS_CH_STEERING);
    return ESP_OK;
}

uint16_t elrs_get_channel(int ch)
{
    if (ch < 0 || ch >= CRSF_NUM_CHANNELS) return 992;
    return s_channels[ch];
}

float elrs_get_channel_pct(int ch) { return channel_to_pct(elrs_get_channel(ch)); }

bool elrs_is_connected(void)
{
    return (esp_timer_get_time() - s_last_frame_us) < 1000000;
}

void elrs_set_rc_control(bool enable)
{
    s_rc_control = enable;
    if (!enable) { motor_coast(); s_last_throttle = 0; s_last_steering = 0; }
    ESP_LOGI(TAG, "RC control %s", enable ? "ON" : "OFF");
}

bool elrs_get_rc_control(void) { return s_rc_control; }
