#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_console.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "motor.h"
#include "elrs.h"
#include "passthru.h"

static const char *TAG = "main";

static int cmd_motor(int argc, char **argv)
{
    if (argc != 2) { printf("Usage: m <-100..100>\n"); return 1; }
    return motor_set_speed(strtof(argv[1], NULL)) == ESP_OK ? 0 : 1;
}

static int cmd_brake(int argc, char **argv) { return motor_brake() == ESP_OK ? 0 : 1; }
static int cmd_coast(int argc, char **argv) { return motor_coast() == ESP_OK ? 0 : 1; }

static int cmd_stby(int argc, char **argv)
{
    if (argc != 2) { printf("Usage: stby <0|1>\n"); return 1; }
    return motor_set_standby(atoi(argv[1]) != 0) == ESP_OK ? 0 : 1;
}

static int cmd_drive(int argc, char **argv)
{
    if (argc != 3) { printf("Usage: drive <throttle> <steering>\n"); return 1; }
    return motor_drive(strtof(argv[1], NULL), strtof(argv[2], NULL)) == ESP_OK ? 0 : 1;
}

static int cmd_rc(int argc, char **argv)
{
    elrs_set_rc_control(!elrs_get_rc_control());
    return 0;
}

static int cmd_ch(int argc, char **argv)
{
    printf("ELRS %s  RC:%s\n",
           elrs_is_connected() ? "CONNECTED" : "NO SIGNAL",
           elrs_get_rc_control() ? "ON" : "OFF");
    for (int i = 0; i < 8; i++)
        printf("  CH%d: %4d (%+6.1f%%)\n", i + 1,
               elrs_get_channel(i), elrs_get_channel_pct(i));
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    printf("A: %.1f%%  B: %.1f%%  State: %s  ELRS:%s  RC:%s  revA:%s  revB:%s  pwrA:%d%%  pwrB:%d%%  A:%s  B:%s\n",
           motor_get_speed_a(), motor_get_speed_b(), motor_get_state(),
           elrs_is_connected() ? "ok" : "--",
           elrs_get_rc_control() ? "ON" : "OFF",
           motor_get_reverse_a() ? "ON" : "OFF",
           motor_get_reverse_b() ? "ON" : "OFF",
           motor_get_power_a(), motor_get_power_b(),
           motor_get_enable_a() ? "on" : "OFF",
           motor_get_enable_b() ? "on" : "OFF");
    return 0;
}

static int cmd_rev(int argc, char **argv)
{
    if (argc != 2 || (strcmp(argv[1], "a") != 0 && strcmp(argv[1], "b") != 0)) {
        printf("Usage: rev <a|b>\n");
        return 1;
    }
    if (argv[1][0] == 'a')
        motor_set_reverse_a(!motor_get_reverse_a());
    else
        motor_set_reverse_b(!motor_get_reverse_b());
    return 0;
}

static int cmd_pwr(int argc, char **argv)
{
    if (argc == 1) {
        printf("power A=%d%%  B=%d%%\n", motor_get_power_a(), motor_get_power_b());
        return 0;
    }
    if (argc != 3 || (strcmp(argv[1], "a") != 0 && strcmp(argv[1], "b") != 0)) {
        printf("Usage: pwr <a|b> <0-100>\n");
        return 1;
    }
    if (argv[1][0] == 'a') motor_set_power_a(atoi(argv[2]));
    else                   motor_set_power_b(atoi(argv[2]));
    return 0;
}

static int cmd_en(int argc, char **argv)
{
    if (argc == 1) {
        printf("motor A %s  B %s\n", motor_get_enable_a() ? "on" : "OFF",
               motor_get_enable_b() ? "on" : "OFF");
        return 0;
    }
    if (argc < 2 || argc > 3 || (strcmp(argv[1], "a") != 0 && strcmp(argv[1], "b") != 0)) {
        printf("Usage: en <a|b> [0|1]\n");
        return 1;
    }
    bool a  = argv[1][0] == 'a';
    bool en = argc == 3 ? atoi(argv[2]) != 0
                        : !(a ? motor_get_enable_a() : motor_get_enable_b());
    if (a) motor_set_enable_a(en);
    else   motor_set_enable_b(en);
    return 0;
}

static int cmd_arm(int argc, char **argv)
{
    if (argc != 2) { printf("Usage: arm <1-16|off>\n"); return 1; }
    if (strcmp(argv[1], "off") == 0)
        elrs_set_arm_channel(0);
    else
        elrs_set_arm_channel(atoi(argv[1]));
    return 0;
}

static int cmd_steer(int argc, char **argv)
{
    if (argc == 1) {
        printf("steering at 0%% speed=%d%%  at 100%% speed=%d%%\n",
               elrs_get_steer_lo(), elrs_get_steer_hi());
        return 0;
    }
    if (argc != 3) { printf("Usage: steer <lo|hi> <0-100>\n"); return 1; }
    int v = atoi(argv[2]);
    if (strcmp(argv[1], "lo") == 0)      elrs_set_steer_lo(v);
    else if (strcmp(argv[1], "hi") == 0) elrs_set_steer_hi(v);
    else { printf("Usage: steer <lo|hi> <0-100>\n"); return 1; }
    return 0;
}

static int cmd_out(int argc, char **argv)
{
    if (argc == 1) {
        for (int i = 0; i < PASSTHRU_NUM_OUTPUTS; i++)
            printf("OUT%d GPIO%d <- CH%d  %d us\n", i + 1, passthru_get_gpio(i),
                   passthru_get_channel(i), passthru_get_pulse_us(i));
        return 0;
    }
    int out = argc == 3 ? atoi(argv[1]) : 0;
    if (out < 1 || out > PASSTHRU_NUM_OUTPUTS) {
        printf("Usage: out <1-%d> <1-16|off>\n", PASSTHRU_NUM_OUTPUTS);
        return 1;
    }
    passthru_set_channel(out - 1, strcmp(argv[2], "off") == 0 ? 0 : atoi(argv[2]));
    return 0;
}

static int cmd_thr(int argc, char **argv)
{
    if (argc == 1) {
        printf("main=CH%d max=%d%%  fine max=%d%%  reverse cut=%d%%\n",
               elrs_get_main_channel(), elrs_get_main_max(), elrs_get_fine_max(), elrs_get_rev_cut());
        return 0;
    }
    if (argc != 3) { printf("Usage: thr <ch 0-16|max 0-100|fine 0-100|rev 0-100>\n"); return 1; }
    int v = atoi(argv[2]);
    if (strcmp(argv[1], "ch") == 0)        elrs_set_main_channel(v);
    else if (strcmp(argv[1], "max") == 0)  elrs_set_main_max(v);
    else if (strcmp(argv[1], "fine") == 0) elrs_set_fine_max(v);
    else if (strcmp(argv[1], "rev") == 0)  elrs_set_rev_cut(v);
    else { printf("Usage: thr <ch 0-16|max 0-100|fine 0-100|rev 0-100>\n"); return 1; }
    return 0;
}

static volatile bool s_streaming;

static void stream_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(200));
        if (!s_streaming) continue;
        printf("{\"ch\":[%d,%d,%d,%d,%d,%d,%d,%d,"
               "%d,%d,%d,%d,%d,%d,%d,%d],"
               "\"a\":%.1f,\"b\":%.1f,\"st\":\"%s\","
               "\"elrs\":%s,\"rc\":%s,"
               "\"ra\":%s,\"rb\":%s,\"arm\":%d,\"ab\":%s,"
               "\"mc\":%d,\"mm\":%d,\"fm\":%d,\"sl\":%d,\"sh\":%d,"
               "\"o1\":%d,\"o2\":%d,\"u1\":%d,\"u2\":%d,\"pa\":%d,\"pb\":%d,\"rv\":%d,"
               "\"ea\":%s,\"eb\":%s}\n",
               elrs_get_channel(0),  elrs_get_channel(1),
               elrs_get_channel(2),  elrs_get_channel(3),
               elrs_get_channel(4),  elrs_get_channel(5),
               elrs_get_channel(6),  elrs_get_channel(7),
               elrs_get_channel(8),  elrs_get_channel(9),
               elrs_get_channel(10), elrs_get_channel(11),
               elrs_get_channel(12), elrs_get_channel(13),
               elrs_get_channel(14), elrs_get_channel(15),
               motor_get_speed_a(), motor_get_speed_b(),
               motor_get_state(),
               elrs_is_connected() ? "true" : "false",
               elrs_get_rc_control() ? "true" : "false",
               motor_get_reverse_a() ? "true" : "false",
               motor_get_reverse_b() ? "true" : "false",
               elrs_get_arm_channel(),
               elrs_is_arm_blocked() ? "true" : "false",
               elrs_get_main_channel(), elrs_get_main_max(), elrs_get_fine_max(),
               elrs_get_steer_lo(), elrs_get_steer_hi(),
               passthru_get_channel(0), passthru_get_channel(1),
               passthru_get_pulse_us(0), passthru_get_pulse_us(1),
               motor_get_power_a(), motor_get_power_b(), elrs_get_rev_cut(),
               motor_get_enable_a() ? "true" : "false",
               motor_get_enable_b() ? "true" : "false");
    }
}

static int cmd_stream(int argc, char **argv)
{
    s_streaming = !s_streaming;
    printf("stream %s\n", s_streaming ? "ON" : "OFF");
    return 0;
}

static void register_commands(void)
{
    const esp_console_cmd_t cmds[] = {
        { .command = "m",      .help = "Set both motors (-100..100)",   .func = &cmd_motor },
        { .command = "drive",  .help = "Tank drive <throttle> <steer>", .func = &cmd_drive },
        { .command = "brake",  .help = "Short brake",                   .func = &cmd_brake },
        { .command = "coast",  .help = "Coast (free spin)",             .func = &cmd_coast },
        { .command = "stby",   .help = "Standby 0|1",                  .func = &cmd_stby },
        { .command = "rc",     .help = "Toggle RC control from ELRS",   .func = &cmd_rc },
        { .command = "ch",     .help = "Show ELRS channels",            .func = &cmd_ch },
        { .command = "status", .help = "Show motor/ELRS state",         .func = &cmd_status },
        { .command = "rev",    .help = "Toggle reverse <a|b>",          .func = &cmd_rev },
        { .command = "pwr",    .help = "Motor power <a|b> <0-100>",     .func = &cmd_pwr },
        { .command = "en",     .help = "Enable motor <a|b> [0|1] (no arg = toggle)", .func = &cmd_en },
        { .command = "arm",    .help = "Set arm channel <1-16|off>",   .func = &cmd_arm },
        { .command = "thr",    .help = "Main throttle <ch|max|fine|rev> <v>", .func = &cmd_thr },
        { .command = "steer",  .help = "Steering strength <lo|hi> <0-100>", .func = &cmd_steer },
        { .command = "out",    .help = "Pass-through output <1-2> <ch|off>", .func = &cmd_out },
        { .command = "stream", .help = "Toggle JSON telemetry stream", .func = &cmd_stream },
    };
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++)
        esp_console_cmd_register(&cmds[i]);
}

static void blink_onboard_led(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << CONFIG_ONBOARD_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);

    for (int i = 0; i < 5; i++) {
        gpio_set_level(CONFIG_ONBOARD_LED_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(150));
        gpio_set_level(CONFIG_ONBOARD_LED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    gpio_set_level(CONFIG_ONBOARD_LED_GPIO, 0);
}

void app_main(void)
{
    ESP_LOGI(TAG, "RC Car");
    ESP_ERROR_CHECK(nvs_flash_init());
    blink_onboard_led();
    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(elrs_init());
    ESP_ERROR_CHECK(passthru_init());

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "rc> ";

    esp_console_dev_usb_serial_jtag_config_t hw_config =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw_config, &repl_config, &repl));

    xTaskCreate(stream_task, "stream", 3072, NULL, 3, NULL);
    register_commands();
    esp_console_register_help_command();

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
