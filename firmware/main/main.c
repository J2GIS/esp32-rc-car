#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_console.h"
#include "driver/gpio.h"
#include "motor.h"
#include "elrs.h"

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
    printf("A: %.1f%%  B: %.1f%%  State: %s  ELRS:%s  RC:%s\n",
           motor_get_speed_a(), motor_get_speed_b(), motor_get_state(),
           elrs_is_connected() ? "ok" : "--",
           elrs_get_rc_control() ? "ON" : "OFF");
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
    blink_onboard_led();
    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(elrs_init());

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "rc> ";

    esp_console_dev_usb_serial_jtag_config_t hw_config =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&hw_config, &repl_config, &repl));

    register_commands();
    esp_console_register_help_command();

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
