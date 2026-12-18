#include <gpiod.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <unistd.h>
#include <fcntl.h>
#include <string.h>

#define CHIP_NAME "/dev/gpiochip0"
#define PIN_IN1 14
#define PIN_IN2 16
#define PWM_PATH "/sys/class/pwm/pwmchip0/pwm0"
#define PWM_PERIOD_NS 1000000

typedef enum
{
    MOTOR_FORWARD,
    MOTOR_BACKWARD,
    MOTOR_STOP
} MotorDirection;

int current_duty = 0;

void sysfs_write(const char *path, const char *value)
{
    int fd = open(path, O_WRONLY);
    if (fd >= 0)
    {
        write(fd, value, strlen(value));
        close(fd);
    }
}

void init_pwm(void)
{
    sysfs_write("/sys/class/pwm/pwmchip0/export", "0");
    usleep(100000);
    sysfs_write(PWM_PATH "/period", "1000000");
    sysfs_write(PWM_PATH "/duty_cycle", "0");
    sysfs_write(PWM_PATH "/enable", "1");
}

void set_motor_speed(int duty_percent)
{
    if (duty_percent < 0)
        duty_percent = 0;
    if (duty_percent > 100)
        duty_percent = 100;

    long duty_ns = (PWM_PERIOD_NS * duty_percent) / 100;
    char buffer[32];
    snprintf(buffer, sizeof(buffer), "%ld", duty_ns);
    sysfs_write(PWM_PATH "/duty_cycle", buffer);
}

void set_motor_speed_smooth(int target_duty, int step_ms)
{
    if (target_duty < 0)
        target_duty = 0;
    if (target_duty > 100)
        target_duty = 100;

    while (current_duty != target_duty)
    {
        if (current_duty < target_duty)
        {
            current_duty++;
        }
        else
        {
            current_duty--;
        }
        set_motor_speed(current_duty);
        usleep(step_ms * 1000);
    }
}

void set_motor_direction(struct gpiod_line_request *motor_req, MotorDirection dir)
{
    enum gpiod_line_value values[2];

    if (dir == MOTOR_FORWARD)
    {
        values[0] = GPIOD_LINE_VALUE_ACTIVE;
        values[1] = GPIOD_LINE_VALUE_INACTIVE;
    }
    else if (dir == MOTOR_BACKWARD)
    {
        values[0] = GPIOD_LINE_VALUE_INACTIVE;
        values[1] = GPIOD_LINE_VALUE_ACTIVE;
    }
    else
    {
        values[0] = GPIOD_LINE_VALUE_INACTIVE;
        values[1] = GPIOD_LINE_VALUE_INACTIVE;
    }

    gpiod_line_request_set_values(motor_req, values);
}

int main(void)
{
    init_pwm();

    struct gpiod_chip *chip = gpiod_chip_open(CHIP_NAME);
    if (!chip)
        return EXIT_FAILURE;

    struct gpiod_line_settings *motor_settings = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(motor_settings, GPIOD_LINE_DIRECTION_OUTPUT);

    unsigned int motor_offsets[2] = {PIN_IN1, PIN_IN2};
    struct gpiod_line_config *motor_line_cfg = gpiod_line_config_new();
    gpiod_line_config_add_line_settings(motor_line_cfg, motor_offsets, 2, motor_settings);

    struct gpiod_request_config *motor_req_cfg = gpiod_request_config_new();
    gpiod_request_config_set_consumer(motor_req_cfg, "motor-control-smooth");

    struct gpiod_line_request *motor_request = gpiod_chip_request_lines(chip, motor_req_cfg, motor_line_cfg);

    set_motor_direction(motor_request, MOTOR_FORWARD);

    printf("Acelerando suavemente de 0%% a 80%%...\n");
    set_motor_speed_smooth(80, 20);
    sleep(2);

    printf("Desacelerando suavemente de 80%% a 30%%...\n");
    set_motor_speed_smooth(30, 30);
    sleep(2);

    printf("Frenando hasta 0%%...\n");
    set_motor_speed_smooth(0, 15);

    set_motor_direction(motor_request, MOTOR_STOP);

    gpiod_line_request_release(motor_request);
    gpiod_request_config_free(motor_req_cfg);
    gpiod_line_config_free(motor_line_cfg);
    gpiod_line_settings_free(motor_settings);
    gpiod_chip_close(chip);

    return EXIT_SUCCESS;
}