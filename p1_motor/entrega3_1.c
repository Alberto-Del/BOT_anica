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
    gpiod_request_config_set_consumer(motor_req_cfg, "motor-control");

    struct gpiod_line_request *motor_request = gpiod_chip_request_lines(chip, motor_req_cfg, motor_line_cfg);

    printf("1. Sentido horario al 50%% durante 3s...\n");
    set_motor_direction(motor_request, MOTOR_FORWARD);
    set_motor_speed(50);
    sleep(3);

    printf("2. Detenido durante 1s...\n");
    set_motor_speed(0);
    set_motor_direction(motor_request, MOTOR_STOP);
    sleep(1);

    printf("3. Sentido antihorario al 80%% durante 3s...\n");
    set_motor_direction(motor_request, MOTOR_BACKWARD);
    set_motor_speed(80);
    sleep(3);

    printf("4. Rampa de velocidad de 0%% a 100%%...\n");
    set_motor_speed(0);
    set_motor_direction(motor_request, MOTOR_FORWARD);
    for (int duty = 0; duty <= 100; duty++)
    {
        set_motor_speed(duty);
        usleep(20000);
    }
    sleep(1);

    printf("Fin. Apagando motor.\n");
    set_motor_speed(0);
    set_motor_direction(motor_request, MOTOR_STOP);

    gpiod_line_request_release(motor_request);
    gpiod_request_config_free(motor_req_cfg);
    gpiod_line_config_free(motor_line_cfg);
    gpiod_line_settings_free(motor_settings);
    gpiod_chip_close(chip);

    return EXIT_SUCCESS;
}