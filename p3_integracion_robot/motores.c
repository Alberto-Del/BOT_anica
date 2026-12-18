#include "motores.h"
#include "robot.h"

#include <gpiod.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

// recursos del módulo
static struct gpiod_chip *chip_direccion = NULL;
static struct gpiod_line_request *peticion_direccion = NULL;
static int pwm_preparado[2] = {0, 0};

// escribe en sysfs; 0 si va bien
static int escribir_sysfs(const char *ruta, const char *valor)
{
    int descriptor;
    ssize_t escritos;

    descriptor = open(ruta, O_WRONLY);
    if (descriptor < 0)
    {
        perror(ruta);
        return -1;
    }

    escritos = write(descriptor, valor, strlen(valor));
    close(descriptor);

    if (escritos != (ssize_t)strlen(valor))
    {
        perror("Escritura PWM incompleta");
        return -1;
    }

    return 0;
}

// exporta el canal si no existe (evita EBUSY)
static int pwm_exportar(int canal)
{
    char ruta[128];
    char valor[8];

    snprintf(ruta, sizeof(ruta), "%s/pwm%d", PWM_CHIP, canal);
    if (access(ruta, F_OK) == 0)
    {
        return 0;
    }

    snprintf(ruta, sizeof(ruta), "%s/export", PWM_CHIP);
    snprintf(valor, sizeof(valor), "%d", canal);
    return escribir_sysfs(ruta, valor);
}

// canal a 1 kHz: apagar, duty 0, periodo, enable
static int pwm_configurar(int canal)
{
    char ruta[128];
    int resultado;

    resultado = pwm_exportar(canal);
    if (resultado < 0)
    {
        return -1;
    }

    // espera a sysfs (udev)
    {
        struct timespec pausa = {0, 100000000L};
        nanosleep(&pausa, NULL);
    }

    snprintf(ruta, sizeof(ruta), "%s/pwm%d/enable", PWM_CHIP, canal);
    escribir_sysfs(ruta, "0");

    snprintf(ruta, sizeof(ruta), "%s/pwm%d/duty_cycle", PWM_CHIP, canal);
    resultado = escribir_sysfs(ruta, "0");
    if (resultado < 0)
    {
        return -1;
    }

    snprintf(ruta, sizeof(ruta), "%s/pwm%d/period", PWM_CHIP, canal);
    resultado = escribir_sysfs(ruta, "1000000");
    if (resultado < 0)
    {
        return -1;
    }

    snprintf(ruta, sizeof(ruta), "%s/pwm%d/enable", PWM_CHIP, canal);
    resultado = escribir_sysfs(ruta, "1");
    if (resultado == 0)
    {
        pwm_preparado[canal] = 1;
    }

    return resultado;
}

// duty 0..100 % a la rueda
static void pwm_fijar(int rueda, float porcentaje)
{
    char ruta[128];
    char valor[32];
    long nanosegundos;
    int canal;

    if (porcentaje < 0.0f)
    {
        porcentaje = 0.0f;
    }
    if (porcentaje > 100.0f)
    {
        porcentaje = 100.0f;
    }

    canal = (rueda == 0) ? PWM_CANAL_IZQ : PWM_CANAL_DER;
    if (!pwm_preparado[canal])
    {
        return;
    }

    nanosegundos = (long)((porcentaje * PWM_PERIOD_NS) / 100.0f);

    snprintf(ruta, sizeof(ruta), "%s/pwm%d/duty_cycle", PWM_CHIP, canal);
    snprintf(valor, sizeof(valor), "%ld", nanosegundos);
    escribir_sysfs(ruta, valor);
}

// pide GPIO de dirección y PWM; arranca parado
int motores_iniciar(void)
{
    struct gpiod_line_settings *ajustes;
    struct gpiod_line_config *config_lineas;
    struct gpiod_request_config *config_peticion;
    unsigned int pines[4] = {
        PIN_IN1_IZQ, PIN_IN2_IZQ, PIN_IN3_DER, PIN_IN4_DER
    };

    // fuerza ALT0 en B12/B13 (PWM0/PWM1)
    if (system("pinctrl set 12 a0") != 0 ||
        system("pinctrl set 13 a0") != 0)
    {
        fprintf(stderr, "No se pudieron seleccionar PWM0/PWM1 en B12/B13\n");
        return -1;
    }

    chip_direccion = gpiod_chip_open(GPIO_CHIP);
    if (chip_direccion == NULL)
    {
        perror("No se pudo abrir el GPIO de motores");
        return -1;
    }

    ajustes = gpiod_line_settings_new();
    config_lineas = gpiod_line_config_new();
    config_peticion = gpiod_request_config_new();
    if (ajustes == NULL || config_lineas == NULL || config_peticion == NULL)
    {
        fprintf(stderr, "No se pudieron crear las configuraciones GPIO\n");
        gpiod_line_settings_free(ajustes);
        gpiod_line_config_free(config_lineas);
        gpiod_request_config_free(config_peticion);
        return -1;
    }

    gpiod_line_settings_set_direction(ajustes, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(ajustes, GPIOD_LINE_VALUE_INACTIVE);
    gpiod_line_config_add_line_settings(config_lineas, pines, 4, ajustes);
    gpiod_request_config_set_consumer(config_peticion, "robot-direccion");

    peticion_direccion = gpiod_chip_request_lines(
        chip_direccion, config_peticion, config_lineas);

    gpiod_line_settings_free(ajustes);
    gpiod_line_config_free(config_lineas);
    gpiod_request_config_free(config_peticion);

    if (peticion_direccion == NULL)
    {
        perror("No se pudieron solicitar los pines de dirección");
        return -1;
    }

    if (pwm_configurar(PWM_CANAL_IZQ) < 0)
    {
        return -1;
    }
    if (pwm_configurar(PWM_CANAL_DER) < 0)
    {
        return -1;
    }

    motores_parar();
    return 0;
}

// fija sentido y duty de una rueda
void motor_fijar(int rueda, DireccionMotor direccion, float porcentaje)
{
    unsigned int pines[2];
    enum gpiod_line_value valores[2];

    if (peticion_direccion == NULL || (rueda != 0 && rueda != 1))
    {
        return;
    }

    if (rueda == 0)
    {
        pines[0] = PIN_IN1_IZQ;
        pines[1] = PIN_IN2_IZQ;
    }
    else
    {
        pines[0] = PIN_IN3_DER;
        pines[1] = PIN_IN4_DER;
    }

    if (porcentaje <= 0.0f)
    {
        direccion = MOTOR_PARADO;
    }

    if (direccion == MOTOR_AVANCE)
    {
        // IN invertido para que AVANCE vaya hacia delante
        valores[0] = GPIOD_LINE_VALUE_INACTIVE;
        valores[1] = GPIOD_LINE_VALUE_ACTIVE;
    }
    else if (direccion == MOTOR_RETROCESO)
    {
        valores[0] = GPIOD_LINE_VALUE_ACTIVE;
        valores[1] = GPIOD_LINE_VALUE_INACTIVE;
    }
    else
    {
        valores[0] = GPIOD_LINE_VALUE_INACTIVE;
        valores[1] = GPIOD_LINE_VALUE_INACTIVE;
        porcentaje = 0.0f;
    }

    gpiod_line_request_set_values_subset(
        peticion_direccion, 2, pines, valores);
    pwm_fijar(rueda, porcentaje);
}

// corta PWM y deja IN en reposo
void motores_parar(void)
{
    if (pwm_preparado[0])
    {
        pwm_fijar(0, 0.0f);
    }
    if (pwm_preparado[1])
    {
        pwm_fijar(1, 0.0f);
    }

    if (peticion_direccion != NULL)
    {
        motor_fijar(0, MOTOR_PARADO, 0.0f);
        motor_fijar(1, MOTOR_PARADO, 0.0f);
    }
}

// deshabilita PWM y libera GPIO
void motores_liberar(void)
{
    char ruta[128];
    int canal;

    motores_parar();

    for (canal = 0; canal < 2; canal++)
    {
        if (pwm_preparado[canal])
        {
            snprintf(ruta, sizeof(ruta), "%s/pwm%d/enable", PWM_CHIP, canal);
            escribir_sysfs(ruta, "0");
            pwm_preparado[canal] = 0;
        }
    }

    if (peticion_direccion != NULL)
    {
        gpiod_line_request_release(peticion_direccion);
        peticion_direccion = NULL;
    }
    if (chip_direccion != NULL)
    {
        gpiod_chip_close(chip_direccion);
        chip_direccion = NULL;
    }
}
