#include "indicador.h"
#include "robot.h"

#include <gpiod.h>
#include <stdio.h>

static struct gpiod_chip *chip_led = NULL;
static struct gpiod_line_request *peticion_led = NULL;

// configura los dos LEDs (apagados)
int indicador_iniciar(void)
{
    struct gpiod_line_settings *ajustes;
    struct gpiod_line_config *config_lineas;
    struct gpiod_request_config *config_peticion;
    unsigned int pines[2] = {PIN_LED_OBSTACULO, PIN_LED_2};

    chip_led = gpiod_chip_open(GPIO_CHIP);
    if (chip_led == NULL)
    {
        perror("No se pudo abrir el GPIO del LED");
        return -1;
    }

    ajustes = gpiod_line_settings_new();
    config_lineas = gpiod_line_config_new();
    config_peticion = gpiod_request_config_new();
    if (ajustes == NULL || config_lineas == NULL || config_peticion == NULL)
    {
        fprintf(stderr, "No se pudo crear la configuración del LED\n");
        gpiod_line_settings_free(ajustes);
        gpiod_line_config_free(config_lineas);
        gpiod_request_config_free(config_peticion);
        return -1;
    }

    gpiod_line_settings_set_direction(ajustes, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(ajustes, GPIOD_LINE_VALUE_INACTIVE);
    gpiod_line_config_add_line_settings(config_lineas, pines, 2, ajustes);
    gpiod_request_config_set_consumer(config_peticion, "robot-leds");

    peticion_led = gpiod_chip_request_lines(
        chip_led, config_peticion, config_lineas);

    gpiod_line_settings_free(ajustes);
    gpiod_line_config_free(config_lineas);
    gpiod_request_config_free(config_peticion);

    if (peticion_led == NULL)
    {
        perror("No se pudo solicitar el LED de obstáculo");
        return -1;
    }

    return 0;
}

// enciende/apaga LED1 (obstáculo)
void indicador_fijar(int encendido)
{
    enum gpiod_line_value valor;

    if (peticion_led == NULL)
    {
        return;
    }

    valor = encendido ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE;
    gpiod_line_request_set_value(peticion_led, PIN_LED_OBSTACULO, valor);
}

// enciende/apaga LED2 (tesoro)
void indicador_fijar_2(int encendido)
{
    enum gpiod_line_value valor;

    if (peticion_led == NULL)
    {
        return;
    }

    valor = encendido ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE;
    gpiod_line_request_set_value(peticion_led, PIN_LED_2, valor);
}

// apaga LEDs y libera GPIO
void indicador_liberar(void)
{
    indicador_fijar(0);
    indicador_fijar_2(0);

    if (peticion_led != NULL)
    {
        gpiod_line_request_release(peticion_led);
        peticion_led = NULL;
    }
    if (chip_led != NULL)
    {
        gpiod_chip_close(chip_led);
        chip_led = NULL;
    }
}
