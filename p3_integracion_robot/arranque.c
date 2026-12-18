#include "robot.h"
#include "arranque.h"
#include "indicador.h"
#include "sensores.h"

#include <gpiod.h>
#include <stdio.h>
#include <time.h>

// umbrales de mano: puesta y retirada
#define ARRANQUE_UMBRAL_MANO_CM 10.0f
#define ARRANQUE_UMBRAL_RETIRADA_CM 15.0f

// 15 ciclos = 0,3 s
#define ARRANQUE_MANO_CONFIRMA_CICLOS 15

// cuenta atrás: 3 destellos de LED1
#define ARRANQUE_DESTELLOS 3
#define ARRANQUE_DESTELLO_ON_MS 400.0

// antirrebote y periodo de espera
#define ARRANQUE_REBOTE_MS 30.0
#define ARRANQUE_PERIODO_MS 20.0

// SW1 opcional
static struct gpiod_chip *chip_boton = NULL;
static struct gpiod_line_request *peticion_boton = NULL;
static int boton_disponible = 0;

// pausa en ms
static void pausa_ms(double milisegundos)
{
    struct timespec pausa;

    pausa.tv_sec = (time_t)(milisegundos / 1000.0);
    pausa.tv_nsec = (long)((milisegundos -
                            (double)pausa.tv_sec * 1000.0) * 1000000.0);
    nanosleep(&pausa, NULL);
}

static double segundos_monotonicos(void)
{
    struct timespec ahora;

    clock_gettime(CLOCK_MONOTONIC, &ahora);
    return (double)ahora.tv_sec + (double)ahora.tv_nsec / 1000000000.0;
}

// 1 si SW1 pulsado (cierra a GND)
static int boton_pulsado(void)
{
    enum gpiod_line_value valor;

    if (!boton_disponible)
    {
        return 0;
    }

    valor = gpiod_line_request_get_value(peticion_boton, PIN_BOTON_SW1);
    if (valor != GPIOD_LINE_VALUE_INACTIVE)
    {
        return 0;
    }

    pausa_ms(ARRANQUE_REBOTE_MS);
    valor = gpiod_line_request_get_value(peticion_boton, PIN_BOTON_SW1);
    return (valor == GPIOD_LINE_VALUE_INACTIVE);
}

// mínimo de los dos Sharp (plano delantero)
static float distancia_frontal(const LecturasSensores *lecturas)
{
    float distancia = lecturas->sharp_cm_frontal[0];

    if (lecturas->sharp_cm_frontal[1] < distancia)
    {
        distancia = lecturas->sharp_cm_frontal[1];
    }
    return distancia;
}

static int mano_delante(const LecturasSensores *lecturas)
{
    return distancia_frontal(lecturas) < ARRANQUE_UMBRAL_MANO_CM;
}

static int mano_retirada(const LecturasSensores *lecturas)
{
    return distancia_frontal(lecturas) > ARRANQUE_UMBRAL_RETIRADA_CM;
}

// telemetría de la espera (cada 0,5 s)
static void imprimir_espera(const LecturasSensores *lecturas)
{
    printf("arranque: esperando (SW1 en B6 o mano retirada del Sharp) | "
           "CNY I=%4d(%s) D=%4d(%s) | SH tras=%5.1f del=%5.1f cm | %s\n",
           lecturas->cny_crudo[0],
           lecturas->cny_negro[0] ? "N" : "B",
           lecturas->cny_crudo[1],
           lecturas->cny_negro[1] ? "N" : "B",
           lecturas->sharp_cm_frontal[0],
           lecturas->sharp_cm_frontal[1],
           lecturas->datos_validos ? "datos OK" : "sin datos");
    fflush(stdout);
}

// cuenta atrás con LED1; -1 si Ctrl+C
static int cuenta_atras(void)
{
    int destello;

    for (destello = 0; destello < ARRANQUE_DESTELLOS; destello++)
    {
        if (!ejecutando)
        {
            indicador_fijar(0);
            return -1;
        }

        indicador_fijar(1);
        pausa_ms(ARRANQUE_DESTELLO_ON_MS);

        if (!ejecutando)
        {
            indicador_fijar(0);
            return -1;
        }

        indicador_fijar(0);
        pausa_ms(ARRANQUE_DESTELLO_ON_MS);
    }

    return 0;
}

// pide SW1; sin él se arranca con el Sharp
int arranque_iniciar(void)
{
    struct gpiod_line_settings *ajustes;
    struct gpiod_line_config *config_lineas;
    struct gpiod_request_config *config_peticion;
    unsigned int pin = PIN_BOTON_SW1;

    chip_boton = gpiod_chip_open(GPIO_CHIP);
    if (chip_boton == NULL)
    {
        fprintf(stderr, "aviso: sin GPIO para SW1; arranque por Sharp.\n");
        return 0;
    }

    ajustes = gpiod_line_settings_new();
    config_lineas = gpiod_line_config_new();
    config_peticion = gpiod_request_config_new();
    if (ajustes == NULL || config_lineas == NULL || config_peticion == NULL)
    {
        fprintf(stderr, "aviso: sin configuración de SW1; arranque por Sharp.\n");
        gpiod_line_settings_free(ajustes);
        gpiod_line_config_free(config_lineas);
        gpiod_request_config_free(config_peticion);
        gpiod_chip_close(chip_boton);
        chip_boton = NULL;
        return 0;
    }

    gpiod_line_settings_set_direction(ajustes, GPIOD_LINE_DIRECTION_INPUT);
    gpiod_line_settings_set_bias(ajustes, GPIOD_LINE_BIAS_PULL_UP);
    gpiod_line_config_add_line_settings(config_lineas, &pin, 1, ajustes);
    gpiod_request_config_set_consumer(config_peticion, "robot-arranque");

    peticion_boton = gpiod_chip_request_lines(chip_boton, config_peticion,
                                              config_lineas);

    gpiod_line_settings_free(ajustes);
    gpiod_line_config_free(config_lineas);
    gpiod_request_config_free(config_peticion);

    if (peticion_boton == NULL)
    {
        fprintf(stderr, "aviso: no se pudo solicitar SW1; arranque por Sharp.\n");
        gpiod_chip_close(chip_boton);
        chip_boton = NULL;
        return 0;
    }

    boton_disponible = 1;
    return 0;
}

// espera SW1 o mano retirada; 0 = arrancar
int arranque_esperar(void)
{
    LecturasSensores lecturas;
    int mano_vista = 0;
    int confirmaciones = 0;
    double proximo_aviso = 0.0;

    indicador_fijar(0);

    while (ejecutando)
    {
        sensores_obtener(&lecturas);

        if (boton_pulsado())
        {
            return cuenta_atras();
        }

        if (mano_delante(&lecturas))
        {
            if (confirmaciones < ARRANQUE_MANO_CONFIRMA_CICLOS)
            {
                confirmaciones++;
            }
            mano_vista = 1;
        }
        else if (mano_vista)
        {
            if (mano_retirada(&lecturas) &&
                confirmaciones >= ARRANQUE_MANO_CONFIRMA_CICLOS)
            {
                return cuenta_atras();
            }
            if (mano_retirada(&lecturas) &&
                confirmaciones < ARRANQUE_MANO_CONFIRMA_CICLOS)
            {
                // se retiró antes de confirmar
                mano_vista = 0;
                confirmaciones = 0;
            }
        }

        if (segundos_monotonicos() >= proximo_aviso)
        {
            imprimir_espera(&lecturas);
            proximo_aviso = segundos_monotonicos() + TELEMETRIA_DT_SEG;
        }

        pausa_ms(ARRANQUE_PERIODO_MS);
    }

    return -1;
}

// libera SW1 (seguro tras init parcial)
void arranque_liberar(void)
{
    if (peticion_boton != NULL)
    {
        gpiod_line_request_release(peticion_boton);
        peticion_boton = NULL;
    }
    if (chip_boton != NULL)
    {
        gpiod_chip_close(chip_boton);
        chip_boton = NULL;
    }
    boton_disponible = 0;
}
