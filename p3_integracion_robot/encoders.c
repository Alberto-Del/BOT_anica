#include "encoders.h"
#include "robot.h"

#include <gpiod.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>

static struct gpiod_chip *chip_encoder = NULL;
static struct gpiod_line_request *peticion_encoder = NULL;
static pthread_t hilo_encoder;
static int hilo_creado = 0;

static long pulsos[2] = {0, 0};
static pthread_mutex_t mutex_pulsos = PTHREAD_MUTEX_INITIALIZER;

// tabla de cuadratura
static const int8_t TABLA_CUADRATURA[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

// pin -> rueda (0 izq, 1 der, -1 otro)
static int rueda_de_pin(unsigned int pin)
{
    if (pin == PIN_ENC_A_IZQ || pin == PIN_ENC_B_IZQ)
    {
        return 0;
    }
    if (pin == PIN_ENC_A_DER || pin == PIN_ENC_B_DER)
    {
        return 1;
    }
    return -1;
}

// actualiza el estado A/B y da el delta
static int procesar_flanco(int estados[2], unsigned int pin, int nivel)
{
    int rueda;
    int anterior;
    int nuevo;
    int es_canal_a;

    rueda = rueda_de_pin(pin);
    if (rueda < 0)
    {
        return 0;
    }

    es_canal_a = (pin == PIN_ENC_A_IZQ || pin == PIN_ENC_A_DER);
    anterior = estados[rueda];

    if (es_canal_a)
    {
        nuevo = (anterior & 0x01) | (nivel << 1);
    }
    else
    {
        nuevo = (anterior & 0x02) | nivel;
    }

    estados[rueda] = nuevo;
    return TABLA_CUADRATURA[((anterior & 0x03) << 2) | nuevo];
}

// hilo: acumula pulsos de los encoders
static void *trabajo_encoder(void *argumento)
{
    struct gpiod_edge_event_buffer *buffer;
    enum gpiod_line_value valores[4];
    int estados[2] = {0, 0};
    int espera;

    (void)argumento;
    buffer = gpiod_edge_event_buffer_new(64);
    if (buffer == NULL)
    {
        fprintf(stderr, "No se pudo crear el búfer de encoders\n");
        ejecutando = 0;
        return NULL;
    }

    if (gpiod_line_request_get_values(peticion_encoder, valores) < 0)
    {
        perror("No se pudo leer el estado inicial de encoders");
        gpiod_edge_event_buffer_free(buffer);
        ejecutando = 0;
        return NULL;
    }

    estados[0] = ((valores[0] == GPIOD_LINE_VALUE_ACTIVE) << 1) |
                 (valores[1] == GPIOD_LINE_VALUE_ACTIVE);
    estados[1] = ((valores[2] == GPIOD_LINE_VALUE_ACTIVE) << 1) |
                 (valores[3] == GPIOD_LINE_VALUE_ACTIVE);

    while (ejecutando)
    {
        espera = gpiod_line_request_wait_edge_events(
            peticion_encoder, 100000000);

        if (espera < 0)
        {
            perror("Error esperando eventos de encoder");
            ejecutando = 0;
        }
        else if (espera > 0)
        {
            int cantidad;
            int indice;

            cantidad = gpiod_line_request_read_edge_events(
                peticion_encoder, buffer, 64);

            for (indice = 0; indice < cantidad; indice++)
            {
                struct gpiod_edge_event *evento;
                unsigned int pin;
                enum gpiod_edge_event_type tipo;
                int nivel;
                int incremento;

                evento = gpiod_edge_event_buffer_get_event(buffer, indice);
                pin = gpiod_edge_event_get_line_offset(evento);
                tipo = gpiod_edge_event_get_event_type(evento);
                nivel = (tipo == GPIOD_EDGE_EVENT_RISING_EDGE) ? 1 : 0;
                incremento = procesar_flanco(estados, pin, nivel);

                if (incremento != 0)
                {
                    int rueda = rueda_de_pin(pin);
                    pthread_mutex_lock(&mutex_pulsos);
                    pulsos[rueda] += incremento;
                    pthread_mutex_unlock(&mutex_pulsos);
                }
            }
        }
    }

    gpiod_edge_event_buffer_free(buffer);
    return NULL;
}

// pide los 4 canales y lanza el hilo
int encoders_iniciar(void)
{
    struct gpiod_line_settings *ajustes;
    struct gpiod_line_config *config_lineas;
    struct gpiod_request_config *config_peticion;
    unsigned int pines[4] = {
        PIN_ENC_A_IZQ, PIN_ENC_B_IZQ, PIN_ENC_A_DER, PIN_ENC_B_DER
    };
    int resultado;

    chip_encoder = gpiod_chip_open(GPIO_CHIP);
    if (chip_encoder == NULL)
    {
        perror("No se pudo abrir el GPIO de encoders");
        return -1;
    }

    ajustes = gpiod_line_settings_new();
    config_lineas = gpiod_line_config_new();
    config_peticion = gpiod_request_config_new();
    if (ajustes == NULL || config_lineas == NULL || config_peticion == NULL)
    {
        fprintf(stderr, "No se pudieron crear las configuraciones de encoder\n");
        gpiod_line_settings_free(ajustes);
        gpiod_line_config_free(config_lineas);
        gpiod_request_config_free(config_peticion);
        return -1;
    }

    gpiod_line_settings_set_direction(ajustes, GPIOD_LINE_DIRECTION_INPUT);
    gpiod_line_settings_set_bias(ajustes, GPIOD_LINE_BIAS_PULL_UP);
    gpiod_line_settings_set_edge_detection(ajustes, GPIOD_LINE_EDGE_BOTH);
    gpiod_line_config_add_line_settings(config_lineas, pines, 4, ajustes);
    gpiod_request_config_set_consumer(config_peticion, "robot-encoders");

    peticion_encoder = gpiod_chip_request_lines(
        chip_encoder, config_peticion, config_lineas);

    gpiod_line_settings_free(ajustes);
    gpiod_line_config_free(config_lineas);
    gpiod_request_config_free(config_peticion);

    if (peticion_encoder == NULL)
    {
        perror("No se pudieron solicitar los encoders");
        return -1;
    }

    resultado = pthread_create(&hilo_encoder, NULL, trabajo_encoder, NULL);
    if (resultado != 0)
    {
        fprintf(stderr, "No se pudo crear el hilo de encoders\n");
        return -1;
    }

    hilo_creado = 1;
    return 0;
}

// copia los pulsos (con mutex)
void encoders_leer_pulsos(long salida[2])
{
    pthread_mutex_lock(&mutex_pulsos);
    salida[0] = pulsos[0];
    salida[1] = pulsos[1];
    pthread_mutex_unlock(&mutex_pulsos);
}

// join del hilo y libera GPIO
void encoders_liberar(void)
{
    if (hilo_creado)
    {
        pthread_join(hilo_encoder, NULL);
        hilo_creado = 0;
    }
    if (peticion_encoder != NULL)
    {
        gpiod_line_request_release(peticion_encoder);
        peticion_encoder = NULL;
    }
    if (chip_encoder != NULL)
    {
        gpiod_chip_close(chip_encoder);
        chip_encoder = NULL;
    }
}
