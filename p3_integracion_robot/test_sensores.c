// test_sensores.c: muestra los 4 sensores (crudo y cm)
#include "robot.h"
#include "sensores.h"

#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#define PERIODO_MS 300.0

// bandera de salida (señales)
volatile sig_atomic_t ejecutando = 1;

static void manejar_senal(int senal)
{
    (void)senal;
    ejecutando = 0;
}

// pausa en ms
static void pausa_ms(double milisegundos)
{
    struct timespec pausa;

    pausa.tv_sec = (time_t)(milisegundos / 1000.0);
    pausa.tv_nsec = (long)((milisegundos -
                            (double)pausa.tv_sec * 1000.0) * 1000000.0);
    nanosleep(&pausa, NULL);
}

static double transcurrido(const struct timespec *inicio)
{
    struct timespec ahora;

    clock_gettime(CLOCK_MONOTONIC, &ahora);
    return (double)(ahora.tv_sec - inicio->tv_sec) +
           (double)(ahora.tv_nsec - inicio->tv_nsec) / 1000000000.0;
}

// texto de estado de la telemetría
static const char *estado_de(const LecturasSensores *lecturas)
{
    if (lecturas->bloqueo_obstaculo)
    {
        return (lecturas->sharp_cm_frontal[1] >= DISTANCIA_PARADA_CM) ?
               "OBSTACULO TRAS" : "OBSTACULO";
    }

    return lecturas->datos_validos ? "MARCHA" : "ESPERANDO DATOS";
}

int main(void)
{
    struct timespec inicio;
    LecturasSensores lecturas;

    signal(SIGINT, manejar_senal);
    signal(SIGTERM, manejar_senal);

    if (sensores_iniciar() != 0)
    {
        fprintf(stderr, "No se pudo iniciar la adquisición de sensores.\n");
        return EXIT_FAILURE;
    }

    printf("test de sensores: CNY izquierdo (A5) y derecho (A6), sharp "
           "delantero (A4) y trasero (A7).\n");
    printf("SHtras: crudo/medido y '->' referido al delantero "
           "(desfase %.1f cm).\n", DESFASE_SHARP_TRASERO_CM);
    printf("Ctrl+C para salir.\n\n");
    fflush(stdout);

    clock_gettime(CLOCK_MONOTONIC, &inicio);

    while (ejecutando)
    {
        sensores_obtener(&lecturas);

        printf("t=%6.1f | CNY I=%4d(%s) D=%4d(%s) | "
               "SHtras=%4d/%5.1f->%5.1fcm SHdel=%4d/%5.1fcm | %s\n",
               transcurrido(&inicio),
               lecturas.cny_crudo[0], lecturas.cny_negro[0] ? "N" : "B",
               lecturas.cny_crudo[1], lecturas.cny_negro[1] ? "N" : "B",
               lecturas.sharp_crudo[0], lecturas.sharp_cm[0],
               lecturas.sharp_cm_frontal[0],
               lecturas.sharp_crudo[1], lecturas.sharp_cm[1],
               estado_de(&lecturas));
        fflush(stdout);

        pausa_ms(PERIODO_MS);
    }

    sensores_liberar();
    printf("prueba terminada.\n");
    return EXIT_SUCCESS;
}
