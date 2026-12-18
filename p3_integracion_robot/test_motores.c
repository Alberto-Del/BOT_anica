// test_motores.c: mueve las ruedas y muestra los pulsos
#include "robot.h"
#include "encoders.h"
#include "motores.h"

#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#define PORCENTAJE_PRUEBA 100.0f
#define PASO_MS 200
#define PASOS_MAXIMOS 300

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

static void imprimir_uso(const char *nombre)
{
    fprintf(stderr, "Uso: %s [segundos 1-60] [rueda 0=izq 1=der] [a|r]\n",
            nombre);
}

int main(int argc, char *argv[])
{
    long pulsos[2] = {0, 0};
    DireccionMotor direccion = MOTOR_AVANCE;
    int segundos = 10;
    int rueda = -1;
    int pasos;
    int paso;
    int correcto;

    if (argc > 4)
    {
        imprimir_uso(argv[0]);
        return EXIT_FAILURE;
    }

    if (argc >= 2)
    {
        segundos = atoi(argv[1]);
        if (segundos < 1 || segundos > 60)
        {
            imprimir_uso(argv[0]);
            return EXIT_FAILURE;
        }
    }

    if (argc >= 3)
    {
        rueda = atoi(argv[2]);
        if (rueda != 0 && rueda != 1)
        {
            imprimir_uso(argv[0]);
            return EXIT_FAILURE;
        }
    }

    if (argc >= 4)
    {
        if (argv[3][0] == 'r')
        {
            direccion = MOTOR_RETROCESO;
        }
        else if (argv[3][0] != 'a')
        {
            imprimir_uso(argv[0]);
            return EXIT_FAILURE;
        }
    }

    signal(SIGINT, manejar_senal);
    signal(SIGTERM, manejar_senal);

    correcto = motores_iniciar();
    if (correcto == 0)
    {
        correcto = encoders_iniciar();
    }

    if (correcto != 0)
    {
        fprintf(stderr, "No se pudo iniciar la prueba de motores.\n");
        motores_liberar();
        return EXIT_FAILURE;
    }

    printf("Movimiento al %.0f %% durante %d segundos",
           PORCENTAJE_PRUEBA, segundos);
    if (rueda < 0)
    {
        printf(" (ambas ruedas)");
    }
    else
    {
        printf(" (rueda %s)", (rueda == 0) ? "izquierda" : "derecha");
    }
    printf(" en sentido %s. Ctrl+C para parar antes.\n",
           (direccion == MOTOR_AVANCE) ? "avance" : "retroceso");
    fflush(stdout);

    if (rueda < 0 || rueda == 0)
    {
        motor_fijar(0, direccion, PORCENTAJE_PRUEBA);
    }
    if (rueda < 0 || rueda == 1)
    {
        motor_fijar(1, direccion, PORCENTAJE_PRUEBA);
    }

    pasos = segundos * (1000 / PASO_MS);
    if (pasos > PASOS_MAXIMOS)
    {
        pasos = PASOS_MAXIMOS;
    }

    for (paso = 0; paso < pasos && ejecutando; paso++)
    {
        pausa_ms(PASO_MS);
        encoders_leer_pulsos(pulsos);
        printf("t=%4d ms | pulsos I=%ld D=%ld\n", (paso + 1) * PASO_MS,
               pulsos[0], pulsos[1]);
        fflush(stdout);
    }

    ejecutando = 0;
    motores_parar();
    encoders_liberar();
    motores_liberar();
    printf("Motores detenidos. Pulsos finales I=%ld D=%ld\n",
           pulsos[0], pulsos[1]);

    return EXIT_SUCCESS;
}
