// siguelineas.c: sigue la cinta negra con los CNY70 (P5)
#include "robot.h"
#include "arranque.h"
#include "encoders.h"
#include "indicador.h"
#include "motores.h"
#include "odometria.h"
#include "pid.h"
#include "sensores.h"

#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

// ajustes de línea
#define RPM_BASE_LINEA 80.0f
#define K_GIRO_LINEA 45.0f
// búsqueda: pivote y barrido (3 s)
#define RPM_BUSQUEDA_LINEA 60.0f
#define CICLOS_CAMBIO_BUSQUEDA 150
// tope de 20 s sin línea
#define CICLOS_MAX_SIN_LINEA 1000
// primer pivote a la izquierda
#define LADO_BUSQUEDA_INICIAL -1

// música de la manga
#define MUSICA_FICHERO "musica_manga.mp3"
#define MUSICA_DISPOSITIVO "plughw:CARD=Headphones,DEV=0"
#define MUSICA_VOLUMEN "100"
// volumen al 300 % por software
#define MUSICA_FILTRO_VOLUMEN "volume=5.0"
#define MUSICA_ORDEN_VOLUMEN "amixer -q -D hw:CARD=Headphones sset PCM 100%"

// bandera de salida (señales)
volatile sig_atomic_t ejecutando = 1;

// ajustes por argumentos
static float config_rpm = RPM_BASE_LINEA;
static float config_giro = K_GIRO_LINEA;
static float config_busqueda = RPM_BUSQUEDA_LINEA;

// pid de la música (-1 = no hay)
static pid_t musica_pid = -1;

// estado de la búsqueda de línea
typedef struct
{
    int lado_ultimo;
    int lado_busqueda;
    int buscando;
    long ciclos_sin_linea;
    long ciclos_pivote;
} EstadoSigue;

// Ctrl+C: solo pide salir
static void manejar_senal(int senal)
{
    (void)senal;
    ejecutando = 0;
}

// arranca ffplay en bucle (hijo)
static void iniciar_musica(void)
{
    pid_t pid;

    if (system(MUSICA_ORDEN_VOLUMEN) != 0)
    {
        fprintf(stderr, "aviso: no se pudo fijar el volumen al maximo.\n");
    }

    pid = fork();
    if (pid < 0)
    {
        perror("No se pudo arrancar la musica");
        return;
    }

    if (pid == 0)
    {
        setenv("SDL_AUDIODRIVER", "alsa", 1);
        setenv("AUDIODEV", MUSICA_DISPOSITIVO, 1);
        execlp("ffplay", "ffplay", "-nodisp", "-autoexit",
               "-volume", MUSICA_VOLUMEN, "-af", MUSICA_FILTRO_VOLUMEN,
               "-loop", "0", "-loglevel", "error",
               MUSICA_FICHERO, (char *)NULL);
        perror("No se pudo ejecutar ffplay");
        _exit(127);
    }

    musica_pid = pid;
}

// corta y recoge el hijo de música
static void parar_musica(void)
{
    if (musica_pid <= 0)
    {
        return;
    }

    kill(musica_pid, SIGTERM);
    while (waitpid(musica_pid, NULL, 0) < 0 && errno == EINTR)
    {
    }
    musica_pid = -1;
}

static void mostrar_uso(const char *programa)
{
    printf("Uso: %s [--rpm N] [--giro N] [--busqueda N] [--umbral N] "
           "[--sensores]\n", programa);
    printf("  --rpm       velocidad base de crucero en RPM (defecto %.0f)\n",
           RPM_BASE_LINEA);
    printf("  --giro      correccion por sensor en RPM (defecto %.0f)\n",
           K_GIRO_LINEA);
    printf("  --busqueda  RPM de pivote al perder la linea (defecto %.0f)\n",
           RPM_BUSQUEDA_LINEA);
    printf("  --umbral    umbral CNY de los dos sensores, 1..1023 "
           "(defecto 100)\n");
    printf("  --sensores  solo lectura de CNY, sin mover motores\n");
    printf("  0 en --rpm/--giro/--busqueda: banco, sin movimiento "
           "(la musica suena tras arrancar)\n");
}

// lee los argumentos opcionales
static int leer_argumentos(int argc, char *argv[], float *rpm, float *giro,
                           float *busqueda, int *umbral_cny,
                           int *solo_sensores)
{
    int indice;

    *rpm = RPM_BASE_LINEA;
    *giro = K_GIRO_LINEA;
    *busqueda = RPM_BUSQUEDA_LINEA;
    *umbral_cny = -1;
    *solo_sensores = 0;

    for (indice = 1; indice < argc; indice++)
    {
        if (strcmp(argv[indice], "--rpm") == 0 && indice + 1 < argc)
        {
            indice++;
            *rpm = (float)atof(argv[indice]);
        }
        else if (strcmp(argv[indice], "--giro") == 0 && indice + 1 < argc)
        {
            indice++;
            *giro = (float)atof(argv[indice]);
        }
        else if (strcmp(argv[indice], "--busqueda") == 0 && indice + 1 < argc)
        {
            indice++;
            *busqueda = (float)atof(argv[indice]);
        }
        else if (strcmp(argv[indice], "--umbral") == 0 && indice + 1 < argc)
        {
            indice++;
            *umbral_cny = atoi(argv[indice]);
        }
        else if (strcmp(argv[indice], "--sensores") == 0)
        {
            *solo_sensores = 1;
        }
        else
        {
            return -1;
        }
    }

    if (*rpm < 0.0f || *giro < 0.0f || *busqueda < 0.0f)
    {
        return -1;
    }
    if (*umbral_cny != -1 && (*umbral_cny < 1 || *umbral_cny > 1023))
    {
        return -1;
    }

    return 0;
}

// RPM de las dos ruedas (odometría)
static void estimar_ruedas(RuedaOdometria ruedas[2], const long pulsos[2],
                           float rpm[2])
{
    rpm[0] = rueda_odometria_actualizar(&ruedas[0], pulsos[0],
                                        SIGNO_ENCODER_IZQ, CONTROL_DT_SEG);
    rpm[1] = rueda_odometria_actualizar(&ruedas[1], pulsos[1],
                                        SIGNO_ENCODER_DER, CONTROL_DT_SEG);
}

// decisión de línea: recto, giro o búsqueda
static void decidir_linea(const LecturasSensores *lecturas, EstadoSigue *estado,
                          float refs[2])
{
    int negro_izq;
    int negro_der;
    int error;

    refs[0] = 0.0f;
    refs[1] = 0.0f;

    if (!lecturas->datos_validos)
    {
        return;
    }

    negro_izq = lecturas->cny_negro[0];
    negro_der = lecturas->cny_negro[1];

    if (!negro_izq && !negro_der)
    {
        if (!estado->buscando)
        {
            estado->buscando = 1;
            estado->ciclos_sin_linea = 0;
            estado->ciclos_pivote = 0;
            estado->lado_busqueda = (estado->lado_ultimo != 0) ?
                                    estado->lado_ultimo : LADO_BUSQUEDA_INICIAL;
        }
        else
        {
            estado->ciclos_sin_linea++;
            estado->ciclos_pivote++;
            if (estado->ciclos_pivote >= CICLOS_CAMBIO_BUSQUEDA)
            {
                estado->lado_busqueda = -estado->lado_busqueda;
                estado->ciclos_pivote = 0;
            }
        }

        if (estado->lado_busqueda < 0)
        {
            refs[0] = -config_busqueda;
            refs[1] = config_busqueda;
        }
        else
        {
            refs[0] = config_busqueda;
            refs[1] = -config_busqueda;
        }
        return;
    }

    estado->buscando = 0;
    estado->ciclos_sin_linea = 0;
    estado->ciclos_pivote = 0;

    error = negro_der - negro_izq;
    if (error < 0)
    {
        estado->lado_ultimo = -1;
    }
    else if (error > 0)
    {
        estado->lado_ultimo = 1;
    }

    refs[0] = config_rpm + config_giro * (float)error;
    refs[1] = config_rpm - config_giro * (float)error;
}

// PID de cada rueda según las referencias
static void aplicar_control(const float refs[2], ControladorPID pids[2],
                            float rpm[2], float pwm[2])
{
    int rueda;

    for (rueda = 0; rueda < 2; rueda++)
    {
        if (refs[rueda] == 0.0f)
        {
            pid_reiniciar(&pids[rueda]);
            pwm[rueda] = 0.0f;
            motor_fijar(rueda, MOTOR_PARADO, 0.0f);
        }
        else
        {
            DireccionMotor direccion;
            float deseada;
            float medida;

            direccion = (refs[rueda] > 0.0f) ? MOTOR_AVANCE : MOTOR_RETROCESO;
            deseada = fabsf(refs[rueda]);
            medida = fabsf(rpm[rueda]);
            pwm[rueda] = pid_calcular(&pids[rueda], deseada, medida,
                                      CONTROL_DT_SEG);
            motor_fijar(rueda, direccion, pwm[rueda]);
        }
    }
}

// telemetría (cada 0,5 s)
static void imprimir_telemetria(float tiempo, const EstadoSigue *estado,
                                const LecturasSensores *lecturas,
                                const float refs[2], const float rpm[2],
                                const float pwm[2])
{
    const char *modo;

    if (!lecturas->datos_validos)
    {
        modo = "SIN DATOS";
    }
    else if (estado->buscando)
    {
        modo = "BUSCA";
    }
    else
    {
        modo = "LINEA";
    }

    printf("t=%6.2f | %-9s | CNY I=%4d(%s) D=%4d(%s) | "
           "REF=%6.1f/%6.1f RPM=%6.1f/%6.1f PWM=%5.1f/%5.1f | "
           "sin_linea=%4.1fs\n",
           tiempo, modo,
           lecturas->cny_crudo[0],
           lecturas->cny_negro[0] ? "N" : "B",
           lecturas->cny_crudo[1],
           lecturas->cny_negro[1] ? "N" : "B",
           refs[0], refs[1], rpm[0], rpm[1], pwm[0], pwm[1],
           (float)estado->ciclos_sin_linea * CONTROL_DT_SEG);
    fflush(stdout);
}

// init, arranque y lazo a 50 Hz
int main(int argc, char *argv[])
{
    ControladorPID pids[2];
    RuedaOdometria ruedas[2];
    EstadoSigue estado = {0, 0, 0, 0, 0};
    struct timespec siguiente;
    long pulsos[2] = {0, 0};
    float rpm[2] = {0.0f, 0.0f};
    float refs[2] = {0.0f, 0.0f};
    float pwm[2] = {0.0f, 0.0f};
    float tiempo = 0.0f;
    float proxima_telemetria = 0.0f;
    int solo_sensores = 0;
    int umbral_cny = -1;
    int busqueda_anterior = 0;
    int correcto = 0;
    int indice;

    signal(SIGINT, manejar_senal);
    signal(SIGTERM, manejar_senal);

    if (leer_argumentos(argc, argv, &config_rpm, &config_giro,
                        &config_busqueda, &umbral_cny, &solo_sensores) < 0)
    {
        mostrar_uso(argv[0]);
        return EXIT_FAILURE;
    }

    // umbral antes de lanzar el hilo de sensores
    if (umbral_cny > 0)
    {
        sensores_fijar_umbral_cny(umbral_cny);
    }

    if (!solo_sensores)
    {
        correcto = motores_iniciar();
        if (correcto == 0)
        {
            correcto = indicador_iniciar();
        }
        if (correcto == 0)
        {
            correcto = arranque_iniciar();
        }
    }
    if (correcto == 0)
    {
        correcto = encoders_iniciar();
    }
    if (correcto == 0)
    {
        correcto = sensores_iniciar();
    }

    if (correcto == 0)
    {
        encoders_leer_pulsos(pulsos);
        rueda_odometria_iniciar(&ruedas[0], pulsos[0], ODOM_CM_POR_PULSO);
        rueda_odometria_iniciar(&ruedas[1], pulsos[1], ODOM_CM_POR_PULSO);

        for (indice = 0; indice < 2; indice++)
        {
            pid_iniciar(&pids[indice], PID_KP_INICIAL, PID_KI_INICIAL,
                        PID_KD_INICIAL, 0.0f, 100.0f);
        }

        printf("Siguelineas listo: control 50 Hz, sensores 25 Hz.\n");
        printf("Arranque: SW1 en B6 o mano retirada de un Sharp.\n");
        printf("Ajustes: --rpm %.0f --giro %.0f --busqueda %.0f "
               "--umbral %d; tope 20 s sin linea.\n",
               config_rpm, config_giro, config_busqueda,
               (umbral_cny > 0) ? umbral_cny : CNY_UMBRAL_IZQ);

        if (solo_sensores)
        {
            printf("Modo --sensores: motores parados, Ctrl+C para salir.\n");
        }
        else
        {
            // la música suena ya en la espera
            iniciar_musica();

            if (arranque_esperar() == 0)
            {
                // referencia de encoders en la salida
                encoders_leer_pulsos(pulsos);
                rueda_odometria_iniciar(&ruedas[0], pulsos[0],
                                        ODOM_CM_POR_PULSO);
                rueda_odometria_iniciar(&ruedas[1], pulsos[1],
                                        ODOM_CM_POR_PULSO);
            }
        }

        clock_gettime(CLOCK_MONOTONIC, &siguiente);
    }

    while (ejecutando && correcto == 0)
    {
        LecturasSensores lecturas;

        encoders_leer_pulsos(pulsos);
        sensores_obtener(&lecturas);
        estimar_ruedas(ruedas, pulsos, rpm);

        if (!solo_sensores)
        {
            decidir_linea(&lecturas, &estado, refs);

            if (estado.buscando != busqueda_anterior)
            {
                indicador_fijar(estado.buscando);
                busqueda_anterior = estado.buscando;
            }

            if (estado.buscando &&
                estado.ciclos_sin_linea >= CICLOS_MAX_SIN_LINEA)
            {
                printf("20 s sin linea: se detiene el intento.\n");
                fflush(stdout);
                refs[0] = 0.0f;
                refs[1] = 0.0f;
                ejecutando = 0;
            }

            aplicar_control(refs, pids, rpm, pwm);
        }
        else
        {
            refs[0] = 0.0f;
            refs[1] = 0.0f;
            pwm[0] = 0.0f;
            pwm[1] = 0.0f;
        }

        if (tiempo >= proxima_telemetria)
        {
            imprimir_telemetria(tiempo, &estado, &lecturas, refs, rpm, pwm);
            proxima_telemetria = tiempo + TELEMETRIA_DT_SEG;
        }

        tiempo += CONTROL_DT_SEG;
        siguiente.tv_nsec += CONTROL_DT_NS;
        if (siguiente.tv_nsec >= 1000000000L)
        {
            siguiente.tv_sec++;
            siguiente.tv_nsec -= 1000000000L;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &siguiente, NULL);
    }

    parar_musica();
    ejecutando = 0;
    motores_parar();
    indicador_fijar(0);
    sensores_liberar();
    encoders_liberar();
    arranque_liberar();
    indicador_liberar();
    motores_liberar();

    if (correcto == 0)
    {
        printf("siguelineas: robot detenido y recursos liberados.\n");
        return EXIT_SUCCESS;
    }

    fprintf(stderr, "siguelineas: no se pudo inicializar el robot.\n");
    return EXIT_FAILURE;
}
