// robot.c: movimiento manual por teclado (w/a/s/d)
#include "robot.h"
#include "encoders.h"
#include "indicador.h"
#include "motores.h"
#include "pid.h"
#include "sensores.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define TECLA_ADELANTE 'w'
#define TECLA_ATRAS 's'
#define TECLA_IZQUIERDA 'a'
#define TECLA_DERECHA 'd'
#define TECLA_PARAR 'x'
#define TECLA_RAPIDO '+'
#define TECLA_LENTO '-'
#define TECLA_SALIR 'q'
#define TECLA_RUMBO_MENOS '['
#define TECLA_RUMBO_MAS ']'

// paso y límites de velocidad
#define RPM_PASO 20.0f
#define RPM_MINIMA 20.0f
#define RPM_MAXIMA 200.0f

// paso y límites del rumbo
#define RUMBO_PASO 0.01f
#define RUMBO_MINIMO 0.70f
#define RUMBO_MAXIMO 1.30f

// hombre muerto: caducidad de la tecla
#define TIEMPO_SIN_TECLA_MS 400.0

#define PAUSA_TECLADO_MS 20.0

// bandera de salida (señales)
volatile sig_atomic_t ejecutando = 1;

// marcha pedida por el teclado
typedef enum
{
    MARCHA_PARADO = 0,
    MARCHA_ADELANTE,
    MARCHA_ATRAS,
    MARCHA_IZQUIERDA,
    MARCHA_DERECHA
} Marcha;

typedef struct
{
    Marcha marcha;
    float velocidad;
    double sello_seg;        // última tecla de movimiento
    float correccion_izq;    // corrección de rumbo de la izquierda
} OrdenManual;

// estimación de velocidad de una rueda
typedef struct
{
    long pulsos_anteriores;
    float rpm_filtrada;
} EstadoRueda;

static pthread_mutex_t mutex_orden = PTHREAD_MUTEX_INITIALIZER;
static OrdenManual orden_compartida = {MARCHA_PARADO, RPM_BASE, 0.0,
                                       CORRECCION_RUEDA_IZQ};
static pthread_t hilo_teclado;
static int hilo_teclado_creado = 0;

// Ctrl+C: solo pide salir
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

static double segundos_monotonicos(void)
{
    struct timespec ahora;

    clock_gettime(CLOCK_MONOTONIC, &ahora);
    return (double)ahora.tv_sec + (double)ahora.tv_nsec / 1000000000.0;
}

// RPM con filtro EWMA (P3)
static float calcular_rpm(EstadoRueda *estado, long pulsos_actuales,
                          int signo, float dt)
{
    long incremento;
    float rpm_instantanea;

    incremento = (pulsos_actuales - estado->pulsos_anteriores) * signo;
    rpm_instantanea = ((float)incremento * 60.0f) /
                      (CUENTAS_POR_VUELTA * dt);

    estado->rpm_filtrada = FILTRO_RPM_ALFA * rpm_instantanea +
                           (1.0f - FILTRO_RPM_ALFA) * estado->rpm_filtrada;
    estado->pulsos_anteriores = pulsos_actuales;
    return estado->rpm_filtrada;
}

static const char *nombre_marcha(Marcha marcha)
{
    if (marcha == MARCHA_ADELANTE)
    {
        return "adelante";
    }
    if (marcha == MARCHA_ATRAS)
    {
        return "atras";
    }
    if (marcha == MARCHA_IZQUIERDA)
    {
        return "izquierda";
    }
    if (marcha == MARCHA_DERECHA)
    {
        return "derecha";
    }
    return "parado";
}

// marcha -> referencia de cada rueda
static void referencias_de_orden(const OrdenManual *orden, float referencias[2])
{
    referencias[0] = 0.0f;
    referencias[1] = 0.0f;

    if (orden->marcha == MARCHA_ADELANTE)
    {
        referencias[0] = orden->velocidad;
        referencias[1] = orden->velocidad;
    }
    else if (orden->marcha == MARCHA_ATRAS)
    {
        referencias[0] = -orden->velocidad;
        referencias[1] = -orden->velocidad;
    }
    else if (orden->marcha == MARCHA_IZQUIERDA)
    {
        referencias[0] = -orden->velocidad;
        referencias[1] = orden->velocidad;
    }
    else if (orden->marcha == MARCHA_DERECHA)
    {
        referencias[0] = orden->velocidad;
        referencias[1] = -orden->velocidad;
    }

    // ajuste de rumbo en las referencias
    referencias[0] *= orden->correccion_izq;
    referencias[1] *= CORRECCION_RUEDA_DER;
}

// aplica la tecla y muestra el cambio
static void aplicar_tecla(OrdenManual *orden, unsigned char tecla)
{
    // cada repetición renueva el hombre muerto
    if (tecla == TECLA_ADELANTE || tecla == TECLA_ATRAS ||
        tecla == TECLA_IZQUIERDA || tecla == TECLA_DERECHA)
    {
        orden->sello_seg = segundos_monotonicos();
    }

    if (tecla == TECLA_ADELANTE)
    {
        orden->marcha = MARCHA_ADELANTE;
    }
    else if (tecla == TECLA_ATRAS)
    {
        orden->marcha = MARCHA_ATRAS;
    }
    else if (tecla == TECLA_IZQUIERDA)
    {
        orden->marcha = MARCHA_IZQUIERDA;
    }
    else if (tecla == TECLA_DERECHA)
    {
        orden->marcha = MARCHA_DERECHA;
    }
    else if (tecla == TECLA_PARAR || tecla == ' ')
    {
        orden->marcha = MARCHA_PARADO;
    }
    else if (tecla == TECLA_RAPIDO)
    {
        orden->velocidad += RPM_PASO;
        if (orden->velocidad > RPM_MAXIMA)
        {
            orden->velocidad = RPM_MAXIMA;
        }
    }
    else if (tecla == TECLA_LENTO)
    {
        orden->velocidad -= RPM_PASO;
        if (orden->velocidad < RPM_MINIMA)
        {
            orden->velocidad = RPM_MINIMA;
        }
    }
    else if (tecla == TECLA_RUMBO_MENOS)
    {
        orden->correccion_izq -= RUMBO_PASO;
        if (orden->correccion_izq < RUMBO_MINIMO)
        {
            orden->correccion_izq = RUMBO_MINIMO;
        }
    }
    else if (tecla == TECLA_RUMBO_MAS)
    {
        orden->correccion_izq += RUMBO_PASO;
        if (orden->correccion_izq > RUMBO_MAXIMO)
        {
            orden->correccion_izq = RUMBO_MAXIMO;
        }
    }
    else
    {
        return;
    }

    if (tecla == TECLA_RUMBO_MENOS || tecla == TECLA_RUMBO_MAS)
    {
        printf("correccion izquierda: %.2f\n", orden->correccion_izq);
    }
    else
    {
        printf("tecla '%c' -> %s a %.0f rpm\n", tecla,
               nombre_marcha(orden->marcha), orden->velocidad);
    }
    fflush(stdout);
}

// hilo del teclado (raw, no bloqueante)
static void *trabajo_teclado(void *argumento)
{
    struct termios original;
    struct termios sin_canonico;
    int hubo_terminal = 0;
    int leyendo = 1;
    int caducada;
    unsigned char tecla;

    (void)argumento;

    if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &original) == 0)
    {
        sin_canonico = original;
        sin_canonico.c_lflag &= (tcflag_t)~(ICANON | ECHO);
        sin_canonico.c_cc[VMIN] = 1;
        sin_canonico.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &sin_canonico) == 0)
        {
            hubo_terminal = 1;
        }
    }

    fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK);

    while (ejecutando && leyendo)
    {
        ssize_t leidos = read(STDIN_FILENO, &tecla, 1);

        if (leidos > 0)
        {
            if (tecla == TECLA_SALIR)
            {
                ejecutando = 0;
                leyendo = 0;
            }
            else
            {
                pthread_mutex_lock(&mutex_orden);
                aplicar_tecla(&orden_compartida, tecla);
                pthread_mutex_unlock(&mutex_orden);
            }
        }
        else if (leidos == 0)
        {
            pthread_mutex_lock(&mutex_orden);
            orden_compartida.marcha = MARCHA_PARADO;
            pthread_mutex_unlock(&mutex_orden);
            printf("teclado cerrado: el robot queda parado.\n");
            fflush(stdout);
            leyendo = 0;
        }
        else if (errno != EAGAIN && errno != EINTR)
        {
            leyendo = 0;
        }

        // sin repetición: parado
        caducada = 0;
        pthread_mutex_lock(&mutex_orden);
        if (orden_compartida.marcha != MARCHA_PARADO &&
            segundos_monotonicos() - orden_compartida.sello_seg >
                TIEMPO_SIN_TECLA_MS / 1000.0)
        {
            orden_compartida.marcha = MARCHA_PARADO;
            caducada = 1;
        }
        pthread_mutex_unlock(&mutex_orden);

        if (caducada)
        {
            printf("tecla soltada: parado.\n");
            fflush(stdout);
        }

        pausa_ms(PAUSA_TECLADO_MS);
    }

    if (hubo_terminal)
    {
        tcsetattr(STDIN_FILENO, TCSANOW, &original);
    }

    return NULL;
}

// telemetría (cada 0,5 s)
static void imprimir_telemetria(float tiempo, const LecturasSensores *lecturas,
                                Marcha marcha, const float rpm[2],
                                const float referencias[2], const float pwm[2])
{
    const char *estado;

    // distingue el trasero en el aviso
    if (lecturas->bloqueo_obstaculo)
    {
        estado = (lecturas->sharp_cm_frontal[1] >= DISTANCIA_PARADA_CM) ?
                 "SHARP CERCA TRAS" : "SHARP CERCA";
    }
    else
    {
        estado = lecturas->datos_validos ? "MARCHA" : "ESPERANDO DATOS";
    }

    printf("t=%6.2f | %-9s | CNY I=%4d(%s) D=%4d(%s) | "
           "SHtras=%4d/%5.1f->%5.1fcm SHdel=%4d/%5.1fcm | "
           "RPM=%6.1f/%6.1f REF=%6.1f/%6.1f PWM=%5.1f/%5.1f | %s\n",
           tiempo, nombre_marcha(marcha),
           lecturas->cny_crudo[0], lecturas->cny_negro[0] ? "N" : "B",
           lecturas->cny_crudo[1], lecturas->cny_negro[1] ? "N" : "B",
           lecturas->sharp_crudo[0], lecturas->sharp_cm[0],
           lecturas->sharp_cm_frontal[0],
           lecturas->sharp_crudo[1], lecturas->sharp_cm[1],
           rpm[0], rpm[1], referencias[0], referencias[1], pwm[0], pwm[1],
           estado);
    fflush(stdout);
}

// init y lazo de control a 50 Hz
int main(void)
{
    ControladorPID pid_ruedas[2];
    EstadoRueda estados_ruedas[2] = {{0, 0.0f}, {0, 0.0f}};
    struct timespec siguiente;
    float tiempo = 0.0f;
    float proxima_telemetria = 0.0f;
    int correcto = 0;
    int veto_anterior = 0;
    int indice;

    signal(SIGINT, manejar_senal);
    signal(SIGTERM, manejar_senal);

    correcto = motores_iniciar();
    if (correcto == 0)
    {
        correcto = indicador_iniciar();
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
        if (pthread_create(&hilo_teclado, NULL, trabajo_teclado, NULL) != 0)
        {
            fprintf(stderr, "No se pudo crear el hilo del teclado\n");
            correcto = -1;
        }
        else
        {
            hilo_teclado_creado = 1;
        }
    }

    if (correcto == 0)
    {
        for (indice = 0; indice < 2; indice++)
        {
            pid_iniciar(&pid_ruedas[indice], PID_KP_INICIAL,
                        PID_KI_INICIAL, PID_KD_INICIAL, 0.0f, 100.0f);
        }

        printf("Robot listo. Control=50 Hz, sensores=25 Hz.\n");
        printf("Teclas: w adelante, s atras, a izquierda, d derecha, "
               "x parado, + y - velocidad, q salir.\n");
        printf("Hombre muerto: mantén la tecla para andar; al soltarla el "
               "robot se para (%.0f ms).\n", TIEMPO_SIN_TECLA_MS);
        printf("Rumbo: [ y ] bajan o suben la potencia efectiva de la rueda "
               "izquierda (ahora %.2f).\n", CORRECCION_RUEDA_IZQ);
        printf("Sharp < %.1f cm referidos al delantero: bloqueo %s.\n",
               DISTANCIA_PARADA_CM,
               (PARADA_POR_OBSTACULO != 0) ? "ACTIVO" : "desactivado");
        clock_gettime(CLOCK_MONOTONIC, &siguiente);
    }

    while (ejecutando && correcto == 0)
    {
        LecturasSensores lecturas;
        long pulsos[2];
        float rpm[2];
        float referencias[2];
        float pwm[2];
        OrdenManual orden;
        int veto;

        encoders_leer_pulsos(pulsos);
        sensores_obtener(&lecturas);

        rpm[0] = calcular_rpm(&estados_ruedas[0], pulsos[0],
                              SIGNO_ENCODER_IZQ, CONTROL_DT_SEG);
        rpm[1] = calcular_rpm(&estados_ruedas[1], pulsos[1],
                              SIGNO_ENCODER_DER, CONTROL_DT_SEG);

        pthread_mutex_lock(&mutex_orden);
        orden = orden_compartida;
        pthread_mutex_unlock(&mutex_orden);

        referencias_de_orden(&orden, referencias);

        // veto del sharp si PARADA_POR_OBSTACULO = 1
        veto = 0;
        if (PARADA_POR_OBSTACULO)
        {
            if (lecturas.bloqueo_obstaculo &&
                (referencias[0] > 0.0f || referencias[1] > 0.0f))
            {
                veto = 1;
                referencias[0] = 0.0f;
                referencias[1] = 0.0f;
            }
        }
        if (veto && !veto_anterior)
        {
            printf("obstaculo: avance bloqueado (con 's' se retrocede)\n");
            fflush(stdout);
        }
        veto_anterior = veto;

        for (indice = 0; indice < 2; indice++)
        {
            if (referencias[indice] == 0.0f)
            {
                // sin consigna: reinicia el PID
                pid_reiniciar(&pid_ruedas[indice]);
                pwm[indice] = 0.0f;
                motor_fijar(indice, MOTOR_PARADO, 0.0f);
            }
            else
            {
                DireccionMotor direccion;
                float deseada;
                float medida;

                direccion = (referencias[indice] > 0.0f) ?
                            MOTOR_AVANCE : MOTOR_RETROCESO;
                deseada = fabsf(referencias[indice]);
                medida = fabsf(rpm[indice]);
                pwm[indice] = pid_calcular(&pid_ruedas[indice], deseada,
                                           medida, CONTROL_DT_SEG);
                motor_fijar(indice, direccion, pwm[indice]);
            }
        }

        indicador_fijar(lecturas.bloqueo_obstaculo);

        if (tiempo >= proxima_telemetria)
        {
            imprimir_telemetria(tiempo, &lecturas, orden.marcha, rpm,
                                referencias, pwm);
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

    // primero cortar potencia, luego hilos
    ejecutando = 0;
    motores_parar();
    indicador_fijar(0);
    if (hilo_teclado_creado)
    {
        pthread_join(hilo_teclado, NULL);
    }
    sensores_liberar();
    encoders_liberar();
    indicador_liberar();
    motores_liberar();

    if (correcto == 0)
    {
        printf("Robot detenido y recursos liberados.\n");
        return EXIT_SUCCESS;
    }

    fprintf(stderr, "El robot no pudo completar su inicialización.\n");
    return EXIT_FAILURE;
}
