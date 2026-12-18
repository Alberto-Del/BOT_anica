// tesoro.c: navega al tesoro y vuelve a la casa opuesta (P5)
#include "robot.h"
#include "arranque.h"
#include "encoders.h"
#include "indicador.h"
#include "motores.h"
#include "odometria.h"
#include "pid.h"
#include "sensores.h"

#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

// ajustes de navegación
#define RPM_CRUCERO_TESORO 100.0f
#define RPM_LENTO_TESORO 60.0f
#define RPM_PIVOTE_TESORO 80.0f
// rumbo: ganancia y tope
#define K_RUMBO_TESORO 50.0f
#define CORRECCION_RUMBO_MAX_TESORO 60.0f
// la izquierda contaba de más: compensar al avanzar
#define FACTOR_AVANCE_IZQ 0.9855f
// histéresis del pivote
#define UMBRAL_PIVOTE_ENTRADA_RAD 1.05f
#define UMBRAL_PIVOTE_SALIDA_RAD 0.30f
// radios de llegada
#define UMBRAL_LLEGADA_TESORO_CM 12.0f
#define UMBRAL_LLEGADA_CASA_CM 8.0f
// señal 2,5 s; tope de manga 90 s
#define CICLOS_SENALIZACION 125
#define CICLOS_MAX_MANGA 4500

// evasión: aviso a 25 cm, maniobra a 12 cm
#define UMBRAL_OBSTACULO_LEJOS_CM 25.0f
#define UMBRAL_OBSTACULO_CERCA_CM 12.0f
#define RPM_RETROCESO_TESORO 60.0f
#define RPM_GIRO_EVASION_TESORO 80.0f
#define RPM_RODEO_TESORO 60.0f
// fases: retroceso 0,6 s, giro 0,9 s, rodeo 1,5 s
#define CICLOS_RETROCESO 30
#define CICLOS_GIRO_EVASION 45
#define CICLOS_RODEO 75
// primera evasión a la derecha
#define LADO_EVASION_INICIAL 1

// pi local (en C11 no hay M_PI)
#define TESORO_PI 3.14159265f

// bandera de salida (señales)
volatile sig_atomic_t ejecutando = 1;

// ajustes por argumentos
static float config_rpm = RPM_CRUCERO_TESORO;
static float config_kp = K_RUMBO_TESORO;
static float config_escala = ODOM_CM_POR_PULSO;
static float config_llegada = UMBRAL_LLEGADA_TESORO_CM;

// objetivo de la manga
static float tesoro_x = 150.0f;
static float tesoro_y = 150.0f;
static float destino_x = 270.0f;
static float destino_y = 270.0f;

// casas y destinos de la figura 1
static const float CASAS_X[4] = {30.0f, 270.0f, 270.0f, 30.0f};
static const float CASAS_Y[4] = {30.0f, 30.0f, 270.0f, 270.0f};
static const float CASAS_THETA[4] = {0.0f, 3.14159265f, 3.14159265f, 0.0f};
static const float DESTINO_X[4] = {270.0f, 30.0f, 30.0f, 270.0f};
static const float DESTINO_Y[4] = {270.0f, 270.0f, 30.0f, 30.0f};

// estados de la manga
typedef enum
{
    ESTADO_IDA = 0,
    ESTADO_SENALIZACION,
    ESTADO_REGRESO,
    ESTADO_FIN,
    ESTADO_AGOTADO
} EstadoTesoro;

// fases de la evasión
typedef enum
{
    EVASION_NINGUNA = 0,
    EVASION_RETROCESO,
    EVASION_GIRO,
    EVASION_RODEO
} FaseEvasion;

// contexto variable de la manga
typedef struct
{
    EstadoTesoro estado;
    FaseEvasion fase_evasion;
    int lado_evasion;
    int pivoteando;
    long ciclos_estado;
    long ciclos_fase;
    long ciclos_totales;
} ContextoTesoro;

// Ctrl+C: solo pide salir
static void manejar_senal(int senal)
{
    (void)senal;
    ejecutando = 0;
}

static void mostrar_uso(const char *programa)
{
    printf("Uso: %s <casa 1-4> <xT> <yT> [--rpm N] [--kp N]\n"
           "          [--escala CM_POR_PULSO] [--llegada CM] [--sensores]\n",
           programa);
    printf("  casa       1..4: pose inicial y casa destino de la figura 1\n");
    printf("  xT, yT     centro del tesoro en cm (0..300)\n");
    printf("  --rpm      velocidad de crucero en RPM (defecto %.0f)\n",
           RPM_CRUCERO_TESORO);
    printf("  --kp       ganancia de rumbo en RPM/rad (defecto %.0f)\n",
           K_RUMBO_TESORO);
    printf("  --escala   cm por cuenta de encoder (defecto %.5f)\n",
           ODOM_CM_POR_PULSO);
    printf("  --llegada  radio de llegada al tesoro en cm (defecto %.0f)\n",
           UMBRAL_LLEGADA_TESORO_CM);
    printf("  --sensores solo sensores y odometria, sin mover motores\n");
}

// lee casa, tesoro y opciones
static int leer_argumentos(int argc, char *argv[], int *casa,
                           float *x_tesoro, float *y_tesoro, float *rpm,
                           float *kp, float *escala, float *llegada,
                           int *solo_sensores)
{
    int indice;
    int posicionales = 0;

    *casa = 0;
    *x_tesoro = 0.0f;
    *y_tesoro = 0.0f;
    *rpm = RPM_CRUCERO_TESORO;
    *kp = K_RUMBO_TESORO;
    *escala = ODOM_CM_POR_PULSO;
    *llegada = UMBRAL_LLEGADA_TESORO_CM;
    *solo_sensores = 0;

    for (indice = 1; indice < argc; indice++)
    {
        if (strcmp(argv[indice], "--rpm") == 0 && indice + 1 < argc)
        {
            indice++;
            *rpm = (float)atof(argv[indice]);
        }
        else if (strcmp(argv[indice], "--kp") == 0 && indice + 1 < argc)
        {
            indice++;
            *kp = (float)atof(argv[indice]);
        }
        else if (strcmp(argv[indice], "--escala") == 0 && indice + 1 < argc)
        {
            indice++;
            *escala = (float)atof(argv[indice]);
        }
        else if (strcmp(argv[indice], "--llegada") == 0 && indice + 1 < argc)
        {
            indice++;
            *llegada = (float)atof(argv[indice]);
        }
        else if (strcmp(argv[indice], "--sensores") == 0)
        {
            *solo_sensores = 1;
        }
        else if (argv[indice][0] == '-')
        {
            return -1;
        }
        else if (posicionales == 0)
        {
            *casa = atoi(argv[indice]);
            posicionales++;
        }
        else if (posicionales == 1)
        {
            *x_tesoro = (float)atof(argv[indice]);
            posicionales++;
        }
        else if (posicionales == 2)
        {
            *y_tesoro = (float)atof(argv[indice]);
            posicionales++;
        }
        else
        {
            return -1;
        }
    }

    if (posicionales != 3)
    {
        return -1;
    }
    if (*casa < 1 || *casa > 4)
    {
        return -1;
    }
    if (*x_tesoro < 0.0f || *x_tesoro > 300.0f ||
        *y_tesoro < 0.0f || *y_tesoro > 300.0f)
    {
        return -1;
    }
    if (*rpm <= 0.0f || *kp <= 0.0f || *escala <= 0.0f || *llegada <= 0.0f)
    {
        return -1;
    }

    return 0;
}

// ángulo a (-pi, pi]
static float normalizar_angulo(float angulo)
{
    if (angulo > TESORO_PI)
    {
        angulo -= 2.0f * TESORO_PI;
    }
    if (angulo <= -TESORO_PI)
    {
        angulo += 2.0f * TESORO_PI;
    }
    return angulo;
}

static float distancia_entre(float x1, float y1, float x2, float y2)
{
    float dx = x2 - x1;
    float dy = y2 - y1;

    return sqrtf(dx * dx + dy * dy);
}

// ángulo hacia el objetivo
static float rumbo_hacia(const PoseRobot *pose, float x, float y)
{
    return atan2f(y - pose->y_cm, x - pose->x_cm);
}

// navega al punto: pivote o arco
static void referencias_hacia(const PoseRobot *pose, float objetivo_x,
                              float objetivo_y, float crucero,
                              ContextoTesoro *ctx, float refs[2])
{
    float error;
    float correccion;
    int signo;

    error = normalizar_angulo(rumbo_hacia(pose, objetivo_x, objetivo_y) -
                              pose->theta_rad);

    if (ctx->pivoteando)
    {
        if (fabsf(error) <= UMBRAL_PIVOTE_SALIDA_RAD)
        {
            ctx->pivoteando = 0;
        }
    }
    else if (fabsf(error) > UMBRAL_PIVOTE_ENTRADA_RAD)
    {
        ctx->pivoteando = 1;
    }

    if (ctx->pivoteando)
    {
        // error positivo: girar a la izquierda
        signo = (error > 0.0f) ? -1 : 1;
        refs[0] = (float)signo * RPM_PIVOTE_TESORO;
        refs[1] = -(float)signo * RPM_PIVOTE_TESORO;
        return;
    }

    correccion = config_kp * error;
    if (correccion > CORRECCION_RUMBO_MAX_TESORO)
    {
        correccion = CORRECCION_RUMBO_MAX_TESORO;
    }
    if (correccion < -CORRECCION_RUMBO_MAX_TESORO)
    {
        correccion = -CORRECCION_RUMBO_MAX_TESORO;
    }

    refs[0] = crucero - correccion;
    refs[1] = crucero + correccion;
}

// mínimo de los Sharp (plano delantero)
static float distancia_obstaculo(const LecturasSensores *lecturas)
{
    float distancia = lecturas->sharp_cm_frontal[0];

    if (lecturas->sharp_cm_frontal[1] < distancia)
    {
        distancia = lecturas->sharp_cm_frontal[1];
    }
    return distancia;
}

// evasión si ambos Sharp < 12 cm
static int obstaculo_cerca(const LecturasSensores *lecturas)
{
    return lecturas->sharp_cm_frontal[0] < UMBRAL_OBSTACULO_CERCA_CM &&
           lecturas->sharp_cm_frontal[1] < UMBRAL_OBSTACULO_CERCA_CM;
}

// aviso si algún Sharp < 25 cm
static int obstaculo_lejos(const LecturasSensores *lecturas)
{
    return distancia_obstaculo(lecturas) < UMBRAL_OBSTACULO_LEJOS_CM;
}

static void iniciar_evasion(ContextoTesoro *ctx)
{
    ctx->fase_evasion = EVASION_RETROCESO;
    ctx->ciclos_fase = 0;
    ctx->pivoteando = 0;
}

// fases de la evasión: retroceso, giro, rodeo
static void ejecutar_evasion(ContextoTesoro *ctx, float refs[2])
{
    refs[0] = 0.0f;
    refs[1] = 0.0f;

    if (ctx->fase_evasion == EVASION_RETROCESO)
    {
        refs[0] = -RPM_RETROCESO_TESORO;
        refs[1] = -RPM_RETROCESO_TESORO;
    }
    else if (ctx->fase_evasion == EVASION_GIRO)
    {
        refs[0] = (float)ctx->lado_evasion * RPM_GIRO_EVASION_TESORO;
        refs[1] = -(float)ctx->lado_evasion * RPM_GIRO_EVASION_TESORO;
    }
    else if (ctx->fase_evasion == EVASION_RODEO)
    {
        refs[0] = RPM_RODEO_TESORO;
        refs[1] = RPM_RODEO_TESORO;
    }

    ctx->ciclos_fase++;

    if (ctx->fase_evasion == EVASION_RETROCESO &&
        ctx->ciclos_fase >= CICLOS_RETROCESO)
    {
        ctx->fase_evasion = EVASION_GIRO;
        ctx->ciclos_fase = 0;
    }
    else if (ctx->fase_evasion == EVASION_GIRO &&
             ctx->ciclos_fase >= CICLOS_GIRO_EVASION)
    {
        ctx->fase_evasion = EVASION_RODEO;
        ctx->ciclos_fase = 0;
    }
    else if (ctx->fase_evasion == EVASION_RODEO &&
             ctx->ciclos_fase >= CICLOS_RODEO)
    {
        ctx->fase_evasion = EVASION_NINGUNA;
        ctx->ciclos_fase = 0;
        ctx->lado_evasion = -ctx->lado_evasion;
    }
}

// compensa la izquierda solo al avanzar
static void compensar_avance(float refs[2])
{
    if (refs[0] > 0.0f && refs[1] > 0.0f)
    {
        refs[0] *= FACTOR_AVANCE_IZQ;
    }
}

static const char *nombre_estado(EstadoTesoro estado)
{
    if (estado == ESTADO_IDA)
    {
        return "IDA";
    }
    if (estado == ESTADO_SENALIZACION)
    {
        return "SENAL";
    }
    if (estado == ESTADO_REGRESO)
    {
        return "REGRESO";
    }
    if (estado == ESTADO_FIN)
    {
        return "FIN";
    }
    return "AGOTADO";
}

// máquina de estados de la manga
static void maquina_tesoro(ContextoTesoro *ctx, const PoseRobot *pose,
                           const LecturasSensores *lecturas, float refs[2])
{
    float distancia;
    float crucero;

    refs[0] = 0.0f;
    refs[1] = 0.0f;

    if (ctx->estado != ESTADO_FIN && ctx->estado != ESTADO_AGOTADO &&
        ctx->ciclos_totales > CICLOS_MAX_MANGA)
    {
        printf("tesoro: 90 s de manga agotados; se detiene.\n");
        fflush(stdout);
        ctx->estado = ESTADO_AGOTADO;
        ctx->fase_evasion = EVASION_NINGUNA;
        indicador_fijar(0);
        return;
    }

    if (ctx->fase_evasion != EVASION_NINGUNA)
    {
        ejecutar_evasion(ctx, refs);
        return;
    }

    if (ctx->estado == ESTADO_SENALIZACION)
    {
        ctx->ciclos_estado++;
        if (ctx->ciclos_estado >= CICLOS_SENALIZACION)
        {
            indicador_fijar(0);
            ctx->estado = ESTADO_REGRESO;
            ctx->pivoteando = 0;
        }
        return;
    }

    if (ctx->estado == ESTADO_FIN || ctx->estado == ESTADO_AGOTADO)
    {
        return;
    }

    if (ctx->estado == ESTADO_IDA)
    {
        distancia = distancia_entre(pose->x_cm, pose->y_cm,
                                    tesoro_x, tesoro_y);
        if (distancia <= config_llegada)
        {
            ctx->estado = ESTADO_SENALIZACION;
            ctx->ciclos_estado = 0;
            indicador_fijar(1);
            return;
        }
        if (obstaculo_cerca(lecturas))
        {
            iniciar_evasion(ctx);
            return;
        }
        crucero = obstaculo_lejos(lecturas) ? RPM_LENTO_TESORO : config_rpm;
        referencias_hacia(pose, tesoro_x, tesoro_y, crucero, ctx, refs);
        return;
    }

    distancia = distancia_entre(pose->x_cm, pose->y_cm, destino_x, destino_y);
    if (distancia <= UMBRAL_LLEGADA_CASA_CM)
    {
        ctx->estado = ESTADO_FIN;
        indicador_fijar_2(1);
        printf("tesoro: FIN | pose=(%.1f, %.1f) theta=%.2f rad | "
               "casa destino=(%.0f, %.0f) | error estimado=%.1f cm\n",
               pose->x_cm, pose->y_cm, pose->theta_rad,
               destino_x, destino_y, distancia);
        fflush(stdout);
        return;
    }
    if (obstaculo_cerca(lecturas))
    {
        iniciar_evasion(ctx);
        return;
    }
    crucero = obstaculo_lejos(lecturas) ? RPM_LENTO_TESORO : config_rpm;
    referencias_hacia(pose, destino_x, destino_y, crucero, ctx, refs);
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
static void imprimir_telemetria(float tiempo, const PoseRobot *pose,
                                const ContextoTesoro *ctx,
                                const LecturasSensores *lecturas,
                                const float refs[2], const float rpm[2],
                                const float pwm[2])
{
    const char *estado;
    float distancia = 0.0f;

    if (ctx->fase_evasion != EVASION_NINGUNA)
    {
        estado = "EVASION";
    }
    else
    {
        estado = nombre_estado(ctx->estado);
    }

    if (ctx->estado == ESTADO_IDA)
    {
        distancia = distancia_entre(pose->x_cm, pose->y_cm,
                                    tesoro_x, tesoro_y);
    }
    else if (ctx->estado == ESTADO_REGRESO)
    {
        distancia = distancia_entre(pose->x_cm, pose->y_cm,
                                    destino_x, destino_y);
    }

    printf("t=%6.2f | %-9s | pose=(%6.1f,%6.1f) th=%5.2f | "
           "d=%5.1fcm | SH tras=%5.1f del=%5.1f | "
           "REF=%6.1f/%6.1f RPM=%6.1f/%6.1f PWM=%5.1f/%5.1f\n",
           tiempo, estado, pose->x_cm, pose->y_cm, pose->theta_rad,
           distancia,
           lecturas->sharp_cm_frontal[0],
           lecturas->sharp_cm_frontal[1],
           refs[0], refs[1], rpm[0], rpm[1], pwm[0], pwm[1]);
    fflush(stdout);
}

// init, arranque y manga a 50 Hz
int main(int argc, char *argv[])
{
    ControladorPID pids[2];
    RuedaOdometria ruedas[2];
    ContextoTesoro ctx = {ESTADO_IDA, EVASION_NINGUNA, LADO_EVASION_INICIAL,
                          0, 0, 0, 0};
    PoseRobot pose;
    struct timespec siguiente;
    long pulsos[2] = {0, 0};
    float rpm[2] = {0.0f, 0.0f};
    float refs[2] = {0.0f, 0.0f};
    float pwm[2] = {0.0f, 0.0f};
    float tiempo = 0.0f;
    float proxima_telemetria = 0.0f;
    int casa = 1;
    int solo_sensores = 0;
    int correcto = 0;
    int indice;

    signal(SIGINT, manejar_senal);
    signal(SIGTERM, manejar_senal);

    if (leer_argumentos(argc, argv, &casa, &tesoro_x, &tesoro_y,
                        &config_rpm, &config_kp, &config_escala,
                        &config_llegada, &solo_sensores) < 0)
    {
        mostrar_uso(argv[0]);
        return EXIT_FAILURE;
    }

    destino_x = DESTINO_X[casa - 1];
    destino_y = DESTINO_Y[casa - 1];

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
        rueda_odometria_iniciar(&ruedas[0], pulsos[0], config_escala);
        rueda_odometria_iniciar(&ruedas[1], pulsos[1], config_escala);
        pose_iniciar(&pose, CASAS_X[casa - 1], CASAS_Y[casa - 1],
                     CASAS_THETA[casa - 1]);

        for (indice = 0; indice < 2; indice++)
        {
            pid_iniciar(&pids[indice], PID_KP_INICIAL, PID_KI_INICIAL,
                        PID_KD_INICIAL, 0.0f, 100.0f);
        }

        printf("Tesoro listo: casa %d pose=(%.0f,%.0f,%.2f rad) "
               "tesoro=(%.0f,%.0f) destino=(%.0f,%.0f).\n",
               casa, CASAS_X[casa - 1], CASAS_Y[casa - 1],
               CASAS_THETA[casa - 1], tesoro_x, tesoro_y,
               destino_x, destino_y);
        printf("Ajustes: --rpm %.0f --kp %.0f --escala %.5f --llegada %.0f; "
               "tope 90 s.\n",
               config_rpm, config_kp, config_escala, config_llegada);

        if (solo_sensores)
        {
            printf("Modo --sensores: motores parados; empuja el robot a mano "
                   "para calibrar la odometria. Ctrl+C para salir.\n");
        }
        else if (arranque_esperar() == 0)
        {
            // pose y encoders se reinician en la salida
            encoders_leer_pulsos(pulsos);
            rueda_odometria_iniciar(&ruedas[0], pulsos[0], config_escala);
            rueda_odometria_iniciar(&ruedas[1], pulsos[1], config_escala);
            pose_iniciar(&pose, CASAS_X[casa - 1], CASAS_Y[casa - 1],
                         CASAS_THETA[casa - 1]);
            for (indice = 0; indice < 2; indice++)
            {
                pid_reiniciar(&pids[indice]);
            }
        }

        clock_gettime(CLOCK_MONOTONIC, &siguiente);
    }

    while (ejecutando && correcto == 0)
    {
        LecturasSensores lecturas;

        encoders_leer_pulsos(pulsos);
        sensores_obtener(&lecturas);

        rpm[0] = rueda_odometria_actualizar(&ruedas[0], pulsos[0],
                                            SIGNO_ENCODER_IZQ,
                                            CONTROL_DT_SEG);
        rpm[1] = rueda_odometria_actualizar(&ruedas[1], pulsos[1],
                                            SIGNO_ENCODER_DER,
                                            CONTROL_DT_SEG);
        pose_integrar(&pose, &ruedas[0], &ruedas[1], BASE_RUEDAS_CM);

        if (!solo_sensores)
        {
            ctx.ciclos_totales++;
            maquina_tesoro(&ctx, &pose, &lecturas, refs);
            compensar_avance(refs);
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
            imprimir_telemetria(tiempo, &pose, &ctx, &lecturas, refs, rpm,
                                pwm);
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
        printf("tesoro: robot detenido y recursos liberados.\n");
        return EXIT_SUCCESS;
    }

    fprintf(stderr, "tesoro: no se pudo inicializar el robot.\n");
    return EXIT_FAILURE;
}
