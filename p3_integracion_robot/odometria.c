#include "odometria.h"
#include "robot.h"

#include <math.h>

#define ODOMETRIA_PI 3.14159265f

static float normalizar_angulo(float angulo)
{
    if (angulo > ODOMETRIA_PI)
    {
        angulo -= 2.0f * ODOMETRIA_PI;
    }
    if (angulo <= -ODOMETRIA_PI)
    {
        angulo += 2.0f * ODOMETRIA_PI;
    }
    return angulo;
}

// toma la referencia inicial de la rueda
void rueda_odometria_iniciar(RuedaOdometria *rueda, long pulsos,
                             float cm_por_pulso)
{
    rueda->pulsos_anteriores = pulsos;
    rueda->rpm_filtrada = 0.0f;
    rueda->cm_por_pulso = cm_por_pulso;
    rueda->delta_cm = 0.0f;
    rueda->total_cm = 0.0f;
}

// velocidad filtrada y delta_cm del ciclo
float rueda_odometria_actualizar(RuedaOdometria *rueda, long pulsos,
                                 int signo_encoder, float dt_seg)
{
    long incremento;
    float rpm_instantanea;

    if (dt_seg <= 0.0f)
    {
        return rueda->rpm_filtrada;
    }

    incremento = (pulsos - rueda->pulsos_anteriores) * signo_encoder;
    rpm_instantanea = ((float)incremento * 60.0f) /
                      (CUENTAS_POR_VUELTA * dt_seg);

    rueda->rpm_filtrada = FILTRO_RPM_ALFA * rpm_instantanea +
                          (1.0f - FILTRO_RPM_ALFA) * rueda->rpm_filtrada;
    rueda->delta_cm = (float)incremento * rueda->cm_por_pulso;
    rueda->total_cm += rueda->delta_cm;
    rueda->pulsos_anteriores = pulsos;

    return rueda->rpm_filtrada;
}

// pose inicial en la casa
void pose_iniciar(PoseRobot *pose, float x_cm, float y_cm, float theta_rad)
{
    pose->x_cm = x_cm;
    pose->y_cm = y_cm;
    pose->theta_rad = normalizar_angulo(theta_rad);
}

// integra la pose (odometría diferencial)
void pose_integrar(PoseRobot *pose, const RuedaOdometria *izq,
                   const RuedaOdometria *der, float base_cm)
{
    float avance;
    float giro;
    float angulo_medio;

    avance = (izq->delta_cm + der->delta_cm) / 2.0f;
    giro = (der->delta_cm - izq->delta_cm) / base_cm;
    angulo_medio = pose->theta_rad + giro / 2.0f;

    pose->x_cm += avance * cosf(angulo_medio);
    pose->y_cm += avance * sinf(angulo_medio);
    pose->theta_rad = normalizar_angulo(pose->theta_rad + giro);
}
