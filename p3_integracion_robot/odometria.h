#ifndef ODOMETRIA_H
#define ODOMETRIA_H

typedef struct
{
    long pulsos_anteriores;
    float rpm_filtrada;
    float cm_por_pulso;
    float delta_cm;
    float total_cm;
} RuedaOdometria;

// pose global en cm y radianes
typedef struct
{
    float x_cm;
    float y_cm;
    float theta_rad;
} PoseRobot;

void rueda_odometria_iniciar(RuedaOdometria *rueda, long pulsos,
                             float cm_por_pulso);
float rueda_odometria_actualizar(RuedaOdometria *rueda, long pulsos,
                                 int signo_encoder, float dt_seg);
void pose_iniciar(PoseRobot *pose, float x_cm, float y_cm, float theta_rad);
void pose_integrar(PoseRobot *pose, const RuedaOdometria *izq,
                   const RuedaOdometria *der, float base_cm);

#endif
