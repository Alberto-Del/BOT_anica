#ifndef PID_H
#define PID_H

// un PID por rueda
typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral;
    float medida_anterior;
    float salida_min;
    float salida_max;
    int primera_medida;
} ControladorPID;

void pid_iniciar(ControladorPID *pid, float kp, float ki, float kd,
                 float salida_min, float salida_max);
void pid_reiniciar(ControladorPID *pid);
float pid_calcular(ControladorPID *pid, float referencia, float medida,
                   float dt);

#endif
