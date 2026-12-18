#include "pid.h"

// inicializa ganancias y límites
void pid_iniciar(ControladorPID *pid, float kp, float ki, float kd,
                 float salida_min, float salida_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->salida_min = salida_min;
    pid->salida_max = salida_max;
    pid_reiniciar(pid);
}

// borra integral y derivada
void pid_reiniciar(ControladorPID *pid)
{
    pid->integral = 0.0f;
    pid->medida_anterior = 0.0f;
    pid->primera_medida = 1;
}

// PID: salida acotada con anti-windup
float pid_calcular(ControladorPID *pid, float referencia, float medida,
                   float dt)
{
    float error;
    float proporcional;
    float derivada;
    float integral_nueva;
    float salida_sin_limite;
    float salida;

    if (dt <= 0.0f)
    {
        return 0.0f;
    }

    error = referencia - medida;
    proporcional = pid->kp * error;
    integral_nueva = pid->integral + pid->ki * error * dt;

    derivada = 0.0f;
    if (!pid->primera_medida)
    {
        derivada = -pid->kd * (medida - pid->medida_anterior) / dt;
    }

    salida_sin_limite = proporcional + integral_nueva + derivada;
    salida = salida_sin_limite;

    if (salida > pid->salida_max)
    {
        salida = pid->salida_max;
    }
    else if (salida < pid->salida_min)
    {
        salida = pid->salida_min;
    }

    // anti-windup: no agravar la saturación
    if (!((salida_sin_limite > pid->salida_max && error > 0.0f) ||
          (salida_sin_limite < pid->salida_min && error < 0.0f)))
    {
        pid->integral = integral_nueva;
    }
    else
    {
        // recalcula con la integral anterior
        salida_sin_limite = proporcional + pid->integral + derivada;
        salida = salida_sin_limite;
        if (salida > pid->salida_max)
        {
            salida = pid->salida_max;
        }
        else if (salida < pid->salida_min)
        {
            salida = pid->salida_min;
        }
    }

    pid->medida_anterior = medida;
    pid->primera_medida = 0;
    return salida;
}
