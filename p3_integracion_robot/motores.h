#ifndef MOTORES_H
#define MOTORES_H

// sentidos del motor
typedef enum
{
    MOTOR_RETROCESO = -1,
    MOTOR_PARADO = 0,
    MOTOR_AVANCE = 1
} DireccionMotor;

int motores_iniciar(void);
void motor_fijar(int rueda, DireccionMotor direccion, float porcentaje);
void motores_parar(void);
void motores_liberar(void);

#endif
