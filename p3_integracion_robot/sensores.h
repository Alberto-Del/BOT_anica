#ifndef SENSORES_H
#define SENSORES_H

#include "robot.h"

int sensores_iniciar(void);
void sensores_obtener(LecturasSensores *salida);
void sensores_fijar_umbral_cny(int umbral);
void sensores_liberar(void);

#endif
