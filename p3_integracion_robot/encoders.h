#ifndef ENCODERS_H
#define ENCODERS_H

int encoders_iniciar(void);
void encoders_leer_pulsos(long salida[2]);
void encoders_liberar(void);

#endif
