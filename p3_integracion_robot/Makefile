CC = gcc
CFLAGS = -std=c11 -O2 -Wall -Wextra -Wpedantic
LDLIBS = -lgpiod -lpthread -lm

CABECERAS = robot.h motores.h sensores.h encoders.h pid.h indicador.h \
            arranque.h odometria.h

# Los cinco programas: movimiento manual, pruebas y las dos competiciones.
all: robot test_sensores test_motores siguelineas tesoro

robot: robot.o motores.o sensores.o encoders.o pid.o indicador.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

test_sensores: test_sensores.o sensores.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

test_motores: test_motores.o motores.o encoders.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

siguelineas: siguelineas.o arranque.o odometria.o motores.o sensores.o \
             encoders.o pid.o indicador.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

tesoro: tesoro.o arranque.o odometria.o motores.o sensores.o \
        encoders.o pid.o indicador.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

%.o: %.c $(CABECERAS)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f robot test_sensores test_motores siguelineas tesoro *.o

.PHONY: all clean
