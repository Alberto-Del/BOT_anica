#ifndef ROBOT_H
#define ROBOT_H

// para clock_gettime y nanosleep
#define _POSIX_C_SOURCE 200809L

#include <signal.h>

// hardware y pines
#define GPIO_CHIP "/dev/gpiochip0"
#define SPI_DEVICE "/dev/spidev0.0"
#define PWM_CHIP "/sys/class/pwm/pwmchip0"

// rueda izquierda (canal 1 L298N)
#define PIN_IN1_IZQ 16
#define PIN_IN2_IZQ 14
#define PWM_CANAL_IZQ 0
#define PIN_ENC_A_IZQ 23
#define PIN_ENC_B_IZQ 24

// rueda derecha (canal 2 L298N)
#define PIN_IN3_DER 21
#define PIN_IN4_DER 26
#define PWM_CANAL_DER 1

// encoder rueda derecha
#define PIN_ENC_A_DER 4
#define PIN_ENC_B_DER 22

// canales ADC: CNY y Sharp
#define CANAL_CNY_IZQ 5
#define CANAL_CNY_DER 6
#define CANAL_SHARP_1 7
#define CANAL_SHARP_2 4

// LED1: unir L1 con B17
#define PIN_LED_OBSTACULO 17

// LED2: unir L2 con B18
#define PIN_LED_2 18

// pulsador SW1
#define PIN_BOTON_SW1 6

// umbral CNY (1..1023)
#define CNY_UMBRAL_IZQ 100
#define CNY_UMBRAL_DER 100

// P4: parada si algún Sharp < 20 cm
#define DISTANCIA_PARADA_CM 20.0f

// 1 = bloquea avance; entregar con 1
#define PARADA_POR_OBSTACULO 0

// trasero 21 cm detrás del delantero
#define DESFASE_SHARP_TRASERO_CM 21.0f

// trasero fiable hasta 30 cm
#define SHARP_TRASERO_UTIL_CM 30.0f

// valor si no hay obstáculo
#define DISTANCIA_SIN_OBSTACULO_CM 99.9f

// pulsos por vuelta (con cuadratura)
#define CUENTAS_POR_VUELTA 2400.0f

// medidas del robot para odometría
#define DIAMETRO_RUEDA_CM 6.5f
#define BASE_RUEDAS_CM 14.0f

// cm por pulso (ajustable con --escala)
#define ODOM_CM_POR_PULSO 0.00851f

// signo del encoder (derecha = -1)
#define SIGNO_ENCODER_IZQ 1
#define SIGNO_ENCODER_DER -1

// tiempos
#define CONTROL_DT_SEG 0.020f
#define CONTROL_DT_NS 20000000L
#define SENSORES_DT_NS 40000000L
#define SENSORES_PAUSA_MUESTRA_NS 1000000L
#define TELEMETRIA_DT_SEG 0.5f

// control
#define RPM_BASE 100.0f
#define RPM_CORRECCION 0.0f
// con Kp=0.1 no vencía la carga
#define PID_KP_INICIAL 1.5f

// corrección de rumbo (1.00 = sin tocar)
#define CORRECCION_RUEDA_IZQ 1.00f
#define CORRECCION_RUEDA_DER 1.00f
#define PID_KI_INICIAL 0.0f
#define PID_KD_INICIAL 0.0f
#define FILTRO_RPM_ALFA 0.35f
#define PWM_PERIOD_NS 1000000L

// datos compartidos
typedef struct
{
    int cny_crudo[2];
    int cny_negro[2];
    int sharp_crudo[2];
    float sharp_cm[2];
    // referidas al plano delantero
    float sharp_cm_frontal[2];
    int cny_validos;
    int datos_validos;
    int bloqueo_obstaculo;
    unsigned long numero_ciclo;
} LecturasSensores;

// bandera de salida: 0 = parar
extern volatile sig_atomic_t ejecutando;

#endif
