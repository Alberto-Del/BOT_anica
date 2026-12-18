#include "sensores.h"

#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define ADC_VELOCIDAD_HZ 1000000
#define MUESTRAS_MEDIANA 5
#define CICLOS_DESPEJADO 3

static int descriptor_spi = -1;
static pthread_t hilo_sensores;
static int hilo_creado = 0;
static pthread_mutex_t mutex_sensores = PTHREAD_MUTEX_INITIALIZER;
static LecturasSensores lecturas_compartidas;

// umbral CNY (lo fija el setter)
static int umbral_cny_izq = CNY_UMBRAL_IZQ;
static int umbral_cny_der = CNY_UMBRAL_DER;

// historial del CNY (3 muestras)
typedef struct
{
    int muestras[3];
    int cantidad;
    int negro;
    int valido;
} FiltroCNY;

// tabla de calibración: {cm, crudo}
typedef struct
{
    float cm;
    int crudo;
} PuntoSharp;

static const PuntoSharp sharp_tabla[] = {
    {4, 910}, {5, 815}, {6, 665}, {7, 570}, {8, 505}, {9, 460},
    {10, 417}, {11, 375}, {12, 352}, {13, 322}, {14, 302},
    {15, 287}, {16, 272}, {17, 242}, {18, 242}, {19, 227},
    {20, 215}, {21, 202}, {22, 187}, {23, 185}, {24, 180},
    {25, 177}, {26, 170}, {27, 160}, {28, 157}, {29, 157},
    {30, 147}, {31, 142}, {32, 140}, {33, 142}, {34, 135},
    {35, 130}, {36, 130}, {37, 125}, {38, 122}, {39, 117},
    {40, 112}, {45, 107}, {50, 105}
};
#define SHARP_CANTIDAD (sizeof(sharp_tabla) / sizeof(sharp_tabla[0]))

// pausa en ns entre muestras
static void pausa_ns(long nanosegundos)
{
    struct timespec pausa;

    pausa.tv_sec = 0;
    pausa.tv_nsec = nanosegundos;
    nanosleep(&pausa, NULL);
}

// lee un canal del MCP3008 (10 bits)
static int adc_leer_canal(uint8_t canal)
{
    uint8_t transmision[3];
    uint8_t recepcion[3] = {0, 0, 0};
    struct spi_ioc_transfer transferencia;

    if (canal > 7 || descriptor_spi < 0)
    {
        return -1;
    }

    transmision[0] = 0x01;
    transmision[1] = (uint8_t)((0x08 | canal) << 4);
    transmision[2] = 0x00;
    memset(&transferencia, 0, sizeof(transferencia));
    transferencia.tx_buf = (unsigned long)transmision;
    transferencia.rx_buf = (unsigned long)recepcion;
    transferencia.len = 3;
    transferencia.speed_hz = ADC_VELOCIDAD_HZ;
    transferencia.bits_per_word = 8;

    if (ioctl(descriptor_spi, SPI_IOC_MESSAGE(1), &transferencia) < 1)
    {
        perror("Error de lectura SPI");
        return -1;
    }

    return ((recepcion[1] & 0x03) << 8) | recepcion[2];
}

// mediana de 5 muestras (descarta la 1ª)
static int adc_leer_mediana(uint8_t canal)
{
    int valores[MUESTRAS_MEDIANA];
    int indice;
    int otro;

    adc_leer_canal(canal);

    for (indice = 0; indice < MUESTRAS_MEDIANA; indice++)
    {
        valores[indice] = adc_leer_canal(canal);
        if (valores[indice] < 0)
        {
            return -1;
        }
        pausa_ns(SENSORES_PAUSA_MUESTRA_NS);
    }

    // ordenación por inserción
    for (indice = 1; indice < MUESTRAS_MEDIANA; indice++)
    {
        int actual = valores[indice];
        otro = indice - 1;
        while (otro >= 0 && valores[otro] > actual)
        {
            valores[otro + 1] = valores[otro];
            otro--;
        }
        valores[otro + 1] = actual;
    }

    return valores[MUESTRAS_MEDIANA / 2];
}

// interpolación lineal en la tabla del Sharp
static float sharp_convertir_a_cm(int crudo)
{
    int indice;

    for (indice = 0; indice < (int)SHARP_CANTIDAD - 1; indice++)
    {
        int crudo_1 = sharp_tabla[indice].crudo;
        int crudo_2 = sharp_tabla[indice + 1].crudo;

        if ((crudo <= crudo_1 && crudo >= crudo_2) ||
            (crudo >= crudo_1 && crudo <= crudo_2))
        {
            float cm_1 = sharp_tabla[indice].cm;
            float cm_2 = sharp_tabla[indice + 1].cm;
            float fraccion;

            if (crudo_1 == crudo_2)
            {
                return cm_1;
            }

            fraccion = (float)(crudo - crudo_1) /
                       (float)(crudo_2 - crudo_1);
            return cm_1 + fraccion * (cm_2 - cm_1);
        }
    }

    if (crudo > sharp_tabla[0].crudo)
    {
        return sharp_tabla[0].cm;
    }
    return sharp_tabla[SHARP_CANTIDAD - 1].cm;
}

// filtro negro/blanco (mayoría de 3)
static void cny_actualizar(FiltroCNY *filtro, int crudo, int umbral,
                           int *negro_salida, int *valido_salida)
{
    int instantaneo = (crudo < umbral);
    int indice;
    int suma = 0;

    if (filtro->cantidad < 3)
    {
        filtro->muestras[filtro->cantidad] = instantaneo;
        filtro->cantidad++;
    }
    else
    {
        for (indice = 0; indice < 2; indice++)
        {
            filtro->muestras[indice] = filtro->muestras[indice + 1];
        }
        filtro->muestras[2] = instantaneo;
    }

    for (indice = 0; indice < filtro->cantidad; indice++)
    {
        suma += filtro->muestras[indice];
    }

    if ((filtro->cantidad == 2 && (suma == 0 || suma == 2)) ||
        filtro->cantidad == 3)
    {
        filtro->negro = (suma * 2 >= filtro->cantidad);
        filtro->valido = 1;
    }

    *negro_salida = filtro->negro;
    *valido_salida = filtro->valido;
}

// trasero -> plano delantero (o sin obstáculo)
static float trasero_al_plano_delantero(float cm)
{
    if (cm >= SHARP_TRASERO_UTIL_CM)
    {
        return DISTANCIA_SIN_OBSTACULO_CM;
    }

    return cm - DESFASE_SHARP_TRASERO_CM;
}

// lee los 4 canales y publica
static void adquirir_y_publicar(FiltroCNY filtros[2], int *ciclos_despejado)
{
    int crudo_cny[2];
    int crudo_sharp[2];
    float distancia[2];
    float distancia_frontal[2];
    int negro[2];
    int valido[2];
    int obstaculo_instantaneo;
    int error = 0;
    int indice;

    crudo_cny[0] = adc_leer_mediana(CANAL_CNY_IZQ);
    crudo_cny[1] = adc_leer_mediana(CANAL_CNY_DER);
    crudo_sharp[0] = adc_leer_mediana(CANAL_SHARP_1);
    crudo_sharp[1] = adc_leer_mediana(CANAL_SHARP_2);

    if (crudo_cny[0] < 0 || crudo_cny[1] < 0 ||
        crudo_sharp[0] < 0 || crudo_sharp[1] < 0)
    {
        error = 1;
    }

    if (error)
    {
        pthread_mutex_lock(&mutex_sensores);
        lecturas_compartidas.datos_validos = 0;
        lecturas_compartidas.cny_validos = 0;
        lecturas_compartidas.bloqueo_obstaculo = 1;
        lecturas_compartidas.numero_ciclo++;
        pthread_mutex_unlock(&mutex_sensores);
        *ciclos_despejado = 0;
        return;
    }

    cny_actualizar(&filtros[0], crudo_cny[0], umbral_cny_izq,
                   &negro[0], &valido[0]);
    cny_actualizar(&filtros[1], crudo_cny[1], umbral_cny_der,
                   &negro[1], &valido[1]);

    distancia[0] = sharp_convertir_a_cm(crudo_sharp[0]);
    distancia[1] = sharp_convertir_a_cm(crudo_sharp[1]);
    distancia_frontal[0] = trasero_al_plano_delantero(distancia[0]);
    distancia_frontal[1] = distancia[1];
    obstaculo_instantaneo = (distancia_frontal[0] < DISTANCIA_PARADA_CM ||
                             distancia_frontal[1] < DISTANCIA_PARADA_CM);

    pthread_mutex_lock(&mutex_sensores);

    for (indice = 0; indice < 2; indice++)
    {
        lecturas_compartidas.cny_crudo[indice] = crudo_cny[indice];
        lecturas_compartidas.cny_negro[indice] = negro[indice];
        lecturas_compartidas.sharp_crudo[indice] = crudo_sharp[indice];
        lecturas_compartidas.sharp_cm[indice] = distancia[indice];
        lecturas_compartidas.sharp_cm_frontal[indice] =
            distancia_frontal[indice];
    }

    lecturas_compartidas.cny_validos = valido[0] && valido[1];
    lecturas_compartidas.datos_validos = lecturas_compartidas.cny_validos;

    if (obstaculo_instantaneo)
    {
        lecturas_compartidas.bloqueo_obstaculo = 1;
        *ciclos_despejado = 0;
    }
    else if (lecturas_compartidas.bloqueo_obstaculo)
    {
        (*ciclos_despejado)++;
        if (*ciclos_despejado >= CICLOS_DESPEJADO)
        {
            lecturas_compartidas.bloqueo_obstaculo = 0;
            *ciclos_despejado = 0;
        }
    }
    else
    {
        *ciclos_despejado = 0;
    }

    lecturas_compartidas.numero_ciclo++;
    pthread_mutex_unlock(&mutex_sensores);
}

// hilo: adquisición a 25 Hz
static void *trabajo_sensores(void *argumento)
{
    FiltroCNY filtros[2];
    struct timespec siguiente;
    int ciclos_despejado = 0;

    (void)argumento;
    memset(filtros, 0, sizeof(filtros));
    clock_gettime(CLOCK_MONOTONIC, &siguiente);

    while (ejecutando)
    {
        adquirir_y_publicar(filtros, &ciclos_despejado);

        siguiente.tv_nsec += SENSORES_DT_NS;
        if (siguiente.tv_nsec >= 1000000000L)
        {
            siguiente.tv_sec++;
            siguiente.tv_nsec -= 1000000000L;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &siguiente, NULL);
    }

    return NULL;
}

// fija el umbral CNY de ambos (antes de iniciar)
void sensores_fijar_umbral_cny(int umbral)
{
    if (umbral < 1 || umbral > 1023)
    {
        return;
    }

    umbral_cny_izq = umbral;
    umbral_cny_der = umbral;
}

// abre SPI y lanza el hilo (bloqueo inicial)
int sensores_iniciar(void)
{
    uint8_t modo = SPI_MODE_0;
    int resultado;

    memset(&lecturas_compartidas, 0, sizeof(lecturas_compartidas));
    lecturas_compartidas.bloqueo_obstaculo = 1;

    descriptor_spi = open(SPI_DEVICE, O_RDWR);
    if (descriptor_spi < 0)
    {
        perror("No se pudo abrir " SPI_DEVICE);
        return -1;
    }

    if (ioctl(descriptor_spi, SPI_IOC_WR_MODE, &modo) < 0)
    {
        perror("No se pudo configurar el modo SPI");
        return -1;
    }

    resultado = pthread_create(&hilo_sensores, NULL, trabajo_sensores, NULL);
    if (resultado != 0)
    {
        fprintf(stderr, "No se pudo crear el hilo de sensores\n");
        return -1;
    }

    hilo_creado = 1;
    return 0;
}

// copia la instantánea (mutex)
void sensores_obtener(LecturasSensores *salida)
{
    pthread_mutex_lock(&mutex_sensores);
    *salida = lecturas_compartidas;
    pthread_mutex_unlock(&mutex_sensores);
}

// join del hilo y cierra SPI
void sensores_liberar(void)
{
    if (hilo_creado)
    {
        pthread_join(hilo_sensores, NULL);
        hilo_creado = 0;
    }
    if (descriptor_spi >= 0)
    {
        close(descriptor_spi);
        descriptor_spi = -1;
    }
}
