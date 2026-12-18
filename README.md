# Robot Móvil Diferencial Autónomo (Raspberry Pi y C)

Implementación en C bajo Linux embebido de los subsistemas de tracción, percepción sensorial y control en lazo cerrado para un robot móvil diferencial. Proyecto desarrollado en la asignatura de Robótica (Ingeniería de Computadores, UCM).

![BOT_anica](/p3_integracion_robot/botanica.jpg)

---

## Hardware y Electrónica

- **Procesamiento:** Raspberry Pi 4B (Raspberry Pi OS) + placa de expansión Bee 2.0.
- **Actuación:** Puente en H L298N + 2 motores DC N20 (reductora 1:200) con encoders en cuadratura.
- **Sensores:**
  - 2 sensores ópticos reflexivos CNY70 (detección/seguimiento de línea).
  - 2 sensores infrarrojos de distancia Sharp GP2Y0A41SK0F (detección de obstáculos).
  - Conversor analógico-digital MCP3008 (8 canales, 10 bits) conectado por bus SPI.
- **Chasis:** Plataforma diferencial compacta montada en estructura tipo maceta (carga útil superior adicional).

---

## Estructura del Repositorio

```text
├── p0_leds/                # Toma de contacto, control de LEDs (gpiod)
├── p1_motor/               # Control de sentido (libgpiod) y velocidad por PWM hardware (sysfs)
├── p2_sensores/            # Lectura analógica MCP3008 (spidev) con Sharp / CNY70
└── p3_integracion_robot/   # Pruebas de subsistemas, integración en la maceta, software de control
```

## Compilación y ejecución

``` bash
gcc main.c -o robot -lgpiod -lpthread -lm
./robot
```

## Limitaciones físicas y lecciones aprendidas

Aunque los subsistemas individuales funcionaron correctamente en pruebas aisladas, la integración final completa sobre el chasis completo presentó varios cuellos de botella físicos y de desarrollo:

- **Caída de tensión y alimentación:** La reutilización de pilas desgastadas durante las pruebas previas, redujo la potencia efectiva disponible en los motores bajo carga.
    
- **Relación peso/par y fricción:** El conjunto completo (~400 g de base con electrónica y baterías + ~300 g de carga superior adicional) llevó a los motores N20 cerca del límite de par, agravado por restos de silicona solidificada en uno de los ejes que generaron fricción asimétrica y saturación en el PWM.
    
- **Ergonomía de mantenimiento:** Las paredes altas y estrechas del chasis dificultaron el acceso al cableado y la depuración rápida en pista.
    
- **Integración software:** En la fase final concurrente se recurrió a código sin validación incremental suficiente sobre el hardware real, impidiendo cerrar estable la integración completa dentro del plazo de entrega.
