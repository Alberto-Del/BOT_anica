## Para usar el ADC

- Unir con un jumper los pines MOSI, MISO, SCLK y CE0 ADC del conector J2 con los B10, B9 B11 y B8 del mismo conector.
- Unir con un jumper los dos pines del conector J11
- Unir con un jumper los pines Vcc y 3.3 del conector J18
- Unir con un jumper los pines Vdd y 3.3 del conector J14

## Para usar el SHARP

- Conectar GND(sharp) a -(protoboard)
- Conectar Vcc(sharp) a +(protoboard)
- Conectar Vo (sharp) a A7(J8)
- Conectar 5V a +(protoboard)
- Conectar -(protoboard) a GND

- Conectar GND(sharp) a -(protoboard)
- Conectar Vcc(sharp) a +(protoboard)                       
- Conectar Vo (sharp) a A4(J8)
- Conectar 5V a +(protoboard)
- Conectar -(protoboard) a GND

## Para usar el CNY70

(pines de izquierda a derecha) 
1
- Conectar out(cny) a A6(J8) 
- Conectar VccD(cny) a pin 7(J20)
- Conectar VccE(cny) a pin 9(J15)
- Conectar GND(cny) a -(protoboard)
- Definir switch 7(U3) a GND
- Definir switch 9(U4) a GND
2
- Conectar out(cny) a A5(J8)
- Conectar VccD(cny) a pin 8(J20)
- Conectar VccE(cny) a pin 8(J15)
- Conectar GND(cny) a -(protoboard)
- Definir switch 6(U3) a GND
- Definir switch 8(U4) a GND

## Para usar el motor

Blanco - M1
Azul - GND
Verde - C1
Amarillo - C2
Negro - Vcc
Rojo - M2

- Conectar M1(motor) a OUT1(Controller)
- Conectar M2(motor) a OUT2(Controller)
- Conectar GND(motor) a -(protoboard)
- Conectar C1(motor) a B23(J5)
- Conectar C2(motor) a B24(J5)
- Conectar Vcc(motor) a +(protoboard)
- Conectar 5V(controller) a +(protoboard)
- Conectar ENA(controller) a B12(J3) PWM0
- Conectar IN1(controller) a B16(J13)
- Conectar IN2(controller) a B14(J13)

- Conectar M1(motor) a OUT3(Controller)
- Conectar M2(motor) a OUT4(Controller)
- Conectar C1(motor) a B4(J5)
- Conectar C2(motor) a B22(J5)
- Conectar ENB(controller) a B13(J3) !!!! Al PWM1
- Conectar IN3(controller) a B26(J16)
- Conectar IN4(controller) a B21(J16)
