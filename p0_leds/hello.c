#include <gpiod.h>
#include <stdlib.h>
#include <stdio.h>
#include <unistd.h>                // Para usleep
#define CHIP_NAME "/dev/gpiochip4" // gpiochip4 en Raspberry Pi 4 / gpiochip0 en RPi 3/5
#define LED_PIN_17 17                 // BCM 17
#define LED_PIN_15 15
#define LED_PIN_14 14
int main(int argc, char *argv[])
{
    // 1. Abrir el chip GPIO
    struct gpiod_chip *chip = gpiod_chip_open(CHIP_NAME);
    if (!chip)
    {
        perror("Error al abrir el chip GPIO");
        return 1;
    }

    int useconds = 20000;
    if(argc == 2){
        useconds = atoi(argv[1]);
    }
    // 2. Configurar los ajustes de la l´ınea (Salida)
    struct gpiod_line_settings *settings = gpiod_line_settings_new();
    gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_OUTPUT);
    // 3. Crear la configuraci´on del conjunto de l´ıneas
    struct gpiod_line_config *line_cfg = gpiod_line_config_new();
    
    unsigned int offset_left = LED_PIN_17;
    unsigned int offset_middle = LED_PIN_15;
    unsigned int offset_right = LED_PIN_14;

    gpiod_line_config_add_line_settings(line_cfg, &offset_left, 1, settings);
    gpiod_line_config_add_line_settings(line_cfg, &offset_middle, 1, settings);
    gpiod_line_config_add_line_settings(line_cfg, &offset_right, 1, settings);

    // 4. Configurar las opciones de la petici´on
    struct gpiod_request_config *req_cfg = gpiod_request_config_new();
    gpiod_request_config_set_consumer(req_cfg, "blink_led");
    // 5. Solicitar el control de la l´ınea
    struct gpiod_line_request *request = gpiod_chip_request_lines(chip, req_cfg, line_cfg);
    // Liberar estructuras intermedias ya no necesarias
    gpiod_request_config_free(req_cfg);
    gpiod_line_config_free(line_cfg);
    gpiod_line_settings_free(settings);
    if (!request)
    {
        perror("Error al solicitar la l´ınea GPIO");
        gpiod_chip_close(chip);
        return 1;
    }
    // 6. Bucle de parpadeo (Blink) (Vuestro c´odigo aqu´ı)

/*     while(1){
        
        gpiod_line_request_set_value(request, LED_PIN, GPIOD_LINE_VALUE_ACTIVE);
        usleep(50000);

        gpiod_line_request_set_value(request, LED_PIN, GPIOD_LINE_VALUE_INACTIVE);
        usleep(50000);
    }
 */

    while(1){
        gpiod_line_request_set_value(request, LED_PIN_17, GPIOD_LINE_VALUE_ACTIVE);
        gpiod_line_request_set_value(request, LED_PIN_15, GPIOD_LINE_VALUE_INACTIVE); 
        gpiod_line_request_set_value(request, LED_PIN_14, GPIOD_LINE_VALUE_INACTIVE);
        usleep(useconds);
        
        gpiod_line_request_set_value(request, LED_PIN_17, GPIOD_LINE_VALUE_INACTIVE);
        gpiod_line_request_set_value(request, LED_PIN_15, GPIOD_LINE_VALUE_ACTIVE); 
        gpiod_line_request_set_value(request, LED_PIN_14, GPIOD_LINE_VALUE_INACTIVE);
        usleep(useconds);

        gpiod_line_request_set_value(request, LED_PIN_17, GPIOD_LINE_VALUE_INACTIVE);
        gpiod_line_request_set_value(request, LED_PIN_15, GPIOD_LINE_VALUE_INACTIVE); 
        gpiod_line_request_set_value(request, LED_PIN_14, GPIOD_LINE_VALUE_ACTIVE);
        usleep(useconds);

        gpiod_line_request_set_value(request, LED_PIN_17, GPIOD_LINE_VALUE_INACTIVE);
        gpiod_line_request_set_value(request, LED_PIN_15, GPIOD_LINE_VALUE_ACTIVE); 
        gpiod_line_request_set_value(request, LED_PIN_14, GPIOD_LINE_VALUE_INACTIVE);

        usleep(useconds);
    }


    // Nota: Tendr´eis que usar la funci´on gpiod_line_request_set_value() para encender y apa
    // 7. Liberar recursos
    gpiod_line_request_release(request);
    gpiod_chip_close(chip);
    return 0;
}