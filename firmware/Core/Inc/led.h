/**
 * @file    led.h
 * @brief   Control de los 4 LEDs de usuario (activos en bajo).
 */
#ifndef LED_H
#define LED_H

#include <stdbool.h>

typedef enum {
    LED_RED = 0,    /* LED1 - D4 - PA8  */
    LED_GREEN,      /* LED2 - D5 - PA9  */
    LED_BLUE,       /* LED3 - D6 - PA10 */
    LED_YELLOW,     /* LED4 - D7 - PB4  */
    LED_COUNT
} led_t;

void led_init(void);
void led_set(led_t led, bool on);
void led_toggle(led_t led);
void led_all(bool on);

#endif /* LED_H */
