/**
 * @file    led.c
 * @brief   Control de los 4 LEDs de usuario (activos en bajo).
 */
#include "led.h"
#include "board.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} led_gpio_t;

static const led_gpio_t leds[LED_COUNT] = {
    [LED_RED]    = { LED1_PORT, LED1_PIN },
    [LED_GREEN]  = { LED2_PORT, LED2_PIN },
    [LED_BLUE]   = { LED3_PORT, LED3_PIN },
    [LED_YELLOW] = { LED4_PORT, LED4_PIN },
};

void led_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    for (int i = 0; i < LED_COUNT; i++) {
        /* Dejar el pin en nivel de apagado antes de configurarlo como salida. */
        HAL_GPIO_WritePin(leds[i].port, leds[i].pin, LED_OFF_LEVEL);
        gpio.Pin = leds[i].pin;
        HAL_GPIO_Init(leds[i].port, &gpio);
    }
}

void led_set(led_t led, bool on)
{
    if (led >= LED_COUNT) {
        return;
    }
    HAL_GPIO_WritePin(leds[led].port, leds[led].pin, on ? LED_ON_LEVEL : LED_OFF_LEVEL);
}

void led_toggle(led_t led)
{
    if (led >= LED_COUNT) {
        return;
    }
    HAL_GPIO_TogglePin(leds[led].port, leds[led].pin);
}

void led_all(bool on)
{
    for (int i = 0; i < LED_COUNT; i++) {
        led_set((led_t)i, on);
    }
}
