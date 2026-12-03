/**
 * @file    swo.c
 * @brief   Salida de texto por SWO usando el canal 0 del ITM.
 *
 * El depurador (STM32CubeProgrammer > SWV, Cortex-Debug, STM32CubeIDE) es el
 * que configura TPIU/ITM y la velocidad del SWO; ITM_SendChar() no hace nada
 * si el ITM o el canal 0 no estan habilitados, asi que es seguro sin cable.
 *
 * Se usa vsnprintf en un buffer propio (no printf/stdout) para no necesitar
 * malloc/_sbrk. newlib-nano no formatea float: imprimir enteros.
 */
#include "swo.h"
#include "main.h"

#include <stdarg.h>
#include <stdio.h>

void swo_puts(const char *s)
{
    while (*s != '\0') {
        (void)ITM_SendChar((uint32_t)(uint8_t)*s++);
    }
}

void swo_printf(const char *fmt, ...)
{
    char buf[160];
    va_list ap;

    va_start(ap, fmt);
    (void)vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    swo_puts(buf);
}
