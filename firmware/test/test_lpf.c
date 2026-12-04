/*
 * Prueba del filtro pasa-bajos en el PC:
 *   cc -std=c11 -Wall -Wextra -Werror -ICore/Inc test/test_lpf.c Core/Src/lpf.c -lm -o test_lpf && ./test_lpf
 */
#include "lpf.h"

#include <math.h>
#include <stdio.h>

static int failures;

static void check(const char *what, float got, float want, float tol)
{
    int ok = fabsf(got - want) <= tol;
    printf("%-40s %8.4f (esperado %7.4f +-%.3f) %s\n", what, got, want, tol, ok ? "OK" : "FALLO");
    if (!ok) failures++;
}

/* Amplitud de salida para una senoidal de frecuencia hz (fs = 100 Hz). */
static float gain(float cutoff, float hz)
{
    lpf2_t f;
    lpf2_init(&f, cutoff, 100.0f);
    lpf2_apply(&f, 0.0f);
    float peak = 0;
    for (int i = 0; i < 2000; i++) {
        float y = lpf2_apply(&f, sinf(2.0f * 3.14159265f * hz * (float)i / 100.0f));
        if (i > 1000 && fabsf(y) > peak) peak = fabsf(y);
    }
    return peak;
}

int main(void)
{
    check("10 Hz: ganancia a 1 Hz", gain(10, 1), 1.0f, 0.01f);
    check("10 Hz: ganancia a 10 Hz (-3 dB)", gain(10, 10), 0.7071f, 0.02f);
    check("10 Hz: ganancia a 25 Hz (vibracion)", gain(10, 25), 0.094f, 0.02f);
    check("desactivado (0 Hz): ganancia a 25 Hz", gain(0, 25), 1.0f, 0.01f);

    /* Valor constante: sin escalon al arrancar ni error en regimen. */
    lpf2_t f;
    lpf2_init(&f, 10, 100);
    float y = 0;
    for (int i = 0; i < 100; i++) y = lpf2_apply(&f, 0.98f);
    check("constante 0.98 g", y, 0.98f, 0.0001f);

    if (failures) { printf("%d fallos\n", failures); return 1; }
    printf("OK: filtro\n");
    return 0;
}
