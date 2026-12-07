/**
 * @file    lpf.c
 * @brief   Butterworth de 2do orden por transformada bilineal. Ver lpf.h.
 */
#include "lpf.h"

#include <math.h>
#include <string.h>

void lpf2_init(lpf2_t *f, float cutoff_hz, float fs_hz)
{
    memset(f, 0, sizeof(*f));
    if (cutoff_hz <= 0.0f || fs_hz <= 0.0f || cutoff_hz >= 0.45f * fs_hz) {
        return;     /* desactivado */
    }
    const float q = 0.70710678f;                  /* Butterworth */
    float k = tanf(3.14159265f * cutoff_hz / fs_hz);
    float norm = 1.0f / (1.0f + k / q + k * k);
    f->b0 = k * k * norm;
    f->b1 = 2.0f * f->b0;
    f->b2 = f->b0;
    f->a1 = 2.0f * (k * k - 1.0f) * norm;
    f->a2 = (1.0f - k / q + k * k) * norm;
    f->enabled = true;
}

float lpf2_apply(lpf2_t *f, float x)
{
    if (!f->enabled) {
        return x;
    }
    if (!f->primed) {
        f->x1 = f->x2 = x;
        f->y1 = f->y2 = x;
        f->primed = true;
        return x;
    }
    float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2 - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}
