/**
 * @file    lpf.h
 * @brief   Filtro pasa-bajos Butterworth de 2do orden (biquad), en float.
 *
 * Sin dependencias de hardware (se prueba en el PC con test/test_lpf.c).
 * Con cutoff_hz <= 0 el filtro no hace nada (deja pasar la senal tal cual).
 */
#ifndef LPF_H
#define LPF_H

#include <stdbool.h>

typedef struct {
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
    bool  enabled;
    bool  primed;
} lpf2_t;

/** cutoff_hz: frecuencia de corte (-3 dB). fs_hz: frecuencia de muestreo. */
void lpf2_init(lpf2_t *f, float cutoff_hz, float fs_hz);

/** Filtra una muestra. La primera muestra inicializa el filtro (sin escalon). */
float lpf2_apply(lpf2_t *f, float x);

#endif /* LPF_H */
