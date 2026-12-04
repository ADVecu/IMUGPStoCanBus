/**
 * @file    attitude.h
 * @brief   Angulo de inclinacion (roll) y pitch de la moto, fusionando giroscopio,
 *          acelerometro y velocidad. Sin dependencias de hardware (se prueba en
 *          el PC con test/test_attitude.c).
 *
 * Ejes del vehiculo (ISO 8855): X adelante, Y izquierda, Z arriba.
 *   roll  > 0 = moto inclinada a la DERECHA
 *   pitch > 0 = nariz ARRIBA (wheelie)
 *
 * Por que no basta el acelerometro: en una curva estable la fuerza resultante
 * (gravedad + centrifuga) cae por el eje vertical de la moto, asi que el
 * acelerometro "ve" la moto derecha aunque vaya a 40 grados.
 *
 * Metodo (filtro complementario):
 *   - Se integra el giroscopio (preciso a corto plazo, deriva a largo plazo).
 *   - Se corrige lentamente hacia una referencia absoluta:
 *       en marcha (v > ~5 m/s):  roll_ref = atan(v * yaw_rate / g)
 *         (angulo de equilibrio en una curva coordinada; yaw_rate en ejes del
 *          mundo, calculado con el giroscopio y el roll actual)
 *       parado / muy lento:      roll_ref = atan2(ay, az)  (gravedad)
 *       pitch_ref = atan2(ax - dv/dt, sqrt(ay^2 + az^2))
 *   - Entre 2 y 5 m/s se mezclan las dos referencias de roll.
 * Sin velocidad valida se usa siempre la referencia de gravedad (bien parado,
 * mal en curvas largas).
 *
 * Sesgo del giroscopio: el BMI088 tiene un offset de ~0.1-1 grados/s que, sin
 * corregir, deja un error fijo de offset * tau (~0.5 grados). Se estima cuando
 * la moto esta quieta (velocidad valida < 1 km/h, giro < 2 grados/s y
 * aceleracion ~1 g durante 1 s) y se resta.
 */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>

typedef struct {
    float roll_deg;
    float pitch_deg;
    bool  initialized;

    /* internos */
    float roll;         /* rad */
    float pitch;        /* rad */
    float speed_f;      /* velocidad filtrada, m/s */
    float accel_long;   /* dv/dt filtrada, m/s^2 */
    bool  speed_prev_valid;
    float gyro_bias[3]; /* sesgo del giroscopio estimado con la moto quieta, dps */
    float still_s;      /* segundos seguidos quieta */
} attitude_t;

void attitude_init(attitude_t *a);

/**
 * Una muestra. acc en g y gyr en grados/s, YA en ejes del vehiculo.
 * dt en segundos. speed_mps solo se usa si speed_valid.
 */
void attitude_update(attitude_t *a, const float acc_g[3], const float gyr_dps[3],
                     float dt, float speed_mps, bool speed_valid);

#endif /* ATTITUDE_H */
