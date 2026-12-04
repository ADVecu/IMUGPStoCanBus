/**
 * @file    mount_cal.c
 * @brief   Rotacion de montaje a partir de la gravedad. Ver mount_cal.h.
 */
#include "mount_cal.h"

#include <math.h>
#include <string.h>

#define RAD2DEG 57.29578f

void mount_cal_identity(mount_cal_t *c)
{
    memset(c, 0, sizeof(*c));
    c->r[0][0] = c->r[1][1] = c->r[2][2] = 1.0f;
}

mount_cal_result_t mount_cal_compute(mount_cal_t *c, const float gravity[3])
{
    float n = sqrtf(gravity[0] * gravity[0] + gravity[1] * gravity[1] +
                    gravity[2] * gravity[2]);
    if (n < 0.5f) {
        return MOUNT_CAL_NOT_STILL;
    }
    float u[3] = { gravity[0] / n, gravity[1] / n, gravity[2] / n };

    /* Angulo entre la gravedad medida y Z del vehiculo. */
    float cos_a = u[2];
    if (cos_a < cosf(MOUNT_CAL_MAX_DEG / RAD2DEG)) {
        return MOUNT_CAL_OUT_OF_RANGE;
    }

    /* Rotacion minima (Rodrigues) que lleva u a z: eje k = u x z, sin giro en Z. */
    float kx = u[1], ky = -u[0];            /* u x (0,0,1) */
    float s = sqrtf(kx * kx + ky * ky);     /* sin(angulo) */
    mount_cal_t t;
    mount_cal_identity(&t);
    if (s > 1e-6f) {
        kx /= s;
        ky /= s;
        float v = 1.0f - cos_a;
        /* k = (kx, ky, 0) */
        t.r[0][0] = cos_a + kx * kx * v;
        t.r[0][1] = kx * ky * v;
        t.r[0][2] = ky * s;
        t.r[1][0] = kx * ky * v;
        t.r[1][1] = cos_a + ky * ky * v;
        t.r[1][2] = -kx * s;
        t.r[2][0] = -ky * s;
        t.r[2][1] = kx * s;
        t.r[2][2] = cos_a;
    }
    t.roll_deg  = atan2f(u[1], u[2]) * RAD2DEG;
    t.pitch_deg = atan2f(u[0], sqrtf(u[1] * u[1] + u[2] * u[2])) * RAD2DEG;
    t.valid = true;
    *c = t;
    return MOUNT_CAL_OK;
}

void mount_cal_apply(const mount_cal_t *c, const float in[3], float out[3])
{
    float x = in[0], y = in[1], z = in[2];
    out[0] = c->r[0][0] * x + c->r[0][1] * y + c->r[0][2] * z;
    out[1] = c->r[1][0] * x + c->r[1][1] * y + c->r[1][2] * z;
    out[2] = c->r[2][0] * x + c->r[2][1] * y + c->r[2][2] * z;
}
