/**
 * @file    attitude.c
 * @brief   Filtro complementario de roll/pitch. Ver attitude.h.
 */
#include "attitude.h"

#include <math.h>
#include <string.h>

#define G_MPS2          9.80665f
#define DEG2RAD         0.017453293f
#define RAD2DEG         57.29578f

#define TAU_KINEMATIC_S 1.0f    /* correccion con atan(v*w/g): confiable */
#define TAU_GRAVITY_S   2.0f    /* correccion con gravedad: vibraciones */
#define TAU_PITCH_S     2.0f
#define TAU_SPEED_S     0.3f    /* filtro de la velocidad para dv/dt */

#define V_LOW_MPS       2.0f    /* por debajo: solo gravedad */
#define V_HIGH_MPS      5.0f    /* por encima: solo cinematica */

#define MAX_ROLL_REF    1.2217f /* 70 grados */

#define STILL_SPEED_MPS 0.3f    /* ~1 km/h */
#define STILL_GYRO_DPS  2.0f
#define STILL_ACC_G     0.05f   /* | |a| - 1 g | */
#define STILL_MIN_S     1.0f
#define TAU_BIAS_S      5.0f
#define MAX_BIAS_DPS    5.0f

void attitude_init(attitude_t *a)
{
    memset(a, 0, sizeof(*a));
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void attitude_update(attitude_t *a, const float acc_g[3], const float gyr_dps[3],
                     float dt, float speed_mps, bool speed_valid)
{
    float ax = acc_g[0], ay = acc_g[1], az = acc_g[2];

    if (dt <= 0.0f || dt > 0.5f) {
        dt = 0.01f;
    }

    /* --- Sesgo del giroscopio (solo con la moto quieta y velocidad conocida) --- */
    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    bool still = speed_valid && speed_mps < STILL_SPEED_MPS &&
                 fabsf(acc_norm - 1.0f) < STILL_ACC_G;
    for (int i = 0; still && i < 3; i++) {
        if (fabsf(gyr_dps[i] - a->gyro_bias[i]) > STILL_GYRO_DPS) {
            still = false;
        }
    }
    a->still_s = still ? a->still_s + dt : 0.0f;
    if (a->still_s >= STILL_MIN_S) {
        float k = dt / (TAU_BIAS_S + dt);
        for (int i = 0; i < 3; i++) {
            a->gyro_bias[i] = clampf(a->gyro_bias[i] + k * (gyr_dps[i] - a->gyro_bias[i]),
                                     -MAX_BIAS_DPS, MAX_BIAS_DPS);
        }
    }

    float gx = (gyr_dps[0] - a->gyro_bias[0]) * DEG2RAD;
    float gy = (gyr_dps[1] - a->gyro_bias[1]) * DEG2RAD;
    float gz = (gyr_dps[2] - a->gyro_bias[2]) * DEG2RAD;

    if (!a->initialized) {
        a->roll  = atan2f(ay, az);
        a->pitch = atan2f(ax, sqrtf(ay * ay + az * az));
        a->initialized = true;
    }

    /* --- Velocidad filtrada y aceleracion longitudinal --- */
    if (speed_valid) {
        if (!a->speed_prev_valid) {
            a->speed_f = speed_mps;
            a->accel_long = 0.0f;
        }
        float k = dt / (TAU_SPEED_S + dt);
        float prev = a->speed_f;
        a->speed_f += k * (speed_mps - a->speed_f);
        float acc = (a->speed_f - prev) / dt;
        a->accel_long += k * (acc - a->accel_long);
    } else {
        a->accel_long = 0.0f;
    }
    a->speed_prev_valid = speed_valid;

    /* --- Prediccion con el giroscopio (angulos de Euler) --- */
    float sr = sinf(a->roll), cr = cosf(a->roll);
    float cp = cosf(a->pitch);
    if (cp < 0.1f) {
        cp = 0.1f;
    }
    float tp = sinf(a->pitch) / cp;
    /* En ejes Y izquierda / Z arriba:
     *   roll'  = gx - (gy*sr + gz*cr) * tan(pitch)
     *   pitch' = -gy*cr + gz*sr
     *   giro en el mundo (+ = a la derecha) = -(gy*sr + gz*cr) / cos(pitch) */
    float turn_rate = -(gy * sr + gz * cr) / cp;
    a->roll  += (gx - (gy * sr + gz * cr) * tp) * dt;
    a->pitch += (-gy * cr + gz * sr) * dt;

    /* --- Referencia de roll --- */
    float roll_grav = atan2f(ay, az);
    float w_kin = 0.0f;
    float roll_kin = 0.0f;
    if (speed_valid) {
        float v = a->speed_f;
        roll_kin = clampf(atanf(v * turn_rate / G_MPS2), -MAX_ROLL_REF, MAX_ROLL_REF);
        w_kin = clampf((v - V_LOW_MPS) / (V_HIGH_MPS - V_LOW_MPS), 0.0f, 1.0f);
    }
    float roll_ref = w_kin * roll_kin + (1.0f - w_kin) * roll_grav;
    float tau = w_kin * TAU_KINEMATIC_S + (1.0f - w_kin) * TAU_GRAVITY_S;
    a->roll += (dt / (tau + dt)) * (roll_ref - a->roll);

    /* --- Referencia de pitch (gravedad sin la aceleracion longitudinal) --- */
    float ax_grav = ax - a->accel_long / G_MPS2;
    float pitch_ref = atan2f(ax_grav, sqrtf(ay * ay + az * az));
    a->pitch += (dt / (TAU_PITCH_S + dt)) * (pitch_ref - a->pitch);

    a->roll_deg  = a->roll * RAD2DEG;
    a->pitch_deg = a->pitch * RAD2DEG;
}
