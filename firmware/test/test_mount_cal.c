/*
 * Prueba de la calibracion de montaje en el PC:
 *   cc -std=c11 -Wall -Wextra -Werror -ICore/Inc test/test_mount_cal.c Core/Src/mount_cal.c -lm -o test_cal && ./test_cal
 */
#include "mount_cal.h"

#include <math.h>
#include <stdio.h>

#define D2R 0.017453293f

static int failures;

static void check(const char *what, float got, float want, float tol)
{
    int ok = fabsf(got - want) <= tol;
    printf("%-46s %8.4f (esperado %7.4f +-%.3f) %s\n", what, got, want, tol, ok ? "OK" : "FALLO");
    if (!ok) failures++;
}

int main(void)
{
    mount_cal_t c;
    float out[3];

    /* Placa montada con 6 grados de roll y 3 de pitch (como en el log real). */
    float g[3] = { sinf(3 * D2R), sinf(6 * D2R) * cosf(3 * D2R), cosf(6 * D2R) * cosf(3 * D2R) };
    check("resultado OK", (float)mount_cal_compute(&c, g), MOUNT_CAL_OK, 0);
    check("roll de montaje medido", c.roll_deg, 6, 0.01f);
    check("pitch de montaje medido", c.pitch_deg, 3, 0.01f);
    mount_cal_apply(&c, g, out);
    check("gravedad corregida X", out[0], 0, 1e-5f);
    check("gravedad corregida Y", out[1], 0, 1e-5f);
    check("gravedad corregida Z", out[2], 1, 1e-5f);

    /* Un vector sobre el eje de giro del montaje no cambia de largo. */
    float v[3] = { 0.3f, -0.2f, 0.9f };
    mount_cal_apply(&c, v, out);
    check("conserva el modulo", sqrtf(out[0]*out[0]+out[1]*out[1]+out[2]*out[2]),
          sqrtf(0.09f + 0.04f + 0.81f), 1e-5f);

    /* Avance recto: sin giro en Z, X sigue apuntando ~adelante. */
    float fwd[3] = { 1, 0, 0 };
    mount_cal_apply(&c, fwd, out);
    check("X adelante sigue adelante (Y ~0)", out[1], 0, 0.01f);

    /* Fuera de rango (35 grados). */
    float g2[3] = { 0, sinf(35 * D2R), cosf(35 * D2R) };
    check("35 grados: fuera de rango", (float)mount_cal_compute(&c, g2), MOUNT_CAL_OUT_OF_RANGE, 0);
    check("conserva la calibracion anterior", c.roll_deg, 6, 0.01f);

    /* Ya derecha: identidad. */
    float g3[3] = { 0, 0, 1 };
    mount_cal_compute(&c, g3);
    mount_cal_apply(&c, v, out);
    check("derecha: identidad", out[0], 0.3f, 1e-6f);

    if (failures) { printf("%d fallos\n", failures); return 1; }
    printf("OK: calibracion de montaje\n");
    return 0;
}
