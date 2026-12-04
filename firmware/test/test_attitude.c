/*
 * Prueba del calculo de inclinacion en el PC:
 *   cc -std=c11 -Wall -Wextra -Werror -ICore/Inc test/test_attitude.c Core/Src/attitude.c -lm -o test_att && ./test_att
 * (desde firmware/). Simula sensores ideales en ejes del vehiculo
 * (X adelante, Y izquierda, Z arriba).
 */
#include "attitude.h"

#include <math.h>
#include <stdio.h>

#define G       9.80665f
#define D2R     0.017453293f

static int failures;

static void check(const char *what, float got, float want, float tol)
{
    int ok = fabsf(got - want) <= tol;
    printf("%-48s %8.2f (esperado %6.2f +-%.1f) %s\n", what, got, want, tol, ok ? "OK" : "FALLO");
    if (!ok) failures++;
}

/* Corre `secs` segundos a 100 Hz con lectura constante. */
static void run(attitude_t *a, float secs, const float acc[3], const float gyr[3],
                float v, int v_ok)
{
    for (int i = 0; i < (int)(secs * 100.0f); i++) {
        attitude_update(a, acc, gyr, 0.01f, v, v_ok != 0);
    }
}

/* Curva coordinada estable: inclinacion phi (+ derecha), velocidad v. */
static void turn(float phi_deg, float v, float acc[3], float gyr[3])
{
    float phi = phi_deg * D2R;
    float rate = G * tanf(phi) / v;             /* rad/s, + = a la derecha */
    acc[0] = 0.0f;
    acc[1] = 0.0f;                               /* la resultante cae por Z de la moto */
    acc[2] = 1.0f / cosf(phi);
    /* giro del mundo (0,0,-rate) en ejes de la moto: arriba = (0, sin, cos) */
    gyr[0] = 0.0f;
    gyr[1] = -rate * sinf(phi) / D2R;
    gyr[2] = -rate * cosf(phi) / D2R;
}

int main(void)
{
    attitude_t a;
    float acc[3], gyr[3] = {0, 0, 0};

    /* 1. Quieta y derecha. */
    attitude_init(&a);
    acc[0] = 0; acc[1] = 0; acc[2] = 1;
    run(&a, 2, acc, gyr, 0, 0);
    check("parada, derecha: roll", a.roll_deg, 0, 0.5f);
    check("parada, derecha: pitch", a.pitch_deg, 0, 0.5f);

    /* 2. Parada sobre la pata lateral (inclinada 15 grados a la izquierda). */
    attitude_init(&a);
    acc[0] = 0; acc[1] = sinf(-15 * D2R); acc[2] = cosf(-15 * D2R);
    run(&a, 3, acc, gyr, 0, 1);
    check("pata lateral 15 izq: roll", a.roll_deg, -15, 0.5f);

    /* 3. Curva a la derecha a 30 grados, 72 km/h. Empieza derecha. */
    attitude_init(&a);
    turn(30, 20, acc, gyr);
    run(&a, 6, acc, gyr, 20, 1);
    check("curva der 30, 72 km/h, con velocidad: roll", a.roll_deg, 30, 1.5f);

    /* 4. Misma curva a la izquierda, 45 grados, 108 km/h. */
    attitude_init(&a);
    turn(-45, 30, acc, gyr);
    run(&a, 6, acc, gyr, 30, 1);
    check("curva izq 45, 108 km/h: roll", a.roll_deg, -45, 1.5f);

    /* 5. Sin velocidad la referencia es la gravedad y la curva se pierde
     *    (por eso hace falta la velocidad). */
    attitude_init(&a);
    turn(30, 20, acc, gyr);
    run(&a, 10, acc, gyr, 0, 0);
    check("curva der 30 SIN velocidad (lejos de 30): roll", a.roll_deg, 0, 10.0f);

    /* 6. Entrada rapida a la curva: el giroscopio sigue el roll de inmediato.
     *    0 -> 40 grados en 1 s (40 dps), luego estable. */
    attitude_init(&a);
    acc[0] = 0; acc[1] = 0; acc[2] = 1;
    gyr[0] = gyr[1] = gyr[2] = 0;
    run(&a, 1, acc, gyr, 25, 1);
    for (int i = 0; i < 100; i++) {
        float phi = 40.0f * (float)(i + 1) / 100.0f;
        float tacc[3], tgyr[3];
        turn(phi, 25, tacc, tgyr);
        tgyr[0] = 40.0f;                         /* roll rate */
        attitude_update(&a, tacc, tgyr, 0.01f, 25, true);
    }
    check("entrada rapida a 40 grados en 1 s: roll", a.roll_deg, 40, 3.0f);

    /* 7. Acelerando a 0.3 g en plano: pitch no debe marcar ~17 grados. */
    attitude_init(&a);
    acc[0] = 0; acc[1] = 0; acc[2] = 1;
    run(&a, 1, acc, gyr, 0, 1);                  /* parada */
    acc[0] = 0.3f;
    {
        float v = 0;
        for (int i = 0; i < 300; i++) {
            v += 0.3f * G * 0.01f;
            attitude_update(&a, acc, gyr, 0.01f, v, true);
        }
    }
    check("acelerando 0.3 g en plano: pitch", a.pitch_deg, 0, 2.0f);

    /* 8. Wheelie: nariz arriba 20 grados, quieta en ese angulo. */
    attitude_init(&a);
    acc[0] = sinf(20 * D2R); acc[1] = 0; acc[2] = cosf(20 * D2R);
    run(&a, 4, acc, gyr, 10, 1);
    check("wheelie 20 grados: pitch", a.pitch_deg, 20, 1.0f);

    /* 9. Sesgo del giroscopio de 0.6 dps en Y y -0.4 en X, quieta inclinada:
     *    sin correccion el pitch quedaria ~1.2 grados corrido. */
    attitude_init(&a);
    acc[0] = sinf(3 * D2R); acc[1] = sinf(6 * D2R); acc[2] = sqrtf(1 - acc[0]*acc[0] - acc[1]*acc[1]);
    gyr[0] = -0.4f; gyr[1] = 0.6f; gyr[2] = 0.2f;
    run(&a, 30, acc, gyr, 0, 1);
    check("sesgo de giro, quieta: pitch", a.pitch_deg, asinf(acc[0]) / D2R, 0.15f);
    check("sesgo de giro, quieta: roll", a.roll_deg, atan2f(acc[1], acc[2]) / D2R, 0.15f);
    check("sesgo estimado Y", a.gyro_bias[1], 0.6f, 0.05f);

    if (failures) { printf("%d fallos\n", failures); return 1; }
    printf("OK: inclinacion\n");
    return 0;
}
