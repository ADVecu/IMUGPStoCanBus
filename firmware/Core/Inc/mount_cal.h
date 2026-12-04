/**
 * @file    mount_cal.h
 * @brief   Calibracion del montaje: compensa que la placa no vaya perfectamente
 *          plana (roll/pitch de montaje de hasta MOUNT_CAL_MAX_DEG).
 *
 * Con la moto derecha y quieta se mide la gravedad (en ejes del vehiculo segun
 * IMU_MOUNT_X/Y/Z). Se calcula la rotacion minima que la lleva a (0, 0, 1 g) y
 * desde entonces se aplica a aceleraciones y giros. No corrige un giro de la
 * placa alrededor de Z (hacia donde apunta X): eso no se puede medir con la
 * gravedad.
 *
 * Sin dependencias de hardware (test/test_mount_cal.c). El guardado en flash
 * esta en settings.c.
 */
#ifndef MOUNT_CAL_H
#define MOUNT_CAL_H

#include <stdbool.h>

#define MOUNT_CAL_MAX_DEG   30.0f

typedef struct {
    float r[3][3];      /* rotacion a aplicar: v_corregido = r * v */
    float roll_deg;     /* inclinacion de montaje medida (informativo) */
    float pitch_deg;
    bool  valid;
} mount_cal_t;

typedef enum {
    MOUNT_CAL_OK = 0,
    MOUNT_CAL_NOT_STILL = 1,    /* se movio durante la medicion */
    MOUNT_CAL_OUT_OF_RANGE = 2, /* mas de MOUNT_CAL_MAX_DEG */
    MOUNT_CAL_FLASH_ERROR = 3,
    MOUNT_CAL_CLEARED = 4,
    MOUNT_CAL_BUSY = 5,         /* midiendo */
} mount_cal_result_t;

/** Sin calibracion (identidad). */
void mount_cal_identity(mount_cal_t *c);

/** Calcula la calibracion a partir de la gravedad media medida (en g). */
mount_cal_result_t mount_cal_compute(mount_cal_t *c, const float gravity[3]);

/** out = r * in (in y out pueden ser el mismo arreglo). */
void mount_cal_apply(const mount_cal_t *c, const float in[3], float out[3]);

#endif /* MOUNT_CAL_H */
