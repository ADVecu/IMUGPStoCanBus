/**
 * @file    bmi088.h
 * @brief   Driver minimo del Bosch BMI088 (U6) por SPI1.
 *
 * El BMI088 son dos chips en un encapsulado: acelerometro (CSB1 = PA4) y
 * giroscopio (CSB2 = PB0), con el bus SPI compartido.
 *
 * Configuracion por defecto (cambiar con los #define de abajo):
 *   - Acelerometro: +-6 g, ODR 100 Hz, filtro normal.
 *   - Giroscopio:   +-500 dps, ODR 100 Hz, filtro 32 Hz.
 */
#ifndef BMI088_H
#define BMI088_H

#include <stdbool.h>
#include <stdint.h>

/* Rango del acelerometro: 0 = 3 g, 1 = 6 g, 2 = 12 g, 3 = 24 g */
#define BMI088_ACC_RANGE        1U
/* Rango del giroscopio: 0 = 2000, 1 = 1000, 2 = 500, 3 = 250, 4 = 125 dps */
#define BMI088_GYR_RANGE        2U

#define BMI088_ACC_CHIP_ID      0x1EU
#define BMI088_GYR_CHIP_ID      0x0FU

typedef enum {
    BMI088_OK = 0,
    BMI088_ERR_SPI,         /* fallo del periferico SPI (timeout, etc.) */
    BMI088_ERR_ACC_ID,      /* el acelerometro no devolvio 0x1E */
    BMI088_ERR_GYR_ID,      /* el giroscopio no devolvio 0x0F */
    BMI088_ERR_ACC_CONFIG,  /* el acelerometro no acepto la configuracion */
    BMI088_ERR_GYR_CONFIG,  /* el giroscopio no acepto la configuracion */
} bmi088_status_t;

typedef struct {
    /* Cuentas crudas del sensor */
    int16_t acc_raw[3];
    int16_t gyr_raw[3];
    int16_t temp_raw;       /* entero de 11 bits con signo, 0.125 C/LSB, 0 = 23 C */

    /* En unidades enteras (para printf sin soporte de float) */
    int32_t acc_mg[3];      /* mili-g */
    int32_t gyr_cdps[3];    /* centesimas de grado/s */
    int32_t temp_dc;        /* decimas de grado C */

    /* En float (para verlas en Live Watch del depurador) */
    float acc_g[3];
    float gyr_dps[3];
    float temp_c;
} bmi088_data_t;

/** Inicializa SPI1, los CS y configura ambos sensores. */
bmi088_status_t bmi088_init(void);

/** Lee los ID de chip tal como responden (para diagnostico). */
void bmi088_read_ids(uint8_t *acc_id, uint8_t *gyr_id);

/** Lee aceleracion y giro (y temperatura si read_temp). */
bmi088_status_t bmi088_read(bmi088_data_t *d, bool read_temp);

#endif /* BMI088_H */
