/**
 * @file    bmi088.c
 * @brief   Driver minimo del Bosch BMI088 por SPI1 (polling, sin interrupciones).
 *
 * Detalles del protocolo SPI del BMI088 (datasheet BST-BMI088-DS001):
 *   - Bit 7 del primer byte = 1 para leer, 0 para escribir.
 *   - Acelerometro: al leer, el primer byte que devuelve despues de la
 *     direccion es basura (dummy) y hay que descartarlo. El giroscopio no.
 *   - Acelerometro: arranca en modo I2C; un flanco de subida en CSB1 lo pasa
 *     a SPI. Por eso se hace una lectura "en falso" al principio y despues de
 *     cada soft-reset.
 *   - Acelerometro: arranca en suspend. Hay que escribir ACC_PWR_CONF y
 *     ACC_PWR_CTRL para que mida.
 *   - SPI modo 0 o 3, maximo 10 MHz. Aqui: modo 3 a 72 MHz / 16 = 4.5 MHz.
 */
#include "bmi088.h"
#include "board.h"
#include "main.h"

/* --- Registros del acelerometro --- */
#define ACC_CHIP_ID         0x00U
#define ACC_ERR_REG         0x02U
#define ACC_STATUS          0x03U
#define ACC_X_LSB           0x12U
#define ACC_TEMP_MSB        0x22U
#define ACC_CONF            0x40U
#define ACC_RANGE           0x41U
#define ACC_PWR_CONF        0x7CU
#define ACC_PWR_CTRL        0x7DU
#define ACC_SOFTRESET       0x7EU

/* --- Registros del giroscopio --- */
#define GYR_CHIP_ID         0x00U
#define GYR_RATE_X_LSB      0x02U
#define GYR_RANGE           0x0FU
#define GYR_BANDWIDTH       0x10U
#define GYR_LPM1            0x11U
#define GYR_SOFTRESET       0x14U

#define SOFTRESET_CMD       0xB6U
#define ACC_CONF_100HZ      0xA8U   /* acc_bwp = normal (0xA), ODR 100 Hz (0x8) */
#define GYR_BW_100HZ_32HZ   0x07U   /* ODR 100 Hz, filtro 32 Hz */

#define SPI_TIMEOUT_MS      10U

static SPI_HandleTypeDef hspi;

typedef enum { DEV_ACC, DEV_GYR } imu_dev_t;

static inline void cs(imu_dev_t dev, bool active)
{
    GPIO_PinState level = active ? GPIO_PIN_RESET : GPIO_PIN_SET;
    if (dev == DEV_ACC) {
        HAL_GPIO_WritePin(IMU_CS_ACC_PORT, IMU_CS_ACC_PIN, level);
    } else {
        HAL_GPIO_WritePin(IMU_CS_GYR_PORT, IMU_CS_GYR_PIN, level);
    }
}

/**
 * Lee len bytes empezando en reg. Agrega el byte dummy si es el acelerometro.
 * buf recibe solo los datos utiles.
 */
static bool reg_read(imu_dev_t dev, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint8_t tx[16] = {0};
    uint8_t rx[16];
    uint16_t skip = (dev == DEV_ACC) ? 2U : 1U;   /* direccion (+ dummy) */
    uint16_t total = (uint16_t)(len + skip);

    if (total > sizeof(tx)) {
        return false;
    }
    tx[0] = reg | 0x80U;

    cs(dev, true);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi, tx, rx, total, SPI_TIMEOUT_MS);
    cs(dev, false);

    if (st != HAL_OK) {
        return false;
    }
    for (uint16_t i = 0; i < len; i++) {
        buf[i] = rx[i + skip];
    }
    return true;
}

static bool reg_write(imu_dev_t dev, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg & 0x7FU, val };

    cs(dev, true);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(&hspi, tx, 2, SPI_TIMEOUT_MS);
    cs(dev, false);
    return st == HAL_OK;
}

static uint8_t reg_read1(imu_dev_t dev, uint8_t reg)
{
    uint8_t v = 0;
    (void)reg_read(dev, reg, &v, 1);
    return v;
}

static void spi_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};

    /* CS en alto (inactivo) antes de hacerlos salida. */
    HAL_GPIO_WritePin(IMU_CS_ACC_PORT, IMU_CS_ACC_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(IMU_CS_GYR_PORT, IMU_CS_GYR_PIN, GPIO_PIN_SET);
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin   = IMU_CS_ACC_PIN;
    HAL_GPIO_Init(IMU_CS_ACC_PORT, &gpio);
    gpio.Pin   = IMU_CS_GYR_PIN;
    HAL_GPIO_Init(IMU_CS_GYR_PORT, &gpio);

    /* SCK, MISO, MOSI en AF5 (los tres estan en GPIOA). */
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF5_SPI1;
    gpio.Pin       = IMU_SCK_PIN | IMU_MISO_PIN | IMU_MOSI_PIN;
    HAL_GPIO_Init(IMU_SCK_PORT, &gpio);

    /* INT1 (acel) e INT3 (giro) como entradas; por ahora no se usan. */
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Pin  = IMU_INT_ACC_PIN;
    HAL_GPIO_Init(IMU_INT_ACC_PORT, &gpio);
    gpio.Pin  = IMU_INT_GYR_PIN;
    HAL_GPIO_Init(IMU_INT_GYR_PORT, &gpio);

    hspi.Instance               = IMU_SPI;
    hspi.Init.Mode              = SPI_MODE_MASTER;
    hspi.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi.Init.CLKPolarity       = SPI_POLARITY_HIGH;    /* modo 3 */
    hspi.Init.CLKPhase          = SPI_PHASE_2EDGE;
    hspi.Init.NSS               = SPI_NSS_SOFT;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; /* 72/16 = 4.5 MHz */
    hspi.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi.Init.CRCPolynomial     = 7;
    hspi.Init.CRCLength         = SPI_CRC_LENGTH_DATASIZE;
    hspi.Init.NSSPMode          = SPI_NSS_PULSE_DISABLE;

    if (HAL_SPI_Init(&hspi) != HAL_OK) {
        Error_Handler();
    }
}

void bmi088_read_ids(uint8_t *acc_id, uint8_t *gyr_id)
{
    /* Lectura en falso: el flanco de subida de CSB1 pasa el acel a SPI. */
    (void)reg_read1(DEV_ACC, ACC_CHIP_ID);
    *acc_id = reg_read1(DEV_ACC, ACC_CHIP_ID);
    *gyr_id = reg_read1(DEV_GYR, GYR_CHIP_ID);
}

static bmi088_status_t acc_config(void)
{
    if (!reg_write(DEV_ACC, ACC_SOFTRESET, SOFTRESET_CMD)) {
        return BMI088_ERR_SPI;
    }
    HAL_Delay(2);
    (void)reg_read1(DEV_ACC, ACC_CHIP_ID);   /* volver a modo SPI tras el reset */
    if (reg_read1(DEV_ACC, ACC_CHIP_ID) != BMI088_ACC_CHIP_ID) {
        return BMI088_ERR_ACC_ID;
    }

    /* Salir de suspend: PWR_CONF = activo, PWR_CTRL = acelerometro encendido.
     * En suspend hacen falta >= 450 us entre escrituras. */
    if (!reg_write(DEV_ACC, ACC_PWR_CONF, 0x00U)) {
        return BMI088_ERR_SPI;
    }
    HAL_Delay(5);
    if (!reg_write(DEV_ACC, ACC_PWR_CTRL, 0x04U)) {
        return BMI088_ERR_SPI;
    }
    HAL_Delay(50);

    if (!reg_write(DEV_ACC, ACC_CONF, ACC_CONF_100HZ) ||
        !reg_write(DEV_ACC, ACC_RANGE, BMI088_ACC_RANGE)) {
        return BMI088_ERR_SPI;
    }
    HAL_Delay(2);

    if (reg_read1(DEV_ACC, ACC_PWR_CTRL) != 0x04U ||
        reg_read1(DEV_ACC, ACC_CONF)     != ACC_CONF_100HZ ||
        reg_read1(DEV_ACC, ACC_RANGE)    != BMI088_ACC_RANGE) {
        return BMI088_ERR_ACC_CONFIG;
    }
    return BMI088_OK;
}

static bmi088_status_t gyr_config(void)
{
    if (!reg_write(DEV_GYR, GYR_SOFTRESET, SOFTRESET_CMD)) {
        return BMI088_ERR_SPI;
    }
    HAL_Delay(30);
    if (reg_read1(DEV_GYR, GYR_CHIP_ID) != BMI088_GYR_CHIP_ID) {
        return BMI088_ERR_GYR_ID;
    }

    if (!reg_write(DEV_GYR, GYR_RANGE, BMI088_GYR_RANGE) ||
        !reg_write(DEV_GYR, GYR_BANDWIDTH, GYR_BW_100HZ_32HZ) ||
        !reg_write(DEV_GYR, GYR_LPM1, 0x00U)) {          /* modo normal */
        return BMI088_ERR_SPI;
    }
    HAL_Delay(2);

    /* El bit 7 de BANDWIDTH siempre se lee en 1. */
    if (reg_read1(DEV_GYR, GYR_RANGE) != BMI088_GYR_RANGE ||
        (reg_read1(DEV_GYR, GYR_BANDWIDTH) & 0x7FU) != GYR_BW_100HZ_32HZ ||
        reg_read1(DEV_GYR, GYR_LPM1) != 0x00U) {
        return BMI088_ERR_GYR_CONFIG;
    }
    return BMI088_OK;
}

bmi088_status_t bmi088_init(void)
{
    static bool spi_ready = false;
    if (!spi_ready) {
        spi_init();
        spi_ready = true;
    }

    HAL_Delay(2);   /* el BMI088 necesita ~1 ms tras el encendido */

    uint8_t acc_id, gyr_id;
    bmi088_read_ids(&acc_id, &gyr_id);
    if (acc_id != BMI088_ACC_CHIP_ID) {
        return BMI088_ERR_ACC_ID;
    }
    if (gyr_id != BMI088_GYR_CHIP_ID) {
        return BMI088_ERR_GYR_ID;
    }

    bmi088_status_t st = acc_config();
    if (st != BMI088_OK) {
        return st;
    }
    return gyr_config();
}

static inline int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

bmi088_status_t bmi088_read(bmi088_data_t *d, bool read_temp)
{
    uint8_t buf[6];

    if (!reg_read(DEV_ACC, ACC_X_LSB, buf, 6)) {
        return BMI088_ERR_SPI;
    }
    for (int i = 0; i < 3; i++) {
        d->acc_raw[i] = le16(&buf[2 * i]);
    }

    if (!reg_read(DEV_GYR, GYR_RATE_X_LSB, buf, 6)) {
        return BMI088_ERR_SPI;
    }
    for (int i = 0; i < 3; i++) {
        d->gyr_raw[i] = le16(&buf[2 * i]);
    }

    if (read_temp) {
        if (!reg_read(DEV_ACC, ACC_TEMP_MSB, buf, 2)) {
            return BMI088_ERR_SPI;
        }
        /* 11 bits: MSB<<3 | LSB>>5, con signo. */
        int16_t t = (int16_t)(((uint16_t)buf[0] << 3) | (buf[1] >> 5));
        if (t > 1023) {
            t -= 2048;
        }
        d->temp_raw = t;
        d->temp_dc  = (int32_t)t * 5 / 4 + 230;     /* 0.125 C/LSB + 23 C */
        d->temp_c   = (float)t * 0.125f + 23.0f;
    }

    /* Escala: fondo de escala / 32768.
     * Acel: 3000 mg << rango.  Giro: 200000 cdps >> rango. */
    const int32_t acc_fs_mg   = 3000 << BMI088_ACC_RANGE;
    const int32_t gyr_fs_cdps = 200000 >> BMI088_GYR_RANGE;
    for (int i = 0; i < 3; i++) {
        d->acc_mg[i]   = (int32_t)d->acc_raw[i] * acc_fs_mg / 32768;
        d->gyr_cdps[i] = (int32_t)((int64_t)d->gyr_raw[i] * gyr_fs_cdps / 32768);
        d->acc_g[i]    = (float)d->acc_raw[i] * ((float)acc_fs_mg / 1000.0f / 32768.0f);
        d->gyr_dps[i]  = (float)d->gyr_raw[i] * ((float)gyr_fs_cdps / 100.0f / 32768.0f);
    }
    return BMI088_OK;
}
