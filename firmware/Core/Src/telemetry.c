/**
 * @file    telemetry.c
 * @brief   Arma y envia las tramas CAN de IMU, GPS y estado (ver telemetry.h).
 */
#include "telemetry.h"
#include "can_bus.h"
#include "main.h"
#include "swo.h"

#include <string.h>

/* Bits del byte de flags de STATUS */
#define STATUS_IMU_OK           (1U << 0)
#define STATUS_GPS_PRESENT      (1U << 1)
#define STATUS_GPS_FIX          (1U << 2)
#define STATUS_CAN_ERR_PASSIVE  (1U << 3)
#define STATUS_CAN_BUS_OFF      (1U << 4)

static uint8_t imu_counter;
static uint8_t gps_counter;
static uint32_t last_status_ms;
static uint32_t last_gps_poll_ms;
static uint32_t last_gps_update = 0xFFFFFFFFU;
static bool gps_present;
static bool gps_fix;

/** Version por defecto: sin modulo GPS. El modulo gps la reemplaza. */
__attribute__((weak)) bool telemetry_gps_get(telemetry_gps_t *out)
{
    (void)out;
    return false;
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static int16_t sat16(int32_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)v;
}

bool telemetry_init(void)
{
    bool ok = can_bus_init();
    if (ok) {
        swo_printf("CAN: %lu bit/s, prescaler %lu, %u tq, muestreo %u %%\r\n",
                   (unsigned long)CAN_BITRATE, (unsigned long)can_bus_stats.prescaler,
                   can_bus_stats.tq_per_bit, can_bus_stats.sample_point_pct);
    } else {
        swo_puts("CAN: no se pudo iniciar el bxCAN\r\n");
    }
    last_status_ms = HAL_GetTick() - TELEMETRY_STATUS_MS;  /* STATUS de inmediato */
    return ok;
}

void telemetry_send_imu(const bmi088_data_t *d, bmi088_status_t imu_status)
{
    uint8_t b[8];

    /* IMU_ACCEL: ax, ay, az int16 [1 mg], estado IMU, contador */
    for (int i = 0; i < 3; i++) {
        put_u16(&b[2 * i], (uint16_t)sat16(d->acc_mg[i]));
    }
    b[6] = (uint8_t)imu_status;
    b[7] = imu_counter;
    can_bus_send(CAN_ID_IMU_ACCEL, b, 8);

    /* IMU_GYRO: gx, gy, gz int16 [0.02 dps], temperatura int16 [0.1 C].
     * gyr_cdps esta en 0.01 dps -> dividir entre 2 (redondeando). */
    for (int i = 0; i < 3; i++) {
        int32_t c = d->gyr_cdps[i];
        int32_t v = (c >= 0) ? (c + 1) / 2 : (c - 1) / 2;
        put_u16(&b[2 * i], (uint16_t)sat16(v));
    }
    put_u16(&b[6], (uint16_t)sat16(d->temp_dc));
    can_bus_send(CAN_ID_IMU_GYRO, b, 8);

    imu_counter++;
}

static void send_gps(const telemetry_gps_t *g)
{
    uint8_t b[8];

    /* GPS_POSITION: lat, lon int32 [1e-7 grados] */
    put_u32(&b[0], (uint32_t)g->lat_e7);
    put_u32(&b[4], (uint32_t)g->lon_e7);
    can_bus_send(CAN_ID_GPS_POSITION, b, 8);

    /* GPS_VELOCITY: velocidad u16 [0.01 m/s], rumbo u16 [0.01 grados], altitud int32 [mm] */
    put_u16(&b[0], g->speed_cms);
    put_u16(&b[2], g->course_cdeg);
    put_u32(&b[4], (uint32_t)g->alt_mm);
    can_bus_send(CAN_ID_GPS_VELOCITY, b, 8);

    /* GPS_STATUS: calidad, tipo, satelites, flags, HDOP u16 [0.01], reservado, contador */
    b[0] = g->fix_quality;
    b[1] = g->fix_type;
    b[2] = g->satellites;
    b[3] = (uint8_t)((g->time_valid ? 1U : 0U) | (g->date_valid ? 2U : 0U));
    put_u16(&b[4], g->hdop_x100);
    b[6] = 0;
    b[7] = gps_counter;
    can_bus_send(CAN_ID_GPS_STATUS, b, 8);

    /* GPS_TIME: anio-2000, mes, dia, hora, minuto, segundo, milisegundos u16 */
    b[0] = g->year;
    b[1] = g->month;
    b[2] = g->day;
    b[3] = g->hour;
    b[4] = g->minute;
    b[5] = g->second;
    put_u16(&b[6], g->millisecond);
    can_bus_send(CAN_ID_GPS_TIME, b, 8);

    gps_counter++;
}

static void send_status(bmi088_status_t imu_status, uint32_t now)
{
    uint8_t b[8];
    uint8_t flags = 0;

    can_bus_update_stats();
    if (imu_status == BMI088_OK)      flags |= STATUS_IMU_OK;
    if (gps_present)                  flags |= STATUS_GPS_PRESENT;
    if (gps_fix)                      flags |= STATUS_GPS_FIX;
    if (can_bus_stats.error_passive)  flags |= STATUS_CAN_ERR_PASSIVE;
    if (can_bus_stats.bus_off)        flags |= STATUS_CAN_BUS_OFF;

    /* STATUS: version, flags, estado IMU, TEC, tiempo encendido u32 [s] */
    b[0] = CAN_PROTOCOL_VERSION;
    b[1] = flags;
    b[2] = (uint8_t)imu_status;
    b[3] = can_bus_stats.tec;
    put_u32(&b[4], now / 1000U);
    can_bus_send(CAN_ID_STATUS, b, 8);
}

void telemetry_poll(bmi088_status_t imu_status)
{
    uint32_t now = HAL_GetTick();

    if (now - last_gps_poll_ms >= TELEMETRY_GPS_POLL_MS) {
        telemetry_gps_t g;
        last_gps_poll_ms = now;
        memset(&g, 0, sizeof(g));
        gps_present = telemetry_gps_get(&g);
        if (gps_present) {
            gps_fix = g.fix_quality != 0U;
            if (g.update_count != last_gps_update) {
                last_gps_update = g.update_count;
                send_gps(&g);
            }
        } else {
            gps_fix = false;
        }
    }

    if (now - last_status_ms >= TELEMETRY_STATUS_MS) {
        last_status_ms = now;
        send_status(imu_status, now);
    }
}
