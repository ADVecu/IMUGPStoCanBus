/**
 * @file    telemetry.c
 * @brief   Arma y envia las tramas CAN de IMU, GPS y estado (ver telemetry.h).
 */
#include "telemetry.h"
#include "attitude.h"
#include "can_bus.h"
#include "lpf.h"
#include "mount_cal.h"
#include "settings.h"
#include "main.h"
#include "swo.h"

#include <math.h>
#include <string.h>

/* Bits del byte de flags de STATUS */
#define STATUS_IMU_OK           (1U << 0)
#define STATUS_GPS_PRESENT      (1U << 1)
#define STATUS_GPS_FIX          (1U << 2)
#define STATUS_CAN_ERR_PASSIVE  (1U << 3)
#define STATUS_CAN_BUS_OFF      (1U << 4)
#define STATUS_MOUNT_CAL        (1U << 5)

static uint8_t imu_counter;
static uint8_t gps_counter;
static uint32_t last_status_ms;
static uint32_t last_gps_poll_ms;
static uint32_t last_gps_update = 0xFFFFFFFFU;
static bool gps_present;
static bool gps_fix;

/* Ultimo dato del GPS y cuando llego (para la velocidad) */
static telemetry_gps_t gps_last;
static uint32_t gps_last_update_ms;
static bool gps_speed_ok_flag;
static uint32_t last_vss_ms;

/* Velocidad recibida de rusEFI */
static uint8_t ecu_kph;
static uint32_t ecu_rx_ms;
static bool ecu_seen;

/* Inclinacion */
static attitude_t att;
static uint32_t last_imu_ms;
static bool imu_started;
static uint8_t att_div;
static uint8_t att_counter;

/* Calibracion de montaje */
static mount_cal_t mount_cal;
static bool cal_running;
static uint32_t cal_n;
static float cal_sum[3];
static bool cal_still;
static bool cal_pending;
static uint32_t cal_start_ms;
static bool cal_have_result;
static mount_cal_result_t cal_last_result;
static uint32_t cal_result_ms;

/* Filtros de las tramas MM5.10: acel X/Y/Z y giro X/Y/Z */
static lpf2_t mm510_lpf[6];

/* Visible en Live Watch / SWO */
volatile telemetry_attitude_t telemetry_attitude;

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


/* ---------- Ejes del vehiculo ---------- */

static float pick_axis(const float v[3], int sel)
{
    int i = (sel < 0 ? -sel : sel) - 1;
    if (i < 0 || i > 2) {
        return 0.0f;
    }
    return sel < 0 ? -v[i] : v[i];
}

static void to_vehicle(const float in[3], float out[3])
{
    out[0] = pick_axis(in, IMU_MOUNT_X);
    out[1] = pick_axis(in, IMU_MOUNT_Y);
    out[2] = pick_axis(in, IMU_MOUNT_Z);
}

static int16_t cdeg(float deg);
static void handle_command(uint8_t cmd);

/* ---------- Velocidad: rusEFI si llega, si no GPS ---------- */

static void rx_poll(uint32_t now)
{
    uint16_t id;
    uint8_t data[8];
    uint8_t len;

    while (can_bus_receive(&id, data, &len)) {
        if (id == ECU_SPEED_CAN_ID && len > ECU_SPEED_BYTE) {
            ecu_kph = data[ECU_SPEED_BYTE];
            ecu_rx_ms = now;
            ecu_seen = true;
        } else if (id == CAN_ID_COMMAND && len >= 3U &&
                   data[1] == CMD_KEY1 && data[2] == CMD_KEY2) {
            handle_command(data[0]);
        }
    }
}

static bool gps_speed_ok(uint32_t now)
{
    return gps_speed_ok_flag && (now - gps_last_update_ms) < GPS_SPEED_TIMEOUT_MS;
}

static speed_source_t current_speed(uint32_t now, float *mps)
{
    if (ecu_seen && (now - ecu_rx_ms) < ECU_SPEED_TIMEOUT_MS) {
        *mps = (float)ecu_kph / 3.6f;
        return SPEED_SRC_ECU;
    }
    if (gps_speed_ok(now)) {
        *mps = (float)gps_last.speed_cms / 100.0f;
        return SPEED_SRC_GPS;
    }
    *mps = 0.0f;
    return SPEED_SRC_NONE;
}

/* ---------- Codificacion ---------- */

/** Valor con offset 0x8000, como el Bosch MM5.10 (y como lo lee rusEFI). */
static uint16_t mm510(float value, float per_lsb)
{
    float raw = value / per_lsb;
    raw += (raw >= 0.0f) ? 0.5f : -0.5f;
    if (raw > 32767.0f) {
        raw = 32767.0f;
    } else if (raw < -32768.0f) {
        raw = -32768.0f;
    }
    return (uint16_t)((int32_t)raw + 0x8000);
}

static int16_t cdeg(float deg)
{
    float v = deg * 100.0f;
    v += (v >= 0.0f) ? 0.5f : -0.5f;
    return sat16((int32_t)v);
}

static void send_mm510(const float acc[3], const float gyr[3])
{
    uint8_t b[8];

    /* 0x174: bytes 0-1 yaw rate, 4-5 aceleracion lateral (Y) */
    put_u16(&b[0], mm510(gyr[2], MM510_RATE_DPS_PER_LSB));
    put_u16(&b[2], 0x8000U);
    put_u16(&b[4], mm510(acc[1], MM510_ACC_G_PER_LSB));
    put_u16(&b[6], 0);
    can_bus_send(CAN_ID_MM510_YAW_Y, b, 8);

    /* 0x178: bytes 0-1 roll rate (rusEFI no lo lee), 4-5 aceleracion longitudinal (X) */
    put_u16(&b[0], mm510(gyr[0], MM510_RATE_DPS_PER_LSB));
    put_u16(&b[4], mm510(acc[0], MM510_ACC_G_PER_LSB));
    can_bus_send(CAN_ID_MM510_ROLL_X, b, 8);

    /* 0x17C: bytes 0-1 pitch rate (rusEFI no lo lee), 4-5 aceleracion vertical (Z) */
    put_u16(&b[0], mm510(gyr[1], MM510_RATE_DPS_PER_LSB));
    put_u16(&b[4], mm510(acc[2], MM510_ACC_G_PER_LSB));
    can_bus_send(CAN_ID_MM510_Z, b, 8);
}

static void send_attitude(float speed_mps, speed_source_t src)
{
    uint8_t b[8];
    uint32_t v = (uint32_t)(speed_mps * 360.0f + 0.5f);   /* 0.01 km/h */

    put_u16(&b[0], (uint16_t)cdeg(att.roll_deg));
    put_u16(&b[2], (uint16_t)cdeg(att.pitch_deg));
    put_u16(&b[4], (uint16_t)(v > 0xFFFFU ? 0xFFFFU : v));
    b[6] = (uint8_t)src;
    b[7] = att_counter++;
    can_bus_send(CAN_ID_ATTITUDE, b, 8);
}

static void send_e46_speed(void)
{
    uint8_t b[8];
    /* E46 ABS 0x1F0: 4 velocidades de rueda, uint16 LE, km/h * 16.
     * rusEFI promedia las traseras (bytes 4-7). */
    uint32_t kph16 = ((uint32_t)gps_last.speed_cms * 576U + 500U) / 1000U;
    uint16_t w = (uint16_t)(kph16 > 0xFFFFU ? 0xFFFFU : kph16);
    for (int i = 0; i < 4; i++) {
        put_u16(&b[2 * i], w);
    }
    can_bus_send(CAN_ID_E46_ABS, b, 8);
}

/* ---------- Calibracion de montaje ---------- */

static void send_cal_result(mount_cal_result_t r)
{
    uint8_t b[8] = {0};
    b[0] = (uint8_t)r;
    b[1] = mount_cal.valid ? 1U : 0U;
    put_u16(&b[2], (uint16_t)cdeg(mount_cal.roll_deg));
    put_u16(&b[4], (uint16_t)cdeg(mount_cal.pitch_deg));
    can_bus_send(CAN_ID_CAL_RESULT, b, 8);
}

static void cal_begin(void)
{
    cal_pending = false;
    cal_running = true;
    cal_n = 0;
    cal_sum[0] = cal_sum[1] = cal_sum[2] = 0.0f;
    cal_still = true;
    send_cal_result(MOUNT_CAL_BUSY);
    swo_puts("Montaje: calibrando, no mover...\r\n");
}

void telemetry_start_calibration(uint32_t delay_ms)
{
    cal_have_result = false;
    cal_pending = true;
    cal_start_ms = HAL_GetTick() + delay_ms;
}

cal_led_t telemetry_cal_led(uint32_t now)
{
    if (cal_pending || cal_running) {
        return CAL_LED_RUNNING;
    }
    if (cal_have_result && (now - cal_result_ms) < 3000U) {
        return (cal_last_result == MOUNT_CAL_OK || cal_last_result == MOUNT_CAL_CLEARED)
               ? CAL_LED_OK : CAL_LED_FAIL;
    }
    return CAL_LED_NONE;
}

static void handle_command(uint8_t cmd)
{
    if (cmd == CMD_CALIBRATE) {
        cal_have_result = false;
        cal_begin();
    } else if (cmd == CMD_CLEAR_CAL) {
        cal_running = false;
        bool ok = settings_clear();
        mount_cal_identity(&mount_cal);
        attitude_init(&att);
        cal_have_result = true;
        cal_last_result = ok ? MOUNT_CAL_CLEARED : MOUNT_CAL_FLASH_ERROR;
        cal_result_ms = HAL_GetTick();
        send_cal_result(cal_last_result);
        swo_puts("Montaje: calibracion borrada\r\n");
    }
}

/** Acumula una muestra (acel/giro en ejes del vehiculo, SIN calibrar). */
static void cal_sample(const float acc[3], const float gyr[3])
{
    float n = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (fabsf(n - 1.0f) > CAL_STILL_ACC_G) {
        cal_still = false;
    }
    for (int i = 0; i < 3; i++) {
        if (fabsf(gyr[i]) > CAL_STILL_GYRO_DPS) {
            cal_still = false;
        }
        cal_sum[i] += acc[i];
    }
    if (++cal_n < CAL_SAMPLES) {
        return;
    }
    cal_running = false;

    mount_cal_result_t r = MOUNT_CAL_NOT_STILL;
    if (cal_still) {
        float g[3] = { cal_sum[0] / (float)cal_n, cal_sum[1] / (float)cal_n,
                       cal_sum[2] / (float)cal_n };
        r = mount_cal_compute(&mount_cal, g);
        if (r == MOUNT_CAL_OK) {
            if (!settings_save_mount_cal(&mount_cal)) {
                r = MOUNT_CAL_FLASH_ERROR;
            }
            attitude_init(&att);    /* reiniciar con los ejes nuevos */
        }
    }
    send_cal_result(r);
    cal_have_result = true;
    cal_last_result = r;
    cal_result_ms = HAL_GetTick();
    swo_printf("Montaje: resultado %u, roll %ld pitch %ld (centesimas de grado)\r\n",
               (unsigned)r, (long)(mount_cal.roll_deg * 100.0f),
               (long)(mount_cal.pitch_deg * 100.0f));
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
    if (ok) {
        static const uint16_t rx_ids[] = { ECU_SPEED_CAN_ID, CAN_ID_COMMAND };
        if (!can_bus_set_rx_ids(rx_ids, 2)) {
            swo_puts("CAN: no se pudo configurar el filtro de recepcion\r\n");
        }
    }
    attitude_init(&att);
    if (settings_load_mount_cal(&mount_cal)) {
        swo_printf("Montaje: calibrado, roll %ld pitch %ld (centesimas de grado)\r\n",
                   (long)(mount_cal.roll_deg * 100.0f), (long)(mount_cal.pitch_deg * 100.0f));
    } else {
        swo_puts("Montaje: sin calibrar\r\n");
    }
    for (int i = 0; i < 3; i++) {
        lpf2_init(&mm510_lpf[i], MM510_LPF_ACC_HZ, IMU_SAMPLE_HZ);
        lpf2_init(&mm510_lpf[3 + i], MM510_LPF_GYRO_HZ, IMU_SAMPLE_HZ);
    }
    last_status_ms = HAL_GetTick() - TELEMETRY_STATUS_MS;  /* STATUS de inmediato */
    return ok;
}

void telemetry_send_imu(const bmi088_data_t *d, bmi088_status_t imu_status)
{
    uint32_t now = HAL_GetTick();
    float acc[3], gyr[3];

    /* --- Inclinacion (ejes del vehiculo) --- */
    to_vehicle(d->acc_g, acc);
    to_vehicle(d->gyr_dps, gyr);
    if (cal_pending && (int32_t)(now - cal_start_ms) >= 0) {
        cal_begin();
    }
    if (cal_running) {
        cal_sample(acc, gyr);
    }
    mount_cal_apply(&mount_cal, acc, acc);
    mount_cal_apply(&mount_cal, gyr, gyr);

    float dt = imu_started ? (float)(now - last_imu_ms) / 1000.0f : 0.01f;
    last_imu_ms = now;
    imu_started = true;

    rx_poll(now);
    float speed_mps;
    speed_source_t src = current_speed(now, &speed_mps);
    attitude_update(&att, acc, gyr, dt, speed_mps, src != SPEED_SRC_NONE);

    telemetry_attitude.roll_deg   = att.roll_deg;
    telemetry_attitude.pitch_deg  = att.pitch_deg;
    telemetry_attitude.speed_kmh  = speed_mps * 3.6f;
    telemetry_attitude.speed_src  = src;
    telemetry_attitude.mount_roll_deg  = mount_cal.roll_deg;
    telemetry_attitude.mount_pitch_deg = mount_cal.pitch_deg;
    telemetry_attitude.mount_cal_valid = mount_cal.valid;

#if TELEMETRY_RUSEFI_IMU
    {
        float facc[3], fgyr[3];
        for (int i = 0; i < 3; i++) {
            facc[i] = lpf2_apply(&mm510_lpf[i], acc[i]);
            fgyr[i] = lpf2_apply(&mm510_lpf[3 + i], gyr[i]);
        }
        send_mm510(facc, fgyr);
    }
#endif
    if (++att_div >= TELEMETRY_ATTITUDE_DIV) {
        att_div = 0;
        send_attitude(speed_mps, src);
    }

#if TELEMETRY_RAW_IMU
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

#endif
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
    if (mount_cal.valid)              flags |= STATUS_MOUNT_CAL;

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

    rx_poll(now);

    if (now - last_gps_poll_ms >= TELEMETRY_GPS_POLL_MS) {
        telemetry_gps_t g;
        last_gps_poll_ms = now;
        memset(&g, 0, sizeof(g));
        gps_present = telemetry_gps_get(&g);
        if (gps_present) {
            gps_fix = g.fix_quality != 0U;
            if (g.update_count != last_gps_update) {
                last_gps_update = g.update_count;
                gps_last = g;
                gps_last_update_ms = now;
                gps_speed_ok_flag = gps_fix;
                send_gps(&g);
            }
        } else {
            gps_fix = false;
            gps_speed_ok_flag = false;
        }
    }

#if TELEMETRY_RUSEFI_VSS
    /* Velocidad GPS para rusEFI, solo con fix (sin trama, rusEFI la invalida
     * a los 500 ms). */
    if (now - last_vss_ms >= TELEMETRY_VSS_MS) {
        last_vss_ms = now;
        if (gps_speed_ok(now)) {
            send_e46_speed();
        }
    }
#endif

    if (now - last_status_ms >= TELEMETRY_STATUS_MS) {
        last_status_ms = now;
        send_status(imu_status, now);
    }
}
