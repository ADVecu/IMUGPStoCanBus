/**
 * @file    telemetry.h
 * @brief   Tramas CAN con los datos de la IMU y del GPS.
 *
 * El formato completo (IDs, bytes, escalas) esta en docs/can_protocol.md y en
 * docs/imugps2can.dbc. Todas las senales son little-endian (Intel).
 *
 * Resumen (IDs estandar de 11 bits, base CAN_BASE_ID = 0x100):
 *
 *   ID     Nombre        Periodo   Contenido
 *   0x100  IMU_ACCEL     10 ms     ax, ay, az [1 mg]       estado, contador
 *   0x101  IMU_GYRO      10 ms     gx, gy, gz [0.02 dps]   temperatura [0.1 C]
 *   0x102  STATUS        1 s       estado IMU/GPS/CAN, tiempo encendido
 *   0x110  GPS_POSITION  cada fix  latitud, longitud [1e-7 grados]
 *   0x111  GPS_VELOCITY  cada fix  velocidad [0.01 m/s], rumbo [0.01 grados], altitud [mm]
 *   0x112  GPS_STATUS    cada fix  calidad del fix, satelites, HDOP, contador
 *   0x113  GPS_TIME      cada fix  fecha y hora UTC
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#include "bmi088.h"

/* ID base. Para poner dos modulos en el mismo bus, cambiar la base del segundo
 * (p. ej. 0x200). Los IDs se calculan sumando el desplazamiento. */
#ifndef CAN_BASE_ID
#define CAN_BASE_ID             0x100U
#endif

#define CAN_ID_IMU_ACCEL        (CAN_BASE_ID + 0x00U)
#define CAN_ID_IMU_GYRO         (CAN_BASE_ID + 0x01U)
#define CAN_ID_STATUS           (CAN_BASE_ID + 0x02U)
#define CAN_ID_GPS_POSITION     (CAN_BASE_ID + 0x10U)
#define CAN_ID_GPS_VELOCITY     (CAN_BASE_ID + 0x11U)
#define CAN_ID_GPS_STATUS       (CAN_BASE_ID + 0x12U)
#define CAN_ID_GPS_TIME         (CAN_BASE_ID + 0x13U)

/* Version del formato de tramas, va en STATUS. Subirla si cambia el formato. */
#define CAN_PROTOCOL_VERSION    1U

#define TELEMETRY_STATUS_MS     1000U
#define TELEMETRY_GPS_POLL_MS   20U     /* cada cuanto se pregunta si hay fix nuevo */

/* Escalas */
#define CAN_GYRO_LSB_PER_DPS    50      /* 0.02 dps por bit -> +-655 dps */

/**
 * Datos del GPS que se mandan por CAN. Todo en enteros.
 *
 * El modulo del GPS debe definir telemetry_gps_get() (ver abajo) y llenar esta
 * estructura. Si no hay modulo GPS, se usa una version __weak__ que devuelve
 * false y no se envian tramas de GPS.
 */
typedef struct {
    uint32_t update_count;  /* sube en 1 cada vez que hay datos nuevos (fix nuevo).
                               Solo se envian las tramas cuando cambia. */
    uint8_t  fix_quality;   /* 0 = sin fix, 1 = GPS, 2 = DGPS, ... (campo 6 de GGA) */
    uint8_t  fix_type;      /* 1 = sin fix, 2 = 2D, 3 = 3D (GSA); 0 = desconocido */
    uint8_t  satellites;    /* satelites usados */
    uint16_t hdop_x100;     /* HDOP * 100; 0xFFFF = desconocido */
    int32_t  lat_e7;        /* latitud en 1e-7 grados, + = norte */
    int32_t  lon_e7;        /* longitud en 1e-7 grados, + = este */
    int32_t  alt_mm;        /* altitud sobre el nivel del mar en mm */
    uint16_t speed_cms;     /* velocidad sobre el suelo en cm/s */
    uint16_t course_cdeg;   /* rumbo en centesimas de grado (0..35999) */
    bool     time_valid;    /* hora UTC valida */
    bool     date_valid;    /* fecha UTC valida */
    uint8_t  year;          /* anio - 2000 */
    uint8_t  month;         /* 1..12 */
    uint8_t  day;           /* 1..31 */
    uint8_t  hour;
    uint8_t  minute;
    uint8_t  second;
    uint16_t millisecond;
} telemetry_gps_t;

/**
 * La implementa el modulo del GPS. Copia el ultimo dato en *out y devuelve true
 * si el modulo GPS existe y esta recibiendo tramas NMEA (aunque no haya fix).
 * Se llama desde el lazo principal, no desde una interrupcion.
 */
bool telemetry_gps_get(telemetry_gps_t *out);

/** Arranca el CAN. Devuelve false si fallo (el resto sigue funcionando). */
bool telemetry_init(void);

/** Envia IMU_ACCEL e IMU_GYRO con una muestra nueva. Llamar a 100 Hz. */
void telemetry_send_imu(const bmi088_data_t *d, bmi088_status_t imu_status);

/** Envia STATUS y las tramas de GPS cuando toca. Llamar seguido (cada ~1-10 ms). */
void telemetry_poll(bmi088_status_t imu_status);

#endif /* TELEMETRY_H */
