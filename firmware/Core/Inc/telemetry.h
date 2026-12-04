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
 *   0x103  ATTITUDE      20 ms     inclinacion y pitch [0.01 grados], velocidad usada
 *
 * Compatibilidad con rusEFI (IDs fijos, no dependen de CAN_BASE_ID):
 *   0x174  MM5.10 YAW_Y  10 ms     yaw rate y aceleracion lateral (Bosch MM5.10)
 *   0x178  MM5.10 ROLL_X 10 ms     roll rate y aceleracion longitudinal
 *   0x17C  MM5.10 Z      10 ms     pitch rate y aceleracion vertical
 *   0x1F0  BMW E46 ABS   50 ms     velocidad GPS como velocidad de ruedas (solo con fix)
 * Y se recibe:
 *   0x201  rusEFI Speeds (broadcast base 0x200 + 1), byte 6 = velocidad [km/h]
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
#define CAN_ID_ATTITUDE         (CAN_BASE_ID + 0x03U)
#define CAN_ID_CAL_RESULT       (CAN_BASE_ID + 0x0EU)   /* respuesta a la calibracion */
#define CAN_ID_COMMAND          (CAN_BASE_ID + 0x0FU)   /* comandos al modulo (se recibe) */

/* Comandos (trama CAN_ID_COMMAND, 3 bytes o mas):
 *   byte 0 = comando, bytes 1-2 = 0xCA 0x1B (clave, evita disparos por error)
 *   0x01 = calibrar montaje (moto derecha y quieta ~1 s), 0x02 = borrar calibracion */
#define CMD_KEY1                0xCAU
#define CMD_KEY2                0x1BU
#define CMD_CALIBRATE           0x01U
#define CMD_CLEAR_CAL           0x02U
#define CAL_SAMPLES             100U    /* 1 s a 100 Hz */
#define CAL_STILL_GYRO_DPS      3.0f
#define CAL_STILL_ACC_G         0.05f

/* --- Compatibilidad con rusEFI --- */
/* Poner en 0 para no mandar las tramas MM5.10 / E46. */
#ifndef TELEMETRY_RUSEFI_IMU
#define TELEMETRY_RUSEFI_IMU    1
#endif
#ifndef TELEMETRY_RUSEFI_VSS
#define TELEMETRY_RUSEFI_VSS    1
#endif
/* Poner en 0 para no mandar 0x100/0x101 (si solo se usa MM5.10). */
#ifndef TELEMETRY_RAW_IMU
#define TELEMETRY_RAW_IMU       1
#endif

#define CAN_ID_MM510_YAW_Y      0x174U  /* rusEFI: imuType = MM5.10 */
#define CAN_ID_MM510_ROLL_X     0x178U
#define CAN_ID_MM510_Z          0x17CU
#define MM510_RATE_DPS_PER_LSB  0.005f      /* como en rusEFI can_rx.cpp */
#define MM510_ACC_G_PER_LSB     0.0001274f
/*
 * Filtro pasa-bajos (Butterworth 2do orden) SOLO para las tramas MM5.10, para
 * que el log de rusEFI no muestre la vibracion del motor. El Bosch MM5.10 real
 * filtra a ~15 Hz. 0 = sin filtro. ATTITUDE y 0x100/0x101 van sin filtrar.
 * Mas bajo = mas suave pero con mas retardo (10 Hz: ~25 ms; 5 Hz: ~50 ms).
 */
#ifndef MM510_LPF_ACC_HZ
#define MM510_LPF_ACC_HZ        10.0f
#endif
#ifndef MM510_LPF_GYRO_HZ
#define MM510_LPF_GYRO_HZ       10.0f
#endif
#define IMU_SAMPLE_HZ           100.0f

#define CAN_ID_E46_ABS          0x1F0U  /* rusEFI: CAN VSS = BMW e46 */
#define TELEMETRY_VSS_MS        50U

/* Velocidad que transmite rusEFI (Enable verbose CAN TX, base 0x200 por
 * defecto): trama "Speeds" = base + 1, byte 6 = km/h (uint8). */
#ifndef ECU_SPEED_CAN_ID
#define ECU_SPEED_CAN_ID        0x201U
#endif
#define ECU_SPEED_BYTE          6U
#define ECU_SPEED_TIMEOUT_MS    500U
#define GPS_SPEED_TIMEOUT_MS    1500U

#define TELEMETRY_ATTITUDE_DIV  2U      /* ATTITUDE cada 2 muestras = 50 Hz */

/*
 * Montaje de la placa: que eje del BMI088 (con signo) apunta a cada eje del
 * vehiculo (X adelante, Y izquierda, Z arriba). 1 = X, 2 = Y, 3 = Z del sensor;
 * negativo invierte. Por defecto: placa plana, X del sensor hacia adelante.
 * Ejemplo: X del sensor hacia atras y Z arriba -> X = -1, Y = -2, Z = 3.
 * Afecta a MM5.10 y ATTITUDE; 0x100/0x101 van siempre en ejes del sensor.
 */
#ifndef IMU_MOUNT_X
#define IMU_MOUNT_X             1
#endif
#ifndef IMU_MOUNT_Y
#define IMU_MOUNT_Y             2
#endif
#ifndef IMU_MOUNT_Z
#define IMU_MOUNT_Z             3
#endif

typedef enum {
    SPEED_SRC_NONE = 0,
    SPEED_SRC_ECU  = 1,     /* rusEFI (0x201) */
    SPEED_SRC_GPS  = 2,
} speed_source_t;

/* Version del formato de tramas, va en STATUS. Subirla si cambia el formato. */
#define CAN_PROTOCOL_VERSION    2U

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

/** Ultima inclinacion calculada (para SWO / Live Watch). */
typedef struct {
    float mount_roll_deg;   /* calibracion de montaje en uso (0 si no hay) */
    float mount_pitch_deg;
    bool  mount_cal_valid;
    float roll_deg;         /* + = inclinada a la derecha */
    float pitch_deg;        /* + = nariz arriba */
    float speed_kmh;        /* velocidad usada en el calculo */
    speed_source_t speed_src;
} telemetry_attitude_t;

extern volatile telemetry_attitude_t telemetry_attitude;

/** Inicia la calibracion de montaje dentro de delay_ms (como el comando CAN 0x01). */
void telemetry_start_calibration(uint32_t delay_ms);

typedef enum {
    CAL_LED_NONE = 0,
    CAL_LED_RUNNING,    /* esperando o midiendo */
    CAL_LED_OK,         /* durante 3 s despues de calibrar bien */
    CAL_LED_FAIL,       /* durante 3 s despues de fallar */
} cal_led_t;

/** Estado de la calibracion para mostrarlo en los LEDs. */
cal_led_t telemetry_cal_led(uint32_t now);

/** Arranca el CAN. Devuelve false si fallo (el resto sigue funcionando). */
bool telemetry_init(void);

/** Envia IMU_ACCEL e IMU_GYRO con una muestra nueva. Llamar a 100 Hz. */
void telemetry_send_imu(const bmi088_data_t *d, bmi088_status_t imu_status);

/** Envia STATUS y las tramas de GPS cuando toca. Llamar seguido (cada ~1-10 ms). */
void telemetry_poll(bmi088_status_t imu_status);

#endif /* TELEMETRY_H */
