/**
 * @file    gps_nmea.h
 * @brief   Parser NMEA 0183 incremental (byte a byte), sin floats ni malloc.
 *
 * No depende del hardware: se compila tambien en el PC para las pruebas
 * (ver test/test_gps_nmea.c).
 *
 * Sentencias usadas (con cualquier talker: $GP, $GN, $BD, $GL, $GA...):
 *   - RMC: hora, fecha, valido (A/V), latitud, longitud, velocidad, rumbo.
 *   - GGA: calidad del fix, satelites usados, HDOP, altitud.
 *   - GSA: tipo de fix (sin fix / 2D / 3D).
 *   - VTG: velocidad y rumbo (por si el modulo se configura sin RMC).
 * Las demas (GSV, GLL, ZDA, TXT...) se cuentan pero se ignoran.
 * Toda sentencia con checksum malo se descarta.
 */
#ifndef GPS_NMEA_H
#define GPS_NMEA_H

#include <stdbool.h>
#include <stdint.h>

#define GPS_NMEA_MAX_LEN    90U     /* NMEA 0183 dice 82 caracteres maximo */

typedef enum {
    GPS_FIX_NONE = 1,   /* valores de GSA */
    GPS_FIX_2D   = 2,
    GPS_FIX_3D   = 3,
} gps_fix_type_t;

typedef struct {
    /* Estado del fix */
    bool     valid;          /* RMC = 'A': posicion valida */
    uint8_t  fix_quality;    /* GGA: 0 sin fix, 1 GPS, 2 DGPS, 6 estimado... */
    uint8_t  fix_type;       /* GSA: gps_fix_type_t (0 = aun no recibido) */
    uint8_t  satellites;     /* GGA: satelites usados en la solucion */
    uint16_t hdop_x100;      /* GGA: HDOP * 100 (0xFFFF = desconocido) */

    /* Posicion */
    int32_t  lat_e7;         /* grados * 1e7, positivo = Norte */
    int32_t  lon_e7;         /* grados * 1e7, positivo = Este  */
    int32_t  alt_cm;         /* altitud sobre el nivel del mar, cm (GGA) */

    /* Movimiento */
    uint32_t speed_mm_s;     /* velocidad sobre el suelo, mm/s */
    uint16_t course_cdeg;    /* rumbo verdadero, centesimas de grado (0..35999) */

    /* Hora y fecha UTC (RMC; la hora tambien de GGA) */
    bool     time_valid;     /* ya llego una hora valida */
    uint8_t  hour, minute, second;
    uint16_t millis;
    uint8_t  day, month;     /* 0 = aun sin fecha */
    uint16_t year;           /* 2000 + yy */
} gps_data_t;

typedef struct {
    uint32_t sentences;      /* sentencias con checksum correcto */
    uint32_t checksum_errors;
    uint32_t overflows;      /* lineas demasiado largas o basura */
    uint32_t rmc, gga, gsa, vtg;
} gps_nmea_stats_t;

typedef struct {
    char     line[GPS_NMEA_MAX_LEN + 1];
    uint8_t  len;
    bool     in_sentence;
    gps_data_t       data;
    gps_nmea_stats_t stats;
} gps_nmea_t;

void gps_nmea_init(gps_nmea_t *p);

/**
 * Alimenta un byte. Devuelve true si con ese byte se completo una sentencia
 * valida que actualizo los datos (RMC, GGA, GSA o VTG).
 */
bool gps_nmea_feed(gps_nmea_t *p, char c);

/** Calcula el checksum NMEA (XOR) de body (sin '$' ni '*'). */
uint8_t gps_nmea_checksum(const char *body);

#endif /* GPS_NMEA_H */
