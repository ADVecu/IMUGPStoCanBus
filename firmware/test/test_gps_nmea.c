/*
 * Prueba del parser NMEA en el PC (no en el micro):
 *   cc -std=c11 -Wall -Wextra -Werror -ICore/Inc test/test_gps_nmea.c Core/Src/gps_nmea.c -o /tmp/t && /tmp/t
 * (desde firmware/). Usa las sentencias de ejemplo del manual E108-GN03.
 */
#include "gps_nmea.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;

#define CHECK_EQ(a, b) do { \
    long long _a = (long long)(a), _b = (long long)(b); \
    if (_a != _b) { printf("FALLO %s:%d: %s = %lld, esperado %lld\n", __FILE__, __LINE__, #a, _a, _b); failures++; } \
} while (0)

static int feed(gps_nmea_t *p, const char *s)
{
    int n = 0;
    while (*s) n += gps_nmea_feed(p, *s++);
    return n;
}

/* Agrega checksum correcto a "GNRMC,..." */
static void feed_body(gps_nmea_t *p, const char *body)
{
    char buf[128];
    snprintf(buf, sizeof(buf), "$%s*%02X\r\n", body, gps_nmea_checksum(body));
    feed(p, buf);
}

int main(void)
{
    gps_nmea_t p;
    gps_nmea_init(&p);

    /* Ejemplo literal del manual (RMC). */
    CHECK_EQ(feed(&p, "$GPRMC,100646.000,A,3109.9704,N,12123.4219,E,0.257,335.62,291216,,,A*59\r\n"), 1);
    CHECK_EQ(p.data.valid, 1);
    CHECK_EQ(p.data.time_valid, 1);
    CHECK_EQ(p.data.hour, 10); CHECK_EQ(p.data.minute, 6); CHECK_EQ(p.data.second, 46);
    CHECK_EQ(p.data.day, 29); CHECK_EQ(p.data.month, 12); CHECK_EQ(p.data.year, 2016);
    CHECK_EQ(p.data.lat_e7, 311661733);     /* 31 + 9.9704/60 */
    CHECK_EQ(p.data.lon_e7, 1213903650);    /* 121 + 23.4219/60 */
    CHECK_EQ(p.data.speed_mm_s, 132);       /* 0.257 kn */
    CHECK_EQ(p.data.course_cdeg, 33562);

    /* Checksum malo: se descarta. */
    CHECK_EQ(feed(&p, "$GPRMC,100646.000,A,0000.0000,N,00000.0000,E,0.257,335.62,291216,,,A*58\r\n"), 0);
    CHECK_EQ(p.stats.checksum_errors, 1);
    CHECK_EQ(p.data.lat_e7, 311661733);

    /* GGA con talker GN, hemisferio sur/oeste (Colombia: norte/oeste). */
    feed_body(&p, "GNGGA,220500.000,0448.1234,N,07541.5678,W,1,09,0.85,1452.3,M,10.1,M,,");
    CHECK_EQ(p.data.fix_quality, 1);
    CHECK_EQ(p.data.satellites, 9);
    CHECK_EQ(p.data.hdop_x100, 85);
    CHECK_EQ(p.data.alt_cm, 145230);
    CHECK_EQ(p.data.lat_e7, 48020567);
    CHECK_EQ(p.data.lon_e7, -756927967);

    feed_body(&p, "GNGGA,220501.000,3340.0000,S,07041.5678,W,1,04,1.5,-12.5,M,,M,,");
    CHECK_EQ(p.data.lat_e7, -336666667);  /* 33 + 40/60 */
    CHECK_EQ(p.data.alt_cm, -1250);

    /* GSA: fix 3D. */
    feed_body(&p, "GNGSA,A,3,01,02,03,04,,,,,,,,,1.2,0.9,0.8,1");
    CHECK_EQ(p.data.fix_type, 3);

    /* VTG: 36 km/h = 10000 mm/s. */
    feed_body(&p, "GNVTG,90.5,T,,M,19.438,N,36.000,K,A");
    CHECK_EQ(p.data.speed_mm_s, 10000);
    CHECK_EQ(p.data.course_cdeg, 9050);

    /* Sin fix: valid = false, la posicion se conserva, la hora se actualiza. */
    int32_t lat = p.data.lat_e7;
    feed_body(&p, "GNRMC,000102.500,V,,,,,,,031226,,,N");
    CHECK_EQ(p.data.valid, 0);
    CHECK_EQ(p.data.lat_e7, lat);
    CHECK_EQ(p.data.millis, 500);
    CHECK_EQ(p.data.year, 2026);
    feed_body(&p, "GNGGA,000102.500,,,,,0,00,99.99,,,,,,");
    CHECK_EQ(p.data.fix_quality, 0);
    CHECK_EQ(p.data.satellites, 0);
    CHECK_EQ(p.data.hdop_x100, 9999);

    /* GSV y propietarias se ignoran sin error. */
    unsigned before = p.stats.checksum_errors;
    feed_body(&p, "GPGSV,3,1,10,14,75,001,31,32,67,111,38,31,57,331,33,26,47,221,20");
    feed_body(&p, "PCAS02,1000");
    CHECK_EQ(p.stats.checksum_errors, before);

    /* Basura y linea cortada a la mitad, luego una buena. */
    feed(&p, "\x01\xff garbage $GPRMC,1234");
    feed(&p, "$GPRMC,100646.000,A,3109.9704,N,12123.4219,E,0.257,335.62,291216,,,A*59\r\n");
    CHECK_EQ(p.data.valid, 1);
    char longline[200];
    memset(longline, 'A', sizeof(longline) - 1); longline[0] = '$'; longline[199] = 0;
    feed(&p, longline);
    CHECK_EQ(feed(&p, "$GPRMC,100646.000,A,3109.9704,N,12123.4219,E,0.257,335.62,291216,,,A*59\r\n"), 1);

    /* Checksum de los comandos de ejemplo del manual. */
    CHECK_EQ(gps_nmea_checksum("PCAS01,1"), 0x1D);
    CHECK_EQ(gps_nmea_checksum("PCAS02,1000"), 0x2E);
    CHECK_EQ(gps_nmea_checksum("PCAS04,3"), 0x1A);

    if (failures) { printf("%d fallos\n", failures); return 1; }
    printf("OK: parser NMEA\n");
    return 0;
}
