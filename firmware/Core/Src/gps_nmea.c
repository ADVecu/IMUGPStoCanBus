/**
 * @file    gps_nmea.c
 * @brief   Parser NMEA 0183 incremental. Ver gps_nmea.h.
 *
 * Todo en enteros (punto fijo) para no depender de strtod/float en newlib-nano.
 */
#include "gps_nmea.h"

#include <string.h>

#define MAX_FIELDS  24

void gps_nmea_init(gps_nmea_t *p)
{
    memset(p, 0, sizeof(*p));
    p->data.hdop_x100 = 0xFFFFU;
}

uint8_t gps_nmea_checksum(const char *body)
{
    uint8_t cs = 0;
    while (*body != '\0' && *body != '*') {
        cs ^= (uint8_t)*body++;
    }
    return cs;
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/**
 * Convierte "123.4567" a entero con `decimals` decimales fijos (trunca o
 * rellena con ceros): ("123.4567", 2) -> 12345. Acepta signo '-'.
 * Devuelve false si el campo esta vacio o no es un numero.
 */
static bool parse_fixed(const char *s, unsigned decimals, int64_t *out)
{
    bool neg = false;
    bool digits = false;
    int64_t v = 0;

    if (*s == '-') {
        neg = true;
        s++;
    }
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s++ - '0');
        digits = true;
    }
    unsigned d = 0;
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            if (d < decimals) {
                v = v * 10 + (*s - '0');
                d++;
            }
            s++;
            digits = true;
        }
    }
    if (!digits || *s != '\0') {
        return false;
    }
    for (; d < decimals; d++) {
        v *= 10;
    }
    *out = neg ? -v : v;
    return true;
}

static bool parse_uint(const char *s, uint32_t *out)
{
    int64_t v;
    if (!parse_fixed(s, 0, &v) || v < 0 || v > 0xFFFFFFFF) {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

/**
 * Latitud "ddmm.mmmm" / longitud "dddmm.mmmm" + hemisferio -> grados * 1e7.
 */
static bool parse_coord(const char *val, const char *hemi, int32_t *out)
{
    int64_t v;  /* ddmm.mmmmm * 1e5 */
    if (!parse_fixed(val, 5, &v) || v < 0) {
        return false;
    }
    int64_t deg   = v / 10000000;          /* parte dd */
    int64_t min_5 = v % 10000000;          /* minutos * 1e5 */
    if (min_5 >= 6000000) {                /* minutos >= 60: invalido */
        return false;
    }
    /* minutos/60 * 1e7 = min_5 * 100 / 60 = min_5 * 5 / 3 (redondeado) */
    int64_t e7 = deg * 10000000 + (min_5 * 5 + 1) / 3;

    if (hemi[0] == 'S' || hemi[0] == 'W') {
        e7 = -e7;
    } else if (hemi[0] != 'N' && hemi[0] != 'E') {
        return false;
    }
    *out = (int32_t)e7;
    return true;
}

/** "hhmmss.sss" */
static bool parse_time(const char *s, gps_data_t *d)
{
    int64_t v;  /* hhmmss * 1000 + ms */
    if (!parse_fixed(s, 3, &v) || v < 0) {
        return false;
    }
    uint32_t hms = (uint32_t)(v / 1000);
    uint8_t h = (uint8_t)(hms / 10000U);
    uint8_t m = (uint8_t)((hms / 100U) % 100U);
    uint8_t sec = (uint8_t)(hms % 100U);
    if (h > 23 || m > 59 || sec > 60) {
        return false;
    }
    d->hour = h;
    d->minute = m;
    d->second = sec;
    d->millis = (uint16_t)(v % 1000);
    d->time_valid = true;
    return true;
}

/** "ddmmyy" */
static bool parse_date(const char *s, gps_data_t *d)
{
    uint32_t v;
    if (strlen(s) != 6 || !parse_uint(s, &v)) {
        return false;
    }
    uint8_t day = (uint8_t)(v / 10000U);
    uint8_t mon = (uint8_t)((v / 100U) % 100U);
    if (day < 1 || day > 31 || mon < 1 || mon > 12) {
        return false;
    }
    d->day = day;
    d->month = mon;
    d->year = (uint16_t)(2000U + v % 100U);
    return true;
}

static void set_course(const char *s, gps_data_t *d)
{
    int64_t v;
    if (parse_fixed(s, 2, &v) && v >= 0) {
        d->course_cdeg = (uint16_t)(v % 36000);
    }
}

/* $--RMC,time,status,lat,N,lon,E,knots,course,ddmmyy,magvar,E,mode*cs */
static void handle_rmc(gps_data_t *d, char **f, int n)
{
    if (n < 10) {
        return;
    }
    (void)parse_time(f[1], d);
    (void)parse_date(f[9], d);
    d->valid = (f[2][0] == 'A');
    if (!d->valid) {
        return;     /* sin fix: conservar la ultima posicion conocida */
    }
    int32_t lat, lon;
    if (parse_coord(f[3], f[4], &lat) && parse_coord(f[5], f[6], &lon)) {
        d->lat_e7 = lat;
        d->lon_e7 = lon;
    }
    int64_t knots_e3;
    if (parse_fixed(f[7], 3, &knots_e3) && knots_e3 >= 0) {
        /* 1 nudo = 514.444 mm/s */
        d->speed_mm_s = (uint32_t)((knots_e3 * 514444 + 500000) / 1000000);
    }
    set_course(f[8], d);
}

/* $--GGA,time,lat,N,lon,E,quality,sats,hdop,alt,M,geoid,M,age,station*cs */
static void handle_gga(gps_data_t *d, char **f, int n)
{
    if (n < 10) {
        return;
    }
    uint32_t u;
    int64_t v;

    (void)parse_time(f[1], d);
    d->fix_quality = parse_uint(f[6], &u) ? (uint8_t)u : 0U;
    d->satellites  = parse_uint(f[7], &u) ? (uint8_t)u : 0U;
    d->hdop_x100   = (parse_fixed(f[8], 2, &v) && v >= 0 && v < 0xFFFF)
                     ? (uint16_t)v : 0xFFFFU;
    if (d->fix_quality == 0U) {
        return;
    }
    int32_t lat, lon;
    if (parse_coord(f[2], f[3], &lat) && parse_coord(f[4], f[5], &lon)) {
        d->lat_e7 = lat;
        d->lon_e7 = lon;
    }
    if (parse_fixed(f[9], 2, &v)) {
        d->alt_cm = (int32_t)v;
    }
}

/* $--GSA,mode,fixtype,sv1..sv12,pdop,hdop,vdop[,system]*cs */
static void handle_gsa(gps_data_t *d, char **f, int n)
{
    uint32_t u;
    if (n >= 3 && parse_uint(f[2], &u) && u >= 1U && u <= 3U) {
        d->fix_type = (uint8_t)u;
    }
}

/* $--VTG,courseT,T,courseM,M,knots,N,kmh,K,mode*cs */
static void handle_vtg(gps_data_t *d, char **f, int n)
{
    if (n < 8) {
        return;
    }
    set_course(f[1], d);
    int64_t kmh_e3;
    if (parse_fixed(f[7], 3, &kmh_e3) && kmh_e3 >= 0) {
        d->speed_mm_s = (uint32_t)((kmh_e3 * 10 + 18) / 36);  /* /3.6 */
    }
}

/** Procesa p->line (sin '$', terminada en '\0'). */
static bool process_line(gps_nmea_t *p)
{
    char *star = strchr(p->line, '*');
    if (star == NULL || hex_val(star[1]) < 0 || hex_val(star[2]) < 0 || star[3] != '\0') {
        p->stats.checksum_errors++;
        return false;
    }
    uint8_t expected = (uint8_t)((hex_val(star[1]) << 4) | hex_val(star[2]));
    if (gps_nmea_checksum(p->line) != expected) {
        p->stats.checksum_errors++;
        return false;
    }
    *star = '\0';
    p->stats.sentences++;

    char *f[MAX_FIELDS];
    int n = 0;
    char *s = p->line;
    f[n++] = s;
    while (*s != '\0' && n < MAX_FIELDS) {
        if (*s == ',') {
            *s = '\0';
            f[n++] = s + 1;
        }
        s++;
    }

    /* Identificador: 2 letras de talker + 3 de tipo ("GNRMC"). */
    const char *id = f[0];
    if (strlen(id) != 5 || id[0] == 'P') {
        return false;   /* propietaria ($PCAS...) u otra cosa */
    }
    const char *type = id + 2;
    if (strcmp(type, "RMC") == 0) {
        p->stats.rmc++;
        handle_rmc(&p->data, f, n);
    } else if (strcmp(type, "GGA") == 0) {
        p->stats.gga++;
        handle_gga(&p->data, f, n);
    } else if (strcmp(type, "GSA") == 0) {
        p->stats.gsa++;
        handle_gsa(&p->data, f, n);
    } else if (strcmp(type, "VTG") == 0) {
        p->stats.vtg++;
        handle_vtg(&p->data, f, n);
    } else {
        return false;
    }
    return true;
}

bool gps_nmea_feed(gps_nmea_t *p, char c)
{
    if (c == '$') {
        if (p->in_sentence && p->len > 0U) {
            p->stats.overflows++;   /* sentencia anterior cortada */
        }
        p->in_sentence = true;
        p->len = 0;
        return false;
    }
    if (!p->in_sentence) {
        return false;
    }
    if (c == '\r' || c == '\n') {
        p->in_sentence = false;
        p->line[p->len] = '\0';
        return process_line(p);
    }
    if (c < 0x20 || c > 0x7E || p->len >= GPS_NMEA_MAX_LEN) {
        p->stats.overflows++;
        p->in_sentence = false;
        return false;
    }
    p->line[p->len++] = c;
    return false;
}
