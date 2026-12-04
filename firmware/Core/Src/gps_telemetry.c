/**
 * @file    gps_telemetry.c
 * @brief   Pasa los datos del GPS al modulo de telemetria/CAN.
 *
 * telemetry.h (del modulo CAN) declara telemetry_gps_get() como __weak que
 * devuelve false; aqui va la version real. Se llama desde el bucle
 * principal, igual que gps_poll(), asi que no hace falta deshabilitar IRQs.
 *
 * Si telemetry.h todavia no existe en el arbol, este archivo queda vacio.
 */
#if __has_include("telemetry.h")

#include "telemetry.h"
#include "gps.h"

#include <string.h>

bool telemetry_gps_get(telemetry_gps_t *out)
{
    gps_data_t g;
    (void)gps_get_data(&g);

    memset(out, 0, sizeof(*out));
    out->update_count = gps_update_count();
    out->fix_quality  = g.valid ? g.fix_quality : 0U;
    out->fix_type     = g.fix_type;
    out->satellites   = g.satellites;
    out->hdop_x100    = g.hdop_x100;
    out->lat_e7       = g.lat_e7;
    out->lon_e7       = g.lon_e7;
    out->alt_mm       = g.alt_cm * 10;
    uint32_t cms      = (g.speed_mm_s + 5U) / 10U;
    out->speed_cms    = (cms > 0xFFFFU) ? 0xFFFFU : (uint16_t)cms;
    out->course_cdeg  = g.course_cdeg;
    out->time_valid   = g.time_valid;
    out->date_valid   = (g.day != 0U);
    out->year         = (g.year >= 2000U) ? (uint8_t)(g.year - 2000U) : 0U;
    out->month        = g.month;
    out->day          = g.day;
    out->hour         = g.hour;
    out->minute       = g.minute;
    out->second       = g.second;
    out->millisecond  = g.millis;

    return gps_link_ok();
}

#else
/* ISO C no permite una unidad de traduccion vacia. */
typedef int gps_telemetry_unused_t;
#endif
