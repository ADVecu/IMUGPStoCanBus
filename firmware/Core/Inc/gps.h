/**
 * @file    gps.h
 * @brief   GPS Ebyte E108-GN03G-485 por USART2 (RS-485 con U4 o TTL directo).
 *
 * Recepcion sin bloquear: el DMA1 canal 6 copia los bytes de USART2 a un
 * buffer circular, y gps_poll() (llamada desde el bucle principal) los pasa
 * por el parser NMEA. No usa interrupciones.
 *
 * Valores de fabrica del modulo (manual E108-GN03 v1.3): 9600 8N1, 1 Hz,
 * NMEA 0183 v4.1 con GGA, GLL, GSA, GSV, RMC, VTG...
 *
 * Uso:
 *     gps_init();
 *     for (;;) {
 *         gps_poll();               // al menos cada ~500 ms
 *         gps_data_t g;
 *         if (gps_get_data(&g)) { ... posicion valida ... }
 *     }
 */
#ifndef GPS_H
#define GPS_H

#include "gps_nmea.h"

#include <stdbool.h>
#include <stdint.h>

#ifndef GPS_BAUD
#define GPS_BAUD            9600U   /* de fabrica; cambiar con $PCAS01 */
#endif

/* Si no llega ningun byte en este tiempo, gps_link_ok() devuelve false. */
#define GPS_LINK_TIMEOUT_MS 2000U

/** Configura PA1/PA2/PA3, USART2 y el DMA, y empieza a recibir. */
void gps_init(void);

/** Procesa los bytes recibidos. No bloquea. */
void gps_poll(void);

/**
 * Copia los ultimos datos decodificados en *out.
 * Devuelve true si hay fix valido (RMC = 'A') y llegan datos del GPS.
 */
bool gps_get_data(gps_data_t *out);

/** true si llegaron bytes del GPS en los ultimos GPS_LINK_TIMEOUT_MS. */
bool gps_link_ok(void);

/**
 * Sube en 1 con cada RMC recibido, es decir una vez por ciclo de posicion
 * (1 Hz de fabrica). Sirve para saber si hay un dato nuevo.
 */
uint32_t gps_update_count(void);

/** Contadores del parser (sentencias, errores de checksum...). */
const gps_nmea_stats_t *gps_get_stats(void);

/**
 * Envia un comando al modulo. `body` va sin '$' ni checksum, por ejemplo
 * "PCAS02,200" (5 Hz). Agrega "$", "*CS" y CRLF.
 * Bloquea mientras transmite (~1 ms por caracter a 9600). En RS-485 sube
 * DIR (PA1) durante la transmision y lo baja al terminar.
 * Ojo: el bus RS-485 es half-duplex y el GPS transmite cuando quiere, asi que
 * el comando puede chocar con una sentencia; reenviarlo si no surte efecto.
 */
void gps_send_command(const char *body);

#endif /* GPS_H */
