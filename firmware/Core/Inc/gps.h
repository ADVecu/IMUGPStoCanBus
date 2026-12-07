/**
 * @file    gps.h
 * @brief   GPS Ebyte E108-GN03G-485 por USART2 (RS-485 con U4 o TTL directo).
 *
 * Recepcion sin bloquear: el DMA1 canal 6 copia los bytes de USART2 a un
 * buffer circular, y gps_poll() (llamada desde el bucle principal) los pasa
 * por el parser NMEA. No usa interrupciones.
 *
 * Valores de fabrica del modulo (manual E108-GN03 v1.3): 9600 8N1, 1 Hz,
 * NMEA 0183 v4.1 con GGA, GLL, GSA, GSV, RMC, VTG... El firmware lo pasa a
 * 115200 y 10 Hz al arrancar (ver GPS_AUTOCONFIG).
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

/*
 * Autoconfiguracion al arrancar (GPS_AUTOCONFIG = 1):
 *   1. Escucha a GPS_RUN_BAUD. Si llegan sentencias validas, listo.
 *   2. Si no, escucha a 9600 (fabrica). Cuando el GPS termina una rafaga le
 *      manda: solo GGA, GSA y RMC ($PCAS03), 115200 baudios ($PCAS01),
 *      GPS_RATE_MS ($PCAS02) y guardar ($PCAS00).
 *   3. Confirma a GPS_RUN_BAUD. Hasta 3 intentos; si no, se queda a 9600.
 * Si en marcha se dejan de recibir datos 3 s, vuelve a empezar (el GPS pudo
 * reiniciarse y perder la configuracion). No bloquea salvo ~150 ms al enviar.
 */
#ifndef GPS_AUTOCONFIG
#define GPS_AUTOCONFIG      1
#endif
#define GPS_FACTORY_BAUD    9600U
#define GPS_RUN_BAUD        115200U
#define GPS_PCAS01_CODE     5U      /* 5 = 115200 en $PCAS01 */
#ifndef GPS_RATE_MS
#define GPS_RATE_MS         100U    /* 100 ms = 10 Hz (el maximo del E108) */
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

/** Baudrate actual de la USART2 (para diagnostico). */
uint32_t gps_baud(void);

/** true si el GPS esta configurado y llegaron bytes en los ultimos GPS_LINK_TIMEOUT_MS. */
bool gps_link_ok(void);

/**
 * Sube en 1 con cada RMC recibido, es decir una vez por ciclo de posicion
 * (10 Hz con la autoconfiguracion). Sirve para saber si hay un dato nuevo.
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
