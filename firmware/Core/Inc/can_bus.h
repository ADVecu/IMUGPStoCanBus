/**
 * @file    can_bus.h
 * @brief   bxCAN del STM32F303K8 (PA11 RX / PA12 TX) con el transceptor U5 TJA1051T/3.
 *
 * Recepcion por polling del FIFO0 (can_bus_receive), solo de los IDs que se
 * pidan con can_bus_set_rx_ids(); por defecto no se recibe nada.
 *
 * Transmision sin interrupciones: cada trama va a un mailbox libre del
 * bxCAN (hay 3). Si los 3 estan ocupados se espera hasta 2 ms a que salga uno;
 * si sigue sin haber (bus desconectado o sin nadie que haga ACK) la trama se
 * descarta y se cuenta en can_bus_stats.tx_dropped, asi el lazo principal
 * nunca se queda trabado.
 *
 * El transceptor no tiene pin de standby controlado por el MCU (S esta a GND,
 * siempre en modo normal) y la terminacion R9 de 120 ohm esta fija en la placa.
 */
#ifndef CAN_BUS_H
#define CAN_BUS_H

#include <stdbool.h>
#include <stdint.h>

/* Velocidad del bus en bit/s. Cambiar aqui (125000, 250000, 500000, 1000000).
 * Los tiempos de bit se calculan solos a partir del reloj APB1 real. */
#ifndef CAN_BITRATE
#define CAN_BITRATE             500000U
#endif

typedef struct {
    uint32_t tx_ok;         /* tramas puestas en un mailbox */
    uint32_t tx_dropped;    /* descartadas porque no habia mailbox libre */
    uint32_t rx_ok;         /* tramas recibidas (de los IDs filtrados) */
    uint8_t  tec;           /* contador de errores de transmision (0..255) */
    uint8_t  rec;           /* contador de errores de recepcion */
    bool     error_passive; /* TEC o REC > 127 */
    bool     bus_off;       /* TEC > 255: el bxCAN se recupera solo (ABOM) */
    uint32_t prescaler;     /* tiempos de bit elegidos, para diagnostico */
    uint8_t  tq_per_bit;
    uint8_t  sample_point_pct;
} can_bus_stats_t;

extern volatile can_bus_stats_t can_bus_stats;

/** Configura PA11/PA12 y el bxCAN y lo arranca. false si no se pudo. */
bool can_bus_init(void);

/** Envia una trama de ID estandar (11 bits). false si se descarto. */
bool can_bus_send(uint16_t std_id, const uint8_t *data, uint8_t len);

/**
 * Acepta solo estos IDs estandar en el FIFO0 (hasta 4). Llamar despues de
 * can_bus_init(). n = 0 no acepta nada.
 */
bool can_bus_set_rx_ids(const uint16_t *ids, uint8_t n);

/** Saca una trama del FIFO0. false si no hay ninguna. No bloquea. */
bool can_bus_receive(uint16_t *std_id, uint8_t *data, uint8_t *len);

/** Actualiza TEC/REC/estado en can_bus_stats. */
void can_bus_update_stats(void);

#endif /* CAN_BUS_H */
