/**
 * @file    can_bus.c
 * @brief   bxCAN en PA11/PA12, solo transmision por mailboxes (ver can_bus.h).
 */
#include "can_bus.h"
#include "board.h"
#include "main.h"

#include <stddef.h>

static CAN_HandleTypeDef hcan;
static bool can_ready;

volatile can_bus_stats_t can_bus_stats;

/**
 * Busca prescaler y cuantos de tiempo (tq) para CAN_BITRATE con el reloj APB1
 * dado. Prefiere bits de 16 a 25 tq con el punto de muestreo cerca de 87.5 %
 * (lo recomendado por CiA para 500 kbit/s y menos).
 *   72 MHz -> APB1 36 MHz, 500 kbit/s: prescaler 4, 18 tq, BS1 15, BS2 2 (88.9 %)
 *   Reloj de respaldo HSI (APB1 32 MHz): prescaler 4, 16 tq, BS1 13, BS2 2 (87.5 %)
 */
static bool can_timing(uint32_t pclk, uint32_t bitrate,
                       uint32_t *presc, uint32_t *bs1, uint32_t *bs2)
{
    for (uint32_t p = 1; p <= 1024U; p++) {
        uint32_t div = bitrate * p;
        if (pclk % div != 0U) {
            continue;
        }
        uint32_t tq = pclk / div;
        if (tq < 8U || tq > 25U) {
            continue;
        }
        uint32_t b2 = (tq + 4U) / 8U;          /* ~12.5 % del bit */
        if (b2 < 1U) {
            b2 = 1U;
        }
        uint32_t b1 = tq - 1U - b2;
        if (b1 < 1U || b1 > 16U || b2 > 8U) {
            continue;
        }
        *presc = p;
        *bs1 = b1;
        *bs2 = b2;
        return true;
    }
    return false;
}

bool can_bus_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t presc, bs1, bs2;

    can_ready = false;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE();

    gpio.Pin       = CAN_RX_PIN | CAN_TX_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF9_CAN;
    HAL_GPIO_Init(CAN_RX_PORT, &gpio);

    if (!can_timing(HAL_RCC_GetPCLK1Freq(), CAN_BITRATE, &presc, &bs1, &bs2)) {
        return false;
    }

    hcan.Instance                  = CAN;
    hcan.Init.Prescaler            = presc;
    hcan.Init.Mode                 = CAN_MODE_NORMAL;
    hcan.Init.SyncJumpWidth        = CAN_SJW_1TQ;
    hcan.Init.TimeSeg1             = (bs1 - 1U) << CAN_BTR_TS1_Pos;
    hcan.Init.TimeSeg2             = (bs2 - 1U) << CAN_BTR_TS2_Pos;
    hcan.Init.TimeTriggeredMode    = DISABLE;
    hcan.Init.AutoBusOff           = ENABLE;   /* se recupera solo del bus-off */
    hcan.Init.AutoWakeUp           = DISABLE;
    hcan.Init.AutoRetransmission   = ENABLE;
    hcan.Init.ReceiveFifoLocked    = DISABLE;
    hcan.Init.TransmitFifoPriority = ENABLE;   /* salen en el orden en que se ponen */

    if (HAL_CAN_Init(&hcan) != HAL_OK) {
        return false;
    }

    /* El bxCAN necesita un filtro configurado; arranca sin aceptar nada
     * (lista con el ID 0 de tipo RTR, que nadie manda). can_bus_set_rx_ids()
     * lo cambia. */
    if (!can_bus_set_rx_ids(NULL, 0)) {
        return false;
    }

    /* HAL_CAN_Start espera a que el bus este libre (11 bits recesivos). Con el
     * bus mal cableado podria tardar; HAL tiene un timeout de 10 ms. */
    if (HAL_CAN_Start(&hcan) != HAL_OK) {
        return false;
    }

    can_bus_stats.prescaler = presc;
    can_bus_stats.tq_per_bit = (uint8_t)(1U + bs1 + bs2);
    can_bus_stats.sample_point_pct = (uint8_t)((100U * (1U + bs1)) / (1U + bs1 + bs2));
    can_ready = true;
    return true;
}

/* Espera maxima por un mailbox libre (HAL_GetTick tiene 1 ms de resolucion,
 * asi que espera entre 1 y 2 ms). */
#define CAN_TX_WAIT_MS  2U

bool can_bus_send(uint16_t std_id, const uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef h = {0};
    uint32_t mailbox;

    if (!can_ready || len > 8U) {
        return false;
    }
    /* Solo hay 3 mailboxes y el GPS manda 4 tramas seguidas: esperar un poco
     * a que se libere uno (una trama de 8 bytes tarda ~0.25 ms a 500 kbit/s).
     * Si nadie hace ACK, al pasar CAN_TX_WAIT_MS se descarta como antes. */
    uint32_t start = HAL_GetTick();
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) {
        if (HAL_GetTick() - start >= CAN_TX_WAIT_MS) {
            can_bus_stats.tx_dropped++;
            return false;
        }
    }

    h.StdId = std_id & 0x7FFU;
    h.IDE   = CAN_ID_STD;
    h.RTR   = CAN_RTR_DATA;
    h.DLC   = len;
    h.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(&hcan, &h, data, &mailbox) != HAL_OK) {
        can_bus_stats.tx_dropped++;
        return false;
    }
    can_bus_stats.tx_ok++;
    return true;
}

bool can_bus_set_rx_ids(const uint16_t *ids, uint8_t n)
{
    /* Modo lista de 16 bits: 4 IDs por banco. Formato de cada registro de
     * 16 bits: STDID[10:0] << 5 | RTR << 4 | IDE << 3 | EXTID[17:15]. */
    uint16_t r[4];
    for (uint8_t i = 0; i < 4U; i++) {
        if (i < n) {
            r[i] = (uint16_t)((ids[i] & 0x7FFU) << 5);
        } else {
            r[i] = (uint16_t)(1U << 4);     /* ID 0 RTR: no se usa */
        }
    }
    CAN_FilterTypeDef f = {0};
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDLIST;
    f.FilterScale          = CAN_FILTERSCALE_16BIT;
    f.FilterIdLow          = r[0];
    f.FilterMaskIdLow      = r[1];
    f.FilterIdHigh         = r[2];
    f.FilterMaskIdHigh     = r[3];
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;
    return HAL_CAN_ConfigFilter(&hcan, &f) == HAL_OK;
}

bool can_bus_receive(uint16_t *std_id, uint8_t *data, uint8_t *len)
{
    CAN_RxHeaderTypeDef h;

    if (!can_ready || HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) == 0U) {
        return false;
    }
    if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &h, data) != HAL_OK) {
        return false;
    }
    if (h.IDE != CAN_ID_STD || h.RTR != CAN_RTR_DATA) {
        return false;
    }
    *std_id = (uint16_t)h.StdId;
    *len = (uint8_t)h.DLC;
    can_bus_stats.rx_ok++;
    return true;
}

void can_bus_update_stats(void)
{
    uint32_t esr = CAN->ESR;
    can_bus_stats.tec = (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);
    can_bus_stats.rec = (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos);
    can_bus_stats.error_passive = (esr & CAN_ESR_EPVF) != 0U;
    can_bus_stats.bus_off = (esr & CAN_ESR_BOFF) != 0U;
}
