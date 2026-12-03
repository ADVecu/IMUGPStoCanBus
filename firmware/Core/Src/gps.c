/**
 * @file    gps.c
 * @brief   GPS por USART2 con DMA circular. Ver gps.h.
 *
 * Hardware (board.h): PA2 = USART2_TX, PA3 = USART2_RX (AF7),
 * PA1 = DIR de U4 SN65HVD1781 (DE y ~RE juntos): 0 = recibir, 1 = transmitir.
 * R5 es pull-down, asi que con el MCU en reset U4 queda recibiendo.
 * Con los jumpers JP2/JP3 en TTL directo, DIR no afecta a nada.
 *
 * USART2_RX esta fijo en DMA1 canal 6 en el STM32F303.
 * Se programa por registros (sin HAL_UART) para que no haga falta ninguna
 * interrupcion: el DMA corre en modo circular para siempre y gps_poll() lee
 * hasta donde va el DMA. Se desactiva la deteccion de overrun (OVRDIS) para
 * que un byte perdido no detenga la recepcion; el checksum NMEA descarta la
 * sentencia afectada.
 */
#include "gps.h"
#include "board.h"
#include "main.h"

#include <stdio.h>
#include <string.h>

/* 1024 bytes = ~1 s de datos a 9600 baudios: gps_poll() puede atrasarse
 * hasta ~1 s (por ejemplo durante un HAL_Delay) sin perder bytes. */
#define RX_BUF_SIZE     1024U

#define GPS_DMA_CH      DMA1_Channel6

static uint8_t rx_buf[RX_BUF_SIZE];
static uint32_t rx_tail;
static uint32_t last_rx_tick;
static bool rx_seen;

/* Global (no static) para verlo en Live Watch: gps_nmea.data, gps_nmea.stats */
gps_nmea_t gps_nmea;

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* DIR en bajo antes de configurarlo como salida: U4 recibiendo. */
    HAL_GPIO_WritePin(RS485_DIR_PORT, RS485_DIR_PIN, GPIO_PIN_RESET);
    g.Pin   = RS485_DIR_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(RS485_DIR_PORT, &g);

    g.Pin       = GPS_TX_PIN | GPS_RX_PIN;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;      /* RX ya tiene R4; TX en reposo alto */
    g.Speed     = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPS_TX_PORT, &g);
}

void gps_init(void)
{
    gps_nmea_init(&gps_nmea);
    rx_tail = 0;
    rx_seen = false;

    gpio_init();

    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_USART2_FORCE_RESET();
    __HAL_RCC_USART2_RELEASE_RESET();

    /* USART2: 8N1, oversampling x16, reloj = PCLK1 (36 MHz, o 32 con HSI). */
    USART_TypeDef *u = GPS_UART;
    u->CR1 = 0;
    u->CR2 = 0;
    u->CR3 = USART_CR3_OVRDIS | USART_CR3_DMAR;
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    u->BRR = (pclk + GPS_BAUD / 2U) / GPS_BAUD;

    /* DMA1 canal 6: periferico (RDR) -> memoria, bytes, circular. */
    GPS_DMA_CH->CCR   = 0;
    GPS_DMA_CH->CPAR  = (uint32_t)&u->RDR;
    GPS_DMA_CH->CMAR  = (uint32_t)rx_buf;
    GPS_DMA_CH->CNDTR = RX_BUF_SIZE;
    GPS_DMA_CH->CCR   = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PL_0;
    GPS_DMA_CH->CCR  |= DMA_CCR_EN;

    u->ICR = 0xFFFFFFFFU;
    u->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    last_rx_tick = HAL_GetTick();
}

void gps_poll(void)
{
    uint32_t head = RX_BUF_SIZE - GPS_DMA_CH->CNDTR;
    if (head >= RX_BUF_SIZE) {
        head = 0;   /* CNDTR recargado justo en el limite */
    }

    if (head != rx_tail) {
        last_rx_tick = HAL_GetTick();
        rx_seen = true;
    }
    while (rx_tail != head) {
        (void)gps_nmea_feed(&gps_nmea, (char)rx_buf[rx_tail]);
        rx_tail = (rx_tail + 1U) % RX_BUF_SIZE;
    }

    /* Ruido / error de trama: limpiar banderas (no detienen el DMA). */
    GPS_UART->ICR = USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF | USART_ICR_ORECF;
}

bool gps_link_ok(void)
{
    return rx_seen && (HAL_GetTick() - last_rx_tick) < GPS_LINK_TIMEOUT_MS;
}

bool gps_get_data(gps_data_t *out)
{
    *out = gps_nmea.data;
    return out->valid && gps_link_ok();
}

uint32_t gps_update_count(void)
{
    /* El E108 manda RMC al final de cada ciclo (despues de GGA y GSA), asi que
     * contar RMC da un numero por posicion, con todos los campos ya al dia. */
    return gps_nmea.stats.rmc;
}

const gps_nmea_stats_t *gps_get_stats(void)
{
    return &gps_nmea.stats;
}

void gps_send_command(const char *body)
{
    char msg[GPS_NMEA_MAX_LEN + 8];
    int n = snprintf(msg, sizeof(msg), "$%s*%02X\r\n", body,
                     (unsigned)gps_nmea_checksum(body));
    if (n <= 0 || (size_t)n >= sizeof(msg)) {
        return;
    }

    USART_TypeDef *u = GPS_UART;
    HAL_GPIO_WritePin(RS485_DIR_PORT, RS485_DIR_PIN, GPIO_PIN_SET);
    for (int i = 0; i < n; i++) {
        while ((u->ISR & USART_ISR_TXE) == 0U) { }
        u->TDR = (uint8_t)msg[i];
    }
    /* Esperar a que salga el ultimo bit antes de soltar el bus. */
    while ((u->ISR & USART_ISR_TC) == 0U) { }
    HAL_GPIO_WritePin(RS485_DIR_PORT, RS485_DIR_PIN, GPIO_PIN_RESET);
}
