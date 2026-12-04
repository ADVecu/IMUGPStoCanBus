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
#include "swo.h"

#include <stdio.h>
#include <string.h>

/* 2048 bytes = ~0.5 s de datos a 115200 / 10 Hz (o ~2 s a 9600): gps_poll()
 * puede atrasarse eso sin perder bytes. */
#define RX_BUF_SIZE     2048U

#define GPS_DMA_CH      DMA1_Channel6

/* Autoconfiguracion (ver gps.h) */
#define PROBE_MS        1200U   /* tiempo para ver sentencias a un baudrate */
#define PROBE_GOOD      3U      /* sentencias validas para darlo por bueno */
#define QUIET_MS        20U     /* silencio en la linea antes de transmitir */
#define LOST_MS         3000U   /* sin datos en RUN -> volver a detectar */
#define MAX_ATTEMPTS    3U

typedef enum {
    ST_PROBE_FAST,      /* escuchando a GPS_RUN_BAUD */
    ST_PROBE_SLOW,      /* escuchando a GPS_FACTORY_BAUD, para configurar */
    ST_VERIFY,          /* configurado: confirmar a GPS_RUN_BAUD */
    ST_RUN,
} gps_state_t;

static uint8_t rx_buf[RX_BUF_SIZE];
static uint32_t rx_tail;
static uint32_t last_rx_tick;
static bool rx_seen;

static gps_state_t state;
static uint32_t state_tick;
static uint32_t state_sentences;
static uint32_t baud;
static uint8_t attempts;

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

static void set_baud(uint32_t b)
{
    USART_TypeDef *u = GPS_UART;
    while ((u->ISR & USART_ISR_TC) == 0U) { }   /* no cortar una transmision */
    u->CR1 &= ~USART_CR1_UE;
    u->BRR = (HAL_RCC_GetPCLK1Freq() + b / 2U) / b;
    u->ICR = 0xFFFFFFFFU;
    u->CR1 |= USART_CR1_UE;
    baud = b;
}

static void enter(gps_state_t st)
{
    state = st;
    state_tick = HAL_GetTick();
    state_sentences = gps_nmea.stats.sentences;
}

void gps_init(void)
{
    gps_nmea_init(&gps_nmea);
    rx_tail = 0;
    rx_seen = false;
    attempts = 0;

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

    /* DMA1 canal 6: periferico (RDR) -> memoria, bytes, circular. */
    GPS_DMA_CH->CCR   = 0;
    GPS_DMA_CH->CPAR  = (uint32_t)&u->RDR;
    GPS_DMA_CH->CMAR  = (uint32_t)rx_buf;
    GPS_DMA_CH->CNDTR = RX_BUF_SIZE;
    GPS_DMA_CH->CCR   = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PL_0;
    GPS_DMA_CH->CCR  |= DMA_CCR_EN;

    u->BRR = (HAL_RCC_GetPCLK1Freq() + GPS_RUN_BAUD / 2U) / GPS_RUN_BAUD;
    baud = GPS_RUN_BAUD;
    u->ICR = 0xFFFFFFFFU;
    u->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    last_rx_tick = HAL_GetTick();
#if GPS_AUTOCONFIG
    enter(ST_PROBE_FAST);
#else
    enter(ST_RUN);
#endif
}

/** Manda la configuracion a 9600 y pasa el modulo (y la USART) a 115200. */
static void send_config(void)
{
    char cmd[24];

    /* Solo GGA (cada fix), GSA (cada 5 fixes) y RMC (cada fix). */
    gps_send_command("PCAS03,1,0,5,0,1,0,0,0,0,0,,,0,0,,,,0");
    (void)snprintf(cmd, sizeof(cmd), "PCAS01,%u", (unsigned)GPS_PCAS01_CODE);
    gps_send_command(cmd);
    set_baud(GPS_RUN_BAUD);
    HAL_Delay(50);              /* el modulo cambia de baudrate */
    (void)snprintf(cmd, sizeof(cmd), "PCAS02,%u", (unsigned)GPS_RATE_MS);
    gps_send_command(cmd);
    HAL_Delay(20);
    gps_send_command(cmd);      /* por si choco con una sentencia */
    gps_send_command("PCAS00"); /* guardar en flash (si el modulo lo soporta) */
}

static void autoconfig_step(uint32_t now)
{
    uint32_t good = gps_nmea.stats.sentences - state_sentences;
    uint32_t elapsed = now - state_tick;

    switch (state) {
    case ST_PROBE_FAST:
        if (good >= PROBE_GOOD) {
            swo_printf("GPS: recibiendo a %lu baudios\r\n", (unsigned long)baud);
            enter(ST_RUN);
        } else if (elapsed >= PROBE_MS) {
            set_baud(GPS_FACTORY_BAUD);
            enter(ST_PROBE_SLOW);
        }
        break;

    case ST_PROBE_SLOW:
        /* Esperar a ver una sentencia y luego un silencio (fin de la rafaga)
         * para no transmitir encima del GPS en el bus RS-485. */
        if (good >= 1U && (now - last_rx_tick) >= QUIET_MS) {
            swo_printf("GPS: configurando a %lu baudios y %u ms\r\n",
                       (unsigned long)GPS_RUN_BAUD, (unsigned)GPS_RATE_MS);
            send_config();
            enter(ST_VERIFY);
        } else if (elapsed >= 2U * PROBE_MS) {
            /* Tampoco a 9600: GPS desconectado o en otro baudrate. */
            set_baud(GPS_RUN_BAUD);
            enter(ST_PROBE_FAST);
        }
        break;

    case ST_VERIFY:
        if (good >= PROBE_GOOD) {
            swo_puts("GPS: configuracion OK\r\n");
            enter(ST_RUN);
        } else if (elapsed >= PROBE_MS) {
            if (++attempts >= MAX_ATTEMPTS) {
                /* No acepta la configuracion: quedarse a 9600 de fabrica. */
                swo_puts("GPS: no acepto la configuracion, sigo a 9600\r\n");
                set_baud(GPS_FACTORY_BAUD);
                enter(ST_RUN);
            } else {
                enter(ST_PROBE_FAST);
            }
        }
        break;

    case ST_RUN:
        /* Si el GPS se reinicio (y perdio la configuracion), volver a detectar. */
        if (attempts < MAX_ATTEMPTS && (now - last_rx_tick) >= LOST_MS) {
            set_baud(GPS_RUN_BAUD);
            enter(ST_PROBE_FAST);
        }
        break;
    }
}

void gps_poll(void)
{
    uint32_t head = RX_BUF_SIZE - GPS_DMA_CH->CNDTR;
    if (head >= RX_BUF_SIZE) {
        head = 0;   /* CNDTR recargado justo en el limite */
    }

    uint32_t now = HAL_GetTick();
    if (head != rx_tail) {
        last_rx_tick = now;
        rx_seen = true;
    }
    while (rx_tail != head) {
        (void)gps_nmea_feed(&gps_nmea, (char)rx_buf[rx_tail]);
        rx_tail = (rx_tail + 1U) % RX_BUF_SIZE;
    }

    /* Ruido / error de trama: limpiar banderas (no detienen el DMA). */
    GPS_UART->ICR = USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF | USART_ICR_ORECF;

#if GPS_AUTOCONFIG
    autoconfig_step(now);
#endif
}

uint32_t gps_baud(void)
{
    return baud;
}

bool gps_link_ok(void)
{
    return rx_seen && state == ST_RUN &&
           (HAL_GetTick() - last_rx_tick) < GPS_LINK_TIMEOUT_MS;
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
