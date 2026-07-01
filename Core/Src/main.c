#include "main.h"
#include <stdio.h>
#include <string.h>

/* -----------------------------------------------------------------------
 * Hardware: STM32F103C8T (Blue Pill)
 * Sniff I2C1 bus: SCL=PB6, SDA=PB7 (same pins as I2C1, but used as GPIO)
 * Both pins connected to target bus via direct probe — do NOT configure
 * as I2C peripheral, only as GPIO inputs with pull-up.
 * EXTI6 + EXTI7 (both edges) → capture (pin, level) events.
 * Main loop decodes captured events into I2C transactions.
 * Timestamps use HAL_GetTick() (ms) — avoids TIM2 16-bit overflow on F103.
 * Output via USB CDC Virtual COM Port.
 *
 * Accuracy note: works reliably at 100 kHz (SMBus). At 400 kHz the
 * EXTI ISR latency (~0.3 µs) may cause occasional missed edges.
 * ----------------------------------------------------------------------- */

USBD_HandleTypeDef hUsbDeviceFS;

/* -----------------------------------------------------------------------
 * Edge event ring buffer (filled by EXTI ISR, drained by main loop)
 * Size must be a power of two.
 * ----------------------------------------------------------------------- */
#define EVT_BUF_SIZE  2048

typedef struct {
    uint8_t pin;     /* 0 = SCL, 1 = SDA */
    uint8_t level;   /* new level after edge */
} i2c_edge_t;

static volatile i2c_edge_t s_evt[EVT_BUF_SIZE];
static volatile uint32_t   s_head = 0;   /* written by ISR */
static volatile uint32_t   s_tail = 0;   /* consumed by main loop */
static volatile uint32_t   s_overflow = 0;

/* Called from EXTI9_5_IRQHandler — keep it minimal */
static inline void edge_enqueue(uint8_t pin, uint8_t level)
{
    uint32_t next = (s_head + 1) & (EVT_BUF_SIZE - 1);
    if (next == s_tail) {
        s_overflow++;
        return;
    }
    s_evt[s_head].pin   = pin;
    s_evt[s_head].level = level;
    s_head = next;
}

void EXTI9_5_IRQHandler(void)
{
    if (EXTI->PR & SNIFF_SCL_PIN) {
        edge_enqueue(0, (GPIOB->IDR >> 6) & 1u);
        EXTI->PR = SNIFF_SCL_PIN;
    }
    if (EXTI->PR & SNIFF_SDA_PIN) {
        edge_enqueue(1, (GPIOB->IDR >> 7) & 1u);
        EXTI->PR = SNIFF_SDA_PIN;
    }
}

/* -----------------------------------------------------------------------
 * I2C decoder state machine
 * ----------------------------------------------------------------------- */
#define MAX_DATA_BYTES  64

typedef struct {
    uint8_t  scl;           /* last known SCL level */
    uint8_t  sda;           /* last known SDA level */
    int      in_trans;      /* 1 = inside START..STOP */
    uint8_t  cur_byte;      /* byte being assembled */
    int      bit_cnt;       /* bits received so far (0..8, 8 = ACK slot) */
    int      byte_idx;      /* 0 = address byte, 1+ = data bytes */
    uint8_t  addr;          /* 7-bit address */
    uint8_t  is_read;       /* direction bit */
    uint8_t  data[MAX_DATA_BYTES];
    uint8_t  ack[MAX_DATA_BYTES]; /* 0=ACK, 1=NACK */
    int      data_len;
    uint32_t start_ts;
} i2c_dec_t;

static i2c_dec_t s_dec;

static void dec_reset(i2c_dec_t *d)
{
    d->in_trans = 0;
    d->bit_cnt  = 0;
    d->byte_idx = 0;
    d->data_len = 0;
    d->cur_byte = 0;
}

/* Print completed transaction */
static void dec_print_transaction(i2c_dec_t *d)
{
    printf("[%7lu.%03lu] S 0x%02X %s [%s]",
           d->start_ts / 1000u,
           d->start_ts % 1000u,
           d->addr,
           d->is_read ? "R" : "W",
           d->ack[0] ? "N" : "A");

    for (int i = 0; i < d->data_len; i++) {
        printf(" %02X [%s]", d->data[i], d->ack[i + 1] ? "N" : "A");
    }
    printf(" P\n");
}

static void dec_process_edge(i2c_dec_t *d, const i2c_edge_t *e)
{
    uint8_t old_scl = d->scl;
    uint8_t old_sda = d->sda;

    if (e->pin == 1) {
        /* SDA changed */
        d->sda = e->level;

        if (d->scl) {
            /* SCL is high — check for START or STOP condition */
            if (!d->sda && old_sda) {
                /* SDA falling while SCL high → START (or Repeated START) */
                if (d->in_trans) {
                    /* Repeated start: print current transaction first */
                    dec_print_transaction(d);
                }
                d->in_trans  = 1;
                d->bit_cnt   = 0;
                d->byte_idx  = 0;
                d->data_len  = 0;
                d->cur_byte  = 0;
                d->start_ts  = HAL_GetTick();
            } else if (d->sda && !old_sda) {
                /* SDA rising while SCL high → STOP condition */
                if (d->in_trans) {
                    dec_print_transaction(d);
                    dec_reset(d);
                }
            }
        }
    } else {
        /* SCL changed */
        d->scl = e->level;

        if (d->scl && !old_scl && d->in_trans) {
            /* SCL rising edge — sample SDA for current bit */
            if (d->bit_cnt < 8) {
                d->cur_byte = (d->cur_byte << 1) | d->sda;
                d->bit_cnt++;
            } else {
                /* Bit 9: ACK/NACK */
                uint8_t nack = d->sda;

                if (d->byte_idx == 0) {
                    /* Address byte */
                    d->addr    = d->cur_byte >> 1;
                    d->is_read = d->cur_byte & 1u;
                    if (d->data_len < MAX_DATA_BYTES)
                        d->ack[d->data_len] = nack;
                } else {
                    /* Data byte */
                    int di = d->data_len;
                    if (di < MAX_DATA_BYTES) {
                        d->data[di]  = d->cur_byte;
                        d->ack[di + 1] = nack;
                        d->data_len++;
                    }
                }
                d->byte_idx++;
                d->cur_byte = 0;
                d->bit_cnt  = 0;
            }
        }
    }
}

/* -----------------------------------------------------------------------
 * Peripheral initialisation
 * ----------------------------------------------------------------------- */

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef pclk = {0};

    /* HSE 8 MHz → PLL ×9 = 72 MHz, USB = 72/1.5 = 48 MHz */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL     = RCC_PLL_MUL9;
    HAL_RCC_OscConfig(&osc);

    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                         RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;   /* APB1 = 36 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;   /* APB2 = 72 MHz */
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2);

    pclk.PeriphClockSelection = RCC_PERIPHCLK_USB;
    pclk.UsbClockSelection    = RCC_USBCLKSOURCE_PLL_DIV1_5;
    HAL_RCCEx_PeriphCLKConfig(&pclk);
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* LED (PC13, active-low) */
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
    g.Pin   = LED_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &g);

    /* SCL (PB6) and SDA (PB7) as GPIO input with pull-up, both-edge EXTI */
    g.Pin   = SNIFF_SCL_PIN | SNIFF_SDA_PIN;
    g.Mode  = GPIO_MODE_IT_RISING_FALLING;
    g.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(SNIFF_PORT, &g);

    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

/* -----------------------------------------------------------------------
 * main
 * ----------------------------------------------------------------------- */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();

    /* USB: briefly pull PA12 (DP) low to force host re-enumeration */
    {
        GPIO_InitTypeDef g = {0};
        g.Pin   = GPIO_PIN_12;
        g.Mode  = GPIO_MODE_OUTPUT_PP;
        g.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOA, &g);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
        HAL_Delay(50);
        HAL_GPIO_DeInit(GPIOA, GPIO_PIN_12);
    }

    USBD_Init(&hUsbDeviceFS, &VCP_Desc, DEVICE_FS);
    USBD_RegisterClass(&hUsbDeviceFS, USBD_CDC_CLASS);
    USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_Interface_fops_FS);
    USBD_Start(&hUsbDeviceFS);

    /* Allow USB to enumerate before printing anything */
    HAL_Delay(500);

    printf("I2C sniffer ready. SCL=PB6, SDA=PB7\n");

    memset(&s_dec, 0, sizeof(s_dec));
    s_dec.scl = 1;
    s_dec.sda = 1;

    uint32_t last_overflow_report = 0;
    uint32_t last_event_ms = HAL_GetTick();
    uint32_t session = 0;
    uint8_t  bus_idle = 1;  /* start idle so first activity always prints a header */

    while (1) {
        /* Drain edge event queue; flush USB every 32 events */
        uint32_t batch = 0;
        uint8_t  got_event = 0;
        while (s_tail != s_head) {
            i2c_edge_t e;
            __disable_irq();
            e.pin   = s_evt[s_tail].pin;
            e.level = s_evt[s_tail].level;
            s_tail = (s_tail + 1) & (EVT_BUF_SIZE - 1);
            __enable_irq();

            last_event_ms = HAL_GetTick();
            got_event = 1;
            dec_process_edge(&s_dec, &e);

            if (++batch >= 32) { cdc_flush(); batch = 0; }
        }

        /* New session: bus became active after being idle.
         * TX was drained during the idle gap so this header always gets through. */
        if (got_event && bus_idle) {
            bus_idle = 0;
            session++;
            printf("\n=== session %lu (T+%lu ms) ===\n", session, HAL_GetTick());
        }

        /* Bus-idle: no events for 1.5 s — target powered off.
         * Give TX 300 ms to drain gracefully, then force-discard whatever
         * remains so the next session's output is never blocked. */
        if (!bus_idle && (HAL_GetTick() - last_event_ms > 1500)) {
            bus_idle = 1;
            dec_reset(&s_dec);
            s_dec.scl = 1;
            s_dec.sda = 1;
            uint32_t t = HAL_GetTick();
            while (cdc_tx_pending() && (HAL_GetTick() - t < 300))
                cdc_flush();
            cdc_tx_discard();   /* clear anything still stuck */
        }

        /* Report ring-buffer overflows */
        if (s_overflow && (HAL_GetTick() - last_overflow_report > 1000)) {
            uint32_t ov;
            __disable_irq();
            ov = s_overflow;
            s_overflow = 0;
            __enable_irq();
            printf("[warn] %lu edges dropped\n", ov);
            last_overflow_report = HAL_GetTick();
        }

        cdc_flush();

        /* Keep-alive: print state every 5 s so we can see the sniffer is alive */
        static uint32_t last_ka = 0;
        if (HAL_GetTick() - last_ka > 5000) {
            last_ka = HAL_GetTick();
            uint32_t ago = HAL_GetTick() - last_event_ms;
            printf("[ka T=%lu idle=%u last_edge=%lums_ago sess=%lu ovf=%lu]\n",
                   HAL_GetTick(), bus_idle, ago, session, s_overflow);
            cdc_flush();
        }

        static uint32_t last_blink = 0;
        if (HAL_GetTick() - last_blink > 500) {
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
            last_blink = HAL_GetTick();
        }
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        for (volatile int i = 0; i < 200000; i++);
    }
}
