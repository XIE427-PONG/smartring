/*
 * ============================================================================
 *  野火“指南者” STM32F103VET6 —— DHT11 教室温湿度串口显示（独立程序）
 * ============================================================================
 *  硬件接线（在 JP4 排针上接线）：
 *      JP4 = SPI1 6x2P 排针（原理图第5页）：
 *          1 CS(PA4)  2 CLK(PA5)  3 MISO(PA7) 4 MOSI(PA6)
 *          5 IO1(PE5) 6 IO2(PE6)  7 IO3(PC4)  8 IO4(PC13)
 *          9 IO5(PB0) 10 GND      11 5V        12 3V3
 *      DHT11 模块 OUT(DATA) -> JP4 第 6 脚 IO2 -> MCU PE6
 *          （PE6 也是板上 DHT11/DS18B20 座 U16 的数据脚，已有 R32 4.7K 上拉到 3V3）
 *      DHT11 VCC -> JP4 第 12 脚 3V3（模块要求 5V 时可接第 11 脚 5V）
 *      DHT11 GND -> JP4 第 10 脚 GND
 *      PA9  = USART1_TX -> CH340G RXD（J17 跳帽需插好）
 *      PA10 = USART1_RX <- CH340G TXD
 *
 *  协议依据：《DHT11 温湿度传感器说明书（奥松电子，2022年12月）》
 *      表6 / 表7 / 5.4 节：
 *        起始信号：主机拉低总线 18~30ms（本程序 20ms）后释放（切换为输入上拉）
 *        响应信号：传感器拉低 83us（78~88）后拉高 87us（80~92）
 *        数据位  ：每位先低 54us，随后高 24us(23~27)=0 / 高 71us(68~74)=1
 *                  高位先发，共 40bit：湿度整数、湿度小数、温度整数、
 *                  温度符号+小数（bit7=1 为负温）、校验和（前 4 字节之和低 8 位）
 *        采样间隔：>= 2s；上电后需等待 >= 2s 再首次读取
 *
 *  时钟与计时：
 *      HSE 8MHz -> PLL x9 -> SYSCLK 72MHz（APB1=36MHz，APB2=72MHz）
 *      SysTick 配置为自由运行 1ms 计数器（72MHz / 72000，不开中断），
 *      既用于 2s 周期调度，也用于微秒级脉宽测量（1 tick = 1/72 us）。
 *      全程不使用除法/取模（Cortex-M3 无硬件除法指令，避免 UDIV）。
 *
 *  串口输出（野火多功能调试助手：COM3 / 115200 / 8N1 / ASCII）：
 *      [CLASSROOM] TEMP: 25.0 C   HUMI: 60.0 %RH
 *  读取失败时：
 *      DHT11 ERROR: no valid data on PE6(JP4 IO2)
 * ============================================================================
 */

#include <stddef.h>
#include <stdint.h>

/* ---------------------------- 寄存器结构体 ---------------------------- */

typedef struct
{
    volatile uint32_t CR;          /* 0x00 */
    volatile uint32_t CFGR;        /* 0x04 */
    volatile uint32_t CIR;         /* 0x08 */
    volatile uint32_t APB2RSTR;    /* 0x0C */
    volatile uint32_t APB1RSTR;    /* 0x10 */
    volatile uint32_t AHBENR;      /* 0x14 */
    volatile uint32_t APB2ENR;     /* 0x18 */
    volatile uint32_t APB1ENR;     /* 0x1C */
    volatile uint32_t BDCR;        /* 0x20 */
    volatile uint32_t CSR;         /* 0x24 */
} RCC_TypeDef;

typedef struct
{
    volatile uint32_t ACR;         /* 0x00 */
    volatile uint32_t KEYR;        /* 0x04 */
    volatile uint32_t OPTKEYR;     /* 0x08 */
    volatile uint32_t SR;          /* 0x0C */
    volatile uint32_t CR;          /* 0x10 */
    volatile uint32_t AR;          /* 0x14 */
    volatile uint32_t RESERVED;    /* 0x18 */
    volatile uint32_t OBR;         /* 0x1C */
    volatile uint32_t WRPR;        /* 0x20 */
} FLASH_TypeDef;

typedef struct
{
    volatile uint32_t CRL;         /* 0x00 */
    volatile uint32_t CRH;         /* 0x04 */
    volatile uint32_t IDR;         /* 0x08 */
    volatile uint32_t ODR;         /* 0x0C */
    volatile uint32_t BSRR;        /* 0x10 */
    volatile uint32_t BRR;         /* 0x14 */
    volatile uint32_t LCKR;        /* 0x18 */
} GPIO_TypeDef;

typedef struct
{
    volatile uint32_t SR;          /* 0x00 */
    volatile uint32_t DR;          /* 0x04 */
    volatile uint32_t BRR;         /* 0x08 */
    volatile uint32_t CR1;         /* 0x0C */
    volatile uint32_t CR2;         /* 0x10 */
    volatile uint32_t CR3;         /* 0x14 */
    volatile uint32_t GTPR;        /* 0x18 */
} USART_TypeDef;

typedef struct
{
    volatile uint32_t CTRL;        /* 0x00 */
    volatile uint32_t LOAD;        /* 0x04 */
    volatile uint32_t VAL;         /* 0x08 */
    volatile uint32_t CALIB;       /* 0x0C */
} SysTick_TypeDef;

#define RCC_BASE        ((uint32_t)0x40021000UL)
#define FLASH_BASE      ((uint32_t)0x40022000UL)
#define GPIOA_BASE      ((uint32_t)0x40010800UL)
#define GPIOE_BASE      ((uint32_t)0x40011800UL)
#define USART1_BASE     ((uint32_t)0x40013800UL)
#define SYSTICK_BASE    ((uint32_t)0xE000E010UL)

#define RCC             ((RCC_TypeDef *)RCC_BASE)
#define FLASH           ((FLASH_TypeDef *)FLASH_BASE)
#define GPIOA           ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOE           ((GPIO_TypeDef *)GPIOE_BASE)
#define USART1          ((USART_TypeDef *)USART1_BASE)
#define SYSTICK         ((SysTick_TypeDef *)SYSTICK_BASE)

/* 编译期寄存器偏移检查：偏移写错直接编译失败 */
typedef char rcc_apb2enr_check[(offsetof(RCC_TypeDef, APB2ENR) == 0x18UL) ? 1 : -1];
typedef char gpio_crl_check[(offsetof(GPIO_TypeDef, CRL) == 0x00UL) ? 1 : -1];
typedef char gpio_idr_check[(offsetof(GPIO_TypeDef, IDR) == 0x08UL) ? 1 : -1];
typedef char gpio_bsrr_check[(offsetof(GPIO_TypeDef, BSRR) == 0x10UL) ? 1 : -1];
typedef char gpio_brr_check[(offsetof(GPIO_TypeDef, BRR) == 0x14UL) ? 1 : -1];
typedef char usart_sr_check[(offsetof(USART_TypeDef, SR) == 0x00UL) ? 1 : -1];
typedef char usart_dr_check[(offsetof(USART_TypeDef, DR) == 0x04UL) ? 1 : -1];
typedef char usart_brr_check[(offsetof(USART_TypeDef, BRR) == 0x08UL) ? 1 : -1];
typedef char usart_cr1_check[(offsetof(USART_TypeDef, CR1) == 0x0CUL) ? 1 : -1];
typedef char systick_val_check[(offsetof(SysTick_TypeDef, VAL) == 0x08UL) ? 1 : -1];

/* ---------------------------- 位定义 ---------------------------- */

/* RCC_APB2ENR */
#define GPIOA_EN        ((uint32_t)(1UL << 2))
#define GPIOE_EN        ((uint32_t)(1UL << 6))
#define USART1_EN       ((uint32_t)(1UL << 14))

/* RCC_CR / CFGR */
#define HSE_START       ((uint32_t)(1UL << 16))
#define HSE_READY       ((uint32_t)(1UL << 17))
#define PLL_START       ((uint32_t)(1UL << 24))
#define PLL_READY       ((uint32_t)(1UL << 25))
#define PLLSRC_HSE      ((uint32_t)(1UL << 16))
#define PLLMUL_X9       ((uint32_t)(7UL << 18))
#define APB1_DIV2       ((uint32_t)(4UL << 8))
#define PLL_AS_SYSCLK   ((uint32_t)(2UL << 0))
#define PLL_SYSCLK_RDY  ((uint32_t)(2UL << 2))

/* FLASH_ACR */
#define FLASH_LATENCY_2 ((uint32_t)(2UL << 0))
#define FLASH_PRFTBE    ((uint32_t)(1UL << 4))

/* SysTick：72MHz 自由运行 1ms（不开中断） */
#define SYST_LOAD_1MS   ((uint32_t)71999UL)        /* 72MHz / 72000 = 1kHz */
#define SYST_CTRL_RUN   ((uint32_t)0x5UL)          /* CLKSOURCE | ENABLE */
#define TICKS_PER_MS    ((uint32_t)72000UL)

/* USART1：72MHz / (16 * 115200) = 39.0625 -> BRR = 0x271，8N1 */
#define USART_BRR_115200 ((uint32_t)0x271UL)
#define USART_CR1_UE     ((uint32_t)(1UL << 13))
#define USART_CR1_TE     ((uint32_t)(1UL << 3))
#define USART_CR1_RE     ((uint32_t)(1UL << 2))
#define USART_SR_TXE     ((uint32_t)(1UL << 7))

/* DHT11：OUT 接 JP4 第6脚 IO2 = PE6；GPIOE_CRL[27:24] */
#define DHT_PIN         ((uint32_t)6UL)
#define DHT_CRL_SHIFT   ((uint32_t)24UL)
#define DHT_MASK        ((uint32_t)(1UL << 6))

/* 时序阈值（单位：SysTick 时钟，72MHz 时 1us = 72 tick） */
#define TICKS_20MS      ((uint32_t)1440000UL)      /* 72MHz * 20ms：起始拉低 */
#define TICKS_200US     ((uint32_t)14400UL)        /* 超时判定：200us */
#define DHT_ONE_MIN     ((uint32_t)3600UL)         /* 50us：24~27us=0 / 68~74us=1 的分界 */
#define RES_LOW_MIN     ((uint32_t)3600UL)         /* 响应低 >= 50us（规范 78~88） */
#define RES_LOW_MAX     ((uint32_t)9360UL)         /* 响应低 <= 130us */
#define RES_HIGH_MIN    ((uint32_t)3600UL)         /* 响应高 >= 50us（规范 80~92） */
#define RES_HIGH_MAX    ((uint32_t)9360UL)         /* 响应高 <= 130us */

/* 读取周期（说明书要求最小 2s；上电也需等 2s 再首次读取） */
#define READ_INTERVAL_MS ((uint32_t)2000UL)

/* ---------------------------- 基础计时 ---------------------------- */

static void delay_ticks(uint32_t ticks)
{
    uint32_t prev;
    uint32_t now;
    uint32_t acc;

    if (ticks == 0UL) { return; }

    prev = SYSTICK->VAL;
    acc  = 0UL;
    while (acc < ticks)
    {
        now = SYSTICK->VAL;
        if (prev >= now)
        {
            acc += (prev - now);
        }
        else
        {
            acc += (prev + (SYST_LOAD_1MS + 1UL) - now);
        }
        prev = now;
    }
}

static void delay_ms(uint32_t ms)
{
    while (ms > 0UL)
    {
        delay_ticks(TICKS_PER_MS);
        ms--;
    }
}

/* SysTick 上电即启动：1ms 自由计数，不产生中断 */
static void systick_init(void)
{
    SYSTICK->CTRL = 0UL;
    SYSTICK->LOAD = SYST_LOAD_1MS;
    SYSTICK->VAL  = 0UL;
    SYSTICK->CTRL = SYST_CTRL_RUN;
}

/* ---------------------------- 系统时钟 72MHz ---------------------------- */

void SystemInit(void)
{
    uint32_t timeout;

    FLASH->ACR = (FLASH->ACR & ~((uint32_t)0x7UL)) | FLASH_LATENCY_2 | FLASH_PRFTBE;

    RCC->CR |= HSE_START;
    timeout = 0UL;
    while ((RCC->CR & HSE_READY) == 0UL)
    {
        timeout++;
        if (timeout > 2000000UL) { break; }
    }

    RCC->CFGR &= ~((uint32_t)(0xFUL << 18));
    RCC->CFGR |= PLLSRC_HSE | PLLMUL_X9;        /* HSE 8MHz * 9 = 72MHz */

    RCC->CFGR &= ~((uint32_t)(0x7UL << 8));
    RCC->CFGR |= APB1_DIV2;                     /* APB1 = 36MHz，APB2 = 72MHz */

    RCC->CR |= PLL_START;
    timeout = 0UL;
    while ((RCC->CR & PLL_READY) == 0UL)
    {
        timeout++;
        if (timeout > 2000000UL) { break; }
    }

    RCC->CFGR &= ~((uint32_t)0x3UL);
    RCC->CFGR |= PLL_AS_SYSCLK;
    while ((RCC->CFGR & ((uint32_t)0xCUL)) != PLL_SYSCLK_RDY)
    {
        /* 等待 PLL 成为系统时钟 */
    }
}

/* ---------------------------- USART1 轮询发送 ---------------------------- */

static void usart1_init(void)
{
    RCC->APB2ENR |= GPIOA_EN | USART1_EN;

    /* PA9  = USART1_TX：复用推挽输出 50MHz（0xB），位于 GPIOA_CRH[7:4]
     * PA10 = USART1_RX：输入浮空（0x4），位于 GPIOA_CRH[11:8]（本程序只发不收） */
    GPIOA->CRH &= ~(((uint32_t)0xFUL << 4) | ((uint32_t)0xFUL << 8));
    GPIOA->CRH |=  (((uint32_t)0xBUL << 4) | ((uint32_t)0x4UL << 8));

    USART1->BRR = USART_BRR_115200;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void uart_putc(uint8_t c)
{
    while ((USART1->SR & USART_SR_TXE) == 0UL)
    {
        /* 等待发送数据寄存器空 */
    }
    USART1->DR = (uint32_t)c;
}

static void uart_puts(const char *s)
{
    while (*s != '\0')
    {
        uart_putc((uint8_t)*s);
        s++;
    }
}

/* 输出 0~99 的十进制整数（纯减法实现，不使用除法/取模） */
static void uart_put_u8(uint8_t v)
{
    uint32_t x = (uint32_t)v;
    uint32_t tens = 0UL;

    while (x >= 10UL)
    {
        x -= 10UL;
        tens++;
    }
    if (tens > 0UL)
    {
        uart_putc((uint8_t)('0' + (int)tens));
    }
    uart_putc((uint8_t)('0' + (int)x));
}

/* ---------------------------- DHT11（JP4 IO2 / PE6） ---------------------------- */

/* 总线空闲/释放：输入上拉（CNF=10, MODE=00 -> 0x8；ODR=1 选择上拉） */
static void dht_bus_release(void)
{
    GPIOE->BSRR = DHT_MASK;
    GPIOE->CRL &= ~((uint32_t)0xFUL << DHT_CRL_SHIFT);
    GPIOE->CRL |=  ((uint32_t)0x8UL << DHT_CRL_SHIFT);
}

/* 主机拉低总线：通用推挽输出 50MHz（CNF=00, MODE=11 -> 0x3） */
static void dht_bus_low(void)
{
    GPIOE->BRR = DHT_MASK;                     /* 先清 ODR，避免切换瞬间出高电平毛刺 */
    GPIOE->CRL &= ~((uint32_t)0xFUL << DHT_CRL_SHIFT);
    GPIOE->CRL |=  ((uint32_t)0x3UL << DHT_CRL_SHIFT);
}

/* 等待总线变为指定电平（1=高，0=低）；超时返回 0 */
static int dht_wait_level(uint32_t level, uint32_t timeout_ticks)
{
    uint32_t prev = SYSTICK->VAL;
    uint32_t now;
    uint32_t acc = 0UL;

    while (((GPIOE->IDR & DHT_MASK) != 0UL) != (level != 0UL))
    {
        now = SYSTICK->VAL;
        if (prev >= now)
        {
            acc += (prev - now);
        }
        else
        {
            acc += (prev + (SYST_LOAD_1MS + 1UL) - now);
        }
        prev = now;
        if (acc >= timeout_ticks)
        {
            return 0;
        }
    }
    return 1;
}

/* 测量当前电平持续到翻转的时间（单位 tick）；超时返回 0 */
static int dht_measure_level(uint32_t level, uint32_t timeout_ticks, uint32_t *elapsed)
{
    uint32_t prev = SYSTICK->VAL;
    uint32_t now;
    uint32_t acc = 0UL;

    /* 先确认当前已经处于该电平（若不在则先等它进来） */
    if (dht_wait_level(level, timeout_ticks) == 0)
    {
        return 0;
    }

    prev = SYSTICK->VAL;
    while (((GPIOE->IDR & DHT_MASK) != 0UL) == (level != 0UL))
    {
        now = SYSTICK->VAL;
        if (prev >= now)
        {
            acc += (prev - now);
        }
        else
        {
            acc += (prev + (SYST_LOAD_1MS + 1UL) - now);
        }
        prev = now;
        if (acc >= timeout_ticks)
        {
            return 0;
        }
    }
    *elapsed = acc;
    return 1;
}

/* 读取一次 DHT11：成功返回 1 并填充 5 字节原始数据；失败返回 0 */
static int dht11_read(uint8_t *buf)
{
    uint32_t i;
    uint32_t dur;
    uint8_t  byte;
    uint8_t  idx;
    uint32_t sum;

    /* 1) 起始信号：拉低 20ms（说明书 18~30ms） */
    dht_bus_low();
    delay_ticks(TICKS_20MS);

    /* 2) 释放总线：切回输入上拉，13~30us 后传感器应拉低应答 */
    dht_bus_release();

    /* 3) 响应信号：低 83us -> 高 87us，并做范围校验 */
    if (dht_measure_level(0UL, TICKS_200US, &dur) == 0) { return 0; }
    if ((dur < RES_LOW_MIN) || (dur > RES_LOW_MAX))     { return 0; }

    if (dht_measure_level(1UL, TICKS_200US, &dur) == 0) { return 0; }
    if ((dur < RES_HIGH_MIN) || (dur > RES_HIGH_MAX))   { return 0; }

    /* 4) 40 位数据：每字节高位先出 */
    byte = 0u;
    idx  = 0u;
    for (i = 0UL; i < 40UL; i++)
    {
        /* 位起始低电平（典型 54us）：等待并测完，不参与判别 */
        if (dht_measure_level(0UL, TICKS_200US, &dur) == 0) { return 0; }

        /* 高电平时长决定 0/1：>50us 为 1，否则为 0 */
        if (dht_measure_level(1UL, TICKS_200US, &dur) == 0) { return 0; }
        byte <<= 1;
        if (dur > DHT_ONE_MIN)
        {
            byte |= 1u;
        }
        if ((i & 7UL) == 7UL)
        {
            buf[idx] = byte;
            idx++;
            byte = 0u;
        }
    }

    /* 5) 校验：校验和 = 前 4 字节之和的低 8 位 */
    sum = ((uint32_t)buf[0] + (uint32_t)buf[1] +
           (uint32_t)buf[2] + (uint32_t)buf[3]) & 0xFFUL;
    if (sum != (uint32_t)buf[4])
    {
        return 0;
    }
    return 1;
}

static void dht_print_error(void)
{
    uart_puts("DHT11 ERROR: no valid data on PE6(JP4 IO2)\r\n");
}

/* 读取并打印教室温湿度 */
static void classroom_task(void)
{
    uint8_t d[5];
    uint8_t humi_int;
    uint8_t humi_dec;
    uint8_t temp_int;
    uint8_t temp_dec;

    if (dht11_read(d) == 0)
    {
        dht_print_error();
        return;
    }

    humi_int = d[0];
    humi_dec = d[1];
    temp_int = d[2];
    temp_dec = (uint8_t)(d[3] & 0x7FU);        /* bit7 为符号位，低 7 位为小数 */

    uart_puts("[CLASSROOM] TEMP: ");
    if ((d[3] & 0x80u) != 0u)
    {
        uart_puts("-");                         /* 负温度 */
    }
    uart_put_u8(temp_int);
    uart_puts(".");
    uart_put_u8(temp_dec);
    uart_puts(" C   HUMI: ");
    uart_put_u8(humi_int);
    uart_puts(".");
    uart_put_u8(humi_dec);
    uart_puts(" %RH\r\n");
}

/* ---------------------------- 主函数 ---------------------------- */

int main(void)
{
    RCC->APB2ENR |= GPIOE_EN;

    /* PE6 (JP4 pin6 / IO2) 空闲：输入上拉，保证单总线空闲为高电平 */
    dht_bus_release();

    usart1_init();
    systick_init();

    uart_puts("\r\n");
    uart_puts("================================\r\n");
    uart_puts(" DHT11 CLASSROOM TEMPERATURE\r\n");
    uart_puts(" OUT -> JP4 pin6 IO2 (PE6) | USART1 115200 8N1\r\n");
    uart_puts("================================\r\n");

    /* 说明书 5.4 节：上电后至少等待 2s 再首次读取 */
    delay_ms(2000UL);

    while (1)
    {
        classroom_task();
        delay_ms(READ_INTERVAL_MS);             /* 两次读取间隔 >= 2s */
    }
}
