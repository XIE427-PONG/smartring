/*
 * 野火“指南者”STM32F103VET6 蜂鸣器示例
 *
 * 原理图依据：
 *   BEEP 网络由 PA8 控制，PA8 -> R18(1K) -> Q4 基极；
 *   Q4 为 NPN 三极管，发射极接 GND，集电极接蜂鸣器 BEEP1 一端；
 *   蜂鸣器另一端接 3V3。因此 PA8 输出高电平时蜂鸣器通电发声，
 *   输出低电平时蜂鸣器断电停止。
 *
 * 板载蜂鸣器为有源蜂鸣器，给直流电平即可发声，无需 PWM。
 *
 * 时钟：外部 8MHz 晶振（HSE）经 PLL 倍频到 72MHz。
 * 默认固件：SOS 求救信号（三短三长三短）。
 * 编译时加 -DBEEP_PATTERN_THREE 可生成三声短提示（滴滴滴）固件。
 */

#include <stdint.h>
#include <stddef.h>

/* 编译模式：默认 SOS 求救信号；定义 BEEP_PATTERN_THREE 时为 3 声短提示 */
#ifdef BEEP_PATTERN_THREE
#define PATTERN_IS_SOS 0
#else
#define PATTERN_IS_SOS 1
#endif

/* ---------------- 寄存器类型定义（不依赖 CMSIS/标准库） ---------------- */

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
    volatile uint32_t CRL;
    volatile uint32_t CRH;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t BRR;
    volatile uint32_t LCKR;
} GPIO_TypeDef;

typedef struct
{
    volatile uint32_t ACR;
    volatile uint32_t KEY0;
    volatile uint32_t KEY1;
    volatile uint32_t SR;
} FLASH_TypeDef;

typedef struct
{
    volatile uint32_t CTRL;
    volatile uint32_t LOAD;
    volatile uint32_t VAL;
    volatile uint32_t CALIB;
} SysTick_TypeDef;

#define RCC_BASE        ((uint32_t)0x40021000UL)
#define GPIOA_BASE      ((uint32_t)0x40010800UL)
#define FLASH_BASE      ((uint32_t)0x40022000UL)
#define SYSTICK_BASE    ((uint32_t)0xE000E010UL)

#define RCC             ((RCC_TypeDef *)RCC_BASE)
#define GPIOA           ((GPIO_TypeDef *)GPIOA_BASE)
#define FLASH           ((FLASH_TypeDef *)FLASH_BASE)
#define SYSTICK         ((SysTick_TypeDef *)SYSTICK_BASE)

/* 编译期寄存器偏移检查，避免 RCC/GPIO 结构体排错导致 GPIO 无输出 */
typedef char rcc_apb2enr_offset_check[(offsetof(RCC_TypeDef, APB2ENR) == 0x18UL) ? 1 : -1];
typedef char rcc_apb1enr_offset_check[(offsetof(RCC_TypeDef, APB1ENR) == 0x1CUL) ? 1 : -1];
typedef char gpioa_crh_offset_check[(offsetof(GPIO_TypeDef, CRH) == 0x04UL) ? 1 : -1];
typedef char flash_acr_offset_check[(offsetof(FLASH_TypeDef, ACR) == 0x00UL) ? 1 : -1];
typedef char systick_load_offset_check[(offsetof(SysTick_TypeDef, LOAD) == 0x04UL) ? 1 : -1];

#define GPIOA_EN        ((uint32_t)(1UL << 2))   /* RCC_APB2ENR.IOPAEN */
#define BEEP_PIN        ((uint32_t)(1UL << 8))   /* PA8 */
#define HSE_START       ((uint32_t)(1UL << 16))  /* RCC_CR.HSEON */
#define HSE_READY       ((uint32_t)(1UL << 17))  /* RCC_CR.HSERDY */
#define PLL_START       ((uint32_t)(1UL << 24))  /* RCC_CR.PLLON */
#define PLL_READY       ((uint32_t)(1UL << 25))  /* RCC_CR.PLLRDY */
#define PLLSRC_HSE      ((uint32_t)(1UL << 16))  /* RCC_CFGR.PLLSRC */
#define PLLMUL_X9       ((uint32_t)(7UL << 18))  /* RCC_CFGR.PLLMUL = x9 */
#define PLL_AS_SYSCLK   ((uint32_t)(2UL << 0))   /* RCC_CFGR.SW = PLL */
#define PLL_SYSCLK_RDY  ((uint32_t)(2UL << 2))   /* RCC_CFGR.SWS = PLL */
#define APB1_DIV2       ((uint32_t)(4UL << 8))   /* RCC_CFGR.PPRE1 = /2 */

#define FLASH_LATENCY_2 ((uint32_t)(2UL << 0))   /* 72MHz 需要 2 个等待周期 */
#define FLASH_PRFTBE    ((uint32_t)(1UL << 4))   /* 使能指令预取 */

#define SYSTICK_ENABLE  ((uint32_t)(1UL << 0))
#define SYSTICK_CLKSRC  ((uint32_t)(1UL << 2))   /* 使用 HCLK = 72MHz */
#define SYSTICK_COUNTFLAG ((uint32_t)(1UL << 16))
#define SYSTICK_RELOAD  ((uint32_t)(72000UL - 1UL)) /* 1ms = 72000 个时钟 */

/* SOS 与三声短提示的节奏，单位 ms */
#define BEEP_SHORT_MS   ((uint32_t)120)
#define BEEP_LONG_MS    ((uint32_t)360)
#define GAP_SHORT_MS    ((uint32_t)120)
#define GAP_LETTER_MS   ((uint32_t)360)
#define GAP_REPEAT_MS   ((uint32_t)1200)
#define TRIPLE_ON_MS    ((uint32_t)100)
#define TRIPLE_OFF_MS   ((uint32_t)120)
#define TRIPLE_PAUSE_MS ((uint32_t)1000)

/* ---------------- 内部函数 ---------------- */

static void delay_ms(uint32_t ms)
{
    while (ms > 0UL)
    {
        SYSTICK->VAL = 0UL;                 /* 清零并触发重新装载 */
        while ((SYSTICK->CTRL & SYSTICK_COUNTFLAG) == 0UL)
        {
            /* 等待本次 1ms 计时结束 */
        }
        ms--;
    }
}

static void beep_on(void)
{
    GPIOA->BSRR = BEEP_PIN;                 /* PA8 = 1，Q4 导通，蜂鸣器响 */
}

static void beep_off(void)
{
    GPIOA->BRR = BEEP_PIN;                  /* PA8 = 0，Q4 截止，蜂鸣器停 */
}

static void beep_once(uint32_t on_ms)
{
    beep_on();
    delay_ms(on_ms);
    beep_off();
}

#if !PATTERN_IS_SOS
static void beep_three_short(void)
{
    uint32_t i;
    for (i = 0UL; i < 3UL; i++)
    {
        beep_once(TRIPLE_ON_MS);
        delay_ms(TRIPLE_OFF_MS);
    }
    delay_ms(TRIPLE_PAUSE_MS);
}
#endif

#if PATTERN_IS_SOS
static void beep_sos(void)
{
    uint32_t i;

    /* 三短：... */
    for (i = 0UL; i < 3UL; i++)
    {
        beep_once(BEEP_SHORT_MS);
        delay_ms(GAP_SHORT_MS);
    }
    delay_ms(GAP_LETTER_MS);

    /* 三长：--- */
    for (i = 0UL; i < 3UL; i++)
    {
        beep_once(BEEP_LONG_MS);
        delay_ms(GAP_SHORT_MS);
    }
    delay_ms(GAP_LETTER_MS);

    /* 三短：... */
    for (i = 0UL; i < 3UL; i++)
    {
        beep_once(BEEP_SHORT_MS);
        delay_ms(GAP_SHORT_MS);
    }
    delay_ms(GAP_REPEAT_MS);
}
#endif

/* ---------------- 系统初始化 ---------------- */

/* 该函数由启动文件在进入 main 之前调用 */
void SystemInit(void)
{
    uint32_t timeout;

    /* 72MHz 时 Flash 需要 2 个等待周期，并开启预取缓冲 */
    FLASH->ACR = (FLASH->ACR & ~((uint32_t)0x7UL)) | FLASH_LATENCY_2 | FLASH_PRFTBE;

    /* 外部 8MHz 晶振作为 PLL 输入，PLL 9 倍频到 72MHz */
    RCC->CR |= HSE_START;
    timeout = 0UL;
    while ((RCC->CR & HSE_READY) == 0UL)
    {
        timeout++;
        if (timeout > 2000000UL)
        {
            break;                          /* 防止晶振异常时死等 */
        }
    }

    RCC->CFGR &= ~((uint32_t)(0xFUL << 18)); /* 清空 PLLMUL */
    RCC->CFGR |= PLLSRC_HSE | PLLMUL_X9;

    /* AHB=/1, APB2=/1, APB1=/2 */
    RCC->CFGR &= ~((uint32_t)(0x7UL << 8));
    RCC->CFGR |= APB1_DIV2;

    RCC->CR |= PLL_START;
    timeout = 0UL;
    while ((RCC->CR & PLL_READY) == 0UL)
    {
        timeout++;
        if (timeout > 2000000UL)
        {
            break;
        }
    }

    RCC->CFGR &= ~((uint32_t)0x3UL);
    RCC->CFGR |= PLL_AS_SYSCLK;
    while ((RCC->CFGR & ((uint32_t)0xCUL)) != PLL_SYSCLK_RDY)
    {
        /* 等待 PLL 成为系统时钟 */
    }
}

static void systick_init_ms(void)
{
    SYSTICK->LOAD = SYSTICK_RELOAD;
    SYSTICK->VAL = 0UL;
    SYSTICK->CTRL = SYSTICK_CLKSRC | SYSTICK_ENABLE;
}

static void beep_gpio_init(void)
{
    RCC->APB2ENR |= GPIOA_EN;               /* 使能 GPIOA 时钟 */

    /* PA8：推挽输出，50MHz。CRH 的 bit[3:0] 对应 PA8 */
    GPIOA->CRH &= ~((uint32_t)0xFUL);
    GPIOA->CRH |= (uint32_t)0x3UL;          /* CNF=00, MODE=11 */

    beep_off();                             /* 上电先静音 */
}

int main(void)
{
    beep_gpio_init();
    systick_init_ms();

    while (1)
    {
#if PATTERN_IS_SOS
        beep_sos();
#else
        beep_three_short();
#endif
    }
}
