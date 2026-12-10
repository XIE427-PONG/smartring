/*
 * 野火“指南者”STM32F103VET6 RGB 七色彩虹灯
 *
 * 原理图依据（原理图第 2 页 LED 电路）：
 *   RGBLED_5MM 为共阳极，公共端接 3V3；
 *   PB5 -> 470R -> LED_R，同时是 TIM3_CH2（需要 TIM3 部分重映射）；
 *   PB0 -> 330R -> LED_G，同时是 TIM3_CH3；
 *   PB1 -> 100R -> LED_B，同时是 TIM3_CH4。
 *
 * 因为是共阳极，GPIO/PWM 输出低电平时对应颜色点亮，
 * 输出高电平时对应颜色熄灭。程序用 TIM3 三路 PWM 逐色点亮七色彩虹：
 * 红 -> 橙 -> 黄 -> 绿 -> 青 -> 蓝 -> 紫，每种颜色单独亮 600ms 后切换。
 *
 * 时钟：外部 8MHz 晶振（HSE）经 PLL 倍频到 72MHz。
 * PWM：TIM3 计数时钟 72MHz，ARR=255，PWM 频率约 281kHz。
 *
 * 注意：Cortex-M3 没有硬件除法指令（UDIV/SDIV 在 M3 上是未定义指令，
 * 会触发 HardFault），所以本文件里不允许出现任何 "/" 或 "%" 运算，
 * 亮度值直接等于比较寄存器 CCR 的值，靠 CCxP 反相实现共阳极极性。
 */

#include <stdint.h>
#include <stddef.h>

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
    volatile uint32_t EVCR;        /* 0x00 */
    volatile uint32_t MAPR;        /* 0x04 */
    volatile uint32_t EXTICR1;     /* 0x08 */
    volatile uint32_t EXTICR2;     /* 0x0C */
    volatile uint32_t EXTICR3;     /* 0x10 */
    volatile uint32_t EXTICR4;     /* 0x14 */
} AFIO_TypeDef;

typedef struct
{
    volatile uint32_t ACR;         /* 0x00 */
    volatile uint32_t KEY0;        /* 0x04 */
    volatile uint32_t KEY1;        /* 0x08 */
    volatile uint32_t SR;          /* 0x0C */
} FLASH_TypeDef;

typedef struct
{
    volatile uint32_t CTRL;        /* 0x00 */
    volatile uint32_t LOAD;        /* 0x04 */
    volatile uint32_t VAL;         /* 0x08 */
    volatile uint32_t CALIB;       /* 0x0C */
} SysTick_TypeDef;

typedef struct
{
    volatile uint32_t CR1;         /* 0x00 */
    volatile uint32_t CR2;         /* 0x04 */
    volatile uint32_t SMCR;        /* 0x08 */
    volatile uint32_t DIER;        /* 0x0C */
    volatile uint32_t SR;          /* 0x10 */
    volatile uint32_t EGR;         /* 0x14 */
    volatile uint32_t CCMR1;       /* 0x18 */
    volatile uint32_t CCMR2;       /* 0x1C */
    volatile uint32_t CCER;        /* 0x20 */
    volatile uint32_t CNT;         /* 0x24 */
    volatile uint32_t PSC;         /* 0x28 */
    volatile uint32_t ARR;         /* 0x2C */
    volatile uint32_t RCR;         /* 0x30 */
    volatile uint32_t CCR1;        /* 0x34 */
    volatile uint32_t CCR2;        /* 0x38 */
    volatile uint32_t CCR3;        /* 0x3C */
    volatile uint32_t CCR4;        /* 0x40 */
} TIM_TypeDef;

#define RCC_BASE        ((uint32_t)0x40021000UL)
#define AFIO_BASE       ((uint32_t)0x40010000UL)
#define GPIOB_BASE      ((uint32_t)0x40010C00UL)
#define FLASH_BASE      ((uint32_t)0x40022000UL)
#define TIM3_BASE       ((uint32_t)0x40000400UL)
#define SYSTICK_BASE    ((uint32_t)0xE000E010UL)

#define RCC             ((RCC_TypeDef *)RCC_BASE)
#define AFIO            ((AFIO_TypeDef *)AFIO_BASE)
#define GPIOB           ((GPIO_TypeDef *)GPIOB_BASE)
#define FLASH           ((FLASH_TypeDef *)FLASH_BASE)
#define TIM3            ((TIM_TypeDef *)TIM3_BASE)
#define SYSTICK         ((SysTick_TypeDef *)SYSTICK_BASE)

/* 编译期寄存器偏移检查 */
typedef char rcc_apb2enr_offset_check[(offsetof(RCC_TypeDef, APB2ENR) == 0x18UL) ? 1 : -1];
typedef char rcc_apb1enr_offset_check[(offsetof(RCC_TypeDef, APB1ENR) == 0x1CUL) ? 1 : -1];
typedef char afio_mapr_offset_check[(offsetof(AFIO_TypeDef, MAPR) == 0x04UL) ? 1 : -1];
typedef char gpiob_crl_offset_check[(offsetof(GPIO_TypeDef, CRL) == 0x00UL) ? 1 : -1];
typedef char tim3_ccr2_offset_check[(offsetof(TIM_TypeDef, CCR2) == 0x38UL) ? 1 : -1];
typedef char tim3_ccr3_offset_check[(offsetof(TIM_TypeDef, CCR3) == 0x3CUL) ? 1 : -1];
typedef char tim3_ccr4_offset_check[(offsetof(TIM_TypeDef, CCR4) == 0x40UL) ? 1 : -1];

/* RCC 位定义 */
#define AFIO_EN         ((uint32_t)(1UL << 0))   /* RCC_APB2ENR.AFIOEN */
#define GPIOB_EN        ((uint32_t)(1UL << 3))   /* RCC_APB2ENR.IOPBEN */
#define TIM3_EN         ((uint32_t)(1UL << 1))   /* RCC_APB1ENR.TIM3EN */
#define TIM3_PARTIAL_REMAP ((uint32_t)(2UL << 10)) /* AFIO_MAPR.TIM3_REMAP = 10 */
#define HSE_START       ((uint32_t)(1UL << 16))
#define HSE_READY       ((uint32_t)(1UL << 17))
#define PLL_START       ((uint32_t)(1UL << 24))
#define PLL_READY       ((uint32_t)(1UL << 25))
#define PLLSRC_HSE      ((uint32_t)(1UL << 16))
#define PLLMUL_X9       ((uint32_t)(7UL << 18))
#define PLL_AS_SYSCLK   ((uint32_t)(2UL << 0))
#define PLL_SYSCLK_RDY  ((uint32_t)(2UL << 2))
#define APB1_DIV2       ((uint32_t)(4UL << 8))

#define FLASH_LATENCY_2 ((uint32_t)(2UL << 0))
#define FLASH_PRFTBE    ((uint32_t)(1UL << 4))

#define SYSTICK_ENABLE  ((uint32_t)(1UL << 0))
#define SYSTICK_CLKSRC  ((uint32_t)(1UL << 2))
#define SYSTICK_COUNTFLAG ((uint32_t)(1UL << 16))
#define SYSTICK_RELOAD  ((uint32_t)(72000UL - 1UL))

/* GPIO 引脚：PB0/PB1/PB5 */
#define LED_R_PIN       ((uint32_t)(1UL << 5))   /* TIM3_CH2 */
#define LED_G_PIN       ((uint32_t)(1UL << 0))   /* TIM3_CH3 */
#define LED_B_PIN       ((uint32_t)(1UL << 1))   /* TIM3_CH4 */

#define PWM_PERIOD      ((uint32_t)256UL)        /* ARR = 255，计数范围 0..255 */
#define PWM_MAX         ((uint32_t)255UL)        /* 亮度满量程，同时也是最大 CCR */
#define COLOR_HOLD_MS   ((uint32_t)600UL)        /* 每种颜色单独点亮的时间 */

/* 七个彩虹色：红、橙、黄、绿、青、蓝、紫 */
static const uint8_t rainbow[7][3] =
{
    { 255u,   0u,   0u },   /* 红 */
    { 255u, 128u,   0u },   /* 橙 */
    { 255u, 255u,   0u },   /* 黄 */
    {   0u, 255u,   0u },   /* 绿 */
    {   0u, 255u, 255u },   /* 青 */
    {   0u,   0u, 255u },   /* 蓝 */
    { 128u,   0u, 255u }    /* 紫 */
};

/* ---------------- 基础延时 ---------------- */

static void delay_ms(uint32_t ms)
{
    while (ms > 0UL)
    {
        SYSTICK->VAL = 0UL;
        while ((SYSTICK->CTRL & SYSTICK_COUNTFLAG) == 0UL)
        {
            /* 等待 1ms */
        }
        ms--;
    }
}

static void systick_init_ms(void)
{
    SYSTICK->LOAD = SYSTICK_RELOAD;
    SYSTICK->VAL = 0UL;
    SYSTICK->CTRL = SYSTICK_CLKSRC | SYSTICK_ENABLE;
}

/* ---------------- RGB PWM ---------------- */

/*
 * 共阳极 + CCxP=1（输出极性取反）：
 *   CCR 直接等于亮度（0..255）；
 *   CCR = 0   -> 输出恒为高，LED 完全熄灭（不会有一点余光）；
 *   CCR = 255 -> 一个周期内 255/256 的计数为低电平，LED 最亮。
 * 这样不需要任何除法运算，避免 Cortex-M3 上 UDIV 未定义指令导致 HardFault。
 */
static void set_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    TIM3->CCR2 = (uint32_t)red;    /* PB5 / TIM3_CH2 */
    TIM3->CCR3 = (uint32_t)green;  /* PB0 / TIM3_CH3 */
    TIM3->CCR4 = (uint32_t)blue;   /* PB1 / TIM3_CH4 */
}

static void rgb_gpio_high_before_af(void)
{
    RCC->APB2ENR |= GPIOB_EN;

    /* 先把 ODR 置高，再切成输出，避免上电瞬间 LED 闪亮 */
    GPIOB->BSRR = LED_R_PIN | LED_G_PIN | LED_B_PIN;

    /* PB0、PB1、PB5 先配置为普通推挽输出，2MHz */
    GPIOB->CRL &= ~(((uint32_t)0xFUL << 0) |
                    ((uint32_t)0xFUL << 4) |
                    ((uint32_t)0xFUL << 20));
    GPIOB->CRL |=  (((uint32_t)0x2UL << 0) |
                    ((uint32_t)0x2UL << 4) |
                    ((uint32_t)0x2UL << 20));
}

static void tim3_pwm_init(void)
{
    RCC->APB2ENR |= AFIO_EN;
    RCC->APB1ENR |= TIM3_EN;

    /* PB5 作为 TIM3_CH2 必须使用 TIM3 部分重映射：TIM3_REMAP = 10 */
    AFIO->MAPR &= ~((uint32_t)(0x3UL << 10));
    AFIO->MAPR |= TIM3_PARTIAL_REMAP;

    TIM3->PSC = 0UL;
    TIM3->ARR = PWM_PERIOD - 1UL;

    /* 初始全部熄灭：CCR = 0，配合 CCxP=1，三路都输出常高，共阳极 LED 不导通 */
    TIM3->CCR2 = 0UL;
    TIM3->CCR3 = 0UL;
    TIM3->CCR4 = 0UL;

    /* CH2（PB5）：PWM 模式 1，使能预装载。OC2M 在 CCMR1[14:12]，OC2PE 在 CCMR1[11] */
    TIM3->CCMR1 = ((uint32_t)6UL << 12) | ((uint32_t)1UL << 11);

    /* CH3（PB0）与 CH4（PB1）都在 CCMR2：
     *   OC3M = CCMR2[6:4]，OC3PE = CCMR2[3]
     *   OC4M = CCMR2[14:12]，OC4PE = CCMR2[11]
     * 注意 CH3 的模式位不在 CCMR1 里，写错会导致该通道停留在 Frozen 模式、
     * 输出恒为无效电平，对应颜色永远不亮。 */
    TIM3->CCMR2 = ((uint32_t)6UL << 12) | ((uint32_t)1UL << 11) |
                  ((uint32_t)6UL << 4)  | ((uint32_t)1UL << 3);

    /* 使能 CH2/CH3/CH4，并把三路输出极性都设为低有效（CCxP=1），
     * 对应共阳极 LED：CCR 越小越亮，CCR=0 时完全熄灭 */
    TIM3->CCER = ((uint32_t)1UL << 4)  | ((uint32_t)1UL << 5)  |
                 ((uint32_t)1UL << 8)  | ((uint32_t)1UL << 9)  |
                 ((uint32_t)1UL << 12) | ((uint32_t)1UL << 13);

    TIM3->EGR = 1UL;                          /* 产生更新事件，装载 PSC/ARR */
    TIM3->CR1 = ((uint32_t)1UL << 7) |         /* ARPE */
                ((uint32_t)1UL << 0);          /* CEN */
}

static void rgb_gpio_to_af(void)
{
    /* PB0/PB1/PB5：复用推挽输出，50MHz */
    GPIOB->CRL &= ~(((uint32_t)0xFUL << 0) |
                    ((uint32_t)0xFUL << 4) |
                    ((uint32_t)0xFUL << 20));
    GPIOB->CRL |=  (((uint32_t)0xBUL << 0) |
                    ((uint32_t)0xBUL << 4) |
                    ((uint32_t)0xBUL << 20));
}

/* ---------------- 系统初始化 ---------------- */

void SystemInit(void)
{
    uint32_t timeout;

    /* 72MHz 需要 2 个 Flash 等待周期，并开启预取 */
    FLASH->ACR = (FLASH->ACR & ~((uint32_t)0x7UL)) | FLASH_LATENCY_2 | FLASH_PRFTBE;

    /* HSE 8MHz */
    RCC->CR |= HSE_START;
    timeout = 0UL;
    while ((RCC->CR & HSE_READY) == 0UL)
    {
        timeout++;
        if (timeout > 2000000UL)
        {
            break;
        }
    }

    /* PLL = HSE * 9 = 72MHz */
    RCC->CFGR &= ~((uint32_t)(0xFUL << 18));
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

int main(void)
{
    uint32_t i;

    systick_init_ms();

    rgb_gpio_high_before_af();
    tim3_pwm_init();
    rgb_gpio_to_af();

    /* 上电先全灭 */
    set_rgb(0u, 0u, 0u);
    delay_ms(200UL);

    while (1)
    {
        /* 七种颜色一个一个点亮：每种颜色保持 COLOR_HOLD_MS 后切到下一种 */
        for (i = 0UL; i < 7UL; i++)
        {
            set_rgb(rainbow[i][0], rainbow[i][1], rainbow[i][2]);
            delay_ms(COLOR_HOLD_MS);
        }

        /* 一轮结束先全灭一下，让"逐个点亮"的节奏更清楚 */
        set_rgb(0u, 0u, 0u);
        delay_ms(300UL);
    }
}
