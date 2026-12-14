/*
 * 野火“指南者” STM32F103VET6 —— 外部中断（EXTI）按键控制
 *
 * 功能（K1 与 K2 是两个互不干扰的独立开关，上电默认全关）：
 *   按一次 K1 -> 七色彩虹灯开始逐个循环；再按一次 K1 -> 灯全灭
 *   按一次 K2 -> 蜂鸣器持续鸣叫；        再按一次 K2 -> 静音
 *
 * 核心：按键不由主循环轮询，而是用 EXTI 外部中断的上升沿捕获：
 *   K1 = PA0  -> EXTI0      -> EXTI0_IRQHandler     (IRQ 6)
 *   K2 = PC13 -> EXTI13     -> EXTI15_10_IRQHandler (IRQ 40，共享中断)
 *   ISR 只做“清挂起 + 60ms 消抖判定 + 置请求标志”，
 *   实际的开关切换与七彩灯推进放主循环，保证中断服务足够短。
 *
 * 原理图依据：
 *   [第2页 按键] K1 -> PA0，K2 -> PC13；两路完全对称：
 *                R7/R11 = 1K 串联，R4/R5 = 4.7K 下拉到 GND，
 *                C6/C14 = 104 并在节点上，按键另一端接 3V3。
 *                => 未按下低电平，按下高电平，用【上升沿】触发 EXTI。
 *   [第2页 LED] RGBLED_5MM (D3) 共阳极接 3V3：
 *                PB5 -> 470R (R26) -> LED_R (TIM3_CH2，需 TIM3 部分重映射)
 *                PB0 -> 330R (R24) -> LED_G (TIM3_CH3)
 *                PB1 -> 100R (R44) -> LED_B (TIM3_CH4)
 *                => 低电平点亮；用 CCxP=1 硬件反相，CCR 直接等于亮度。
 *   [第3页 蜂鸣] BEEP 网络 = PA8，经 R19(1K) 到 Q4 基极；
 *                Q4 = NPN（发射极接地，集电极接蜂鸣器下端），
 *                蜂鸣器上端接 3V3，D6(IN4148) 续流二极管并联两端。
 *                => PA8 高电平导通；带续流二极管说明是无源电磁式蜂鸣器，
 *                   直流电平不持续发声，必须由 SysTick 翻转出 2kHz 方波。
 *
 * 时基：SysTick 0.25ms 中断一次，4 次合成 1ms（g_ms）；
 *       “响”期间每个 tick 翻转 PA8 -> 2kHz 方波；静音时恒低。
 * 时钟：HSE 8MHz 经 PLL 倍频到 72MHz。
 * 注意：Cortex-M3 没有 UDIV/SDIV 硬件除法指令，本文件禁止任何 "/" 与 "%" 运算。
 */

#include <stdint.h>
#include <stddef.h>

/* ---------------- 寄存器类型定义（不依赖 CMSIS / 标准外设库） ---------------- */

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
    volatile uint32_t IMR;         /* 0x00 中断屏蔽 */
    volatile uint32_t EMR;         /* 0x04 事件屏蔽 */
    volatile uint32_t RTSR;        /* 0x08 上升沿触发选择 */
    volatile uint32_t FTSR;        /* 0x0C 下降沿触发选择 */
    volatile uint32_t SWIER;       /* 0x10 软件中断事件 */
    volatile uint32_t PR;          /* 0x14 挂起寄存器，写 1 清零 */
} EXTI_TypeDef;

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
#define EXTI_BASE       ((uint32_t)0x40010400UL)
#define GPIOA_BASE      ((uint32_t)0x40010800UL)
#define GPIOB_BASE      ((uint32_t)0x40010C00UL)
#define GPIOC_BASE      ((uint32_t)0x40011000UL)
#define FLASH_BASE      ((uint32_t)0x40022000UL)
#define TIM3_BASE       ((uint32_t)0x40000400UL)
#define SYSTICK_BASE    ((uint32_t)0xE000E010UL)

#define RCC             ((RCC_TypeDef *)RCC_BASE)
#define AFIO            ((AFIO_TypeDef *)AFIO_BASE)
#define EXTI            ((EXTI_TypeDef *)EXTI_BASE)
#define GPIOA           ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB           ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC           ((GPIO_TypeDef *)GPIOC_BASE)
#define FLASH           ((FLASH_TypeDef *)FLASH_BASE)
#define TIM3            ((TIM_TypeDef *)TIM3_BASE)
#define SYSTICK         ((SysTick_TypeDef *)SYSTICK_BASE)

/* NVIC 中断使能寄存器：ISER0 管 IRQ 0..31，ISER1 管 IRQ 32..63 */
#define NVIC_ISER0      (*((volatile uint32_t *)0xE000E100UL))
#define NVIC_ISER1      (*((volatile uint32_t *)0xE000E104UL))

/* 编译期寄存器偏移检查 */
typedef char rcc_apb2enr_check[(offsetof(RCC_TypeDef, APB2ENR) == 0x18UL) ? 1 : -1];
typedef char rcc_apb1enr_check[(offsetof(RCC_TypeDef, APB1ENR) == 0x1CUL) ? 1 : -1];
typedef char afio_exticr1_check[(offsetof(AFIO_TypeDef, EXTICR1) == 0x08UL) ? 1 : -1];
typedef char afio_exticr4_check[(offsetof(AFIO_TypeDef, EXTICR4) == 0x14UL) ? 1 : -1];
typedef char exti_rtsr_check[(offsetof(EXTI_TypeDef, RTSR) == 0x08UL) ? 1 : -1];
typedef char exti_pr_check[(offsetof(EXTI_TypeDef, PR) == 0x14UL) ? 1 : -1];
typedef char tim3_ccr2_check[(offsetof(TIM_TypeDef, CCR2) == 0x38UL) ? 1 : -1];
typedef char tim3_ccr3_check[(offsetof(TIM_TypeDef, CCR3) == 0x3CUL) ? 1 : -1];
typedef char tim3_ccr4_check[(offsetof(TIM_TypeDef, CCR4) == 0x40UL) ? 1 : -1];

/* RCC 位定义 */
#define AFIO_EN         ((uint32_t)(1UL << 0))
#define GPIOA_EN        ((uint32_t)(1UL << 2))
#define GPIOB_EN        ((uint32_t)(1UL << 3))
#define GPIOC_EN        ((uint32_t)(1UL << 4))
#define TIM3_EN         ((uint32_t)(1UL << 1))    /* RCC_APB1ENR */
#define TIM3_PARTIAL_REMAP ((uint32_t)(2UL << 10))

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

/* SysTick：0.25ms@72MHz = 18000 个时钟；4 次合成 1ms；翻转 PA8 得 2kHz 方波 */
#define SYSTICK_ENABLE  ((uint32_t)(1UL << 0))
#define SYSTICK_TICKINT ((uint32_t)(1UL << 1))
#define SYSTICK_CLKSRC  ((uint32_t)(1UL << 2))
#define SYSTICK_RELOAD  ((uint32_t)(18000UL - 1UL))

/* 引脚与中断线 */
#define KEY1_PIN        ((uint32_t)(1UL << 0))    /* PA0  / K1 / EXTI0  */
#define KEY2_PIN        ((uint32_t)(1UL << 13))   /* PC13 / K2 / EXTI13 */
#define BEEP_PIN        ((uint32_t)(1UL << 8))    /* PA8                */
#define LED_R_PIN       ((uint32_t)(1UL << 5))    /* PB5 / TIM3_CH2 */
#define LED_G_PIN       ((uint32_t)(1UL << 0))    /* PB0 / TIM3_CH3 */
#define LED_B_PIN       ((uint32_t)(1UL << 1))    /* PB1 / TIM3_CH4 */

#define PWM_PERIOD      ((uint32_t)256UL)        /* ARR = 255 */

#define EXTI0_LINE      ((uint32_t)(1UL << 0))
#define EXTI13_LINE     ((uint32_t)(1UL << 13))

/* AFIO_EXTICR 端口选择编码 */
#define EXTI_SRC_PA     ((uint32_t)0x0UL)
#define EXTI_SRC_PC     ((uint32_t)0x2UL)

/* NVIC IRQ 号 */
#define EXTI0_IRQn      ((uint32_t)6UL)           /* ISER0 bit6 */
#define EXTI15_10_IRQn  ((uint32_t)40UL)          /* ISER1 bit8 */

/* 时序 */
#define KEY_LOCK_MS     ((uint32_t)60UL)         /* 消抖锁定期 */
#define COLOR_HOLD_MS   ((uint32_t)600UL)        /* 每色保持 */
#define COLOR_OFF_MS    ((uint32_t)300UL)        /* 一轮结束全灭 */
#define RAINBOW_COLORS  ((uint32_t)7UL)
#define RGB_STEPS       ((uint32_t)8UL)          /* 7 色 + 1 次全灭 */

/* 七色：红、橙、黄、绿、青、蓝、紫 */
static const uint8_t rainbow[RAINBOW_COLORS][3] =
{
    { 255u,   0u,   0u },   /* 红 */
    { 255u, 128u,   0u },   /* 橙 */
    { 255u, 255u,   0u },   /* 黄 */
    {   0u, 255u,   0u },   /* 绿 */
    {   0u, 255u, 255u },   /* 青 */
    {   0u,   0u, 255u },   /* 蓝 */
    { 128u,   0u, 255u }    /* 紫 */
};

/* ---------------- 全局状态（ISR 与主循环共享，必须 volatile） ---------------- */

static volatile uint32_t g_ms;          /* 1ms 时基 */
static volatile uint8_t  g_quarter;     /* 0.25ms 相位，0..3 */
static volatile uint8_t  g_beep_wave;   /* 1 = PA8 正在输出方波 */
static volatile uint8_t  g_wave_level;  /* 当前 PA8 电平 */

static volatile uint8_t  g_req_k1;      /* K1 中断置的按下请求 */
static volatile uint8_t  g_req_k2;      /* K2 中断置的按下请求 */
static volatile uint32_t g_k1_ms;       /* K1 上次有效触发时刻 */
static volatile uint32_t g_k2_ms;       /* K2 上次有效触发时刻 */

/* K1 控制的七彩灯状态 */
static uint8_t  g_rgb_on;
static uint32_t g_rgb_step;
static uint32_t g_rgb_t0;
static uint32_t g_rgb_hold;

/* K2 控制的蜂鸣器状态 */
static uint8_t  g_beep_on;

/* ---------------- SysTick 0.25ms 中断 ----------------
 * 覆盖 startup 里的 WEAK SysTick_Handler。
 * 每 4 次中断合成 1ms；同时在“响”期间翻转 PA8 产生 2kHz 方波。
 */
void SysTick_Handler(void)
{
    uint8_t q = (uint8_t)(g_quarter + 1u);

    if (q >= 4u)
    {
        q = 0u;
        g_ms++;
    }
    g_quarter = q;

    if (g_beep_wave != 0u)
    {
        g_wave_level = (uint8_t)(g_wave_level == 0u);
        if (g_wave_level != 0u)
        {
            GPIOA->BSRR = BEEP_PIN;      /* PA8 = 1 */
        }
        else
        {
            GPIOA->BRR = BEEP_PIN;       /* PA8 = 0 */
        }
    }
    else
    {
        /* 静音期间每个 tick 都强制拉低，消除与主循环写 BSRR 的竞态 */
        GPIOA->BRR = BEEP_PIN;
    }

    (void)SYSTICK->CTRL;                /* 读 CTRL 清 COUNTFLAG */
}

static void systick_init_ms(void)
{
    g_ms = 0UL;
    g_quarter = 0u;
    g_beep_wave = 0u;
    g_wave_level = 0u;

    SYSTICK->LOAD = SYSTICK_RELOAD;
    SYSTICK->VAL = 0UL;
    SYSTICK->CTRL = SYSTICK_CLKSRC | SYSTICK_TICKINT | SYSTICK_ENABLE;
}

/* ---------------- EXTI0：K1 (PA0) ----------------
 * 按下 = 0->1 上升沿。ISR 只清挂起 + 消抖 + 置标志。
 */
void EXTI0_IRQHandler(void)
{
    EXTI->PR = EXTI0_LINE;              /* 写 1 清挂起 */

    if ((uint32_t)(g_ms - g_k1_ms) >= KEY_LOCK_MS)
    {
        g_k1_ms = g_ms;
        g_req_k1 = 1u;
    }
}

/* ---------------- EXTI15_10：K2 (PC13 -> EXTI13) ----------------
 * EXTI10..15 共用这一个入口，必须先读 PR 判断是哪条线。
 */
void EXTI15_10_IRQHandler(void)
{
    uint32_t pending = EXTI->PR;

    if ((pending & EXTI13_LINE) != 0UL)
    {
        EXTI->PR = EXTI13_LINE;         /* 只清 EXTI13，不影响其它线 */

        if ((uint32_t)(g_ms - g_k2_ms) >= KEY_LOCK_MS)
        {
            g_k2_ms = g_ms;
            g_req_k2 = 1u;
        }
    }
}

/* ---------------- 底层输出 ---------------- */

static void beep_set(uint8_t on)
{
    if (on != 0u)
    {
        GPIOA->BSRR = BEEP_PIN;          /* 立刻给高电平 */
        g_wave_level = 1u;
        g_beep_wave = 1u;               /* ISR 每 0.25ms 翻转 -> 2kHz 方波 */
    }
    else
    {
        g_beep_wave = 0u;
        GPIOA->BRR = BEEP_PIN;           /* 恒低静音 */
    }
}

/*
 * 共阳极 + CCxP=1（输出极性取反）：
 *   CCR 直接等于亮度（0..255）；CCR = 0 输出恒高，LED 完全熄灭；
 *   CCR = 255 最亮。不使用任何除法，避免 Cortex-M3 上 UDIV 导致 HardFault。
 */
static void set_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    TIM3->CCR2 = (uint32_t)red;          /* PB5 / TIM3_CH2 */
    TIM3->CCR3 = (uint32_t)green;        /* PB0 / TIM3_CH3 */
    TIM3->CCR4 = (uint32_t)blue;         /* PB1 / TIM3_CH4 */
}

/* ---------------- 两个独立开关（由中断请求驱动） ---------------- */

static void toggle_rgb(void)
{
    g_rgb_on = (uint8_t)(g_rgb_on == 0u);

    if (g_rgb_on != 0u)
    {
        g_rgb_step = 0UL;
        g_rgb_t0 = g_ms;
        g_rgb_hold = COLOR_HOLD_MS;
        set_rgb(rainbow[0][0], rainbow[0][1], rainbow[0][2]);
    }
    else
    {
        set_rgb(0u, 0u, 0u);            /* 立刻全灭 */
    }
}

static void toggle_beep(void)
{
    g_beep_on = (uint8_t)(g_beep_on == 0u);
    beep_set(g_beep_on);                /* 开 = 持续 2kHz 方波；关 = 恒低 */
}

/* ---------------- 七彩灯任务（非阻塞状态机） ---------------- */

static void rgb_task(uint32_t now)
{
    if (g_rgb_on == 0u)
    {
        return;
    }

    if ((uint32_t)(now - g_rgb_t0) < g_rgb_hold)
    {
        return;
    }

    g_rgb_t0 = now;
    g_rgb_step++;
    if (g_rgb_step >= RGB_STEPS)
    {
        g_rgb_step = 0UL;
    }

    if (g_rgb_step < RAINBOW_COLORS)
    {
        set_rgb(rainbow[g_rgb_step][0],
                rainbow[g_rgb_step][1],
                rainbow[g_rgb_step][2]);
        g_rgb_hold = COLOR_HOLD_MS;
    }
    else
    {
        set_rgb(0u, 0u, 0u);
        g_rgb_hold = COLOR_OFF_MS;
    }
}

/* ---------------- 硬件初始化 ---------------- */

static void gpio_init(void)
{
    RCC->APB2ENR |= AFIO_EN | GPIOA_EN | GPIOB_EN | GPIOC_EN;

    /* PA0 / K1：输入浮空（CNF=01, MODE=00 = 0x4），在 CRL[3:0]。
     * 电平由板上 4.7K 下拉唯一决定，不启用内部上下拉以免冲突。 */
    GPIOA->CRL &= ~((uint32_t)0xFUL);
    GPIOA->CRL |=  ((uint32_t)0x4UL);

    /* PA8 蜂鸣器：通用推挽输出 2MHz，初值低（不响），在 CRH[3:0] */
    GPIOA->CRH &= ~((uint32_t)0xFUL);
    GPIOA->CRH |=  ((uint32_t)0x2UL);
    GPIOA->BRR = BEEP_PIN;

    /* PC13 / K2：输入浮空，在 CRH[23:20] */
    GPIOC->CRH &= ~((uint32_t)0xFUL << 20);
    GPIOC->CRH |=  ((uint32_t)0x4UL << 20);

    /* RGB 三脚：先置高（熄灭）再配成普通推挽输出，避免上电瞬间闪亮。
     * PB0 在 CRL[3:0]，PB1 在 CRL[7:4]，PB5 在 CRL[23:20]。 */
    GPIOB->BSRR = LED_R_PIN | LED_G_PIN | LED_B_PIN;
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

    TIM3->CCR2 = 0UL;
    TIM3->CCR3 = 0UL;
    TIM3->CCR4 = 0UL;

    /* CH2 在 CCMR1，CH3/CH4 在 CCMR2（写错寄存器会导致对应颜色永不亮） */
    TIM3->CCMR1 = ((uint32_t)6UL << 12) | ((uint32_t)1UL << 11);
    TIM3->CCMR2 = ((uint32_t)6UL << 12) | ((uint32_t)1UL << 11) |
                  ((uint32_t)6UL << 4)  | ((uint32_t)1UL << 3);

    /* 使能 CH2/CH3/CH4，输出极性低有效（CCxP=1），适配共阳极 LED */
    TIM3->CCER = ((uint32_t)1UL << 4)  | ((uint32_t)1UL << 5)  |
                 ((uint32_t)1UL << 8)  | ((uint32_t)1UL << 9)  |
                 ((uint32_t)1UL << 12) | ((uint32_t)1UL << 13);

    TIM3->EGR = 1UL;
    TIM3->CR1 = ((uint32_t)1UL << 7) | ((uint32_t)1UL << 0);
}

static void rgb_gpio_to_af(void)
{
    GPIOB->CRL &= ~(((uint32_t)0xFUL << 0) |
                    ((uint32_t)0xFUL << 4) |
                    ((uint32_t)0xFUL << 20));
    GPIOB->CRL |=  (((uint32_t)0xBUL << 0) |
                    ((uint32_t)0xBUL << 4) |
                    ((uint32_t)0xBUL << 20));
}

static void exti_key_init(void)
{
    /* AFIO 时钟必须在写 EXTICR 之前打开 */
    RCC->APB2ENR |= AFIO_EN;

    /* EXTI0 <- PA0：EXTICR1[3:0] = 0000 (PA)
     * EXTI13 <- PC13：EXTICR4[7:4] = 0010 (PC)
     * 注意 EXTI13 在 EXTICR4 的 bit[7:4]，不是 bit[15:12]。 */
    AFIO->EXTICR1 &= ~((uint32_t)0xFUL);
    AFIO->EXTICR1 |=  (EXTI_SRC_PA << 0);

    AFIO->EXTICR4 &= ~((uint32_t)0xFUL << 4);
    AFIO->EXTICR4 |=  (EXTI_SRC_PC << 4);

    /* 按下为高电平 -> 上升沿触发；关掉下降沿，松开不进中断 */
    EXTI->RTSR |=  EXTI0_LINE | EXTI13_LINE;
    EXTI->FTSR &= ~(EXTI0_LINE | EXTI13_LINE);
    EXTI->IMR  |=  EXTI0_LINE | EXTI13_LINE;
    EXTI->PR    =  EXTI0_LINE | EXTI13_LINE;   /* 写 1 清残留挂起 */

    /* NVIC 使能：EXTI0 = IRQ6 -> ISER0 bit6；EXTI15_10 = IRQ40 -> ISER1 bit8 */
    NVIC_ISER0 = (1UL << (EXTI0_IRQn & 0x1FUL));
    NVIC_ISER1 = (1UL << ((EXTI15_10_IRQn - 32UL) & 0x1FUL));
}

/* ---------------- 系统时钟 72MHz ---------------- */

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
    RCC->CFGR |= PLLSRC_HSE | PLLMUL_X9;

    RCC->CFGR &= ~((uint32_t)(0x7UL << 8));
    RCC->CFGR |= APB1_DIV2;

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

/* ---------------- 主循环：消费中断标志 + 推进七彩灯 ---------------- */

int main(void)
{
    uint32_t now;

    systick_init_ms();
    gpio_init();
    tim3_pwm_init();
    rgb_gpio_to_af();
    exti_key_init();

    g_req_k1 = 0u;
    g_req_k2 = 0u;
    g_k1_ms = 0UL;
    g_k2_ms = 0UL;

    g_rgb_step = 0UL;
    g_rgb_t0 = g_ms;
    g_rgb_hold = COLOR_HOLD_MS;

    /* 上电默认全关，按一次 K1 / K2 才打开 */
    g_rgb_on = 0u;
    g_beep_on = 0u;
    set_rgb(0u, 0u, 0u);
    beep_set(0u);

    while (1)
    {
        now = g_ms;

        /* 按键检测已完全交给 EXTI 中断，主循环不再读 IDR 轮询 */
        if (g_req_k1 != 0u)
        {
            g_req_k1 = 0u;
            toggle_rgb();
        }

        if (g_req_k2 != 0u)
        {
            g_req_k2 = 0u;
            toggle_beep();
        }

        rgb_task(now);
    }
}
