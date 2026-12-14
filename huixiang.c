/*
 * 野火“指南者” STM32F103VET6 —— K1 七彩灯 + K2 蜂鸣器 + 串口中断回响
 *
 * 功能（K1 与 K2 是两个互不干扰的独立开关，上电默认全关）：
 *   按一次 K1 -> 七色彩虹灯开始逐个循环；再按一次 K1 -> 灯全灭
 *   按一次 K2 -> 蜂鸣器持续鸣叫；        再按一次 K2 -> 静音
 *   上电提示（本版新增）：单片机主动通过 USART1 向电脑打印「一段」提示
 *     —— 多行欢迎信息 + CHAM 型字符画（CHAM TYPE），说明板子、串口参数、
 *     K1/K2 功能与回响用法；打印只在上电做一次。
 *   串口回响（Echo，CHAM/CHAR 字符型）：USART1 用【接收中断 RXNE + 发送
 *     中断 TXE】加环形缓冲实现，野火多功能调试助手发任意字符，板子按
 *     【字符型】原样回发（收到什么字符就显什么），不做 HEX 转换、不加前缀、
 *     不解析命令、不自动打印，接收区不会插入任何其它内容。
 *     全中断驱动：主循环不轮询 TXE，发送由 TXE 中断从缓冲里逐字节搬。
 *   保活（排障用）：在收到第一个字符之前，每 2s 补发一行短提示
 *     「ECHO READY - send any char」，这样上位机晚开串口也能看到数据；
 *     一旦收到任意字符立即停止，回到纯字符回响。
 *   串口参数：115200 8N1，上位机选 ASCII 显示（字符型）。
 *
 * 核心：按键不由主循环轮询，而是用 EXTI 外部中断的上升沿捕获：
 *   K1 = PA0  -> EXTI0      -> EXTI0_IRQHandler     (IRQ 6)
 *   K2 = PC13 -> EXTI13     -> EXTI15_10_IRQHandler (IRQ 40，共享中断)
 *   ISR 只做“清挂起 + 60ms 消抖判定 + 置请求标志”，
 *   实际的开关切换与七彩灯推进放主循环，保证中断服务足够短。
 *   串口用 USART1 中断（IRQ 37）：RXNE 读 DR 取字符 -> 立即压入 TX 环形
 *   缓冲（这就是「回响」）；TXE 中断从缓冲取字符写 DR，
 *   缓冲空时自动关 TXEIE。回响全在 ISR 内完成，主循环不参与，足够短。
 *   临界区：主循环压缓冲前用 NVIC_ICER1 关 USART1 中断，压完再开，
 *   保证 g_tx_head 这个「生产者索引」不会被 ISR 抢占改写。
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
 *   [第3页 串口] USB转串口：PA9 = USART1_TX，PA10 = USART1_RX，经 CH340G
 *                转 USB；USART1 默认就映射在 PA9/PA10，无需重映射。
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

typedef struct
{
    volatile uint32_t SR;          /* 0x00 状态：bit5 RXNE，bit7 TXE */
    volatile uint32_t DR;          /* 0x04 数据 */
    volatile uint32_t BRR;         /* 0x08 波特率 */
    volatile uint32_t CR1;         /* 0x0C 控制 1：UE/TE/RE/RXNEIE */
    volatile uint32_t CR2;         /* 0x10 */
    volatile uint32_t CR3;         /* 0x14 */
    volatile uint32_t GTPR;        /* 0x18 */
} USART_TypeDef;

#define RCC_BASE        ((uint32_t)0x40021000UL)
#define AFIO_BASE       ((uint32_t)0x40010000UL)
#define EXTI_BASE       ((uint32_t)0x40010400UL)
#define GPIOA_BASE      ((uint32_t)0x40010800UL)
#define GPIOB_BASE      ((uint32_t)0x40010C00UL)
#define GPIOC_BASE      ((uint32_t)0x40011000UL)
#define FLASH_BASE      ((uint32_t)0x40022000UL)
#define TIM3_BASE       ((uint32_t)0x40000400UL)
#define USART1_BASE     ((uint32_t)0x40013800UL)
#define SYSTICK_BASE    ((uint32_t)0xE000E010UL)

#define RCC             ((RCC_TypeDef *)RCC_BASE)
#define AFIO            ((AFIO_TypeDef *)AFIO_BASE)
#define EXTI            ((EXTI_TypeDef *)EXTI_BASE)
#define GPIOA           ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB           ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC           ((GPIO_TypeDef *)GPIOC_BASE)
#define FLASH           ((FLASH_TypeDef *)FLASH_BASE)
#define TIM3            ((TIM_TypeDef *)TIM3_BASE)
#define USART1          ((USART_TypeDef *)USART1_BASE)
#define SYSTICK         ((SysTick_TypeDef *)SYSTICK_BASE)

/* NVIC 中断使能/清除寄存器：ISER0 管 IRQ 0..31，ISER1 管 IRQ 32..63 */
#define NVIC_ISER0      (*((volatile uint32_t *)0xE000E100UL))
#define NVIC_ISER1      (*((volatile uint32_t *)0xE000E104UL))
#define NVIC_ICER0      (*((volatile uint32_t *)0xE000E180UL))
#define NVIC_ICER1      (*((volatile uint32_t *)0xE000E184UL))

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
typedef char usart_sr_check[(offsetof(USART_TypeDef, SR) == 0x00UL) ? 1 : -1];
typedef char usart_dr_check[(offsetof(USART_TypeDef, DR) == 0x04UL) ? 1 : -1];
typedef char usart_brr_check[(offsetof(USART_TypeDef, BRR) == 0x08UL) ? 1 : -1];
typedef char usart_cr1_check[(offsetof(USART_TypeDef, CR1) == 0x0CUL) ? 1 : -1];

/* RCC 位定义 */
#define AFIO_EN         ((uint32_t)(1UL << 0))
#define GPIOA_EN        ((uint32_t)(1UL << 2))
#define GPIOB_EN        ((uint32_t)(1UL << 3))
#define GPIOC_EN        ((uint32_t)(1UL << 4))
#define TIM3_EN         ((uint32_t)(1UL << 1))    /* RCC_APB1ENR */
#define USART1_EN       ((uint32_t)(1UL << 14))   /* RCC_APB2ENR */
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
#define USART1_IRQn     ((uint32_t)37UL)          /* ISER1 bit5 */
#define EXTI15_10_IRQn  ((uint32_t)40UL)          /* ISER1 bit8 */

/* USART1 配置：115200 8N1 @ PCLK2=72MHz
 * BRR = 72MHz / (16 * 115200) = 39.0625 -> 整数 39(0x27)，小数 1 -> 0x271
 * 直接写常数，避免在 Cortex-M3 上产生 UDIV 指令。 */
#define USART_BRR_115200 ((uint32_t)0x271UL)
#define USART_SR_RXNE    ((uint32_t)(1UL << 5))
#define USART_SR_TXE     ((uint32_t)(1UL << 7))
#define USART_CR1_UE     ((uint32_t)(1UL << 13))
#define USART_CR1_TE     ((uint32_t)(1UL << 3))
#define USART_CR1_RE     ((uint32_t)(1UL << 2))
#define USART_CR1_RXNEIE ((uint32_t)(1UL << 5))
#define USART_CR1_TXEIE  ((uint32_t)(1UL << 7))

/* USART1 中断回响：发送环形缓冲（ISR 消费者 / 主循环与 RXNE ISR 生产者） */
#define TX_BUF_SIZE     ((uint32_t)512UL)   /* 512B 环形缓冲：上电整段提示一次压入不丢字节 */

/* 时序 */
#define KEY_LOCK_MS     ((uint32_t)60UL)         /* 消抖锁定期 */
#define COLOR_HOLD_MS   ((uint32_t)600UL)        /* 每色保持 */
#define COLOR_OFF_MS    ((uint32_t)300UL)        /* 一轮结束全灭 */
#define RAINBOW_COLORS  ((uint32_t)7UL)
#define RGB_STEPS       ((uint32_t)8UL)          /* 7 色 + 1 次全灭 */
#define BANNER_RETRY_MS ((uint32_t)2000UL)       /* 未收到首个字符前，每 2s 重发一行提示 */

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

/* 回响发送缓冲：g_tx_head 由生产者改，g_tx_tail 由 TXE ISR 改 */
static volatile uint8_t  g_tx_buf[TX_BUF_SIZE];
static volatile uint32_t g_tx_head;
static volatile uint32_t g_tx_tail;

/* K1 控制的七彩灯状态 */
static uint8_t  g_rgb_on;
static uint32_t g_rgb_step;
static uint32_t g_rgb_t0;
static uint32_t g_rgb_hold;

/* K2 控制的蜂鸣器状态 */
static uint8_t  g_beep_on;

/* 上电提示保活：收到第一个字符前每 2s 重发一行短提示，便于晚开串口的助手看到 */
static volatile uint8_t  g_echo_started;
static uint32_t g_banner_t0;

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

/* ---------------- USART1 中断回响：TX 环形缓冲 ----------------
 * tx_push() 是「生产者」，缓冲非空时打开 TXEIE；
 * TXE 中断是「消费者」，取空后自动关 TXEIE，避免空中断反复进入。
 * 调用约定：ISR 内可直接调用；主循环调用前必须先用 uart_irq_disable()
 * 屏蔽 USART1 中断，防止 g_tx_head 这个生产者索引被 ISR 抢占改写。
 */
static void tx_push(uint8_t c)
{
    uint32_t next = g_tx_head + 1UL;

    if (next >= TX_BUF_SIZE)
    {
        next = 0UL;
    }
    if (next != g_tx_tail)              /* 缓冲未满才写，满则丢弃 */
    {
        g_tx_buf[g_tx_head] = c;
        g_tx_head = next;
        USART1->CR1 |= USART_CR1_TXEIE; /* 交给 TXE 中断逐字节发送 */
    }
}

static void uart_irq_disable(void)
{
    NVIC_ICER1 = (1UL << (USART1_IRQn - 32UL));
}

static void uart_irq_enable(void)
{
    NVIC_ISER1 = (1UL << (USART1_IRQn - 32UL));
}

/* 主循环侧发送：整串在一个临界区内压入缓冲，不轮询 TXE、不阻塞 */
static void uart_puts(const char *s)
{
    uart_irq_disable();
    while (*s != '\0')
    {
        tx_push((uint8_t)*s);
        s++;
    }
    uart_irq_enable();
}

/* ---------------- 上电主动打印的一段提示 + CHAM 型字符画 ----------------
 * 只在 main() 初始化末尾调用一次；整段约 390 字节，一次压入 512B 缓冲不丢字节。
 * 之后接收区只会出现「字符型回响」，不再有任何主动输出。
 */
static void uart_print_banner(void)
{
    uart_puts("\r\n");
    uart_puts("================================\r\n");
    uart_puts(" STM32F103VET6  USART1 ECHO\r\n");
    uart_puts(" CHAM TYPE (CHAR) ECHO READY\r\n");
    uart_puts(" 115200 8N1 | ASCII display\r\n");
    uart_puts(" K1 = RGB rainbow  K2 = BEEP\r\n");
    uart_puts(" Send any char -> echo back\r\n");
    uart_puts("================================\r\n");
    uart_puts(" CCCC  H   H   AAA   M   M\r\n");
    uart_puts("C      H   H  A   A  MM MM\r\n");
    uart_puts("C      HHHHH  AAAAA  M M M\r\n");
    uart_puts("C      H   H  A   A  M   M\r\n");
    uart_puts(" CCCC  H   H  A   A  M   M\r\n");
    uart_puts("================================\r\n");
    uart_puts("\r\n");
}

/* 保活提示：上位机晚打开串口也不会漏掉上电提示；收到首个字符后立刻停止，
 * 保证「之后收到什么字符就显什么」不受任何额外输出干扰。
 */
static void banner_task(uint32_t now)
{
    if (g_echo_started != 0u)
    {
        return;
    }
    if ((uint32_t)(now - g_banner_t0) < BANNER_RETRY_MS)
    {
        return;
    }
    g_banner_t0 = now;
    uart_puts("ECHO READY - send any char\r\n");
}

/* ---------------- USART1 中断 (IRQ 37)：接收 + 回响发送 ----------------
 * RXNE：读 DR 自动清标志；把字节原样压回 TX 缓冲 => 回响(Echo)。
 * TXE ：从 TX 缓冲取一个字节写 DR；缓冲空则关 TXEIE 退出。
 * ISR 只搬数据，不解析命令、不额外打印，保证「发什么回什么」。
 */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;

    if ((sr & USART_SR_RXNE) != 0UL)
    {
        uint8_t c = (uint8_t)USART1->DR;
        tx_push(c);                     /* 回响：发什么就回什么（唯一动作） */
        g_echo_started = 1u;            /* 首个字符到达后停止保活提示，进入纯回响 */
    }

    if ((sr & USART_SR_TXE) != 0UL)
    {
        if (g_tx_tail != g_tx_head)
        {
            USART1->DR = (uint32_t)g_tx_buf[g_tx_tail];
            g_tx_tail = g_tx_tail + 1UL;
            if (g_tx_tail >= TX_BUF_SIZE)
            {
                g_tx_tail = 0UL;
            }
        }
        else
        {
            USART1->CR1 &= ~USART_CR1_TXEIE;   /* 缓冲空，关发送中断 */
        }
    }
}

static void usart1_init(void)
{
    RCC->APB2ENR |= USART1_EN;

    /* PA9 = USART1_TX 复用推挽输出 50MHz（0xB），在 GPIOA_CRH[7:4]；
     * PA10 = USART1_RX 输入浮空（0x4），在 GPIOA_CRH[11:8]。
     * 注意只改这两段，不要动 CRH[3:0] 上已配好的 PA8 蜂鸣器。 */
    GPIOA->CRH &= ~(((uint32_t)0xFUL << 4) | ((uint32_t)0xFUL << 8));
    GPIOA->CRH |=  (((uint32_t)0xBUL << 4) | ((uint32_t)0x4UL << 8));

    /* 回响缓冲初始为空；TXEIE 由 tx_push() 在首次写入时打开 */
    g_tx_head = 0UL;
    g_tx_tail = 0UL;

    USART1->BRR = USART_BRR_115200;
    /* 注意这里不含 TXEIE：缓冲为空时不能开发送中断，否则会空转 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE |
                  USART_CR1_RXNEIE;

    /* USART1_IRQn = 37 -> ISER1 bit5 */
    NVIC_ISER1 = (1UL << (USART1_IRQn - 32UL));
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

/* ---------------- 主循环：消费中断标志 + 推进七彩灯 ----------------
 * 串口不在这里做任何事：回响完全由 USART1 中断完成，接收区不会被插入日志。
 */

int main(void)
{
    uint32_t now;

    systick_init_ms();
    gpio_init();
    tim3_pwm_init();
    rgb_gpio_to_af();
    exti_key_init();
    usart1_init();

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

    g_echo_started = 0u;
    g_banner_t0 = g_ms;

    /* 上电主动打印一段提示 + CHAM 型；未通信前每 2s 补一行短提示 */
    uart_print_banner();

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

        banner_task(now);
        rgb_task(now);
    }
}
