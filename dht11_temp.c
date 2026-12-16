/*
 * 野火“指南者” STM32F103VET6 —— SysTick 500ms 闪烁灯 + DHT11 教室温湿度 + 串口命令控制
 *
 * 本版新增（DHT11 温湿度读取，串口助手显示教室温度）：
 *   接线：DHT11 模块的 OUT(DATA) 接到板上扩展口 E4 排针，即 MCU 的 PE4。
 *         （原理图 U16 原生走 PE6/R32 4.7K，本版按实际接线改到 PE4；
 *           代码打开 PE4 内部上拉，模块自带 4.7K~10K 上拉更稳。）
 *   按《DHT11 说明书(奥松电子)》5.2/5.3 单总线协议驱动：
 *     起始信号：PE4 推挽输出拉低 20ms（规范 18~30ms）→ 切回上拉输入释放总线；
 *     响应信号：释放 30µs 后，传感器拉低 83µs + 拉高 87µs；
 *     40bit 数据：每位先低 54µs，随后高 24µs=0 / 高 71µs=1（高位先发），
 *                用 SysTick 当前值计数（9MHz, 1 tick≈0.111µs），阈值 400 tick≈44µs；
 *     数据格式：湿度整数、湿度小数、温度整数、温度符号+小数、校验和（前4字节和）；
 *     间隔：按说明书最小 2s，上电 2s 后才首次读取，之后每 2s 读一次并打印。
 *   串口输出（野火多功能调试助手 ASCII 115200 8N1）：
 *     [CLASSROOM] DHT11  TEMP: 25.0 C   HUMI: 60.0 %RH
 *
 * 功能（原保留）：
 *   串口（野火多功能调试助手）发命令字符：
 *     '1' -> 灯亮：进入 亮 500ms / 灭 500ms 交替闪烁（亮相位点亮一色，
 *            每轮亮相位换一种颜色，红橙黄绿青蓝紫循环）
 *     '2' -> 灯灭：停止闪烁并强制熄灭
 *     '3' -> 蜂鸣器响（2kHz 方波，持续鸣叫）
 *     '4' -> 蜂鸣器停（静音）
 *     '0' -> 全部关闭（灯灭 + 蜂鸣器停）
 *     其它字符只原样回显，不动作。
 *   K1(PA0) / K2(PC13) 外部中断按键保留：K1 开关灯、K2 开关蜂鸣器，
 *   与串口命令等效，互不干扰。
 *   串口仍保留字符回显（发什么回什么），上电主动打印一段提示。
 *
 * 本版重点：SysTick 精准 500ms，亮 500ms / 灭 500ms 交替（亮灭由中断直接翻转）
 *   SysTick 时钟源 = HCLK/8 = 72MHz/8 = 9MHz（CTRL.CLKSOURCE = 0）。
 *   500ms 需要 9,000,000 * 0.5 = 4,500,000 个时钟 < 24 位上限 16,777,215，
 *   所以 RELOAD = 4,500,000 - 1 = 4,499,999 (0x44AA1F) 一次装载即可，
 *   每 500ms 产生一次 SysTick 中断，误差 0（不靠软件计数拼接）。
 *   在 SysTick_Handler 里直接做 亮相位 -> 灭相位 -> 亮相位 的翻转，
 *   不在主循环里用软件延时/计数，所以亮、灭各严格 500ms。
 *   命令 '1' 启动时会复位 SysTick 计数器（VAL=0），保证第一个亮相位也是完整 500ms。
 *
 * 本版重点 2：蜂鸣器改由 TIM1_CH1 (PA8) 硬件 PWM 产生 2kHz 方波
 *   SysTick 周期变成 500ms 后不能再靠 SysTick 翻转 PA8，改用定时器硬件输出：
 *   PA8 = TIM1_CH1（默认映射，无需重映射）；PSC=0，ARR=35999 ->
 *   72MHz / 36000 = 2kHz；CCR1=18000 -> 50% 占空比（PWM 模式 1）。
 *   高级定时器 TIM1 必须置 BDTR.MOE=1 才输出。
 *   静音时 CCR1=0 -> PWM 输出恒低 -> PA8 恒低 -> 蜂鸣器不响。
 *
 * 原理图依据：
 *   [第2页 按键] K1 -> PA0，K2 -> PC13；4.7K 下拉，按下接 3V3（上升沿触发）。
 *   [第2页 LED] RGBLED_5MM 共阳极接 3V3：
 *                PB5 = LED_R / TIM3_CH2（需 TIM3 部分重映射）
 *                PB0 = LED_G / TIM3_CH3
 *                PB1 = LED_B / TIM3_CH4
 *                低电平点亮，用 CCxP=1 硬件反相，CCR 直接等于亮度。
 *   [第3页 蜂鸣] BEEP = PA8 -> R19(1K) -> Q4(NPN) -> 无源蜂鸣器 + 续流二极管，
 *                必须方波驱动；PA8 复用为 TIM1_CH1 输出 2kHz 方波。
 *   [第3页 串口] PA9 = USART1_TX，PA10 = USART1_RX -> CH340G；
 *                J17 两个跳帽必须插上。
 *
 * 时钟：HSE 8MHz 经 PLL 倍频到 72MHz（APB1 二分频 36MHz，APB2 72MHz）。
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
    volatile uint32_t BDTR;        /* 0x44 仅高级定时器 TIM1/TIM8 使用（MOE 位） */
    volatile uint32_t DCR;         /* 0x48 */
    volatile uint32_t DMAR;        /* 0x4C */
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
#define GPIOE_BASE      ((uint32_t)0x40011800UL)
#define FLASH_BASE      ((uint32_t)0x40022000UL)
#define TIM3_BASE       ((uint32_t)0x40000400UL)
#define TIM1_BASE       ((uint32_t)0x40012C00UL)
#define USART1_BASE     ((uint32_t)0x40013800UL)
#define SYSTICK_BASE    ((uint32_t)0xE000E010UL)

#define RCC             ((RCC_TypeDef *)RCC_BASE)
#define AFIO            ((AFIO_TypeDef *)AFIO_BASE)
#define EXTI            ((EXTI_TypeDef *)EXTI_BASE)
#define GPIOA           ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB           ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC           ((GPIO_TypeDef *)GPIOC_BASE)
#define GPIOE           ((GPIO_TypeDef *)GPIOE_BASE)
#define FLASH           ((FLASH_TypeDef *)FLASH_BASE)
#define TIM3            ((TIM_TypeDef *)TIM3_BASE)
#define TIM1            ((TIM_TypeDef *)TIM1_BASE)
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
typedef char tim1_bdtr_check[(offsetof(TIM_TypeDef, BDTR) == 0x44UL) ? 1 : -1];
typedef char tim1_ccr1_check[(offsetof(TIM_TypeDef, CCR1) == 0x34UL) ? 1 : -1];
typedef char usart_sr_check[(offsetof(USART_TypeDef, SR) == 0x00UL) ? 1 : -1];
typedef char usart_dr_check[(offsetof(USART_TypeDef, DR) == 0x04UL) ? 1 : -1];
typedef char usart_brr_check[(offsetof(USART_TypeDef, BRR) == 0x08UL) ? 1 : -1];
typedef char usart_cr1_check[(offsetof(USART_TypeDef, CR1) == 0x0CUL) ? 1 : -1];
typedef char systick_val_check[(offsetof(SysTick_TypeDef, VAL) == 0x08UL) ? 1 : -1];

/* RCC 位定义 */
#define AFIO_EN         ((uint32_t)(1UL << 0))
#define GPIOA_EN        ((uint32_t)(1UL << 2))
#define GPIOB_EN        ((uint32_t)(1UL << 3))
#define GPIOC_EN        ((uint32_t)(1UL << 4))
#define GPIOE_EN        ((uint32_t)(1UL << 6))    /* RCC_APB2ENR */
#define TIM1_EN         ((uint32_t)(1UL << 11))   /* RCC_APB2ENR */
#define USART1_EN       ((uint32_t)(1UL << 14))   /* RCC_APB2ENR */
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

/* ---------------- SysTick 精准 500ms ----------------
 * CLKSOURCE = 0 -> 时钟源 HCLK/8 = 72MHz/8 = 9MHz
 * 9MHz * 0.5s = 4,500,000 个时钟 -> RELOAD = 4,500,000 - 1 = 4,499,999 (0x44AA1F)
 * 24 位计数器上限 16,777,215，一次装载即可，无需软件累计，周期精准 500ms。
 */
#define SYSTICK_ENABLE  ((uint32_t)(1UL << 0))
#define SYSTICK_TICKINT ((uint32_t)(1UL << 1))
/* bit2 CLKSOURCE 保持 0 -> HCLK/8 */
#define SYSTICK_RELOAD  ((uint32_t)4499999UL)     /* 0x44AA1F */
#define SYSTICK_HZ      ((uint32_t)9000000UL)     /* HCLK/8 */
#define TICK500_MS      ((uint32_t)500UL)

/* 引脚与中断线 */
#define KEY1_PIN        ((uint32_t)(1UL << 0))    /* PA0  / K1 / EXTI0  */
#define KEY2_PIN        ((uint32_t)(1UL << 13))   /* PC13 / K2 / EXTI13 */
#define BEEP_PIN        ((uint32_t)(1UL << 8))    /* PA8 / TIM1_CH1     */
#define LED_R_PIN       ((uint32_t)(1UL << 5))    /* PB5 / TIM3_CH2 */
#define LED_G_PIN       ((uint32_t)(1UL << 0))    /* PB0 / TIM3_CH3 */
#define LED_B_PIN       ((uint32_t)(1UL << 1))    /* PB1 / TIM3_CH4 */

#define PWM_PERIOD      ((uint32_t)256UL)         /* TIM3 ARR = 255 */

/* TIM1 蜂鸣器：72MHz / (PSC+1) / (ARR+1) = 72MHz / 36000 = 2kHz */
#define BEEP_TIM_ARR    ((uint32_t)35999UL)       /* 0x8C9F */
#define BEEP_TIM_CCR    ((uint32_t)18000UL)       /* 50% 占空比 */

#define EXTI0_LINE      ((uint32_t)(1UL << 0))
#define EXTI13_LINE     ((uint32_t)(1UL << 13))

/* AFIO_EXTICR 端口选择编码 */
#define EXTI_SRC_PA     ((uint32_t)0x0UL)
#define EXTI_SRC_PC     ((uint32_t)0x2UL)

/* DHT11：OUT 接板上 E4 排针 = PE4，单总线；使用 PE4 内部上拉 */
#define DHT_PIN         ((uint32_t)4UL)           /* PE4 (E4) */
#define DHT_CRL_SHIFT   ((uint32_t)16UL)          /* PE4 在 GPIOE_CRL[19:16] */
#define DHT_IDR_MASK    ((uint32_t)(1UL << 4))
#define DHT_ONE_THRESHOLD ((uint32_t)400UL)       /* 约 44.4µs @9MHz：>阈值=1，<阈值=0 */

/* 读取周期：以 500ms 节拍计，4 拍 = 2s（DHT11 说明书要求最小 2s 间隔） */
#define DHT_PERIOD_TICKS ((uint32_t)4UL)

/* NVIC IRQ 号 */
#define EXTI0_IRQn      ((uint32_t)6UL)           /* ISER0 bit6 */
#define USART1_IRQn     ((uint32_t)37UL)          /* ISER1 bit5 */
#define EXTI15_10_IRQn  ((uint32_t)40UL)          /* ISER1 bit8 */

/* USART1 配置：115200 8N1 @ PCLK2=72MHz -> BRR = 0x271 */
#define USART_BRR_115200 ((uint32_t)0x271UL)
#define USART_SR_RXNE    ((uint32_t)(1UL << 5))
#define USART_SR_TXE     ((uint32_t)(1UL << 7))
#define USART_CR1_UE     ((uint32_t)(1UL << 13))
#define USART_CR1_TE     ((uint32_t)(1UL << 3))
#define USART_CR1_RE     ((uint32_t)(1UL << 2))
#define USART_CR1_RXNEIE ((uint32_t)(1UL << 5))
#define USART_CR1_TXEIE  ((uint32_t)(1UL << 7))

/* USART1 回显发送环形缓冲 */
#define TX_BUF_SIZE     ((uint32_t)512UL)

/* 串口命令环形缓冲（ISR 写入，主循环解析） */
#define CMD_BUF_SIZE    ((uint32_t)32UL)

/* 时序（以 SysTick 500ms 节拍为单位） */
#define RAINBOW_COLORS  ((uint32_t)7UL)          /* 红橙黄绿青蓝紫 */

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

/* SysTick_Handler 里要直接翻转灯，先给出底层输出函数原型 */
static void set_rgb(uint8_t red, uint8_t green, uint8_t blue);
static void beep_set(uint8_t on);

/* ---------------- 全局状态（ISR 与主循环共享，必须 volatile） ---------------- */

static volatile uint32_t g_ms;          /* 每 500ms 加 500，仅用于超时比较 */
static volatile uint32_t g_tick500;     /* 500ms 节拍计数，由 SysTick 中断递增 */

static volatile uint8_t  g_req_k1;      /* K1 中断置的按下请求 */
static volatile uint8_t  g_req_k2;      /* K2 中断置的按下请求 */

/* 回显发送缓冲：g_tx_head 由生产者改，g_tx_tail 由 TXE ISR 改 */
static volatile uint8_t  g_tx_buf[TX_BUF_SIZE];
static volatile uint32_t g_tx_head;
static volatile uint32_t g_tx_tail;

/* 命令缓冲：USART1 ISR 写入，主循环读取 */
static volatile uint8_t  g_cmd_buf[CMD_BUF_SIZE];
static volatile uint32_t g_cmd_head;
static volatile uint32_t g_cmd_tail;

/* 灯闪烁状态：由 SysTick_Handler 直接翻转，主循环只改命令状态。
 * g_led_run = 1 表示处于「亮 500ms / 灭 500ms」交替模式；
 * g_led_lit = 1 表示当前处于亮相位；g_led_idx 为亮相位使用的颜色序号。 */
static volatile uint8_t  g_led_run;
static volatile uint8_t  g_led_lit;
static volatile uint32_t g_led_idx;

/* 蜂鸣器状态（主循环使用） */
static uint8_t  g_beep_on;

/* DHT11 读取周期计时（以 500ms 节拍 tick 为单位） */
static uint32_t g_dht_tick;

/* 按键非阻塞状态机：按下确认中 / 等待松开 */
static uint8_t  g_k1_wait_release;
static uint8_t  g_k2_wait_release;

/* ---------------- SysTick 500ms 中断 ----------------
 * 覆盖 startup 里的 WEAK SysTick_Handler。
 * 每 500ms 进一次：g_ms += 500，g_tick500++，并完成灯的亮/灭翻转：
 *   亮相位(500ms) -> 写 CCR 点亮一色；下一次中断进入灭相位(500ms) -> CCR 清 0。
 * 翻转直接写在 ISR 里（set_rgb 只是 3 次寄存器写，耗时极短），
 * 不依赖主循环唤醒时间，亮、灭时长就是 SysTick 硬件周期的精确 500ms。
 */
void SysTick_Handler(void)
{
    g_ms += TICK500_MS;
    g_tick500++;

    if (g_led_run != 0u)
    {
        if (g_led_lit != 0u)
        {
            g_led_lit = 0u;                         /* 进入灭相位 */
            set_rgb(0u, 0u, 0u);                    /* 灯灭 500ms */
        }
        else
        {
            g_led_idx++;                            /* 进入亮相位，换下一色 */
            if (g_led_idx >= RAINBOW_COLORS)
            {
                g_led_idx = 0UL;
            }
            g_led_lit = 1u;
            set_rgb(rainbow[g_led_idx][0],          /* 灯亮 500ms */
                    rainbow[g_led_idx][1],
                    rainbow[g_led_idx][2]);
        }
    }
}

static void systick_init_500ms(void)
{
    g_ms = 0UL;
    g_tick500 = 0UL;

    SYSTICK->LOAD = SYSTICK_RELOAD;             /* 4,499,999 -> 9MHz 下 500ms */
    SYSTICK->VAL  = 0UL;
    /* CLKSOURCE=0（HCLK/8=9MHz）| TICKINT | ENABLE */
    SYSTICK->CTRL = SYSTICK_TICKINT | SYSTICK_ENABLE;
}

/* ---------------- 基于 SysTick 当前值计数的短延时（9MHz） ----------------
 * 用于按键 20ms 消抖确认。SysTick 以 500ms 为周期自动重装，
 * 读 VAL 递减差值累计到 ticks 个时钟即可。
 */
static void delay_systick_ticks(uint32_t ticks)
{
    uint32_t prev = SYSTICK->VAL;
    uint32_t acc  = 0UL;

    while (acc < ticks)
    {
        uint32_t now = SYSTICK->VAL;
        if (prev >= now)
        {
            acc += (prev - now);
        }
        else
        {
            acc += (prev + (SYSTICK_RELOAD + 1UL) - now);
        }
        prev = now;
    }
}

/* ---------------- EXTI0：K1 (PA0) ----------------
 * 按下 = 上升沿。ISR 清挂起、屏蔽本线、置请求标志；
 * 实际确认（20ms 消抖）与动作在主循环完成，ISR 足够短。
 */
void EXTI0_IRQHandler(void)
{
    EXTI->PR = EXTI0_LINE;              /* 写 1 清挂起 */
    EXTI->IMR &= ~EXTI0_LINE;           /* 暂时屏蔽，等主循环确认 + 松开 */
    g_req_k1 = 1u;
}

/* ---------------- EXTI15_10：K2 (PC13 -> EXTI13) ---------------- */
void EXTI15_10_IRQHandler(void)
{
    uint32_t pending = EXTI->PR;

    if ((pending & EXTI13_LINE) != 0UL)
    {
        EXTI->PR = EXTI13_LINE;         /* 只清 EXTI13 */
        EXTI->IMR &= ~EXTI13_LINE;
        g_req_k2 = 1u;
    }
}

/* ---------------- USART1 中断回显：TX 环形缓冲 ---------------- */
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

static void cmd_push(uint8_t c)
{
    uint32_t next = g_cmd_head + 1UL;

    if (next >= CMD_BUF_SIZE)
    {
        next = 0UL;
    }
    if (next != g_cmd_tail)
    {
        g_cmd_buf[g_cmd_head] = c;
        g_cmd_head = next;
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

/* ---------------- 上电主动打印的一段提示 + CHAM 型字符画 ---------------- */
static void uart_print_banner(void)
{
    uart_puts("\r\n");
    uart_puts("================================\r\n");
    uart_puts(" STM32F103VET6  UART CONTROL\r\n");
    uart_puts(" SysTick 500ms: LED ON 500ms/OFF 500ms\r\n");
    uart_puts(" DHT11 on PE4(E4) -> CLASSROOM TEMP every 2s\r\n");
    uart_puts(" 1 = LED ON   2 = LED OFF\r\n");
    uart_puts(" 3 = BEEP ON  4 = BEEP OFF\r\n");
    uart_puts(" 0 = ALL OFF\r\n");
    uart_puts("================================\r\n");
    uart_puts(" CCCC  H   H   AAA   M   M\r\n");
    uart_puts("C      H   H  A   A  MM MM\r\n");
    uart_puts("C      HHHHH  AAAAA  M M M\r\n");
    uart_puts("C      H   H  A   A  M   M\r\n");
    uart_puts(" CCCC  H   H  A   A  M   M\r\n");
    uart_puts("================================\r\n");
    uart_puts("\r\n");
}

/* ---------------- USART1 中断 (IRQ 37)：接收 + 回显 + 命令入队 ----------------
 * RXNE：读 DR 自动清标志；原样压回 TX 缓冲 => 回显；同时压入命令缓冲。
 * TXE ：从 TX 缓冲取一个字节写 DR；缓冲空则关 TXEIE 退出。
 */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;

    if ((sr & USART_SR_RXNE) != 0UL)
    {
        uint8_t c = (uint8_t)USART1->DR;
        tx_push(c);                     /* 回显：发什么就回什么 */
        cmd_push(c);                    /* 交给主循环解析 1/2/3/4 */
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
     * 只改这两段，不动 CRH[3:0] 上 PA8 的 TIM1_CH1 复用配置。 */
    GPIOA->CRH &= ~(((uint32_t)0xFUL << 4) | ((uint32_t)0xFUL << 8));
    GPIOA->CRH |=  (((uint32_t)0xBUL << 4) | ((uint32_t)0x4UL << 8));

    g_tx_head = 0UL;
    g_tx_tail = 0UL;
    g_cmd_head = 0UL;
    g_cmd_tail = 0UL;

    USART1->BRR = USART_BRR_115200;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE |
                  USART_CR1_RXNEIE;

    NVIC_ISER1 = (1UL << (USART1_IRQn - 32UL));
}

/* ---------------- 底层输出 ---------------- */

/* 蜂鸣器：TIM1_CH1 (PA8) 硬件 PWM
 * 开 -> CCR1 = 18000（50% 方波 2kHz）；关 -> CCR1 = 0（PWM 输出恒低）。
 * EGR.UG 置位让预装载的 CCR1 立即生效，不等下一个更新事件。
 */
static void beep_set(uint8_t on)
{
    if (on != 0u)
    {
        TIM1->CCR1 = BEEP_TIM_CCR;
        g_beep_on = 1u;
    }
    else
    {
        TIM1->CCR1 = 0UL;
        g_beep_on = 0u;
    }
    TIM1->EGR = 1UL;                    /* 立即把新 CCR1 装入影子寄存器 */
}

/* 共阳极 + CCxP=1（输出极性取反）：CCR 直接等于亮度（0..255）
 * CCR = 0 输出恒高 -> LED 熄灭；CCR = 255 最亮。
 * 不使用任何除法，避免 Cortex-M3 上 UDIV 导致 HardFault。
 */
static void set_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    TIM3->CCR2 = (uint32_t)red;          /* PB5 / TIM3_CH2 */
    TIM3->CCR3 = (uint32_t)green;        /* PB0 / TIM3_CH3 */
    TIM3->CCR4 = (uint32_t)blue;         /* PB1 / TIM3_CH4 */
}

/* ---------------- 灯与蜂鸣器的开关动作（串口命令与按键共用） ---------------- */

/* 进入/退出 SysTick 中断临界区：只短暂屏蔽 TICKINT，供主循环改灯状态用 */
static void led_crit_enter(void)
{
    SYSTICK->CTRL &= ~SYSTICK_TICKINT;
}

static void led_crit_exit(void)
{
    SYSTICK->CTRL |= SYSTICK_TICKINT;
}

/* '1' 灯亮：启动「亮 500ms / 灭 500ms」交替，从亮相位（红）开始 */
static void rgb_on(void)
{
    led_crit_enter();                   /* 与 SysTick 中断互斥，避免翻转竞态 */
    g_led_run = 1u;
    g_led_lit = 1u;                     /* 立即进入亮相位 */
    g_led_idx = 0UL;                    /* 红 */
    set_rgb(rainbow[0][0], rainbow[0][1], rainbow[0][2]);
    SYSTICK->VAL = 0UL;                 /* 计数器归零，第一个亮相位也是完整 500ms */
    led_crit_exit();
}

/* '2' 灯灭：停止交替并强制全灭 */
static void rgb_off(void)
{
    led_crit_enter();
    g_led_run = 0u;
    g_led_lit = 0u;
    set_rgb(0u, 0u, 0u);
    led_crit_exit();
}

static void toggle_rgb(void)
{
    if (g_led_run != 0u) { rgb_off(); }
    else                 { rgb_on();  }
}

static void toggle_beep(void)
{
    if (g_beep_on != 0u) { beep_set(0u); }
    else                 { beep_set(1u); }
}

/* '0' 全部关闭：灯灭 + 蜂鸣器停 */
static void all_off(void)
{
    rgb_off();
    beep_set(0u);
}

/* ---------------- 串口命令解析：1 灯亮 / 2 灯灭 / 3 蜂鸣器响 / 4 蜂鸣器不响 ---------------- */

static void cmd_task(void)
{
    uint8_t c;

    while (g_cmd_tail != g_cmd_head)
    {
        c = g_cmd_buf[g_cmd_tail];
        g_cmd_tail = g_cmd_tail + 1UL;
        if (g_cmd_tail >= CMD_BUF_SIZE)
        {
            g_cmd_tail = 0UL;
        }

        if (c == (uint8_t)'1')
        {
            rgb_on();                   /* 灯亮：亮 500ms / 灭 500ms 交替 */
        }
        else if (c == (uint8_t)'2')
        {
            rgb_off();                  /* 灯灭：停止交替并全灭 */
        }
        else if (c == (uint8_t)'3')
        {
            beep_set(1u);               /* 蜂鸣器响：2kHz 持续鸣叫 */
        }
        else if (c == (uint8_t)'4')
        {
            beep_set(0u);               /* 蜂鸣器停：静音 */
        }
        else if (c == (uint8_t)'0')
        {
            all_off();                  /* 全部关闭：灯灭 + 蜂鸣器停 */
        }
        else
        {
            /* 其它字符：RXNE ISR 已原样回显，这里不动作 */
        }
    }
}

/* ---------------- 按键处理：20ms 消抖 + 等松开，非阻塞 ---------------- */

static void key_task(void)
{
    if (g_req_k1 != 0u)
    {
        g_req_k1 = 0u;
        delay_systick_ticks(180000UL);  /* 9MHz * 20ms = 180000 */
        if ((GPIOA->IDR & KEY1_PIN) != 0UL)
        {
            toggle_rgb();
        }
        g_k1_wait_release = 1u;
    }
    if ((g_k1_wait_release != 0u) && ((GPIOA->IDR & KEY1_PIN) == 0UL))
    {
        g_k1_wait_release = 0u;
        EXTI->PR  = EXTI0_LINE;
        EXTI->IMR |= EXTI0_LINE;        /* 松开后重新武装 */
    }

    if (g_req_k2 != 0u)
    {
        g_req_k2 = 0u;
        delay_systick_ticks(180000UL);
        if ((GPIOC->IDR & KEY2_PIN) != 0UL)
        {
            toggle_beep();
        }
        g_k2_wait_release = 1u;
    }
    if ((g_k2_wait_release != 0u) && ((GPIOC->IDR & KEY2_PIN) == 0UL))
    {
        g_k2_wait_release = 0u;
        EXTI->PR  = EXTI13_LINE;
        EXTI->IMR |= EXTI13_LINE;
    }
}

/* ---------------- 硬件初始化 ---------------- */

static void gpio_init(void)
{
    RCC->APB2ENR |= AFIO_EN | GPIOA_EN | GPIOB_EN | GPIOC_EN | GPIOE_EN;

    /* PE4 (E4) / DHT11 DATA：空闲为输入上拉（CNF=10 MODE=00 -> 0x8，ODR=1 选上拉），
     * 即使 E4 排针侧没有外部上拉电阻，总线空闲也能保持高电平。
     * PE4 在 GPIOE_CRL[19:16]。 */
    GPIOE->BSRR = DHT_IDR_MASK;
    GPIOE->CRL &= ~((uint32_t)0xFUL << DHT_CRL_SHIFT);
    GPIOE->CRL |=  ((uint32_t)0x8UL << DHT_CRL_SHIFT);

    /* PA0 / K1：输入浮空（CNF=01, MODE=00 = 0x4），在 CRL[3:0] */
    GPIOA->CRL &= ~((uint32_t)0xFUL);
    GPIOA->CRL |=  ((uint32_t)0x4UL);

    /* PA8 / TIM1_CH1（蜂鸣器 PWM）：复用推挽输出 50MHz（0xB），在 CRH[3:0] */
    GPIOA->CRH &= ~((uint32_t)0xFUL);
    GPIOA->CRH |=  ((uint32_t)0xBUL);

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

/* TIM1_CH1 (PA8) 输出 2kHz 方波驱动无源蜂鸣器；初始 CCR1=0 静音 */
static void tim1_beep_init(void)
{
    RCC->APB2ENR |= TIM1_EN;

    TIM1->CR1   = 0UL;
    TIM1->PSC   = 0UL;                  /* 72MHz / 1 = 72MHz 计数 */
    TIM1->ARR   = BEEP_TIM_ARR;         /* 72MHz / 36000 = 2kHz */
    TIM1->CCR1  = 0UL;                  /* 静音：PWM 输出恒低 */

    /* CH1：PWM 模式 1（OC1M=110, bit6:4）+ 预装载使能（OC1PE, bit3） */
    TIM1->CCMR1 = ((uint32_t)6UL << 4) | ((uint32_t)1UL << 3);
    TIM1->CCER  = ((uint32_t)1UL << 0); /* CC1E=1，高有效 */

    TIM1->BDTR  = ((uint32_t)1UL << 15);/* MOE=1：高级定时器主输出使能，必须置位 */
    TIM1->EGR   = 1UL;                  /* 产生更新事件，装载 PSC/ARR */
    TIM1->CR1   = ((uint32_t)1UL << 7) | ((uint32_t)1UL << 0);  /* ARPE | CEN */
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
    RCC->APB2ENR |= AFIO_EN;

    /* EXTI0 <- PA0：EXTICR1[3:0] = 0000 (PA)
     * EXTI13 <- PC13：EXTICR4[7:4] = 0010 (PC) */
    AFIO->EXTICR1 &= ~((uint32_t)0xFUL);
    AFIO->EXTICR1 |=  (EXTI_SRC_PA << 0);

    AFIO->EXTICR4 &= ~((uint32_t)0xFUL << 4);
    AFIO->EXTICR4 |=  (EXTI_SRC_PC << 4);

    /* 按下为高电平 -> 上升沿触发 */
    EXTI->RTSR |=  EXTI0_LINE | EXTI13_LINE;
    EXTI->FTSR &= ~(EXTI0_LINE | EXTI13_LINE);
    EXTI->IMR  |=  EXTI0_LINE | EXTI13_LINE;
    EXTI->PR    =  EXTI0_LINE | EXTI13_LINE;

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

/* ---------------- DHT11 单总线读取（PE4 / E4 排针） ----------------
 * 依据《DHT11 说明书(奥松电子)》表6/表7：
 *   起始：主机拉低 18~30ms（这里 20ms）后释放（切输入上拉，总线回高）；
 *   响应：释放 30µs 后传感器拉低 83µs，再拉高 87µs；
 *   数据位：每位先低 54µs，随后高 24µs=0 / 71µs=1（高位先发）。
 * 时间基准：SysTick 以 HCLK/8 = 9MHz 计数（1 tick ≈ 0.111µs），
 * 直接读 SYSTICK->VAL 递减差值累计，不用任何除法。
 */

/* 累计读数差值：从 prev 走到 now 经过了多少个 SysTick 时钟（处理回绕） */
static uint32_t tick_elapsed(uint32_t prev, uint32_t now)
{
    if (prev >= now)
    {
        return (prev - now);
    }
    return (prev + (SYSTICK_RELOAD + 1UL) - now);
}

/* 等待并测量总线处于 level 电平的持续时间（单位 tick）。
 * 返回 1 表示检测到电平翻转并输出持续时间；返回 0 表示超时（传感器无响应）。 */
static int dht_measure_level(uint32_t level, uint32_t timeout_ticks, uint32_t *elapsed)
{
    uint32_t prev = SYSTICK->VAL;
    uint32_t acc  = 0UL;
    uint32_t now;

    while (((GPIOE->IDR & DHT_IDR_MASK) != 0UL) == (level != 0UL))
    {
        now = SYSTICK->VAL;
        acc += tick_elapsed(prev, now);
        prev = now;
        if (acc >= timeout_ticks)
        {
            return 0;                   /* 超时：线路一直停在当前电平 */
        }
    }
    *elapsed = acc;
    return 1;
}

/* 读一次 DHT11，成功返回 1 并把 5 字节原始数据写入 buf；失败返回 0 */
static int dht11_read(uint8_t *buf)
{
    uint32_t i;
    uint32_t dur;
    uint8_t  byte;
    uint8_t  idx;
    uint32_t sum;

    byte = 0u;
    idx  = 0u;

    /* 1) 起始信号：PE4 推挽输出拉低 20ms（规范 18~30ms）
     *    先写 BRR 清零 ODR，再切输出，避免切换瞬间输出高电平毛刺 */
    GPIOE->BRR = DHT_IDR_MASK;
    GPIOE->CRL &= ~((uint32_t)0xFUL << DHT_CRL_SHIFT);
    GPIOE->CRL |=  ((uint32_t)0x3UL << DHT_CRL_SHIFT);   /* 推挽输出 50MHz */
    delay_systick_ticks(180000UL);                       /* 9MHz * 20ms = 180000 */

    /* 2) 释放总线：切回输入上拉（ODR=1 + CNF=10），总线由内部上拉拉高 */
    GPIOE->BSRR = DHT_IDR_MASK;
    GPIOE->CRL &= ~((uint32_t)0xFUL << DHT_CRL_SHIFT);
    GPIOE->CRL |=  ((uint32_t)0x8UL << DHT_CRL_SHIFT);
    delay_systick_ticks(270UL);                          /* 主机释放 30µs（规范 10~35µs） */

    /* 3) 响应信号：传感器低 83µs -> 高 87µs（超时 3000 tick≈333µs 判定无响应） */
    if (dht_measure_level(0UL, 3000UL, &dur) == 0) { return 0; }   /* 响应低电平 */
    if (dht_measure_level(1UL, 3000UL, &dur) == 0) { return 0; }   /* 响应高电平 */

    /* 4) 40 位数据：先测低电平(54µs)，再测高电平判断 0/1，高位先出 */
    for (i = 0UL; i < 40UL; i++)
    {
        if (dht_measure_level(0UL, 3000UL, &dur) == 0) { return 0; }
        if (dht_measure_level(1UL, 3000UL, &dur) == 0) { return 0; }
        byte <<= 1;
        if (dur > DHT_ONE_THRESHOLD)
        {
            byte |= 1u;                 /* 高电平 ~71µs -> 1；~24µs -> 0 */
        }
        if ((i & 7UL) == 7UL)           /* 每 8 位凑成一字节 */
        {
            buf[idx] = byte;
            idx = (uint8_t)(idx + 1u);
            byte = 0u;
        }
    }

    /* 5) 校验：校验字节 = 湿度整数 + 湿度小数 + 温度整数 + 温度小数 */
    sum = ((uint32_t)buf[0] + (uint32_t)buf[1] +
           (uint32_t)buf[2] + (uint32_t)buf[3]) & 0xFFUL;
    if (sum != (uint32_t)buf[4])
    {
        return 0;                       /* 校验失败，丢弃本次数据 */
    }
    return 1;
}

/* 打印 0~99 的两位十进制（纯减法，不使用除法，避免 Cortex-M3 UDIV） */
static void uart_put_u8(uint8_t v)
{
    char s[4];
    uint32_t n = 0UL;
    uint32_t x = (uint32_t)v;
    uint32_t tens = 0UL;

    while (x >= 10UL)
    {
        x -= 10UL;
        tens++;
    }
    if (tens > 0UL)
    {
        s[n] = (char)('0' + (int)tens);
        n++;
    }
    s[n] = (char)('0' + (int)x);
    n++;
    s[n] = '\0';
    uart_puts(s);
}

/* 周期任务：每 2s 读一次 DHT11，把教室温湿度打印到串口助手 */
static void dht_task(void)
{
    uint8_t d[5];
    uint8_t tmp_dec;
    uint8_t tmp_int;

    if (dht11_read(d) == 0)
    {
        uart_puts("DHT11 ERROR: no valid data on PE4(E4) (check OUT->E4 / VCC / GND)\r\n");
        return;
    }

    tmp_int = d[2];
    tmp_dec = (uint8_t)(d[3] & 0x7Fu);          /* bit7 为符号位，低 7 位为温度小数 */

    uart_puts("[CLASSROOM] DHT11  TEMP: ");
    if ((d[3] & 0x80u) != 0u)
    {
        uart_puts("-");                         /* 负温度 */
    }
    uart_put_u8(tmp_int);
    uart_puts(".");
    uart_put_u8(tmp_dec);
    uart_puts(" C   HUMI: ");
    uart_put_u8(d[0]);
    uart_puts(".");
    uart_put_u8(d[1]);
    uart_puts(" %RH\r\n");
}

/* ---------------- 主循环 ---------------- */

int main(void)
{
    uint32_t tick;

    systick_init_500ms();
    gpio_init();
    tim3_pwm_init();
    tim1_beep_init();
    rgb_gpio_to_af();
    exti_key_init();
    usart1_init();

    g_req_k1 = 0u;
    g_req_k2 = 0u;
    g_k1_wait_release = 0u;
    g_k2_wait_release = 0u;

    g_led_run = 0u;
    g_led_lit = 0u;
    g_led_idx = 0UL;
    set_rgb(0u, 0u, 0u);

    g_beep_on = 0u;
    beep_set(0u);

    g_dht_tick = 0UL;               /* 上电 2s 后（tick=4）才首次读，符合说明书初始化要求 */

    uart_print_banner();

    while (1)
    {
        tick = g_tick500;

        cmd_task();                     /* 串口命令 1/2/3/4/0 */
        key_task();                     /* K1/K2 按键 */

        if ((uint32_t)(tick - g_dht_tick) >= DHT_PERIOD_TICKS)
        {
            g_dht_tick = tick;
            dht_task();                 /* 每 2s 读一次 DHT11 并打印教室温湿度 */
        }
    }
}
