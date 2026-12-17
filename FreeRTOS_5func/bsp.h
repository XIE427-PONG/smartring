/*
 * bsp.h —— 野火"指南者" STM32F103VET6 板级支持包（寄存器级，不依赖 CMSIS / 标准库）
 *           FreeRTOS 五功能任务版：队列 + 互斥量 + 节拍驱动
 *
 * 五个 FreeRTOS 任务子文件共用这里的硬件接口与 IPC 对象。
 * 原理图依据：
 *   [第2页 按键] K1 -> PA0(EXTI0)，K2 -> PC13(EXTI13)；4.7K 下拉，按下接 3V3（上升沿）
 *   [第2页 LED ] RGBLED_5MM 共阳极接 3V3：PB5=LED_R/TIM3_CH2(部分重映射)、
 *                PB0=LED_G/TIM3_CH3、PB1=LED_B/TIM3_CH4；低电平点亮
 *   [第3页 蜂鸣] BEEP = PA8 -> R19(1K) -> Q4(NPN) -> 无源蜂鸣器，必须 2kHz 方波
 *   [第3页 串口] PA9=USART1_TX、PA10=USART1_RX -> CH340G（J17 两个跳帽需插好）
 *   [第3页 DHT ] 板上 U16 座 DATA = PE6 / R32(4.7K 上拉)；JP4 第6脚 IO2 也是 PE6
 */
#ifndef BSP_H
#define BSP_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* ---------------- 寄存器类型定义 ---------------- */
typedef struct
{
    volatile uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR,
                      APB2ENR, APB1ENR, BDCR, CSR;
} RCC_TypeDef;

typedef struct
{
    volatile uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR;
} GPIO_TypeDef;

typedef struct
{
    volatile uint32_t EVCR, MAPR, EXTICR1, EXTICR2, EXTICR3, EXTICR4;
} AFIO_TypeDef;

typedef struct
{
    volatile uint32_t IMR, EMR, RTSR, FTSR, SWIER, PR;
} EXTI_TypeDef;

typedef struct
{
    volatile uint32_t ACR, KEY0, KEY1, SR;
} FLASH_TypeDef;

typedef struct
{
    volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER,
                      CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR, DCR, DMAR;
} TIM_TypeDef;

typedef struct
{
    volatile uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR;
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

#define NVIC_ISER0      (*((volatile uint32_t *)0xE000E100UL))
#define NVIC_ISER1      (*((volatile uint32_t *)0xE000E104UL))
#define NVIC_ICER0      (*((volatile uint32_t *)0xE000E180UL))
#define NVIC_ICER1      (*((volatile uint32_t *)0xE000E184UL))
#define NVIC_IPR_BASE   ((volatile uint8_t *)0xE000E400UL)

#define DEMCR           (*((volatile uint32_t *)0xE000EDFCUL))
#define DWT_CTRL        (*((volatile uint32_t *)0xE0001000UL))
#define DWT_CYCCNT      (*((volatile uint32_t *)0xE0001004UL))

/* ---------------- 时钟 / 外设使能位 ---------------- */
#define AFIO_EN         ((uint32_t)(1UL << 0))
#define GPIOA_EN        ((uint32_t)(1UL << 2))
#define GPIOB_EN        ((uint32_t)(1UL << 3))
#define GPIOC_EN        ((uint32_t)(1UL << 4))
#define GPIOE_EN        ((uint32_t)(1UL << 6))
#define TIM1_EN         ((uint32_t)(1UL << 11))
#define USART1_EN       ((uint32_t)(1UL << 14))
#define TIM3_EN         ((uint32_t)(1UL << 1))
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

/* ---------------- 引脚 / 常量 ---------------- */
#define KEY1_PIN        ((uint32_t)(1UL << 0))    /* PA0  / K1 / EXTI0  */
#define KEY2_PIN        ((uint32_t)(1UL << 13))   /* PC13 / K2 / EXTI13 */
#define BEEP_PIN        ((uint32_t)(1UL << 8))    /* PA8 / TIM1_CH1     */
#define LED_R_PIN       ((uint32_t)(1UL << 5))    /* PB5 / TIM3_CH2 */
#define LED_G_PIN       ((uint32_t)(1UL << 0))    /* PB0 / TIM3_CH3 */
#define LED_B_PIN       ((uint32_t)(1UL << 1))    /* PB1 / TIM3_CH4 */

#define PWM_PERIOD      ((uint32_t)256UL)         /* TIM3 ARR = 255 */
#define BEEP_TIM_ARR    ((uint32_t)35999UL)       /* 72MHz/36000 = 2kHz */
#define BEEP_TIM_CCR    ((uint32_t)18000UL)       /* 50% 占空比 */

#define EXTI0_LINE      ((uint32_t)(1UL << 0))
#define EXTI13_LINE     ((uint32_t)(1UL << 13))
#define EXTI_SRC_PA     ((uint32_t)0x0UL)
#define EXTI_SRC_PC     ((uint32_t)0x2UL)
#define EXTI0_IRQn      ((uint32_t)6UL)           /* ISER0 bit6  */
#define USART1_IRQn     ((uint32_t)37UL)          /* ISER1 bit5  */
#define EXTI15_10_IRQn  ((uint32_t)40UL)          /* ISER1 bit8  */
#define ISR_PRIO        ((uint8_t)(5UL << 4))     /* 与 configMAX_SYSCALL_INTERRUPT_PRIORITY 一致 */

#define USART_BRR_115200 ((uint32_t)0x271UL)
#define USART_SR_RXNE    ((uint32_t)(1UL << 5))
#define USART_SR_TXE     ((uint32_t)(1UL << 7))
#define USART_CR1_UE     ((uint32_t)(1UL << 13))
#define USART_CR1_TE     ((uint32_t)(1UL << 3))
#define USART_CR1_RE     ((uint32_t)(1UL << 2))
#define USART_CR1_RXNEIE ((uint32_t)(1UL << 5))
#define USART_CR1_TXEIE  ((uint32_t)(1UL << 7))

/* ---------------- FreeRTOS 共享对象（由 main.c 创建） ----------------
 * 五个任务按功能划分，彼此不直接调用对方、不直接抢占硬件：
 *   控制任务(按键/串口) --队列--> 执行任务(LED/蜂鸣器)
 *   ISR --队列--> 对应控制任务；所有打印用 g_print_mutex 保护整行。
 */
#define TASK_COUNT      5U
extern TaskHandle_t        g_task[TASK_COUNT];   /* 0..4 五个任务句柄 */
extern QueueHandle_t       g_uart_q;             /* USART1 ISR -> 串口控制任务 */
extern QueueHandle_t       g_key_q;              /* EXTI ISR   -> 按键控制任务 */
extern QueueHandle_t       g_led_q;              /* 控制任务   -> LED 任务 */
extern QueueHandle_t       g_beep_q;             /* 控制任务   -> 蜂鸣器任务 */
extern SemaphoreHandle_t   g_hw_mutex;           /* RGB / TIM1 寄存器写保护 */
extern SemaphoreHandle_t   g_print_mutex;        /* 串口整行打印不交错 */

/* ---------------- 任务间统一命令（FreeRTOS 队列传递） ---------------- */
#define CMD_LED_RAINBOW_TOGGLE  0x11U  /* K1：七色循环 开/关 */
#define CMD_LED_BLINK_ON        0x12U  /* '1'：进入 500ms 亮/灭交替 */
#define CMD_LED_OFF             0x13U  /* '2'/'0'：灭灯 */
#define CMD_BEEP_TOGGLE         0x21U  /* K2：按一下响，再按一下不响 */
#define CMD_BEEP_ON             0x22U  /* '3'：蜂鸣器常响 */
#define CMD_BEEP_OFF            0x23U  /* '4'/'0'：蜂鸣器停 */
#define CMD_BEEP_SOS_DEMO       0x24U  /* 's'：播放一次 SOS 演示后自动静音 */

extern volatile uint8_t    g_beep_on_state;
extern const uint8_t       g_rainbow[7][3];   /* 红橙黄绿青蓝紫 */

/* ---------------- 底层接口 ---------------- */
void     bsp_init(void);
void     rgb_set(uint8_t red, uint8_t green, uint8_t blue);
void     beep_set(uint8_t on);
void     uart_puts(const char *s);
void     uart_put_u8(uint8_t v);
void     dwt_init(void);
uint32_t dwt_cycles(void);

/* 五个功能任务入口（各自一个独立 .c 子文件） */
void task_key(void *arg);
void task_uart(void *arg);
void task_led(void *arg);
void task_beep(void *arg);
void task_dht11(void *arg);

#endif /* BSP_H */
