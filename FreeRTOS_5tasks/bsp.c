/*
 * bsp.c —— 板级支持包：时钟、GPIO、TIM1/TIM3 PWM、USART1、EXTI、DWT
 *
 * 与裸机版最大的不同：SysTick 不再由本文件配置为 500ms 中断，而是由
 * FreeRTOS 内核 (vPortSetupTimerInterrupt) 配置为 1kHz 心跳；五个任务用
 * vTaskDelay / vTaskDelayUntil / 队列 / 互斥量在这个节拍上协同工作。
 *
 * USART1 与 EXTI 中断里只做最小动作并用 xQueueSendFromISR 通知对应任务，
 * 符合 FreeRTOS 的 ISR 设计规范（中断优先级 5 <= configMAX_SYSCALL...）。
 */
#include "bsp.h"

/* ---------------- FreeRTOS 共享对象 ---------------- */
TaskHandle_t        g_task[TASK_COUNT] = { NULL, NULL, NULL, NULL, NULL };
QueueHandle_t       g_uart_q = NULL;
QueueHandle_t       g_key_q  = NULL;
SemaphoreHandle_t   g_hw_mutex = NULL;

volatile uint8_t    g_led_mode     = LED_OFF_MODE;
volatile uint8_t    g_beep_on_state = 0U;
volatile uint8_t    g_sos_enable    = 1U;

const uint8_t g_rainbow[7][3] =
{
    { 255U,   0U,   0U },   /* 红 */
    { 255U, 128U,   0U },   /* 橙 */
    { 255U, 255U,   0U },   /* 黄 */
    {   0U, 255U,   0U },   /* 绿 */
    {   0U, 255U, 255U },   /* 青 */
    {   0U,   0U, 255U },   /* 蓝 */
    { 128U,   0U, 255U }    /* 紫 */
};

/* 任务挂起状态由管理器唯一维护，避免对同一任务重复 vTaskSuspend */
static uint8_t      s_t1_suspended = 0U;
static uint8_t      s_t2_suspended = 0U;

/* ---------------- 串口发送环形缓冲 ---------------- */
#define TX_BUF_SIZE   512UL
static volatile uint8_t  g_tx_buf[TX_BUF_SIZE];
static volatile uint32_t g_tx_head;
static volatile uint32_t g_tx_tail;

static void tx_push(uint8_t c)
{
    uint32_t next = (g_tx_head + 1UL) & (TX_BUF_SIZE - 1UL);
    if (next != g_tx_tail)
    {
        g_tx_buf[g_tx_head] = c;
        g_tx_head = next;
    }
}

/* ---------------- 系统时钟：HSE 8MHz -> PLL x9 -> 72MHz ----------------
 * 由 startup_stm32f10x_hd.s 的 Reset_Handler 在 main() 之前调用。
 */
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

/* ---------------- GPIO ---------------- */
static void gpio_init(void)
{
    RCC->APB2ENR |= AFIO_EN | GPIOA_EN | GPIOB_EN | GPIOC_EN | GPIOE_EN;

    /* PA0 / K1：输入浮空（0x4），CRL[3:0] */
    GPIOA->CRL &= ~((uint32_t)0xFUL);
    GPIOA->CRL |=  ((uint32_t)0x4UL);

    /* PA8 / TIM1_CH1：复用推挽 50MHz（0xB），CRH[3:0] */
    GPIOA->CRH &= ~((uint32_t)0xFUL);
    GPIOA->CRH |=  ((uint32_t)0xBUL);

    /* PC13 / K2：输入浮空，CRH[23:20] */
    GPIOC->CRH &= ~((uint32_t)0xFUL << 20);
    GPIOC->CRH |=  ((uint32_t)0x4UL << 20);

    /* RGB 三脚先置高(熄灭)再配推挽输出，避免上电闪亮 */
    GPIOB->BSRR = LED_R_PIN | LED_G_PIN | LED_B_PIN;
    GPIOB->CRL &= ~(((uint32_t)0xFUL << 0) |
                    ((uint32_t)0xFUL << 4) |
                    ((uint32_t)0xFUL << 20));
    GPIOB->CRL |=  (((uint32_t)0x2UL << 0) |
                    ((uint32_t)0x2UL << 4) |
                    ((uint32_t)0x2UL << 20));
}

/* TIM3_CH2 在 PB5 需要部分重映射，三路 PWM 驱动共阳极 RGB */
static void tim3_pwm_init(void)
{
    RCC->APB2ENR |= AFIO_EN;
    RCC->APB1ENR |= TIM3_EN;

    AFIO->MAPR &= ~((uint32_t)(0x3UL << 10));
    AFIO->MAPR |= TIM3_PARTIAL_REMAP;

    TIM3->PSC  = 0UL;
    TIM3->ARR  = PWM_PERIOD - 1UL;
    TIM3->CCR2 = 0UL;
    TIM3->CCR3 = 0UL;
    TIM3->CCR4 = 0UL;

    /* CH2 在 CCMR1，CH3/CH4 在 CCMR2 */
    TIM3->CCMR1 = ((uint32_t)6UL << 12) | ((uint32_t)1UL << 11);
    TIM3->CCMR2 = ((uint32_t)6UL << 12) | ((uint32_t)1UL << 11) |
                  ((uint32_t)6UL << 4)  | ((uint32_t)1UL << 3);

    /* CCxP=1 低有效，适配共阳极 LED：CCR 直接等于亮度 */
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

/* TIM1_CH1 (PA8) 硬件 PWM 2kHz 驱动无源蜂鸣器 */
static void tim1_beep_init(void)
{
    RCC->APB2ENR |= TIM1_EN;

    TIM1->CR1  = 0UL;
    TIM1->PSC  = 0UL;
    TIM1->ARR  = BEEP_TIM_ARR;
    TIM1->CCR1 = 0UL;
    TIM1->CCMR1 = ((uint32_t)6UL << 4) | ((uint32_t)1UL << 3);
    TIM1->CCER  = ((uint32_t)1UL << 0);
    TIM1->BDTR  = ((uint32_t)1UL << 15);  /* MOE=1：高级定时器主输出使能 */
    TIM1->EGR   = 1UL;
    TIM1->CR1   = ((uint32_t)1UL << 7) | ((uint32_t)1UL << 0);
}

/* DWT->CYCCNT：72MHz 周期计数器，供 DHT11 微秒计时，不占 SysTick */
void dwt_init(void)
{
    DEMCR |= ((uint32_t)1UL << 24);
    DWT_CYCCNT = 0UL;
    DWT_CTRL |= 1UL;
}

uint32_t dwt_cycles(void)
{
    return DWT_CYCCNT;
}

static void nvic_prio_set(uint32_t irq)
{
    NVIC_IPR_BASE[irq] = ISR_PRIO;
}

static void exti_key_init(void)
{
    RCC->APB2ENR |= AFIO_EN;

    AFIO->EXTICR1 &= ~((uint32_t)0xFUL);
    AFIO->EXTICR1 |=  (EXTI_SRC_PA << 0);
    AFIO->EXTICR4 &= ~((uint32_t)0xFUL << 4);
    AFIO->EXTICR4 |=  (EXTI_SRC_PC << 4);

    EXTI->RTSR |=  EXTI0_LINE | EXTI13_LINE;
    EXTI->FTSR &= ~(EXTI0_LINE | EXTI13_LINE);
    EXTI->IMR  |=  EXTI0_LINE | EXTI13_LINE;
    EXTI->PR    =  EXTI0_LINE | EXTI13_LINE;

    nvic_prio_set(EXTI0_IRQn);
    nvic_prio_set(EXTI15_10_IRQn);
    NVIC_ISER0 = (1UL << (EXTI0_IRQn & 0x1FUL));
    NVIC_ISER1 = (1UL << ((EXTI15_10_IRQn - 32UL) & 0x1FUL));
}

static void usart1_init(void)
{
    RCC->APB2ENR |= USART1_EN;

    GPIOA->CRH &= ~(((uint32_t)0xFUL << 4) | ((uint32_t)0xFUL << 8));
    GPIOA->CRH |=  (((uint32_t)0xBUL << 4) | ((uint32_t)0x4UL << 8));

    g_tx_head = 0UL;
    g_tx_tail = 0UL;

    USART1->BRR = USART_BRR_115200;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    nvic_prio_set(USART1_IRQn);
    NVIC_ISER1 = (1UL << (USART1_IRQn - 32UL));
}

void bsp_init(void)
{
    gpio_init();
    tim3_pwm_init();
    tim1_beep_init();
    rgb_gpio_to_af();
    dwt_init();
    exti_key_init();
    usart1_init();
}

/* ---------------- 底层硬件操作（任务上下文） ---------------- */
void rgb_set(uint8_t red, uint8_t green, uint8_t blue)
{
    xSemaphoreTake(g_hw_mutex, portMAX_DELAY);
    TIM3->CCR2 = (uint32_t)red;
    TIM3->CCR3 = (uint32_t)green;
    TIM3->CCR4 = (uint32_t)blue;
    xSemaphoreGive(g_hw_mutex);
}

void beep_set(uint8_t on)
{
    xSemaphoreTake(g_hw_mutex, portMAX_DELAY);
    if (on != 0U)
    {
        TIM1->CCR1 = BEEP_TIM_CCR;
        g_beep_on_state = 1U;
    }
    else
    {
        TIM1->CCR1 = 0UL;
        g_beep_on_state = 0U;
    }
    TIM1->EGR = 1UL;
    xSemaphoreGive(g_hw_mutex);
}

/* 任务侧发送：短临界区内整串入缓冲，然后打开发送中断 */
void uart_puts(const char *s)
{
    taskENTER_CRITICAL();
    while (*s != '\0')
    {
        tx_push((uint8_t)*s);
        s++;
    }
    USART1->CR1 |= USART_CR1_TXEIE;
    taskEXIT_CRITICAL();
}

/* 十进制输出：逐次减 10，不用 / 和 %（Cortex-M3 无 UDIV/SDIV） */
void uart_put_u8(uint8_t v)
{
    uint8_t tens = 0U;
    uint8_t rest = v;
    char buf[4];
    uint32_t n = 0UL;

    while (rest >= 10U)
    {
        rest -= 10U;
        tens++;
    }
    if (tens != 0U)
    {
        buf[n] = (char)('0' + (char)tens);
        n++;
    }
    buf[n] = (char)('0' + (char)rest);
    n++;
    buf[n] = '\0';
    uart_puts(buf);
}

/* ---------------- 管理器：FreeRTOS 对五个任务的统一仲裁 ---------------- */
static void t1_suspend(void)
{
    if ((s_t1_suspended == 0U) && (g_task[0] != NULL))
    {
        vTaskSuspend(g_task[0]);
        s_t1_suspended = 1U;
    }
}

static void t2_suspend(void)
{
    if ((s_t2_suspended == 0U) && (g_task[1] != NULL))
    {
        vTaskSuspend(g_task[1]);
        s_t2_suspended = 1U;
    }
}

static void t2_resume(void)
{
    if ((s_t2_suspended != 0U) && (g_task[1] != NULL))
    {
        vTaskResume(g_task[1]);
        s_t2_suspended = 0U;
    }
}

void mgr_led_rainbow_on(void)
{
    g_led_mode = LED_OFF_MODE;
    rgb_set(0U, 0U, 0U);
    t2_resume();
    g_led_mode = LED_RAINBOW;
}

void mgr_led_blink_on(void)
{
    g_led_mode = LED_OFF_MODE;
    rgb_set(0U, 0U, 0U);
    t2_suspend();
    g_led_mode = LED_BLINK;
}

void mgr_led_off(void)
{
    g_led_mode = LED_OFF_MODE;
    rgb_set(0U, 0U, 0U);
    t2_suspend();
}

void mgr_beep_on(void)
{
    g_sos_enable = 0U;
    t1_suspend();
    beep_set(1U);
}

void mgr_beep_off(void)
{
    g_sos_enable = 0U;
    t1_suspend();
    beep_set(0U);
}

void mgr_all_off(void)
{
    mgr_led_off();
    mgr_beep_off();
}

uint8_t mgr_beep_is_on(void)
{
    return g_beep_on_state;
}

/* ---------------- USART1 中断 (IRQ37)：接收 -> 队列 / 回显 + 发送 ---------------- */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    BaseType_t hpw = pdFALSE;

    if ((sr & USART_SR_RXNE) != 0UL)
    {
        uint8_t c = (uint8_t)USART1->DR;
        tx_push(c);                                   /* 发什么回什么 */
        if (g_uart_q != NULL)
        {
            xQueueSendFromISR(g_uart_q, &c, &hpw);    /* 交给任务4 解析 */
        }
    }

    if ((sr & USART_SR_TXE) != 0UL)
    {
        if (g_tx_head != g_tx_tail)
        {
            USART1->DR = (uint32_t)g_tx_buf[g_tx_tail];
            g_tx_tail = (g_tx_tail + 1UL) & (TX_BUF_SIZE - 1UL);
        }
        else
        {
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }

    portEND_SWITCHING_ISR(hpw);
}

/* ---------------- EXTI0：K1 (PA0) ---------------- */
void EXTI0_IRQHandler(void)
{
    uint8_t ev = 1U;
    BaseType_t hpw = pdFALSE;

    EXTI->PR  = EXTI0_LINE;
    EXTI->IMR &= ~EXTI0_LINE;                 /* 交给任务3 消抖后再重新使能 */
    if (g_key_q != NULL)
    {
        xQueueSendFromISR(g_key_q, &ev, &hpw);
    }
    portEND_SWITCHING_ISR(hpw);
}

/* ---------------- EXTI15_10：K2 (PC13 -> EXTI13) ---------------- */
void EXTI15_10_IRQHandler(void)
{
    uint8_t ev = 2U;
    BaseType_t hpw = pdFALSE;

    EXTI->PR  = EXTI13_LINE;
    EXTI->IMR &= ~EXTI13_LINE;
    if (g_key_q != NULL)
    {
        xQueueSendFromISR(g_key_q, &ev, &hpw);
    }
    portEND_SWITCHING_ISR(hpw);
}
