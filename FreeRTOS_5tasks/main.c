/*
 * main.c —— 野火"指南者" STM32F103VET6 / FreeRTOS 五功能单文件工程
 *
 * 【一个文件里同时实现五个功能，由 FreeRTOS 操作系统统一调度控制】
 *   1. 按键控制   task_key   : K1 切七色灯、K2 切蜂鸣器，两者独立
 *   2. 串口控制   task_uart  : 115200 8N1 回显 + 1/2/3/4/0 命令
 *   3. LED 七色灯 task_led   : 上电灭灯，K1 第一下开红橙黄绿青蓝紫循环、再按关；
 *                             命令 1 进入精准 500ms 亮灭
 *   4. 蜂鸣器响应 task_beep  : K2 按一下响、再按一下不响；上电静音
 *                              （滴滴滴三下 + SOS 演示改由串口 's' 触发一次）
 *   5. DHT11      task_dht11 : OUT -> E6 / JP4 pin6 IO2 (PE6)，每 2s 打印教室温湿度
 *
 * 【FreeRTOS 如何"控制"这五个功能】
 *   - main() 极简入口：BSP_Init() -> xTaskCreate(AppTaskCreate) -> vTaskStartScheduler()；
 *     启动任务在临界区里创建 6 个 IPC 对象与 5 个功能任务后自删（RTOS 标准范式）；
 *   - ISR(USART1/EXTI) 用 xQueueSendFromISR 把事件投递给控制任务；
 *   - 控制任务(按键/串口)只发消息：g_led_q / g_beep_q，绝不直接碰硬件；
 *   - 执行任务(LED/蜂鸣器)各自独占外设，用 vTaskDelayUntil 的 10ms 节拍
 *     驱动时序（SysTick 由内核配成 1kHz），DHT11 任务独立每 2s 采样；
 *   - g_hw_mutex 保护 TIM1/TIM3 寄存器写，g_print_mutex 保证串口整行不交错。
 *
 * 时钟 HSE 8MHz -> PLL x9 -> 72MHz；SysTick 1kHz 内核心跳(LOAD=71999)。
 * 内核源码副本已针对 Cortex-M3 无 UDIV/SDIV 打补丁，禁止运行时 "/" 与 "%"。
 */
#include "bsp.h"

/* 与示例工程命名保持一致：仅在本文件内做别名，不改变底层实现。
 * BSP_Init() -> 本工程的 bsp_init()；printf -> 本工程的串口字符串输出，
 * 避免引入 stdio / MicroLib，和示例的"极简入口"写法完全对齐。 */
#define BSP_Init()   bsp_init()
#define printf       uart_puts

/* ==================== bsp.c ==================== */
/* ---------------- FreeRTOS 共享对象 ---------------- */
TaskHandle_t        g_task[TASK_COUNT] = { NULL, NULL, NULL, NULL, NULL };
QueueHandle_t       g_uart_q = NULL;
QueueHandle_t       g_key_q  = NULL;
QueueHandle_t       g_led_q  = NULL;
QueueHandle_t       g_beep_q = NULL;
SemaphoreHandle_t   g_hw_mutex = NULL;
SemaphoreHandle_t   g_print_mutex = NULL;

volatile uint8_t    g_beep_on_state = 0U;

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

/* ==================== task_key.c ==================== */
#define KEY_DEBOUNCE_MS   30UL
#define KEY_RELEASE_MS    10UL

void task_key(void *arg)
{
    uint8_t ev;

    (void)arg;

    for (;;)
    {
        if (xQueueReceive(g_key_q, &ev, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        vTaskDelay(KEY_DEBOUNCE_MS);

        if (ev == 1U)
        {
            uint8_t cmd = CMD_LED_RAINBOW_TOGGLE;
            /* EXTI 上升沿已确认按键，不再二次采样电平：短按也不会被消抖吞掉 */
            xQueueSend(g_led_q, &cmd, 0UL);
            while ((GPIOA->IDR & KEY1_PIN) != 0UL)
            {
                vTaskDelay(KEY_RELEASE_MS);
            }
            EXTI->PR  = EXTI0_LINE;
            EXTI->IMR |= EXTI0_LINE;
        }
        else
        {
            uint8_t cmd = CMD_BEEP_TOGGLE;
            xQueueSend(g_beep_q, &cmd, 0UL);
            while ((GPIOC->IDR & KEY2_PIN) != 0UL)
            {
                vTaskDelay(KEY_RELEASE_MS);
            }
            EXTI->PR  = EXTI13_LINE;
            EXTI->IMR |= EXTI13_LINE;
        }

        vTaskDelay(50UL);
    }
}

/* ==================== task_uart.c ==================== */
static void uart_print_banner(void)
{
    uart_puts("\r\n");
    uart_puts("================================\r\n");
    uart_puts(" STM32F103VET6  FreeRTOS 5 FUNC\r\n");
    uart_puts(" KEY / UART / LED / BEEP / DHT11\r\n");
    uart_puts(" SysTick 1kHz -> LED ON 500ms/OFF 500ms\r\n");
    uart_puts(" 1 = LED ON   2 = LED OFF\r\n");
    uart_puts(" 3 = BEEP ON  4 = BEEP OFF\r\n");
    uart_puts(" 0 = ALL OFF\r\n");
    uart_puts(" K1 = LED RAINBOW ON/OFF (press once ON, again OFF)\r\n");
    uart_puts(" K2 = BEEP ON/OFF (press once ON, again OFF)\r\n");
    uart_puts(" s = SOS demo once (3 short / 3 long / 3 short)\r\n");
    uart_puts(" DHT11 OUT -> E6 / JP4 pin6 IO2 (PE6)\r\n");
    uart_puts(" DHT11 TEMP/HUMI every 2s (PE6/JP4)\r\n");
    uart_puts("================================\r\n");
    uart_puts(" CCCC  H   H   AAA   M   M\r\n");
    uart_puts("C      H   H  A   A  MM MM\r\n");
    uart_puts("C      HHHHH  AAAAA  M M M\r\n");
    uart_puts("C      H   H  A   A  M   M\r\n");
    uart_puts(" CCCC  H   H  A   A  M   M\r\n");
    uart_puts("================================\r\n");
    uart_puts("READY - send 1=LED ON 2=LED OFF 3=BEEP ON 4=BEEP OFF 0=ALL OFF\r\n");
    uart_puts("\r\n");
}

void task_uart(void *arg)
{
    uint8_t c;
    uint8_t cmd;

    (void)arg;

    xSemaphoreTake(g_print_mutex, portMAX_DELAY);
    uart_print_banner();
    xSemaphoreGive(g_print_mutex);

    for (;;)
    {
        if (xQueueReceive(g_uart_q, &c, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        switch (c)
        {
            case '1':
                cmd = CMD_LED_BLINK_ON;
                xQueueSend(g_led_q, &cmd, 0UL);
                break;
            case '2':
                cmd = CMD_LED_OFF;
                xQueueSend(g_led_q, &cmd, 0UL);
                break;
            case '3':
                cmd = CMD_BEEP_ON;
                xQueueSend(g_beep_q, &cmd, 0UL);
                break;
            case '4':
                cmd = CMD_BEEP_OFF;
                xQueueSend(g_beep_q, &cmd, 0UL);
                break;
            case 's':
            case 'S':
                cmd = CMD_BEEP_SOS_DEMO;
                xQueueSend(g_beep_q, &cmd, 0UL);
                break;
            case '0':
                cmd = CMD_LED_OFF;
                xQueueSend(g_led_q, &cmd, 0UL);
                cmd = CMD_BEEP_OFF;
                xQueueSend(g_beep_q, &cmd, 0UL);
                break;
            default:
                break;
        }
    }
}

/* ==================== task_led.c ==================== */
#define LED_TICK_MS         10UL
#define RAINBOW_ON_TICKS   40UL    /* 400ms */
#define RAINBOW_GAP_TICKS  8UL     /* 80ms  */
#define BLINK_HALF_TICKS   50UL    /* 500ms */

#define LED_MODE_OFF        0U
#define LED_MODE_RAINBOW    1U
#define LED_MODE_BLINK      2U

void task_led(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    uint8_t  mode   = LED_MODE_OFF;       /* 上电灭灯：K1 第一下必定亮 */
    uint8_t  idx    = 0U;
    uint8_t  rphase = 0U;                /* 0=亮相位 1=灭相位 */
    uint8_t  lit    = 1U;
    uint32_t racc   = 0UL;
    uint32_t bacc   = 0UL;
    uint8_t  cmd;

    (void)arg;

    rgb_set(0U, 0U, 0U);                 /* 上电先熄灭，等 K1 第一下开 */

    for (;;)
    {
        while (xQueueReceive(g_led_q, &cmd, 0UL) == pdTRUE)
        {
            switch (cmd)
            {
                case CMD_LED_RAINBOW_TOGGLE:
                    if (mode == LED_MODE_RAINBOW)
                    {
                        mode = LED_MODE_OFF;
                        rgb_set(0U, 0U, 0U);
                    }
                    else
                    {
                        mode   = LED_MODE_RAINBOW;
                        idx    = 0U;
                        rphase = 0U;
                        racc   = 0UL;
                        rgb_set(g_rainbow[0][0], g_rainbow[0][1], g_rainbow[0][2]);
                        idx = 1U;
                    }
                    break;
                case CMD_LED_BLINK_ON:
                    mode = LED_MODE_BLINK;
                    bacc = 0UL;
                    lit  = 1U;
                    idx  = 0U;
                    rgb_set(g_rainbow[0][0], g_rainbow[0][1], g_rainbow[0][2]);
                    idx = 1U;
                    break;
                case CMD_LED_OFF:
                    mode = LED_MODE_OFF;
                    rgb_set(0U, 0U, 0U);
                    break;
                default:
                    break;
            }
        }

        vTaskDelayUntil(&last, LED_TICK_MS);

        if (mode == LED_MODE_RAINBOW)
        {
            racc++;
            if ((rphase == 0U) && (racc >= RAINBOW_ON_TICKS))
            {
                racc   = 0UL;
                rphase = 1U;
                rgb_set(0U, 0U, 0U);
            }
            else if ((rphase == 1U) && (racc >= RAINBOW_GAP_TICKS))
            {
                racc   = 0UL;
                rphase = 0U;
                rgb_set(g_rainbow[idx][0], g_rainbow[idx][1], g_rainbow[idx][2]);
                idx++;
                if (idx >= 7U) { idx = 0U; }
            }
        }
        else if (mode == LED_MODE_BLINK)
        {
            bacc++;
            if (bacc >= BLINK_HALF_TICKS)
            {
                bacc = 0UL;
                if (lit == 0U)
                {
                    lit = 1U;
                    rgb_set(g_rainbow[idx][0], g_rainbow[idx][1], g_rainbow[idx][2]);
                    idx++;
                    if (idx >= 7U) { idx = 0U; }
                }
                else
                {
                    lit = 0U;
                    rgb_set(0U, 0U, 0U);
                }
            }
        }
        else
        {
            racc = 0UL;
            bacc = 0UL;
        }
    }
}

/* ==================== task_beep.c ==================== */
#define BEEP_TICK_MS   10UL

typedef struct
{
    uint8_t  on;      /* 1 = 响，0 = 停 */
    uint16_t ticks;   /* 持续多少个 10ms 节拍 */
} BeepStep;

/* 滴滴滴三下(100/120ms x3) -> 三短(120/120ms x3) -> 三长(400/120ms x3)
 * -> 三短 -> 停 3s（完整一轮）。旧功能保留，但改为串口 's' 触发一次演示，
 * 不再上电自动循环，避免抢掉 K2 的"按一下响、再按一下不响"开关。 */
static const BeepStep sos_seq[] =
{
    { 1U, 10U }, { 0U, 12U }, { 1U, 10U }, { 0U, 12U }, { 1U, 10U }, { 0U, 12U },
    { 0U, 50U },
    { 1U, 12U }, { 0U, 12U }, { 1U, 12U }, { 0U, 12U }, { 1U, 12U }, { 0U, 12U },
    { 0U, 25U },
    { 1U, 40U }, { 0U, 12U }, { 1U, 40U }, { 0U, 12U }, { 1U, 40U }, { 0U, 12U },
    { 0U, 25U },
    { 1U, 12U }, { 0U, 12U }, { 1U, 12U }, { 0U, 12U }, { 1U, 12U }, { 0U, 12U },
    { 0U, 300U }
};

#define SOS_STEPS   ((uint32_t)(sizeof(sos_seq) / sizeof(sos_seq[0])))

#define BEEP_MODE_MANUAL  0U   /* 默认：静音，由 K2 / 串口命令开关 */
#define BEEP_MODE_SOS     1U   /* 仅串口 's' 触发的一次性 SOS 演示 */

void task_beep(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    uint8_t  mode = BEEP_MODE_MANUAL;
    uint8_t  manual_on = 0U;   /* 唯一开关状态：0 = 不响，1 = 响 */
    uint32_t step = 0UL;
    uint32_t step_ticks = 0UL;
    uint8_t  cmd;

    (void)arg;

    beep_set(0U);              /* 上电静音：第一次按 K2 才响 */

    for (;;)
    {
        while (xQueueReceive(g_beep_q, &cmd, 0UL) == pdTRUE)
        {
            switch (cmd)
            {
                case CMD_BEEP_TOGGLE:
                    /* K2：按一下响，再按一下不响，与 SOS 演示彻底解耦 */
                    mode = BEEP_MODE_MANUAL;
                    manual_on ^= 1U;
                    beep_set(manual_on);
                    xSemaphoreTake(g_print_mutex, portMAX_DELAY);
                    if (manual_on != 0U) { uart_puts("BEEP ON  (K2 toggle)\r\n"); }
                    else                 { uart_puts("BEEP OFF (K2 toggle)\r\n"); }
                    xSemaphoreGive(g_print_mutex);
                    break;
                case CMD_BEEP_ON:
                    mode = BEEP_MODE_MANUAL;
                    manual_on = 1U;
                    beep_set(1U);
                    break;
                case CMD_BEEP_OFF:
                    mode = BEEP_MODE_MANUAL;
                    manual_on = 0U;
                    beep_set(0U);
                    break;
                case CMD_BEEP_SOS_DEMO:
                    mode = BEEP_MODE_SOS;
                    manual_on = 0U;
                    step = 0UL;
                    step_ticks = 0UL;
                    beep_set(sos_seq[0].on);
                    break;
                default:
                    break;
            }
        }

        vTaskDelayUntil(&last, BEEP_TICK_MS);

        if (mode != BEEP_MODE_SOS) { continue; }

        step_ticks++;
        if (step_ticks >= (uint32_t)sos_seq[step].ticks)
        {
            step_ticks = 0UL;
            step++;
            if (step >= SOS_STEPS)
            {
                /* 一轮 SOS 播完自动静音回手动模式，K2 开关继续生效 */
                step = 0UL;
                mode = BEEP_MODE_MANUAL;
                manual_on = 0U;
                beep_set(0U);
            }
            else
            {
                beep_set(sos_seq[step].on);
            }
        }
    }
}

/* ==================== task_dht11.c ==================== */
#define DHT_20MS        ((uint32_t)1440000UL)  /* 72MHz * 20ms */
#define DHT_200US       ((uint32_t)14400UL)    /* 各段电平等待超时 */
#define DHT_ONE_MIN     ((uint32_t)3600UL)     /* 50us：0/1 分界 */
#define DHT_RES_LOW_MIN ((uint32_t)3600UL)
#define DHT_RES_LOW_MAX ((uint32_t)9360UL)     /* 130us */
#define DHT_RES_HIGH_MIN ((uint32_t)3600UL)
#define DHT_RES_HIGH_MAX ((uint32_t)9360UL)

static uint32_t s_dht_mask;
static uint32_t s_dht_shift;
static uint8_t  s_dht_sel;        /* 0 = PE6(E6/JP4 IO2)，1 = PE4(E4) */
static uint8_t  s_dht_shown_sel;

static void dht_select(uint8_t sel)
{
    if (sel == 0U)
    {
        s_dht_mask  = (1UL << 6);   /* PE6 = E6 / JP4 pin6 IO2 */
        s_dht_shift = 24UL;         /* GPIOE_CRL[27:24] */
    }
    else
    {
        s_dht_mask  = (1UL << 4);   /* PE4 = E4 排针 */
        s_dht_shift = 16UL;         /* GPIOE_CRL[19:16] */
    }
}

static void dht_bus_release(void)
{
    GPIOE->BSRR = s_dht_mask;
    GPIOE->CRL &= ~((uint32_t)0xFUL << s_dht_shift);
    GPIOE->CRL |=  ((uint32_t)0x8UL << s_dht_shift);  /* 输入上拉 */
}

static void dht_bus_low(void)
{
    GPIOE->BRR = s_dht_mask;
    GPIOE->CRL &= ~((uint32_t)0xFUL << s_dht_shift);
    GPIOE->CRL |=  ((uint32_t)0x3UL << s_dht_shift);  /* 推挽输出 50MHz */
}

static void dht_delay_cycles(uint32_t cycles)
{
    uint32_t start = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - start) < cycles) { }
}

static int dht_wait_level(uint32_t level, uint32_t timeout_cycles)
{
    uint32_t start = DWT_CYCCNT;
    while (((GPIOE->IDR & s_dht_mask) != 0UL) != (level != 0UL))
    {
        if ((uint32_t)(DWT_CYCCNT - start) >= timeout_cycles) { return 0; }
    }
    return 1;
}

static int dht_measure_level(uint32_t level, uint32_t timeout_cycles, uint32_t *elapsed)
{
    uint32_t start;

    if (dht_wait_level(level, timeout_cycles) == 0) { return 0; }
    start = DWT_CYCCNT;
    while (((GPIOE->IDR & s_dht_mask) != 0UL) == (level != 0UL))
    {
        if ((uint32_t)(DWT_CYCCNT - start) >= timeout_cycles) { return 0; }
    }
    *elapsed = (uint32_t)(DWT_CYCCNT - start);
    return 1;
}

static int dht11_read(uint8_t *buf)
{
    uint32_t i, dur, sum;
    uint8_t  byte, idx;

    dht_bus_low();
    dht_delay_cycles(DHT_20MS);
    dht_bus_release();

    if (dht_measure_level(0UL, DHT_200US, &dur) == 0) { return 0; }
    if ((dur < DHT_RES_LOW_MIN) || (dur > DHT_RES_LOW_MAX)) { return 0; }
    if (dht_measure_level(1UL, DHT_200US, &dur) == 0) { return 0; }
    if ((dur < DHT_RES_HIGH_MIN) || (dur > DHT_RES_HIGH_MAX)) { return 0; }

    byte = 0U;
    idx  = 0U;
    for (i = 0UL; i < 40UL; i++)
    {
        if (dht_measure_level(0UL, DHT_200US, &dur) == 0) { return 0; }
        if (dht_measure_level(1UL, DHT_200US, &dur) == 0) { return 0; }
        byte <<= 1;
        if (dur > DHT_ONE_MIN) { byte |= 1U; }
        if ((i & 7UL) == 7UL)
        {
            buf[idx] = byte;
            idx++;
            byte = 0U;
        }
    }

    sum = ((uint32_t)buf[0] + (uint32_t)buf[1] +
           (uint32_t)buf[2] + (uint32_t)buf[3]) & 0xFFUL;
    if (sum != (uint32_t)buf[4]) { return 0; }
    return 1;
}

static void dht_print_value(const uint8_t *d)
{
    uint8_t humi_int = d[0];
    uint8_t humi_dec = d[1];
    uint8_t temp_int = d[2];
    uint8_t temp_dec = (uint8_t)(d[3] & 0x7FU);

    xSemaphoreTake(g_print_mutex, portMAX_DELAY);
    uart_puts("[CLASSROOM] TEMP: ");
    if ((d[3] & 0x80U) != 0U) { uart_puts("-"); }
    uart_put_u8(temp_int);
    uart_puts(".");
    uart_put_u8(temp_dec);
    uart_puts(" C   HUMI: ");
    uart_put_u8(humi_int);
    uart_puts(".");
    uart_put_u8(humi_dec);
    uart_puts(" %RH\r\n");
    xSemaphoreGive(g_print_mutex);
}

/* 读取期间屏蔽 3 个外部中断（不动 SysTick），配合 vTaskSuspendAll 保证时序 */
static void dht_irq_mask(void)
{
    NVIC_ICER0 = (1UL << (EXTI0_IRQn & 0x1FUL));
    NVIC_ICER1 = (1UL << ((EXTI15_10_IRQn - 32UL) & 0x1FUL)) |
                 (1UL << (USART1_IRQn - 32UL));
}

static void dht_irq_unmask(void)
{
    NVIC_ISER0 = (1UL << (EXTI0_IRQn & 0x1FUL));
    NVIC_ISER1 = (1UL << ((EXTI15_10_IRQn - 32UL) & 0x1FUL)) |
                 (1UL << (USART1_IRQn - 32UL));
}

static void classroom_sample(void)
{
    uint8_t d[5];
    uint8_t first  = s_dht_sel;
    uint8_t second = (s_dht_sel == 0U) ? 1U : 0U;
    uint8_t ok = 0U;

    vTaskSuspendAll();          /* 挂起调度器，但 SysTick 中断照常，节拍不丢 */
    dht_irq_mask();

    dht_select(first);
    if (dht11_read(d) != 0)
    {
        ok = 1U;
    }
    else
    {
        dht_select(second);
        if (dht11_read(d) != 0)
        {
            s_dht_sel = second;
            ok = 1U;
        }
        else
        {
            dht_select(first);
        }
    }

    dht_irq_unmask();
    xTaskResumeAll();

    if (ok == 0U)
    {
        xSemaphoreTake(g_print_mutex, portMAX_DELAY);
        uart_puts("DHT11 ERROR: no valid data on PE6(E6/JP4 IO2) or PE4(E4)\r\n");
        xSemaphoreGive(g_print_mutex);
        return;
    }

    if (s_dht_sel != s_dht_shown_sel)
    {
        xSemaphoreTake(g_print_mutex, portMAX_DELAY);
        if (s_dht_sel == 0U)
        {
            uart_puts("DHT11 OK: OUT = E6 / JP4 pin6 IO2 (PE6)\r\n");
        }
        else
        {
            uart_puts("DHT11 OK: OUT = E4 (PE4)\r\n");
        }
        s_dht_shown_sel = s_dht_sel;
        xSemaphoreGive(g_print_mutex);
    }

    dht_print_value(d);
}

void task_dht11(void *arg)
{
    TickType_t last;

    (void)arg;

    dht_select(0U);            /* 默认先试 E6 / JP4 pin6 IO2 (PE6) */
    s_dht_sel = 0U;
    s_dht_shown_sel = 0xFFU;

    last = xTaskGetTickCount();
    vTaskDelayUntil(&last, 2000UL);    /* 上电等待 2s，让 DHT11 稳定 */

    for (;;)
    {
        classroom_sample();
        vTaskDelayUntil(&last, 2000UL); /* 严格 2s 采样间隔 */
    }
}

/* ==================== main.c：极简入口（RTOS 标准范式） ====================
 * 参照示例：main() 只做 BSP_Init()、打印提示、创建一个 AppTaskCreate 启动任务，
 * 再 vTaskStartScheduler()；IPC 对象与 5 个功能任务由启动任务在临界区里创建。
 */
static TaskHandle_t AppTaskCreate_Handle = NULL;

/**
 * @brief 启动任务：在临界区里创建其余 5 个任务，然后自删
 */
static void AppTaskCreate(void *arg)
{
    (void)arg;

    taskENTER_CRITICAL();

    /* 6 个 IPC 对象：队列负责任务间通信，互斥量负责共享资源 */
    g_hw_mutex    = xSemaphoreCreateMutex();
    g_print_mutex = xSemaphoreCreateMutex();
    g_uart_q      = xQueueCreate(32UL, sizeof(uint8_t));
    g_key_q       = xQueueCreate(8UL,  sizeof(uint8_t));
    g_led_q       = xQueueCreate(8UL,  sizeof(uint8_t));
    g_beep_q      = xQueueCreate(8UL,  sizeof(uint8_t));

    configASSERT(g_hw_mutex    != NULL);
    configASSERT(g_print_mutex != NULL);
    configASSERT(g_uart_q      != NULL);
    configASSERT(g_key_q       != NULL);
    configASSERT(g_led_q       != NULL);
    configASSERT(g_beep_q      != NULL);

    /* 五个功能 = 五个 FreeRTOS 任务；控制类优先级高于执行类 */
    xTaskCreate(task_key,   "T_KEY",   160UL, NULL, 4U, &g_task[0]);
    xTaskCreate(task_uart,  "T_UART",  192UL, NULL, 4U, &g_task[1]);
    xTaskCreate(task_dht11, "T_DHT11", 192UL, NULL, 3U, &g_task[2]);
    xTaskCreate(task_led,   "T_LED",   192UL, NULL, 2U, &g_task[3]);
    xTaskCreate(task_beep,  "T_BEEP",  192UL, NULL, 2U, &g_task[4]);

    taskEXIT_CRITICAL();

    vTaskDelete(AppTaskCreate_Handle);      /* 创建完毕，启动任务自删 */
}

/**
  * @brief  主函数：极简入口（RTOS 标准范式）
  */
int main(void)
{
    BaseType_t xReturn = pdPASS;

    BSP_Init();

    printf("FreeRTOS 5 tasks: KEY / UART / LED / BEEP / DHT11\r\n");
    printf("KEY1 toggles LED, KEY2 toggles BEEP, type a char to echo,\r\n");

    /* 建启动任务：它在临界区里创建其余 5 个任务，然后自删 */
    xReturn = xTaskCreate((TaskFunction_t)AppTaskCreate,
                          (const char *)"AppTaskCreate",
                          (uint16_t)512,
                          (void *)NULL,
                          (UBaseType_t)1,
                          (TaskHandle_t *)&AppTaskCreate_Handle);

    if (pdPASS == xReturn)
    {
        vTaskStartScheduler();             /* 启动调度器——成功后永不返回 */
    }

    for (;;)
    {
    }
}
