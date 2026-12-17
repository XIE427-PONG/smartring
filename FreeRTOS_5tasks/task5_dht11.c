/*
 * 任务5 / 子文件 5 —— DHT11 读教室温湿度，串口助手显示
 *
 * 接线：DHT11 OUT -> E6（板上 JP4 第 6 脚 IO2 = MCU PE6），
 *       该网络就是原理图上 DHT11 座 U16 的 DATA，已有 R32(4.7K) 上拉到 3V3；
 *       固件兼容另一处常见接法 E4 排针(PE4)，自动识别并记住成功的脚。
 *       VCC -> JP4 第 12 脚 3V3，GND -> JP4 第 10 脚 GND。
 *
 * 协议（奥松 DHT11 说明书）：主机拉低 18~30ms -> 从机响应低 83us/高 87us
 * -> 40 位数据，每位先低 54us，再高 24us(0) 或 71us(1)，高位先行；
 * 5 字节 = 湿度整数/湿度小数/温度整数/(符号 bit7 + 温度小数)/校验和。
 * 采样间隔 >= 2s，上电先等 2s。
 *
 * 微秒计时用内核 DWT->CYCCNT(72MHz)，不占 SysTick；
 * 读取 40 位期间用 vTaskSuspendAll() 挂起调度器 + 临时屏蔽 3 个外部中断，
 * 保持 SysTick 1kHz 心跳不丢，这样任务4 的 500ms 节拍不受影响。
 */
#include "bsp.h"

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
        uart_puts("DHT11 ERROR: no valid data on PE6(E6/JP4 IO2) or PE4(E4)\r\n");
        return;
    }

    if (s_dht_sel != s_dht_shown_sel)
    {
        if (s_dht_sel == 0U)
        {
            uart_puts("DHT11 OK: OUT = E6 / JP4 pin6 IO2 (PE6)\r\n");
        }
        else
        {
            uart_puts("DHT11 OK: OUT = E4 (PE4)\r\n");
        }
        s_dht_shown_sel = s_dht_sel;
    }

    dht_print_value(d);
}

void task5_dht11(void *arg)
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
