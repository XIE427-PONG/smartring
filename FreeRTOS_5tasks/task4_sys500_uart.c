/*
 * 任务4 / 子文件 4 —— SysTick 精准 500ms 亮灭交替 + 野火调试助手命令
 *
 * 【SysTick 与 500ms 的关系】
 * FreeRTOS 内核把 SysTick 配置为 1kHz（1ms）心跳，五个任务共用这个硬件
 * 时基。本任务用 vTaskDelayUntil() 严格对齐 10ms 节拍，累计 50 个节拍
 * = 精准 500ms，在 500ms 边界上由任务切换灯：亮 500ms / 灭 500ms 交替，
 * 每轮"亮"相位换一种颜色（红橙黄绿青蓝紫循环）。
 * 节拍由 SysTick 硬件中断驱动，不靠软件延时循环，误差为 0。
 *
 * 【串口命令】115200 8N1，USART1 ISR 收到字符即回显并投递到 g_uart_q：
 *   '1' -> 灯亮（进入 500ms 亮灭交替）      '2' -> 灯灭
 *   '3' -> 蜂鸣器响(2kHz 常响)              '4' -> 蜂鸣器停
 *   '0' -> 全部关闭                          其它 -> 只原样回显
 */
#include "bsp.h"

#define BLINK_TICK_MS      10UL
#define BLINK_HALF_MS      500UL
#define BLINK_TICKS_PER_HALF (BLINK_HALF_MS / BLINK_TICK_MS)   /* 50 */

static void uart_print_banner(void)
{
    uart_puts("\r\n");
    uart_puts("================================\r\n");
    uart_puts(" STM32F103VET6  FreeRTOS 5 TASKS\r\n");
    uart_puts(" SysTick 1kHz -> LED ON 500ms/OFF 500ms\r\n");
    uart_puts(" 1 = LED ON   2 = LED OFF\r\n");
    uart_puts(" 3 = BEEP ON  4 = BEEP OFF\r\n");
    uart_puts(" 0 = ALL OFF\r\n");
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

static void cmd_exec(uint8_t c, uint32_t *acc, uint8_t *lit, uint32_t *idx)
{
    switch (c)
    {
        case '1':
            mgr_led_blink_on();          /* 挂起任务2，灯交给本任务的 500ms 节拍 */
            *acc = 0UL;
            *lit = 1U;
            *idx = 0UL;
            rgb_set(g_rainbow[0][0], g_rainbow[0][1], g_rainbow[0][2]);
            break;
        case '2':
            mgr_led_off();
            *acc = 0UL;
            *lit = 0U;
            break;
        case '3':
            mgr_beep_on();               /* 挂起任务1 的 SOS，蜂鸣器常响 */
            break;
        case '4':
            mgr_beep_off();
            break;
        case '0':
            mgr_all_off();
            *acc = 0UL;
            *lit = 0U;
            break;
        default:
            break;                       /* 其它字符已在 ISR 中原样回显 */
    }
}

void task4_sys500_uart(void *arg)
{
    TickType_t last;
    uint32_t   acc = 0UL;
    uint32_t   idx = 0UL;
    uint8_t    lit = 0U;
    uint8_t    c;

    (void)arg;

    uart_print_banner();

    last = xTaskGetTickCount();

    for (;;)
    {
        /* 先把队列里所有命令处理掉，响应不受 500ms 节拍拖慢 */
        while (xQueueReceive(g_uart_q, &c, 0UL) == pdTRUE)
        {
            cmd_exec(c, &acc, &lit, &idx);
        }

        /* 严格 10ms 节拍（SysTick 1kHz），不漂移 */
        vTaskDelayUntil(&last, BLINK_TICK_MS);

        if (g_led_mode != LED_BLINK)
        {
            acc = 0UL;
            continue;
        }

        acc++;
        if (acc >= BLINK_TICKS_PER_HALF)
        {
            acc = 0UL;
            if (lit == 0U)
            {
                /* 进入亮相位 500ms：点亮下一色 */
                lit = 1U;
                rgb_set(g_rainbow[idx][0], g_rainbow[idx][1], g_rainbow[idx][2]);
                idx++;
                if (idx >= 7UL) { idx = 0UL; }
            }
            else
            {
                /* 进入灭相位 500ms */
                lit = 0U;
                rgb_set(0U, 0U, 0U);
            }
        }
    }
}
