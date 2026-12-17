/*
 * 任务2 / 子文件 2 —— 一个一个亮，亮七色彩虹灯
 *
 * RGB 为共阳极，PB5/PB0/PB1 分别由 TIM3_CH2/CH3/CH4 硬件 PWM 驱动
 * （低有效，CCR 直接等于亮度），rgb_set() 经互斥量保护后写三路 CCR。
 * 顺序：红 -> 橙 -> 黄 -> 绿 -> 青 -> 蓝 -> 紫，一个一个亮、循环。
 *
 * 上电自动完整演示两轮，然后由管理器挂起本任务；之后按 K1 恢复本任务
 * （任务3 调 mgr_led_rainbow_on），再按 K1 由管理器挂起并灭灯。
 * 任务4 的 500ms 闪烁模式与 K1/命令 1 也通过 g_led_mode 与本任务互斥。
 */
#include "bsp.h"

#define RAINBOW_HOLD_MS   400UL
#define RAINBOW_GAP_MS    80UL

void task2_rainbow(void *arg)
{
    uint32_t i;
    uint32_t demo_rounds = 0UL;
    uint8_t  demo_done = 0U;

    (void)arg;

    for (;;)
    {
        if (g_led_mode != LED_RAINBOW)
        {
            /* 管理器未授权：让出 CPU，不占用灯 */
            vTaskDelay(50UL);
            continue;
        }

        for (i = 0UL; i < 7UL; i++)
        {
            if (g_led_mode != LED_RAINBOW) { break; }
            rgb_set(g_rainbow[i][0], g_rainbow[i][1], g_rainbow[i][2]);
            vTaskDelay(RAINBOW_HOLD_MS);
            rgb_set(0U, 0U, 0U);
            vTaskDelay(RAINBOW_GAP_MS);
        }

        if (demo_done == 0U)
        {
            demo_rounds++;
            if (demo_rounds >= 2UL)
            {
                demo_done = 1U;
                mgr_led_off();       /* 演示完毕，把灯与任务交还管理器 */
            }
        }
    }
}
