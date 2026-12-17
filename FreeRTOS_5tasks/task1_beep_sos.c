/*
 * 任务1 / 子文件 1 —— 滴滴滴三下 + 三短三长三短 SOS 蜂鸣报警器
 *
 * 蜂鸣器：PA8 = TIM1_CH1 硬件 PWM 2kHz（见 bsp.c），beep_set(1) 即响。
 * 时序全部用 FreeRTOS 的 vTaskDelay（SysTick 1kHz，1 tick = 1ms），
 * 不用软件死等延时，调度器可以继续跑其他四个任务。
 *
 * 上电先"滴滴滴"三下，然后进入 SOS 循环：三短(120ms) / 三长(400ms) /
 * 三短(120ms)，一轮结束后停 3s 再来。任务3(K2) 或任务4(命令 3/4/0)
 * 接管蜂鸣器时，bsp.c 的管理器会挂起本任务并清除 g_sos_enable。
 */
#include "bsp.h"

#define BEEP_DOT_MS       120UL    /* 短：SOS 的 "S" */
#define BEEP_DASH_MS      400UL    /* 长：SOS 的 "O" */
#define BEEP_GAP_MS       120UL    /* 码元间隔 */
#define BEEP_GROUP_GAP_MS 250UL    /* 三组之间间隔 */
#define BEEP_ROUND_GAP_MS 3000UL   /* 一轮 SOS 结束后间隔 */

static void beep_pulse(uint32_t ms)
{
    beep_set(1U);
    vTaskDelay(ms);
    beep_set(0U);
    vTaskDelay(BEEP_GAP_MS);
}

void task1_beep_sos(void *arg)
{
    uint32_t i;

    (void)arg;

    /* 上电：让它滴滴滴响三下 */
    for (i = 0UL; i < 3UL; i++)
    {
        beep_pulse(100UL);
    }
    vTaskDelay(600UL);

    for (;;)
    {
        if (g_sos_enable == 0U)
        {
            /* 已被任务3/任务4 接管，让出 CPU 等待管理器调度 */
            vTaskDelay(200UL);
            continue;
        }

        /* 三短 */
        for (i = 0UL; i < 3UL; i++) { beep_pulse(BEEP_DOT_MS); }
        vTaskDelay(BEEP_GROUP_GAP_MS);

        /* 三长 */
        for (i = 0UL; i < 3UL; i++) { beep_pulse(BEEP_DASH_MS); }
        vTaskDelay(BEEP_GROUP_GAP_MS);

        /* 三短 */
        for (i = 0UL; i < 3UL; i++) { beep_pulse(BEEP_DOT_MS); }
        vTaskDelay(BEEP_ROUND_GAP_MS);
    }
}
