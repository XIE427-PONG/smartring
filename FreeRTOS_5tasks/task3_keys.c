/*
 * 任务3 / 子文件 3 —— K1 与 K2 变成开关，两者分别独立工作
 *
 * K1(PA0/EXTI0)：按一次 -> 七彩灯亮（恢复任务2 的彩虹循环）；
 *                再按一次 -> 七彩灯灭（挂起任务2 并熄灭）。
 * K2(PC13/EXTI13)：按一次 -> 蜂鸣器响（挂起任务1 的 SOS 并常响 2kHz）；
 *                  再按一次 -> 蜂鸣器灭。
 * 两者互不干扰：K1 只动灯，K2 只动蜂鸣器。
 *
 * 按键事件由 EXTI ISR 用 xQueueSendFromISR 投递到 g_key_q，本任务
 * 阻塞等队列、用 vTaskDelay(30) 消抖、等松开后重新使能对应 EXTI 线。
 */
#include "bsp.h"

#define KEY_DEBOUNCE_MS   30UL
#define KEY_RELEASE_MS    10UL

void task3_keys(void *arg)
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
            /* K1：只在确认仍为按下(高电平)时切换一次灯 */
            if ((GPIOA->IDR & KEY1_PIN) != 0UL)
            {
                if (g_led_mode == LED_RAINBOW)
                {
                    mgr_led_off();
                }
                else
                {
                    mgr_led_rainbow_on();
                }
            }
            while ((GPIOA->IDR & KEY1_PIN) != 0UL)
            {
                vTaskDelay(KEY_RELEASE_MS);
            }
            EXTI->PR  = EXTI0_LINE;
            EXTI->IMR |= EXTI0_LINE;
        }
        else
        {
            /* K2：只在确认仍为按下时切换一次蜂鸣器 */
            if ((GPIOC->IDR & KEY2_PIN) != 0UL)
            {
                if (mgr_beep_is_on() != 0U)
                {
                    mgr_beep_off();
                }
                else
                {
                    mgr_beep_on();
                }
            }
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
