/*
 * FreeRTOSConfig.h —— 野火"指南者" STM32F103VET6 / Cortex-M3 / Keil ARMCC 5.05
 *
 * 系统时钟 72MHz；SysTick 由 FreeRTOS 内核配置为 1kHz（1ms）心跳，
 * 五个任务用它做严格的时间基准（vTaskDelay / vTaskDelayUntil）。
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* ---------------- 内核基本配置 ---------------- */
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_16_BIT_TICKS                  0
#define configCPU_CLOCK_HZ                      ( 72000000UL )
#define configSYSTICK_CLOCK_HZ                  ( 72000000UL )
#define configTICK_RATE_HZ                      ( 1000UL )
#define configMAX_PRIORITIES                    ( 6UL )
#define configMINIMAL_STACK_SIZE                ( 128UL )
#define configMAX_TASK_NAME_LEN                 ( 16 )
#define configTOTAL_HEAP_SIZE                   ( 12UL * 1024UL )
#define configIDLE_SHOULD_YIELD                 1
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configSUPPORT_STATIC_ALLOCATION         0
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           0
#define configUSE_QUEUE_SETS                    0
#define configQUEUE_REGISTRY_SIZE               0
#define configUSE_TRACE_FACILITY                0
#define configUSE_APPLICATION_TASK_TAG          0
#define configUSE_NEWLIB_REENTRANT              0
#define configENABLE_BACKWARD_COMPATIBILITY     0
#define configUSE_TICKLESS_IDLE                 0
#define configCHECK_FOR_STACK_OVERFLOW          0
#define configUSE_MALLOC_FAILED_HOOK            0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0
#define configUSE_MINIMAL_IDLE_HOOK             0
#define configASSERT_DEFINED                    1

/* 断言：失败即停机，便于定位（不依赖 printf） */
#define configASSERT( x )    if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ) {} }

/* ---------------- Cortex-M3 中断优先级 ----------------
 * STM32F103 只实现 4 位优先级（高 4 位有效），数值越小优先级越高。
 * 内核（PendSV/SysTick）用最低优先级 15；
 * 允许调用 xxxFromISR() 的中断优先级必须 >= 5（数值上），
 * 因此 USART1 / EXTI0 / EXTI15_10 在 bsp.c 里统一设为 5。
 */
#define configLIBRARY_KERNEL_INTERRUPT_PRIORITY      15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY  5
#define configKERNEL_INTERRUPT_PRIORITY          ( configLIBRARY_KERNEL_INTERRUPT_PRIORITY << 4 )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY     ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << 4 )

/* ---------------- 软件定时器（本工程不用） ---------------- */
#define configUSE_TIMERS                        0
#define configTIMER_TASK_PRIORITY               0
#define configTIMER_QUEUE_LENGTH                0
#define configTIMER_TASK_STACK_DEPTH            0

/* ---------------- 需要编译进内核的 API ---------------- */
#define INCLUDE_vTaskPrioritySet                0
#define INCLUDE_uxTaskPriorityGet               0
#define INCLUDE_vTaskDelete                     1   /* 启动任务 AppTaskCreate 自删需要 */
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xResumeFromISR                  0
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetTickCount               1
#define INCLUDE_xTaskGetSchedulerState          0
#define INCLUDE_xTaskResumeFromISR              0
#define INCLUDE_xQueueSendFromISR               1
#define INCLUDE_xSemaphoreGetMutexHolder        0
#define INCLUDE_xTaskAbortDelay                 0
#define INCLUDE_eTaskGetState                   0

/* ---------------- 向量表映射 ----------------
 * 把 FreeRTOS 的 SVC / PendSV / SysTick 处理函数映射到启动文件的向量名，
 * 覆盖 startup_stm32f10x_hd.s 中的 [WEAK] 死循环定义，无需改启动文件。
 */
#define vPortSVCHandler        SVC_Handler
#define xPortPendSVHandler     PendSV_Handler
#define xPortSysTickHandler    SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
