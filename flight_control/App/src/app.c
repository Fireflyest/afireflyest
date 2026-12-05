#include "app.h"
#include "platform.h"
#include "stm32f4xx.h"
#include "board.h"         /* GPIO_LED / GPIO_LED_PIN */
#include "gfx.h"           /* 致命错误时直接画屏 */
#include "oled.h"          /* OLED_IsDMABusy — 画之前等 DMA 空闲 */

#include <string.h>
#include <stdio.h>

/* ════════════════════════════════════════════════════════════════════
 * App — 静态任务创建 + 控制心跳 ISR + FreeRTOS 静态分配钩子
 * ════════════════════════════════════════════════════════════════════ */

/* ── 静态任务内存 (configSUPPORT_STATIC_ALLOCATION = 1) ─────────────
 * 全部静态分配: 确定性内存、无碎片、无 malloc 失败路径,
 * 也因此可以不编译 heap_4.c (省掉 15KB 静态数组)。 */

static StaticTask_t s_tcbControl;
static StaticTask_t s_tcbSensor;
static StaticTask_t s_tcbComms;
static StaticTask_t s_tcbUi;

static StackType_t  s_stackControl[APP_STACK_CONTROL];
static StackType_t  s_stackSensor[APP_STACK_SENSOR];
static StackType_t  s_stackComms[APP_STACK_COMMS];
static StackType_t  s_stackUi[APP_STACK_UI];

static TaskHandle_t s_hControl;

/* 致命错误上报 (定义在文件末尾) */
static void showFatal(const char *l1, const char *l2);
static void haltBlink(void);

TaskHandle_t App_ControlTaskHandle(void)
{
    return s_hControl;
}

/* ════════════════════════════════════════════════════════════════════
 * 控制心跳 ISR (TIM4)
 *
 * 本 ISR 只做一件事: 把"到点了"通知 control_task。
 * 任何解析/计算都不在这里 —— 顶层原则 3。
 *
 * TIM4 的 NVIC 优先级在 Platform_StartControlTimer 里设为 5,
 * 即 0x50 = configMAX_SYSCALL_INTERRUPT_PRIORITY, 满足调用 FromISR API
 * 的最低要求, 同时高于所有 UART ISR (12 → 0xC0), 不会被串口推迟。
 * ════════════════════════════════════════════════════════════════════ */
void TIM4_IRQHandler(void)
{
    BaseType_t higherPrioWoken = pdFALSE;

    if (TIM_GetITStatus(TIM4, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);

        if (s_hControl != NULL) {
            vTaskNotifyGiveFromISR(s_hControl, &higherPrioWoken);
            portYIELD_FROM_ISR(higherPrioWoken);
        }
    }
}

/* ════════════════════════════════════════════════════════════════════
 * FreeRTOS 静态分配内存钩子
 *
 * configSUPPORT_STATIC_ALLOCATION = 1 时需要 vApplicationGetIdleTaskMemory。
 * 本工程的 configKERNEL_PROVIDED_STATIC_MEMORY 未被关掉 (默认 1),
 * 因此内核在 tasks.c 里已经提供了实现 (静态 TCB + configMINIMAL_STACK_SIZE
 * 栈), 应用侧不要再写一份 —— 否则链接期 multiple definition。
 *
 * (configUSE_TIMERS = 0, 故也没有 vApplicationGetTimerTaskMemory 的需求)
 * ════════════════════════════════════════════════════════════════════ */

/* ════════════════════════════════════════════════════════════════════
 * 任务创建与调度器启动
 * ════════════════════════════════════════════════════════════════════ */
void App_Start(void)
{
    /* 必须先开心跳: 若在 vTaskStartScheduler 之后开,
     * control_task 会先空等一个周期 (甚至因超时误判故障) */
    Platform_StartControlTimer(APP_CONTROL_HZ);

    s_hControl = xTaskCreateStatic(TaskControl_Entry, "control",
                                   APP_STACK_CONTROL, NULL,
                                   APP_PRIO_CONTROL,
                                   s_stackControl, &s_tcbControl);

    (void)xTaskCreateStatic(TaskSensor_Entry, "sensor",
                            APP_STACK_SENSOR, NULL,
                            APP_PRIO_SENSOR,
                            s_stackSensor, &s_tcbSensor);

    (void)xTaskCreateStatic(TaskComms_Entry, "comms",
                            APP_STACK_COMMS, NULL,
                            APP_PRIO_COMMS,
                            s_stackComms, &s_tcbComms);

    (void)xTaskCreateStatic(TaskUi_Entry, "ui",
                            APP_STACK_UI, NULL,
                            APP_PRIO_UI,
                            s_stackUi, &s_tcbUi);

    /* 永不返回 */
    vTaskStartScheduler();

    /* 走到这里说明 vTaskStartScheduler() 返回了 —— 只有启动失败才会:
     *   · 静态内存钩子缺失 / 栈不足 → 创建 Idle 任务失败
     *   · 中断优先级配置不合法 → prvSetupTimerInterrupt 里的断言
     * 画屏 + LED 慢闪, 不再无声死循环 */
    showFatal("SCHED FAIL", "START RETURNED");
    haltBlink();
}

/* ════════════════════════════════════════════════════════════════════
 * 致命错误上报 —— 把"无声卡死"变成"屏幕上有字"
 *
 * 为什么需要: configCHECK_FOR_STACK_OVERFLOW 的钩子和 configASSERT
 * 原本都是 `taskDISABLE_INTERRUPTS(); for(;;);` —— 症状完全一样
 * (LED 冻结、屏幕不刷新), 从外面根本分不出是哪种。
 *
 * 现在两者都先画屏再进入 LED 慢闪循环:
 *   屏幕有字  → 至少知道是哪一类、哪个任务/哪一行
 *   LED 仍在动 → 说明"出错了停住", 而不是"正常跑完停住"
 * ════════════════════════════════════════════════════════════════════ */

/* 直接画屏 (不经过任务、不经 LogBus)。尽力而为: OLED 没初始化就跳过 */
static void showFatal(const char *l1, const char *l2)
{
    uint32_t guard = 0u;

    /* 等正在进行的 OLED DMA 收尾, 避免和中断里的 DMA 撞车 */
    while (OLED_IsDMABusy() && guard < 1000000u) {
        guard++;
    }

    GFX_Clear();
    GFX_DrawString(2, 0,  l1, GFX_COLOR_WHITE);
    GFX_DrawString(2, 16, l2, GFX_COLOR_WHITE);
    GFX_DrawString(2, 32, "HALTED", GFX_COLOR_WHITE);
    GFX_Update();
}

/* LED 慢闪 —— OLED 万一也挂了, 至少灯还在动。
 * 进入死循环前关中断 (与原 configASSERT/栈溢出钩子的语义一致),
 * 但画屏放在关中断之前, 否则 OLED 的 DMA 忙等会失去意义。 */
static void haltBlink(void)
{
    taskDISABLE_INTERRUPTS();

    for (;;) {
        GPIO_LED->BSRRL = GPIO_LED_PIN;   /* 灭 (PC13 低有效) */
        {
            volatile uint32_t i;
            for (i = 0u; i < 4000000u; i++) { __NOP(); }
        }
        GPIO_LED->BSRRH = GPIO_LED_PIN;   /* 亮 */
        {
            volatile uint32_t i;
            for (i = 0u; i < 4000000u; i++) { __NOP(); }
        }
    }
}

/* configASSERT 失败入口 (见 FreeRTOSConfig.h 的宏) */
void App_AssertFail(const char *file, int line){
    const char *base = file;
    const char *p;
    char l2[22];

    for (p = file; *p != '\0'; p++) {
        if (*p == '/' || *p == '\\') {
            base = p + 1;              /* 只显示文件名, 不显示整条路径 */
        }
    }
    snprintf(l2, sizeof(l2), "%s:%d", base, line);

    showFatal("ASSERT", l2);
    haltBlink();
}

/* vApplicationStackOverflowHook 入口 (见 User/src/main.c) */
void App_StackOverflow(const char *task)
{
    showFatal("STACK OVFL", (task != NULL) ? task : "?");
    haltBlink();
}
