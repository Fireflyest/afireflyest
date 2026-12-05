#include "app.h"
#include "state_bus.h"
#include "fps.h"
#include "key.h"
#include "led.h"
#include "navigator.h"
#include "flow.h"
#include "gps.h"           /* GPS_LoopbackTest / GPS_BaudNext */

#include <string.h>

/* ════════════════════════════════════════════════════════════════════
 * ui_task — 界面与按键 (prio 1, 25Hz)
 *
 * 设计约束:
 *   - UI 状态 (UI_Logger / 窗口 / 帧缓冲) 归本任务独占
 *     其他任务要打日志一律走 LogBus_Push, 由本任务 Pop 后写入
 *   - 所有业务数据来自 StateBus 快照, 不直接读 attitude/control
 *   - OLED 刷屏会忙等 DMA (~11ms), 但本任务优先级最低,
 *     control_task (prio 4) 随时可抢占 → 不影响控制环
 * ════════════════════════════════════════════════════════════════════ */

/* ── 按键: 长按档位 ────────────────────────────────────────────────
 * 长按状态机放在本任务 (而非 main), 因为按键处理属于 UI 关注点。 */
static void handle_keys(void)
{
    static uint32_t keyDownTick = 0;
    static uint8_t  keyWasDown  = 0;
    static uint8_t  lvl800Fired = 0;
    static uint8_t  lvl2500Fired = 0;

    uint8_t keyDown = (Key_Status() == KEY_STATE_PRESSED);
    uint8_t win = Window_Current();
    uint32_t held;

    if (keyDown && !keyWasDown) {
        keyDownTick = systemTick;
        lvl800Fired = 0;
        lvl2500Fired = 0;
    }
    held = (uint32_t)(systemTick - keyDownTick);

    if (keyDown) {
        if (win == WINDOW_FLOW) {
            if (!lvl800Fired && held >= 800u) {
                lvl800Fired = 1;
                Window_To(WINDOW_GPS);
            }
        } else if (win == WINDOW_GPS) {
            if (!lvl2500Fired && held >= 2500u) {
                lvl2500Fired = 1;
                Window_To(WINDOW_NONE);
            } else if (!lvl800Fired && held >= 800u) {
                lvl800Fired = 1;
                GPS_LoopbackTest();        /* 需先短接 PA11 <-> PA12 */
            }
        }
    }
    keyWasDown = keyDown;

    /* ── 短按: 窗口切换链 ── */
    if (Key_PressConsume()) {
        if (Window_Current() == WINDOW_FLOW) {
            Flow_ResetPosition();          /* 光流窗口: 短按清零累积位置 */
        } else if (Window_Current() == WINDOW_GPS) {
            GPS_BaudNext();                /* GPS 窗口: 短按切换波特率 */
        } else if (Window_Current() == WINDOW_NONE) {
            Window_To(WINDOW_IMU);
        } else if (Window_Current() == WINDOW_IMU) {
            Window_To(WINDOW_MAGDBG);
        } else if (Window_Current() == WINDOW_MAGDBG) {
            Window_To(WINDOW_CUBE);
        } else if (Window_Current() == WINDOW_CUBE) {
            Window_To(WINDOW_BATTERY);
        } else if (Window_Current() == WINDOW_BATTERY) {
            Window_To(WINDOW_PID);
        } else if (Window_Current() == WINDOW_PID) {
            Window_To(WINDOW_FLOW);
        } else {
            Window_To(WINDOW_NONE);
        }
    }
}

void TaskUi_Entry(void *arg)
{
    TickType_t lastWake = xTaskGetTickCount();

    (void)arg;

    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000u / APP_UI_HZ));

        Key_Toggle_Handler();

        /* 心跳: 500ms 翻转 LED
         * LED 在闪 = ui_task 在跑 (这个任务单独启动是验证通过的) */
        {
            static uint32_t lastBeat = 0;
            static uint8_t  beat = 0;

            if ((uint32_t)(systemTick - lastBeat) >= 500u) {
                lastBeat = systemTick;
                beat = (uint8_t)!beat;
                /* PC13 低电平点亮 */
                if (beat) { GPIO_LED->BSRRL = GPIO_LED_PIN; }
                else      { GPIO_LED->BSRRH = GPIO_LED_PIN; }
            }
        }

        /* ── 排空日志队列 (只有本任务能写 UI_Logger) ── */
        {
            char line[LOG_LINE_LEN];
            while (LogBus_Pop(line)) {
                UI_Logger_AddLine(&logWindow, line);
            }
        }

        handle_keys();

        Window_Render();
    }
}
