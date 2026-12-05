#ifndef __APP_H
#define __APP_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

/* ════════════════════════════════════════════════════════════════════
 * App — 顶层任务编排
 *
 * 优先级 (0 = idle):
 *
 *   4 │ control_task  200Hz  TIM4 ISR 唤醒   硬实时: IMU→EKF→PID→PWM
 *   3 │ sensor_task   100Hz  周期延时        气压/磁力/电池 I/O → 快照
 *   2 │ comms_task      5ms  周期延时        光流/GPS/BLE 解析 + 遥测
 *   1 │ ui_task        25Hz  周期延时        OLED 渲染 + 按键 + 日志
 *   0 │ idle (kernel)
 *
 * 设计约束:
 *   - control_task 是唯一硬实时路径, 内部永不阻塞
 *   - 心跳超时 (APP_CTRL_TIMEOUT_MS) 视为故障 → 立即停机
 *   - 全部静态分配, 不依赖 FreeRTOS 堆
 * ════════════════════════════════════════════════════════════════════ */

/* ── 优先级 ── */
#define APP_PRIO_CONTROL    (configMAX_PRIORITIES - 1)   /* 4 */
#define APP_PRIO_SENSOR     (configMAX_PRIORITIES - 2)   /* 3 */
#define APP_PRIO_COMMS      (configMAX_PRIORITIES - 3)   /* 2 */
#define APP_PRIO_UI         (configMAX_PRIORITIES - 4)   /* 1 */

/* ── 栈深 (单位 StackType_t = 4 字节) ──
 * configCHECK_FOR_STACK_OVERFLOW = 2 会做模式校验, 栈给足比调小安全 */
#define APP_STACK_CONTROL   1024u   /* 4096 B: EKF + PID + 浮点 + 四元数
                                     * 实测 512u(2048B) 在 -O0 下写穿栈底,
                                     * 踩掉下方 4 个 TCB → vListInsert 读到
                                     * 踩进去的浮点 → PRECISERR 冻结。 */
#define APP_STACK_SENSOR    256u    /* 1024 B */
#define APP_STACK_COMMS     384u    /* 1536 B: NMEA 行缓冲 + snprintf */
#define APP_STACK_UI        384u    /* 1536 B: GFX + snprintf */

/* ── 时序 ── */
#define APP_CONTROL_HZ        200u  /* TIM4 心跳 */
#define APP_SENSOR_HZ         100u
#define APP_COMMS_PERIOD_MS   5u
#define APP_UI_HZ             25u
#define APP_CTRL_TIMEOUT_MS   20u   /* 2 个控制周期无心跳 → 急停 */

/* ── 各任务的硬件初始化 (必须在 App_Start 之前调用) ──
 * IMU/气压/磁力的初始化统一在 Sensors_Init() 里完成。 */

/* ── 任务入口 (定义在各自 task_*.c) ── */
void TaskControl_Entry(void *arg);
void TaskSensor_Entry(void *arg);
void TaskComms_Entry(void *arg);
void TaskUi_Entry(void *arg);

/* ── 启动调度器 (永不返回) ── */
void App_Start(void);

/* ── 致命错误上报 (直接画屏 + LED 慢闪, 不经任务) ──
 * configASSERT 与栈溢出钩子原本都只是 `关中断死循环`,
 * 两者症状一模一样分不出来, 现在分别上报。 */
void App_AssertFail(const char *file, int line);
void App_StackOverflow(const char *task);

/* ── control_task 句柄 (TIM4_IRQHandler 用) ── */
TaskHandle_t App_ControlTaskHandle(void);

#endif /* __APP_H */
