#ifndef __PLATFORM_H
#define __PLATFORM_H

#include <stdint.h>
#include "stm32f4xx.h"

/* ════════════════════════════════════════════════════════════════════
 * Platform — 硬件无关的基础设施层 (整个工程最底层, 无业务依赖)
 *
 * 提供三样东西:
 *   1. DWT 周期计数器   — 比 systemTick (1ms) 精细 1000 倍的计时
 *   2. 统一临界区       — 消除"一个模块保护了另一个没保护"的不对称
 *   3. 控制心跳定时器   — 硬件定时器 → FreeRTOS 任务通知
 * ════════════════════════════════════════════════════════════════════ */

/* ── DWT 周期计数器 ────────────────────────────────────────────────
 * 84MHz 下 1 周期 ≈ 11.9ns, 32 位约 51s 回绕 (用减法比较可安全跨回绕)。
 * 必须在 SystemCoreClockUpdate() 之后调用 Platform_Init()。 */
void     Platform_Init(void);
uint32_t Platform_Cycles(void);
uint32_t Platform_CyclesToUs(uint32_t cycles);

/* ── 统一临界区 ────────────────────────────────────────────────────
 * 基于 PRIMASK, 屏蔽所有中断 (含 FreeRTOS tick 与 TIM4 心跳)。
 * 只允许包围"几十字节结构体拷贝"这类有界极短区段。
 *
 * ★ 为什么不用 seqlock / 双缓冲:
 *   本系统的结构是 "读者 = 最高优先级任务 (control, prio4),
 *   写者 = 低优先级任务 (sensor, prio3)"。
 *   seqlock 要求读者自旋等待写者完成 —— 但写者此刻已被读者抢占,
 *   永远无法推进 → 优先级反转, 读者卡死。
 *   临界区让写者不可能被抢占, 从根上避开该问题。
 *   实测开销: 50 字节拷贝 ≈ 0.5µs, 相对 5ms 控制周期 = 0.01%。 */
uint32_t Platform_CritEnter(void);
void     Platform_CritExit(uint32_t primask);

/* ── 控制心跳 (TIM4) ──────────────────────────────────────────────
 * 启动后以 hz 频率触发 TIM4_IRQHandler, 由其向 control_task 发任务通知。
 * TIM4 NVIC 优先级固定为 5 (见 platform.c 注释)。 */
void Platform_StartControlTimer(uint32_t hz);

/* ── 忙等延时 ──────────────────────────────────────────────────────
 * ⚠ 仅限初始化阶段 (调度器未启动) 或传感器驱动的 delay 回调。
 * 任务内禁止使用 —— 任务应改用 vTaskDelayUntil / 任务通知。 */
void Platform_DelayMs(uint32_t ms);

#endif /* __PLATFORM_H */
