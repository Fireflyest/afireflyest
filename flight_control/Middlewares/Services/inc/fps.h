#ifndef __FPS_H
#define __FPS_H

#include "stm32f4xx.h"

/* ════════════════════════════════════════════════════════════════════
 * FPS — 系统毫秒节拍 + 控制环周期统计
 *
 * systemTick 由 SysTick_Handler (1ms) 递增, 保留是因为全工程都在用;
 * RTOS 自己的时基是 xTaskGetTickCount() (configTICK_RATE_HZ = 1000)。
 *
 * 原先的 FPS_StartFrame / FPS_EndFrame 已移除:
 *   FPS_EndFrame 会忙等补齐到 5ms —— 那是"用空转换节拍"的反模式,
 *   现在控制环由 TIM4 硬件定时器驱动, 不需要软件凑周期。
 * ════════════════════════════════════════════════════════════════════ */

extern __IO uint32_t systemTick;

/* 忙等延时 —— 仅限初始化阶段 (调度器未启动)。
 * 已委托给 Platform_DelayMs (DWT 实现, 自包含)。 */
void Delay_ms(__IO uint32_t nTime);

/* control_task 每个控制周期调用一次:
 *   dtSec = 本周期真实时长 (秒), 用于更新 dt 与统计逻辑帧率 */
void FPS_NotifyCycle(float dtSec);

uint32_t FPS_Get(void);      /* 近 1s 的控制周期数 */
float    FPS_GetDeltaTime(void);

#endif /* __FPS_H */