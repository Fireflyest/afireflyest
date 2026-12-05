#include "fps.h"
#include "platform.h"

/* ════════════════════════════════════════════════════════════════════
 * systemTick — 全工程的毫秒时基
 * SysTick_Handler (1ms) 里递增, 见 stm32f4xx_it.c
 * ════════════════════════════════════════════════════════════════════ */
__IO uint32_t systemTick;

static uint32_t s_logicCounter   = 0;
static uint32_t s_logicFps       = 0;
static uint32_t s_lastUpdateTick = 0;
static float    s_dt             = 0.005f;   /* 标称 200Hz */

void Delay_ms(__IO uint32_t nTime)
{
    Platform_DelayMs(nTime);
}

void FPS_NotifyCycle(float dtSec)
{
    if (dtSec > 0.0f) {
        s_dt = dtSec;
    }

    s_logicCounter++;
    if ((uint32_t)(systemTick - s_lastUpdateTick) >= 1000u) {
        s_logicFps       = s_logicCounter;
        s_logicCounter   = 0;
        s_lastUpdateTick = systemTick;
    }
}

uint32_t FPS_Get(void)
{
    return s_logicFps;
}

float FPS_GetDeltaTime(void)
{
    return s_dt;
}


