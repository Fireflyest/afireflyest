#include "platform.h"

/* ════════════════════════════════════════════════════════════════════
 * 1. DWT 周期计数器
 * ════════════════════════════════════════════════════════════════════ */

static uint32_t s_cyclesPerUs = 84u;

void Platform_Init(void)
{
    /* Cortex-M4 的 DWT 默认关闭, 需先开 TRCENA */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    s_cyclesPerUs = SystemCoreClock / 1000000u;
    if (s_cyclesPerUs == 0u) {
        s_cyclesPerUs = 84u;   /* 兜底: 84MHz */
    }
}

uint32_t Platform_Cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t Platform_CyclesToUs(uint32_t cycles)
{
    return cycles / s_cyclesPerUs;
}

/* ════════════════════════════════════════════════════════════════════
 * 2. 统一临界区
 *
 * __get_PRIMASK / __disable_irq / __set_PRIMASK 来自 CMSIS。
 * 保存再恢复 (而不是无条件开中断) 保证嵌套安全。
 * ════════════════════════════════════════════════════════════════════ */

uint32_t Platform_CritEnter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void Platform_CritExit(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* ════════════════════════════════════════════════════════════════════
 * 3. 控制心跳定时器 (TIM4)
 *
 * ── 为什么是 TIM4 ──────────────────────────────────────────────
 * TIM3 已被 PWM 占用, TIM2/DMA1_Stream3 是休眠的 SPI DMA 路径,
 * TIM4 只剩一个从未使能的陈旧 ISR (原挂在 control0.c, 该文件不编译)。
 * 复用 TIM4 一举两得: 拿到心跳 + 清掉半清理状态。
 *
 * ── 为什么 NVIC 优先级 = 5 ─────────────────────────────────────
 * FreeRTOSConfig.h: configMAX_SYSCALL_INTERRUPT_PRIORITY = 80 (0x50)。
 * STM32F4 有 4 个优先级位, 寄存器值 = 优先级 << 4:
 *     优先级 5  → 0x50  == 阈值 → 仍可调用 xTaskNotifyGiveFromISR ✓
 *     优先级 12 → 0xC0  (现有 UART ISR) → 逻辑优先级更低
 * 所以 0x50 < 0xC0, TIM4 会抢占 UART 中断:
 *   控制心跳不会被串口中断推迟 —— 这是最低抖动的合法取值。
 * (优先级 0~4 可调用 FreeRTOS API 会被内核拒绝) */
#define CTRL_TIMER_NVIC_PRIO   5u

void Platform_StartControlTimer(uint32_t hz)
{
    TIM_TimeBaseInitTypeDef tb;
    NVIC_InitTypeDef        nvic;
    uint32_t timerClk;
    uint32_t presc, period;

    if (hz == 0u) {
        hz = 200u;
    }

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    /* APB1 分频系数为 2 时, 挂在 APB1 上的定时器时钟 = 2 × PCLK1 = SYSCLK。
     * (本工程 APB1 = 42MHz, 故 TIM4 时钟 = 84MHz) */
    timerClk = SystemCoreClock;

    presc  = timerClk / 1000000u;          /* 先降到 1MHz */
    if (presc > 0u) {
        presc -= 1u;
    }
    period = 1000000u / hz;                /* 200Hz → 5000 计数 */
    if (period > 0u) {
        period -= 1u;
    }

    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler         = (uint16_t)presc;
    tb.TIM_Period            = period;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM4, &tb);

    TIM_ClearFlag(TIM4, TIM_FLAG_Update);   /* 防止上电残留标志立刻触发 */
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM4, ENABLE);

    nvic.NVIC_IRQChannel             = TIM4_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = CTRL_TIMER_NVIC_PRIO;
    nvic.NVIC_IRQChannelSubPriority  = 0u;
    nvic.NVIC_IRQChannelCmd          = ENABLE;
    NVIC_Init(&nvic);
}

/* ════════════════════════════════════════════════════════════════════
 * 4. 忙等延时 (DWT 实现, 自包含, 不依赖 systemTick)
 * ════════════════════════════════════════════════════════════════════ */

void Platform_DelayMs(uint32_t ms)
{
    uint32_t cyclesPerMs = SystemCoreClock / 1000u;

    while (ms-- != 0u) {
        uint32_t start = DWT->CYCCNT;
        uint32_t guard = 0u;

        while ((uint32_t)(DWT->CYCCNT - start) < cyclesPerMs) {
            /* 兜底: 若 DWT 没被使能 (Platform_Init 没调用或失败),
             * CYCCNT 恒为 0, 内层循环永不退出 → 整个系统死机。
             * 这里给个上界, 最坏情况退化成"偏慢但能跑", 而不是挂死。 */
            if (++guard > (cyclesPerMs << 2)) {
                break;
            }
        }
    }
}
