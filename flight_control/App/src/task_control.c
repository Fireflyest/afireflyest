#include "app.h"
#include "state_bus.h"
#include "sensors.h"
#include "platform.h"
#include "attitude.h"
#include "control.h"
#include "fps.h"

#include <string.h>
#include <stdio.h>

#ifndef RAD2DEG
#define RAD2DEG 57.29577951f
#endif

/* ════════════════════════════════════════════════════════════════════
 * control_task — 硬实时路径 (prio 4, 200Hz)
 *
 *   TIM4 ISR → 任务通知 → 采样 IMU → 姿态估计 → 姿态环 → 速率环 → PWM
 *
 * 设计约束:
 *   - 内部永不阻塞: 没有 delay、没有忙等、没有 I/O 等待
 *   - IMU 必须在这里自己读: 若放到低优先级 sensor_task,
 *     本任务 (prio 4) 会先跑 → 必然读到上一帧 → 多一帧 5ms 滞后
 *     (原 main.c:322-326 注释记录过该问题会导致抖振)
 *   - 心跳超时 = 故障 → 立即急停
 * ════════════════════════════════════════════════════════════════════ */

static bmi260_raw_xyz_t s_acc, s_gyr;
static uint8_t          s_imu[14];

/* 执行时间统计 (1s 窗口, 供日志观察最坏情况) */
static uint32_t s_execMaxCycles;
static uint32_t s_execSumCycles;
static uint32_t s_execCount;
static uint32_t s_statTick;

/* ── 把控制状态发布给遥测/UI ────────────────────────────────────────
 * 只在本任务内读 control/attitude 的内部状态, 因此无并发问题;
 * 其他任务一律通过 StateBus 读, 不直接碰这些模块。 */
static void publish_state(void)
{
    control_state_t cs;
    sm_quat_t q;
    sm_vec3_t g;

    memset(&cs, 0, sizeof(cs));

    Attitude_GetQuat(q);
    cs.quat[0] = q[0];
    cs.quat[1] = q[1];
    cs.quat[2] = q[2];
    cs.quat[3] = q[3];

    Attitude_GetGyro(g);
    cs.gyroDps[0] = g[0] * RAD2DEG;
    cs.gyroDps[1] = g[1] * RAD2DEG;
    cs.gyroDps[2] = g[2] * RAD2DEG;

    cs.rateSet[0] = rateSetRoll;
    cs.rateSet[1] = rateSetPitch;
    cs.rateSet[2] = rateSetYaw;
    cs.rateCmd    = rateCmdRoll;
    cs.thrust     = thrustOutput;
    cs.armed      = Control_IsArmed();
    cs.mode       = (uint8_t)Control_GetMode();
    cs.phase      = (uint8_t)Control_GetFlightPhase();

    StateBus_SetControl(&cs);
}

/* ── 打包诊断量 (只有 control 能读 attitude 内部状态) ─────────────── */
static void publish_diag(void)
{
    diag_state_t d;

    memset(&d, 0, sizeof(d));

    Attitude_MagStats(&d.magOk, &d.magRej);
    Attitude_MagInnovEma(d.innovEma);
    d.innovPp           = Attitude_MagInnovPp();
    d.magNorm           = Attitude_MagFieldNorm();
    d.magRefNorm        = Attitude_MagRefNorm();
    d.magRefCalibrated  = Attitude_MagRefCalibrated();
    d.yawUnwrapped      = Attitude_YawUnwrapped();
    d.magCalibStatus    = Attitude_MagCalibStatus();
    d.magCalibProgress  = Attitude_MagCalibrateProgress();
    d.magCalibValid     = Attitude_MagCalibValid();
    Attitude_AlignStats(&d.alignState, &d.alignCnt, &d.alignMagCnt);

    StateBus_SetDiag(&d);
}

void TaskControl_Entry(void *arg)
{
    uint32_t lastCycles = Platform_Cycles();
    uint32_t t0, cycles;
    uint32_t noBlockCount = 0;
    float dt;

    (void)arg;

    for (;;) {
        /* ── 1. 等待硬件心跳 ──
         * pdTRUE = 取走计数并清零 (不是累加语义),
         * 超时 20ms (2 个周期) 说明 TIM4 或调度出问题 → 急停 */
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(APP_CTRL_TIMEOUT_MS)) == 0u) {
            Control_EmergencyStop();
            noBlockCount = 0;
            continue;
        }

        /* ── 防饿死: 如果连续多次"立刻就取到通知", 说明通知在累积,
         *    也就是本任务一圈比 TIM4 的 5ms 还慢。这时必须让出 CPU,
         *    否则 prio1 的 ui_task 永远轮不到 (表现为屏幕不刷新、灯不闪)。
         *    让出方式: 主动延时 1 个 tick, 让积压的通知被清掉。 */
        if (++noBlockCount >= 4u) {
            noBlockCount = 0;
            vTaskDelay(1);
        }

        t0 = Platform_Cycles();

        /* 用 DWT 算真实 dt (比 1ms 的 systemTick 精细 1000 倍) */
        dt = (float)(t0 - lastCycles) / (float)SystemCoreClock;
        lastCycles = t0;
        if (dt <= 0.0f || dt > 0.1f) {
            dt = 1.0f / (float)APP_CONTROL_HZ;   /* 首帧 / 异常 → 标称周期 */
        }

        /* ── 2. 采样 IMU (必须在姿态更新之前) ── */
        BMI260_ReadAccel(&g_bmi, &s_acc);
        BMI260_ReadGyro(&g_bmi, &s_gyr);
        memcpy(s_imu, &s_acc, 6);
        memcpy(s_imu + 6, &s_gyr, 6);

        /* ARM 是小端, 而后续按 "高字节在前" 解析 → 逐对交换 */
        {
            int i;
            for (i = 0; i < 12; i += 2) {
                uint8_t t = s_imu[i];
                s_imu[i] = s_imu[i + 1];
                s_imu[i + 1] = t;
            }
        }
        StateBus_SetImu(s_imu);

        /* ── 3. 姿态估计 (内部会读 StateBus 的磁力/气压) ── */
        Attitude_Update(dt);

        /* ── 4. 控制律 (外环 → 内环, 同线程顺序执行) ── */
        ControlAttitude_Loop();
        ControlMotor_Loop();     /* 内部直接写 TIM3 CCR → PWM */

        /* ── 5. 发布状态给遥测/UI ── */
        publish_state();
        publish_diag();

        FPS_NotifyCycle(dt);

        /* ── 6. 执行时间统计 (1s 窗口) ── */
        cycles = Platform_Cycles() - t0;
        if (cycles > s_execMaxCycles) {
            s_execMaxCycles = cycles;
        }
        s_execSumCycles += cycles;
        s_execCount++;

        if ((uint32_t)(systemTick - s_statTick) >= 1000u) {
            uint32_t avg = (s_execCount != 0u) ? (s_execSumCycles / s_execCount) : 0u;
            char line[LOG_LINE_LEN];

            /* 最坏/平均执行时间 —— 判断控制环余量的唯一硬指标 */
            snprintf(line, sizeof(line), "CTRL %u/%uus",
                     (unsigned)Platform_CyclesToUs(s_execMaxCycles),
                     (unsigned)Platform_CyclesToUs(avg));
            LogBus_Push(line);

            s_statTick     = systemTick;
            s_execMaxCycles = 0u;
            s_execSumCycles = 0u;
            s_execCount     = 0u;
        }
    }
}
