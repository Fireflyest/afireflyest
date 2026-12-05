#ifndef __STATE_BUS_H
#define __STATE_BUS_H

#include <stdint.h>

/* ════════════════════════════════════════════════════════════════════
 * State Bus — 任务间共享状态的唯一通道
 *
 * 设计约束 (来自顶层原则 4: 每份状态只有一个写者):
 *
 *   ┌─────────────┬──────────────┬──────────────────────────────┐
 *   │ 数据        │ 唯一写者     │ 读者                          │
 *   ├─────────────┼──────────────┼──────────────────────────────┤
 *   │ sensor      │ IMU: control │ control (attitude)            │
 *   │             │ 磁/气压: sensor │ ui (显示)                  │
 *   │ control     │ control      │ comms (遥测) / ui (显示)      │
 *   │ log         │ 任意任务     │ ui (唯一)                     │
 *   └─────────────┴──────────────┴──────────────────────────────┘
 *
 * 同步机制: Platform 临界区 (PRIMASK), 不用 seqlock —— 理由见 platform.h:
 * 读者优先级高于写者时, seqlock 的自旋等待会造成优先级反转。
 * ════════════════════════════════════════════════════════════════════ */

/* ── 传感器快照 ──────────────────────────────────────────────────── */
typedef struct {
    uint8_t  imu[14];       /* BMI260: accel[6] + gyro[6], 大端; [12..13] 保留 */
    uint8_t  mag[6];        /* MMC5983MA, 小端 */
    float    altitude;      /* 气压计高度 (m) */
    float    temperature;   /* 气压计温度 (°C) */
    uint8_t  has_imu;
    uint8_t  has_mag;
    uint8_t  has_baro;
} sensor_sample_t;

/* ── 控制状态快照 (供遥测/显示) ──────────────────────────────────── */
typedef struct {
    float    quat[4];       /* [w, x, y, z] */
    float    rateSet[3];    /* 外环目标角速度 (deg/s) */
    float    rateCmd;       /* 速率环输出 (混控前) */
    float    thrust;        /* 油门 % */
    float    gyroDps[3];    /* 实测陀螺 (deg/s) */
    uint8_t  armed;
    uint8_t  mode;          /* ControlMode_t */
    uint8_t  phase;         /* FlightPhase_t */
} control_state_t;

void StateBus_Init(void);

void StateBus_SetImu(const uint8_t raw[14]);
void StateBus_SetMag(const uint8_t raw[6]);
void StateBus_SetBaro(float altitude, float temperature);
void StateBus_GetSensor(sensor_sample_t *out);

void StateBus_SetControl(const control_state_t *s);
void StateBus_GetControl(control_state_t *out);

/* ── 诊断快照 (磁力计新息 / 对准状态) ──────────────────────────────
 * 这些量全部由 control_task 内部产生。若让 comms/ui 直接调
 * Attitude_Mag* 系列读取, 会与 control 并发访问 attitude 内部状态。
 * 统一由 control 打包成快照, 读者只看快照 → 无并发。 */
typedef struct {
    float    innovEma[3];       /* 磁力新息 EMA (µT) */
    uint32_t magOk;             /* 磁力计接受次数 */
    uint32_t magRej;            /* 磁力计门控拒绝次数 */
    float    innovPp;           /* 最近 1s 新息峰峰值最大分量 (µT) */
    float    magNorm;           /* 实测磁场模长 (µT) */
    float    magRefNorm;        /* 参考磁场模长 (µT) */
    uint8_t  magRefCalibrated;  /* 1 = 地磁参考已标定 */
    float    yawUnwrapped;      /* 连续化 yaw (°) */
    uint8_t  magCalibStatus;    /* 1=采集中 2=有效 3=失败 0=空闲 */
    float    magCalibProgress;  /* 0..1 */
    uint8_t  magCalibValid;     /* 1 = 已有有效参数 */
    uint8_t  alignState;        /* 对准状态 */
    int      alignCnt;          /* IMU 好帧计数 */
    int      alignMagCnt;       /* 磁场好帧计数 */
} diag_state_t;

void StateBus_SetDiag(const diag_state_t *d);
void StateBus_GetDiag(diag_state_t *out);

/* ── 日志消息环 ────────────────────────────────────────────────────
 * 目的: 让 UI 状态 (UI_Logger) 只被 ui_task 触碰。
 * 任意任务 LogBus_Push(), 只有 ui_task LogBus_Pop() 后才写 UI_Logger。 */
#define LOG_LINE_LEN      24   /* TEXTLIST_MAX_CHARS + 1 */
#define LOG_RING_DEPTH    8    /* 2 的幂 */

int  LogBus_Push(const char *line);   /* 任意任务 */
int  LogBus_Pop(char *out);           /* 仅 ui_task */

#endif /* __STATE_BUS_H */
