#include "app.h"
#include "state_bus.h"
#include "fps.h"
#include "ble.h"
#include "extra_sensor.h"
#include "flow.h"
#include "gps.h"
#include "command.h"
#include "battery.h"

#include <string.h>
#include <stdio.h>

/* ════════════════════════════════════════════════════════════════════
 * comms_task — 通信与遥测 (prio 2, 5ms)
 *
 * 职责:
 *   1. 排空三个串口的数据 (光流 USART2 / GPS USART6 / BLE USART1)
 *   2. 解析并执行 BLE 指令
 *   3. 发送遥测包 (全部从 StateBus 快照读, 不碰业务模块内部状态)
 *   4. 周期性诊断文本与链路统计
 *
 * 设计约束:
 *   - 本任务是 GPS/光流解析的唯一执行者 → 可安全读它们的内部状态
 *   - 但 attitude / control 归 control_task 所有, 这里一律走 StateBus
 *   - 所有发送非阻塞 (见 BLE_WriteData 的改动), 绝不等待 DMA
 * ════════════════════════════════════════════════════════════════════ */

#define SEND_BINARY_TELEMETRY 1

/* ── 0x01 状态包 ──────────────────────────────────────────────────── */
static void telem_status(const control_state_t *cs)
{
#if SEND_BINARY_TELEMETRY
    uint8_t buf[32];
    gps_data_t gd;
    int16_t rssi = 0;

    GPS_GetSnapshot(&gd);

    memset(buf, 0, sizeof(buf));
    buf[0] = 0xAA;
    buf[1] = 0x01;
    buf[2] = cs->phase;
    buf[3] = cs->mode;
    buf[4] = cs->armed;
    buf[5] = Battery_GetPercentage();
    buf[6] = gd.sats_used;
    memcpy(&buf[7], &rssi, 2);

    BLE_WriteData(buf, 32);
#endif
}

/* ── 0x02 姿态包 ──────────────────────────────────────────────────── */
static void telem_attitude(const control_state_t *cs)
{
#if SEND_BINARY_TELEMETRY
    uint8_t buf[32];

    memset(buf, 0, sizeof(buf));
    buf[0] = 0xAA;
    buf[1] = 0x02;
    memcpy(&buf[2],  &cs->quat[0], 4);
    memcpy(&buf[6],  &cs->quat[1], 4);
    memcpy(&buf[10], &cs->quat[2], 4);
    memcpy(&buf[14], &cs->quat[3], 4);
    memcpy(&buf[18], &cs->rateSet[0], 4);
    memcpy(&buf[22], &cs->rateSet[1], 4);
    memcpy(&buf[26], &cs->rateSet[2], 4);

    BLE_WriteData(buf, 32);
#endif
}

/* ── 0x04 速率环诊断包 ────────────────────────────────────────────── */
static void telem_rate(const control_state_t *cs)
{
#if SEND_BINARY_TELEMETRY
    uint8_t buf[32];

    memset(buf, 0, sizeof(buf));
    buf[0] = 0xAA;
    buf[1] = 0x04;
    memcpy(&buf[2],  &cs->gyroDps[0], 4);
    memcpy(&buf[6],  &cs->gyroDps[1], 4);
    memcpy(&buf[10], &cs->gyroDps[2], 4);
    memcpy(&buf[14], &cs->rateCmd, 4);

    BLE_WriteData(buf, 32);
#endif
}

/* ── 0x03 GPS 包 ──────────────────────────────────────────────────── */
static void telem_gps(void)
{
#if SEND_BINARY_TELEMETRY
    uint8_t buf[32];
    gps_data_t gd;
    double latitude, longitude;
    float altitude, velocity;

    GPS_GetSnapshot(&gd);

    memset(buf, 0, sizeof(buf));
    buf[0] = 0xAA;
    buf[1] = 0x03;

    /* 计算走硬件单精度再拓宽: double 除法是软件仿真 (慢 20~100 倍),
     * 且 1e-6° 量化 (~0.25m) 远低于 GPS 噪声 (1~2.5m)。
     * 线格式不变 —— 仍是 8 字节 IEEE754 double, 接收端无需改动。 */
    latitude  = (gd.pos_valid && gd.lat_udeg != 0)
                    ? ((float)gd.lat_udeg / 1e6f) : 0.0;
    longitude = (gd.pos_valid && gd.lon_udeg != 0)
                    ? ((float)gd.lon_udeg / 1e6f) : 0.0;
    memcpy(&buf[2],  &latitude, 8);
    memcpy(&buf[10], &longitude, 8);

    /* 高度仍取气压计 (与原实现一致); GPS 未接入融合 */
    {
        sensor_sample_t s;
        StateBus_GetSensor(&s);
        altitude = s.altitude;
    }
    memcpy(&buf[18], &altitude, 4);

    velocity = gd.has_speed ? gd.speed_mps : 0.0f;
    memcpy(&buf[22], &velocity, 4);

    BLE_WriteData(buf, 32);
#endif
}

/* ── 文本诊断行 (500ms, ≤64B 受 BLE_TX_BUFFER_SIZE 限制) ────────────
 * 全部数据来自 control 打包的 diag 快照 —— 本任务绝不直接读 attitude。
 *
 *  C1   = 地磁参考已标定 (磁力计在修正 yaw)
 *  X/Y/Z = 磁场新息 EMA (µT)
 *  Q     = 最近 1s 新息峰峰值最大分量 (µT)
 *  R     = 门控拒绝计数 (k=千)
 *  N/E   = 实测/参考磁场模长 (µT)
 *  W     = yaw (°)
 *  A/M   = 对准状态 / 磁力计校准进度
 * 不用 %f: newlib-nano 未必链接 float printf, 手工拆整数小数 */
static void telem_diag_text(void)
{
    diag_state_t d;
    char line[64];
    int len;

    StateBus_GetDiag(&d);

    {
        int xi = (int)d.innovEma[0];
        int yi = (int)d.innovEma[1];
        int zi = (int)d.innovEma[2];
        char rbuf[6];

        if (xi > 99) xi = 99;   if (xi < -99) xi = -99;
        if (yi > 99) yi = 99;   if (yi < -99) yi = -99;
        if (zi > 99) zi = 99;   if (zi < -99) zi = -99;

        if (d.magRej >= 1000u) {
            unsigned rk = (unsigned)(d.magRej / 1000u);
            if (rk > 999u) rk = 999u;
            snprintf(rbuf, sizeof(rbuf), "%uk", rk);
        } else {
            snprintf(rbuf, sizeof(rbuf), "%u", (unsigned)d.magRej);
        }

        {
            int ni = (int)(d.magNorm + 0.5f);
            int ei = (int)(d.magRefNorm + 0.5f);
            int qp = (int)(d.innovPp + 0.5f);
            float ya = (d.yawUnwrapped < 0.0f) ? -d.yawUnwrapped : d.yawUnwrapped;
            char ysign = (d.yawUnwrapped < 0.0f) ? '-' : '+';
            int ydeg = (int)ya;
            int yfrac = (int)((ya - (float)ydeg) * 10.0f + 0.5f);
            int mv;

            if (ni < 0) ni = 0;  if (ni > 999) ni = 999;
            if (ei < 0) ei = 0;  if (ei > 999) ei = 999;
            if (qp < 0) qp = 0;  if (qp > 999) qp = 999;
            if (yfrac >= 10) { ydeg++; yfrac = 0; }

            if (d.magCalibStatus == 1u) {
                mv = (int)(d.magCalibProgress * 100.0f + 0.5f);
                if (mv > 100) mv = 100;
            } else if (d.magCalibValid) {
                mv = 100;
            } else {
                mv = (d.magCalibStatus == 3u) ? -1 : 0;
            }

            len = snprintf(line, sizeof(line),
                           "C%c A%d M%3d m%3d X%+3d Y%+3d Z%+3d Q%d R%s N%d E%d W%c%d.%d\r\n",
                           d.magRefCalibrated ? '1' : '0',
                           d.alignState, mv, d.alignMagCnt,
                           xi, yi, zi, qp, rbuf, ni, ei,
                           ysign, ydeg, yfrac);
        }
    }

    if (len > 0) {
        if (len >= (int)sizeof(line)) {
            len = (int)sizeof(line) - 1;
        }
        BLE_WriteData((uint8_t*)line, (uint16_t)len);
    }
}

/* ════════════════════════════════════════════════════════════════════
 * 任务主循环
 * ════════════════════════════════════════════════════════════════════ */
void TaskComms_Entry(void *arg)
{
    TickType_t lastWake = xTaskGetTickCount();
    static uint8_t  tick;
    static uint32_t statTick;
    static uint32_t diagTick;

    (void)arg;

    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(APP_COMMS_PERIOD_MS));

        tick++;

        /* ── 光流 (USART2, 二进制帧状态机) ── */
        {
            uint8_t rx[ES_RX_BUFFER_SIZE];
            uint16_t n = ExtraSensor_ReadData(rx);
            if (n > 0u) {
                Flow_FeedBytes(rx, n);
            }
            Flow_Update();      /* 200ms 无有效帧 → link_ok = 0 */
        }

        /* ── GPS (USART6, NMEA) ── */
        GPS_Update();

        /* ── BLE 指令 ── */
        if (bleRxStatusUart1 == BLE_RX_STATE_COMPLETE) {
            uint8_t buf[12];
            uint16_t len = BLE_ReadData(buf);

            if (len > 0u) {
                uint8_t result = Command_ParseAndExecute((char*)buf, len);
                BLE_WriteData(&result, 1);
                LogBus_Push((char*)buf);
            }
        }

        /* ── 遥测 ── */
        {
            control_state_t cs;
            StateBus_GetControl(&cs);

            if (tick % 20u == 0u) telem_status(&cs);
            if (tick % 5u  == 0u) telem_attitude(&cs);
            if (tick % 2u  == 0u) telem_rate(&cs);
            if (tick % 10u == 0u) telem_gps();
        }

        if ((uint32_t)(systemTick - diagTick) >= 500u) {
            diagTick = systemTick;
            telem_diag_text();
        }

        /* ── 10s 链路统计 ── */
        if ((uint32_t)(systemTick - statTick) >= 10000u) {
            const flow_data_t *fl = Flow_Get();
            char line[LOG_LINE_LEN];

            statTick = systemTick;
            snprintf(line, sizeof(line), "F ok%lu c%lu l%lu e%u",
                     (unsigned long)fl->rx_ok,
                     (unsigned long)fl->rx_crc_err,
                     (unsigned long)fl->rx_lost,
                     (unsigned)esUart2Err);
            LogBus_Push(line);
        }
    }
}
