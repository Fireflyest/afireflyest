#include "state_bus.h"
#include "platform.h"

#include <string.h>

/* ════════════════════════════════════════════════════════════════════
 * 1. 传感器快照
 * ════════════════════════════════════════════════════════════════════ */

static sensor_sample_t  s_sensor;
static control_state_t  s_control;

void StateBus_Init(void)
{
    memset(&s_sensor, 0, sizeof(s_sensor));
    memset(&s_control, 0, sizeof(s_control));
    s_control.quat[0] = 1.0f;   /* 单位四元数 */
}

void StateBus_SetImu(const uint8_t raw[14])
{
    uint32_t pm = Platform_CritEnter();
    memcpy(s_sensor.imu, raw, 14);
    s_sensor.has_imu = 1u;
    Platform_CritExit(pm);
}

void StateBus_SetMag(const uint8_t raw[6])
{
    uint32_t pm = Platform_CritEnter();
    memcpy(s_sensor.mag, raw, 6);
    s_sensor.has_mag = 1u;
    Platform_CritExit(pm);
}

void StateBus_SetBaro(float altitude, float temperature)
{
    uint32_t pm = Platform_CritEnter();
    s_sensor.altitude    = altitude;
    s_sensor.temperature = temperature;
    s_sensor.has_baro    = 1u;
    Platform_CritExit(pm);
}

void StateBus_GetSensor(sensor_sample_t *out)
{
    uint32_t pm = Platform_CritEnter();
    *out = s_sensor;
    Platform_CritExit(pm);
}

/* ════════════════════════════════════════════════════════════════════
 * 2. 控制状态快照
 * ════════════════════════════════════════════════════════════════════ */

void StateBus_SetControl(const control_state_t *s)
{
    uint32_t pm = Platform_CritEnter();
    s_control = *s;
    Platform_CritExit(pm);
}

void StateBus_GetControl(control_state_t *out)
{
    uint32_t pm = Platform_CritEnter();
    *out = s_control;
    Platform_CritExit(pm);
}

/* ════════════════════════════════════════════════════════════════════
 * 2b. 诊断快照
 * ════════════════════════════════════════════════════════════════════ */

static diag_state_t s_diag;

void StateBus_SetDiag(const diag_state_t *d)
{
    uint32_t pm = Platform_CritEnter();
    s_diag = *d;
    Platform_CritExit(pm);
}

void StateBus_GetDiag(diag_state_t *out)
{
    uint32_t pm = Platform_CritEnter();
    *out = s_diag;
    Platform_CritExit(pm);
}

/* ════════════════════════════════════════════════════════════════════
 * 3. 日志消息环 (SPSC: 多写者经临界区 / 单读者 ui_task)
 *
 * 写者在临界区内先写数据、再推进 head —— 读者看到 head 前进时,
 * 数据必然已完整, 因此读者无需加锁。
 * ════════════════════════════════════════════════════════════════════ */

static char     s_logBuf[LOG_RING_DEPTH][LOG_LINE_LEN];
static volatile uint16_t s_logHead;   /* 仅写者推进 (临界区内) */
static volatile uint16_t s_logTail;   /* 仅读者推进 (ui_task) */
static volatile uint32_t s_logDrops;

int LogBus_Push(const char *line)
{
    uint16_t next;
    uint32_t pm;

    if (line == NULL) {
        return 0;
    }

    pm = Platform_CritEnter();

    next = (uint16_t)((s_logHead + 1u) % LOG_RING_DEPTH);
    if (next == s_logTail) {
        s_logDrops++;              /* 满: 丢弃, 不阻塞调用者 */
        Platform_CritExit(pm);
        return 0;
    }

    strncpy(s_logBuf[s_logHead], line, LOG_LINE_LEN - 1u);
    s_logBuf[s_logHead][LOG_LINE_LEN - 1u] = '\0';
    s_logHead = next;              /* 数据先写完, 再发布 */

    Platform_CritExit(pm);
    return 1;
}

int LogBus_Pop(char *out)
{
    if (out == NULL) {
        return 0;
    }
    if (s_logTail == s_logHead) {
        return 0;                  /* 空 */
    }

    memcpy(out, s_logBuf[s_logTail], LOG_LINE_LEN);
    out[LOG_LINE_LEN - 1u] = '\0';
    s_logTail = (uint16_t)((s_logTail + 1u) % LOG_RING_DEPTH);
    return 1;
}
