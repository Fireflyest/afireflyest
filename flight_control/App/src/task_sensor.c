#include "app.h"
#include "state_bus.h"
#include "sensors.h"
#include "battery.h"

/* ════════════════════════════════════════════════════════════════════
 * sensor_task — 辅助传感器 I/O (prio 3, 100Hz)
 *
 * 职责边界: 只做 I/O 和换算, 不做任何估计/控制计算。
 *   气压计 BMP580 → 高度/温度 → StateBus
 *   磁力计 MMC5983MA → 原始值   → StateBus (非阻塞轮询, 有新数据才发)
 *   电池 ADC 状态机             → battery 模块自管
 *
 * ★ IMU 不在这里: 见 task_control.c 顶部说明 (优先级会导致读到上一帧)。
 * ════════════════════════════════════════════════════════════════════ */

void TaskSensor_Entry(void *arg)
{
    TickType_t lastWake = xTaskGetTickCount();

    (void)arg;

    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000u / APP_SENSOR_HZ));

        /* ── 气压计 (NORMAL 模式连续测量, 读即取最新) ── */
        BMP580_ReadData(&g_baro, &g_baroData);
        {
            float alt = BMP580_PressureToAltitudeWithTemp(
                g_baroData.pressure_pa,
                g_baroData.temperature_deg,
                g_seaLevelPa);
            StateBus_SetBaro(alt, g_baroData.temperature_deg);
        }

        /* ── 磁力计: 非阻塞状态机, 只有新数据才发布 ── */
        if (MMC5983MA_ReadMagRawPoll(&g_mag, &g_magData)) {
            int32_t xc = (int32_t)g_magData.x - (int32_t)MMC_NULL_FIELD_16BIT;
            int32_t yc = (int32_t)g_magData.y - (int32_t)MMC_NULL_FIELD_16BIT;
            int32_t zc = (int32_t)g_magData.z - (int32_t)MMC_NULL_FIELD_16BIT;
            int16_t x = (int16_t)xc;
            int16_t y = (int16_t)yc;
            int16_t z = (int16_t)zc;
            uint8_t raw[6];

            raw[0] = (uint8_t)(x & 0xFF);
            raw[1] = (uint8_t)((x >> 8) & 0xFF);
            raw[2] = (uint8_t)(y & 0xFF);
            raw[3] = (uint8_t)((y >> 8) & 0xFF);
            raw[4] = (uint8_t)(z & 0xFF);
            raw[5] = (uint8_t)((z >> 8) & 0xFF);

            StateBus_SetMag(raw);
        }

        /* ── 电池 ADC (非阻塞状态机) ── */
        Battery_Measure_Step();
    }
}
