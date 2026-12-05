#include "sensors.h"
#include "spi_sensor.h"
#include "board.h"
#include "fps.h"
#include "navigator.h"     /* logWindow + UI_Logger_AddLine */

#include <stdio.h>

/* ════════════════════════════════════════════════════════════════════
 * 设备句柄 (启动后只读 —— 无并发写风险)
 * ════════════════════════════════════════════════════════════════════ */
bmi260_dev_t        g_bmi;
bmp580_dev_t        g_baro;
bmp580_data_t       g_baroData;
mmc5983ma_dev_t     g_mag;
mmc5983ma_raw_data_t g_magData;

float g_seaLevelPa     = 0.0f;
float g_initAltitude   = 0.0f;
float g_initTemperature = 0.0f;

/**
 * @brief 三传感器一次性初始化
 *
 * 分四步: 注册 → 配置 → 基准测量 → WHO_AM_I 诊断。
 * 每一步都保留原 main.c 的注释, 因为那里记录了实际踩过的坑。
 */
void Sensors_Init(void)
{
    char buf[64];
    int8_t imu_ret, baro_ret, mag_ret;
    uint8_t who;

    /* ── IMU: BMI260 ── */
    g_bmi.sensor_id = SPI_Sensor_Register(GPIO_IMU_SPI, GPIO_IMU_SPI_CS_PIN);
    BMI260_SetDelay(Delay_ms);
    imu_ret = BMI260_Init(&g_bmi);

    /* ── 气压计: BMP580 ── */
    g_baro.sensor_id = SPI_Sensor_Register(GPIO_BARO_SPI, GPIO_BARO_SPI_CS_PIN);
    BMP580_SetDelay(Delay_ms);
    baro_ret = BMP580_Init(&g_baro);

    /* ★ 气压计必须显式配置: BMP580_Init 只校验 chip ID 与状态位,
     * 不写任何测量寄存器。press_en (OSR_CONFIG bit6) 复位值为 0
     * → 压力测量被禁用 → 压力寄存器恒定 → 高度读数不动。
     * (OSR 是噪声/耗时的权衡, ODR 是 NORMAL 模式的连续测量速率) */
    BMP580_ConfigMeasurement(&g_baro,
                             BMP580_OSR_4X,   /* 压力过采样 (降噪声) */
                             BMP580_OSR_2X,   /* 温度过采样 */
                             BMP580_ODR_62HZ, /* 连续测量速率 */
                             1);              /* press_en = 1 使能压力 */

    /* ── 磁力计: MMC5983MA ── */
    g_mag.sensor_id = SPI_Sensor_Register(GPIO_MAG_SPI, GPIO_MAG_SPI_CS_PIN);
    MMC5983MA_SetDelay(Delay_ms);
    mag_ret = MMC5983MA_Init(&g_mag);

    /* ── 气压基准 ────────────────────────────────────────────────
     * 用 50m 假设反算海平面气压, 使开机点高度 = 50m。
     * 这是一个标签: 气压计的相对变化是准确的, 绝对值是假设。
     * (后续可改为用 GPS 的 MSL 海拔反算, 见讨论记录) */
    BMP580_ForcedMeasure(&g_baro, &g_baroData);
    g_seaLevelPa = BMP580_AltitudeToSeaLevelPressure(
        g_baroData.pressure_pa, g_baroData.temperature_deg, 50.0f);
    g_initAltitude = BMP580_PressureToAltitudeWithTemp(
        g_baroData.pressure_pa, g_baroData.temperature_deg, g_seaLevelPa);
    g_initTemperature = g_baroData.temperature_deg;
    BMP580_SetPowerMode(&g_baro, BMP580_MODE_NORMAL);

    Delay_ms(50);

    /* ── 诊断日志 ── */
    UI_Logger_AddLine(&logWindow, "Sensor Init OK");

    BMI260_WhoAmI(&g_bmi, &who);
    snprintf(buf, sizeof(buf), "BMI260: %d %d 0x%02X",
             g_bmi.sensor_id, imu_ret, who);
    UI_Logger_AddLine(&logWindow, buf);

    BMP580_WhoAmI(&g_baro, &who);
    snprintf(buf, sizeof(buf), "BMP580: %d %d 0x%02X",
             g_baro.sensor_id, baro_ret, who);
    UI_Logger_AddLine(&logWindow, buf);

    MMC5983MA_WhoAmI(&g_mag, &who);
    snprintf(buf, sizeof(buf), "MMC5983MA: %d %d 0x%02X",
             g_mag.sensor_id, mag_ret, who);
    UI_Logger_AddLine(&logWindow, buf);
}
