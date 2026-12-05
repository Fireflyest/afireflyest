#ifndef __SENSORS_H
#define __SENSORS_H

#include <stdint.h>
#include "bmi260.h"
#include "bmp580.h"
#include "mmc5983ma.h"

/* ════════════════════════════════════════════════════════════════════
 * Sensors — SPI 传感器设备句柄与一次性初始化
 *
 * 职责边界:
 *   - 本模块持有三个设备句柄 + 气压计换算基准, 只在启动时初始化
 *   - 初始化完成后句柄为只读, 任何任务都可以安全读取 (无并发写)
 *   - 周期性 I/O 由 task_control / task_sensor 各自负责
 * ════════════════════════════════════════════════════════════════════ */

extern bmi260_dev_t     g_bmi;        /* IMU (只在启动后只读) */
extern bmp580_dev_t     g_baro;
extern bmp580_data_t    g_baroData;   /* 由 task_sensor 写 */
extern mmc5983ma_dev_t  g_mag;
extern mmc5983ma_raw_data_t g_magData; /* 由 task_sensor 写 */

extern float g_seaLevelPa;      /* 由 50m 假设反算的海平面气压 */
extern float g_initAltitude;    /* 启动基准高度 (m) */
extern float g_initTemperature; /* 启动温度 (°C) */

/* 完成全部传感器初始化 + 诊断日志。
 * 需在 App_Start() 之前、SPI/GPIO 就绪之后调用。 */
void Sensors_Init(void);

#endif /* __SENSORS_H */
