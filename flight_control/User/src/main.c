#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "control.h"
#include "ble.h"
#include "battery.h"
#include "navigator.h"
#include "flow.h"
#include "gps.h"
#include "platform.h"
#include "state_bus.h"
#include "sensors.h"
#include "app.h"

/* ════════════════════════════════════════════════════════════════════
 * main — 只负责"启动前"的初始化, 随后把控制权交给 FreeRTOS
 *
 * 重构前: 硬件初始化 + 一个 17 步的 for(;;) 主循环。
 * 重构后: 主循环每一步都被搬进 4 个任务 (任务表见 App/inc/app.h):
 *   IMU/EKF/控制 → control_task      气压/磁力/电池 → sensor_task
 *   串口/遥测    → comms_task        UI/按键        → ui_task
 * ════════════════════════════════════════════════════════════════════ */

static float init_altitude;

/* 磁力计重新校准入口 (0x1C): 飞行中拒绝, 避免中途作废地磁参考 */
static int8_t MagCalib_StartSafe(void) {
    if (Control_IsArmed())
        return -1;
    Attitude_StartMagCalibrate();
    return 0;
}

/* GPS 波特率切换 (GPS_BaudNext) 已移至 gps.c —— 它属于 GPS 模块。
 * 文本诊断行 (SendDiagText) 已移至 App/src/task_comms.c 的 telem_diag_text()
 * —— 它是遥测的一部分, 且数据改从 StateBus 诊断快照读取。 */


/* exampleTask (从未被创建的 FreeRTOS 示例任务) 已删除:
 * 调度器现在由 App_Start() 启动, 任务定义见 App/src/task_*.c */


int main() {
    RCC_ClocksTypeDef RCC_Clocks;
    /* Enable Clock Security System(CSS): this will generate an NMI exception
     when HSE clock fails *****************************************************/
    RCC_ClockSecuritySystemCmd(ENABLE);

    /*!< At this stage the microcontroller clock setting is already configured,
        this is done through SystemInit() function which is called from startup
        files before to branch to application main.
        To reconfigure the default setting of SystemInit() function,
        refer to system_stm32f4xx.c file */

    /* SysTick 不在这里配置 —— 交给 FreeRTOS。
     *
     * ★ 这是"加了 OLED_Init 就不闪灯"的真正原因 (与 I2C 无关):
     *   这里若提前开 SysTick, 而 main() 又跑了超过 1ms (OLED_Init 要几十
     *   ms), 第一个 tick 就会在 vTaskStartScheduler() 之前打进来。此时
     *     xNextTaskUnblockTime = 0 且 pxDelayedTaskList = NULL
     *   (tasks.c:494 / :462, 两者都要到 vTaskStartScheduler 里才初始化),
     *   于是 xTaskIncrementTick 走到
     *       listLIST_IS_EMPTY( pxDelayedTaskList )  →  解引用 NULL → HardFault。
     *
     *   不配 SysTick 时 main() 几微秒就进调度器, 恰好躲过这个窗口 ——
     *   所以"能闪灯"其实是运气。
     *
     * FreeRTOS 的 xPortStartScheduler() → prvSetupTimerInterrupt() 会用
     *   configCPU_CLOCK_HZ / configTICK_RATE_HZ - 1 = 83999
     * 重新配置 SysTick, 与原来那行完全等价 (port.c:830)。
     * 而且它在 portDISABLE_INTERRUPTS() 之后才开, 不会有上述竞态。 */
    SystemCoreClockUpdate();                           // 更新  RCC_Clocks 系统时钟变量
    RCC_GetClocksFreq(&RCC_Clocks);                    // 供需要 HCLK 的地方使用
    (void)RCC_Clocks;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    /* ★ 必须在任何 Delay_ms() 之前: 它使能 DWT 周期计数器。
     * 不调用的话 DWT->CYCCNT 恒为 0, Platform_DelayMs() 会死循环
     * (Sensors_Init() 里的 Delay_ms(50) 就会卡住 → 黑屏)。 */
    Platform_Init();

    /* ★ 必须打开: PA0 是按键输入, 不配置上拉就是浮空。
     * 浮空时 GPIOA->IDR 随机跳变, Key_Toggle_Handler 会误判成按键按下,
     * 导致窗口在没有输入的情况下自己从 NONE 跳到 IMU (实测 W2)。
     * GPIOA 的时钟本来就被 UART1/2/6 打开了, 所以不配也"能读", 只是读到噪声。 */
    Key_GPIO_Init();

    LED_GPIO_Init();

    /* ── LED 基准状态: 常亮 ────────────────────────────────────────
     * 上电先点亮, 调度器起来后由 ui_task 心跳接管闪烁 */
    GPIO_LED->BSRRH = GPIO_LED_PIN;    /* PC13 低电平 = 亮 */

    /* 电池: 初始化必须在调度器前 (ADC1 时钟 + EOC 中断 + PC0/PC1)。
     * 测量节拍在 task_sensor (Battery_Measure_Step, 100ms) —— 只迁了
     * Step 没迁 Init 会导致 pwr_adc_raw 恒 0、遥测电量恒 0%。 */
    Battery_GPIO_Init();
    Battery_ADC_Init();
    Battery_Measure_Reset();

    OLED_GPIO_Init();
    OLED_Init();
    GFX_Init();

    /* ══ 第 2 段: 窗口框架 + 状态总线 ══════════════════════════════
     * 注册窗口 + 初始化快照缓冲, 不碰硬件、不启动任务。 */
    UI_Logger_Init(&logWindow, 0, 0, 127, 60);
    Window_Init();
    StateBus_Init();
    Window_To(WINDOW_NONE);   /* 默认进罗盘页 (见 navigator.c Window_Init) */

    /* ══ 第 3 段: SPI + 三传感器 ══════════════════════════════════
     *   - SPI_Sensor_Init 配 SPI2
     *   - Sensors_Init 内部有 Delay_ms(50) (依赖 Platform_Init 的 DWT)
     *   - 三个驱动的 SPI 读写都是"轮询 + 0xFFFF 超时" */
    SPI_Sensor_GPIO_Init();
    SPI_Sensor_Init();
    Sensors_Init();
    init_altitude = g_initAltitude;

    /* ══ 第 4 段: 姿态 + PWM + 控制 ════════════════════════════════
     *   - Attitude_Init: 从 Flash 读加速度/磁力计校准参数 (persistence),
     *     并调 ekf_init() 把 EKF 状态、噪声参数、协方差初值全部铺好
     *   - PWM_TIM_Init: 使能 TIM3 并写 CCR, 这是电机输出通路
     *   - Control_Init: 装 7 个 PID 的参数 */
    Attitude_Init((sm_vec3_t){0}, (sm_vec3_t){1, 1, 1}, init_altitude);
    PWM_GPIO_Init();
    PWM_TIM_Init(PWM_PERIOD, PWM_PRESCALER);
    Control_Init();

    /* ══ 第 5 段: BLE 指令回调注册 ════════════════════════════════
     * 纯函数指针赋值 (command.c 里的 13 个槽位), 不碰硬件。
     * 真正解析 BLE 数据要等 comms_task 起来, 这里只是把表填好。 */
    Command_SetModeCallback(Control_SetMode);
    Command_SetThrottleCallback(Control_SetThrottle);
    Command_SetHeightCallback(Control_SetHeight);
    Command_MoveCallback(Control_Move);
    Command_SetAttitudeCallback(Control_SetAttitude);
    Command_SetArmCallback(Control_Arm);
    Command_SetDisarmCallback(Control_Disarm);
    Command_SetEStopCallback(Control_EmergencyStop);
    Command_SetTakeoffCallback(Control_Takeoff);
    Command_SetLandCallback(Control_Land);
    Command_SetHoverCallback(Control_Hover);
    Command_SetRollOLCallback(Control_RollOpenLoopTest);
    Command_SetMagCalibCallback(MagCalib_StartSafe);

    /* 版本标记: 区分固件版本, 一眼看出烧的是哪版 */
    GFX_Clear();
    GFX_DrawString(2, 28, "FC v2 -O1", GFX_COLOR_WHITE);
    GFX_Update();

    /* ══ 第 6 段: 三个串口 ════════════════════════════════════════
     *   USART1 = BLE      (DMA2 Stream2 RX / Stream7 TX)
     *   USART2 = 光流子板  (RXNE 中断, 无 DMA)
     *   USART6 = GPS      (RXNE 中断, 无 DMA)
     * 这一段会开三个 NVIC 中断, 是最后一个"可能卡"的点。 */
    Init_DMA_For_USART1_RX(bleRxBuffer, sizeof(bleRxBuffer));
    Init_DMA_For_USART1_TX(bleTxBuffer);
    UART1_GPIO_Init();
    UART2_GPIO_Init();
    Flow_Init();                                  /* 光流二进制帧解析器 */
    UART6_GPIO_Init();
    GPS_Init(GPS_BAUDRATE_DEFAULT);               /* NMEA (USART6, 8N1) */
    BLE_Init(BLE_BAUDRATE_115200);
    ExtraSensor_Init(ES_BAUDRATE_115200);
    UI_Logger_AddLine(&logWindow, "UART Init OK");

    /* ══ 第 7 段: 完整启动 (最后一步) ══════════════════════════════
     *   control_task (200Hz, TIM4 唤醒)  IMU → EKF → PID → PWM
     *   sensor_task  (100Hz)             气压/磁力/电池
     *   comms_task   (5ms)               光流/GPS/BLE 解析 + 遥测
     *   ui_task      (25Hz)              OLED 渲染 + 按键 + 心跳 LED
     *
     * ui_task 起来后接管屏幕 (默认罗盘页)。
     * 若失败: 屏幕会显示 ASSERT/STACK OVFL/SCHED FAIL (OLED 已就绪)。 */
    App_Start();

    return 0;   /* 不可达 */
}

/* ── 以下为原 for(;;) 主循环的剩余部分, 已全部搬入 App/src/task_*.c ──
 *  0x01/0x02/0x03/0x04 遥测 + 诊断文本  → task_comms.c (telem_*)
 *   按键长按档位 / 窗口切换链             → task_ui.c (handle_keys)
 *   BLE 指令解析                         → task_comms.c
 *   ControlAttitude_Loop / ControlMotor_Loop → task_control.c
 *   Window_Render                         → task_ui.c
 */

/*-----------------------------------------------------------*/

#if ( configCHECK_FOR_STACK_OVERFLOW > 0 )

    void vApplicationStackOverflowHook( TaskHandle_t xTask,
                                        char * pcTaskName )
    {
        ( void ) xTask;
        ( void ) pcTaskName;

        /* 上报到屏幕 + LED 慢闪, 而不是无声死循环 ——
         * 否则症状与 configASSERT 失败完全一样, 分不出来 */
        App_StackOverflow( pcTaskName );
    }

#endif /* #if ( configCHECK_FOR_STACK_OVERFLOW > 0 ) */
/*-----------------------------------------------------------*/
