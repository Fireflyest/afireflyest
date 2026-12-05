#include "oled.h"
#include "dma.h" // Assumes Init_DMA_For_I2C1_TX is defined here

#define OLED_ADDRESS 0x78

uint16_t hasOLED = 1;

// Initialization Commands for SH1106 / SSD1306
static const uint8_t OLED_Init_Cmds[] = {
    0xAE, // Display Off
    0x20, 0x02, // Set Memory Addressing Mode to Page Mode (0x02) for SH1106 compatibility
    0xB0, // Set Page Start Address for Page Addressing Mode, 0-7
    0xC8, // Set COM Output Scan Direction
    0x00, // Set low column address
    0x10, // Set high column address
    0x40, // Set start line address
    0x81, 0xCF, // Set contrast control register
    0xA1, // Set segment re-map 0 to 127
    0xA6, // Set normal display
    0xA8, 0x3F, // Set multiplex ratio(1 to 64)
    0xA4, // 0xa4,Output follows RAM content;0xa5,Output ignores RAM content
    0xD3, 0x00, // Set display offset
    0xD5, 0x80, // Set display clock divide ratio/oscillator frequency
    0xD9, 0xF1, // Set pre-charge period
    0xDA, 0x12, // Set com pins hardware configuration
    0xDB, 0x40, // Set vcomh
    0x8D, 0x14, // Set Charge Pump enable/disable
    0xAF  // Turn on oled panel
};

/* ~10µs @84MHz —— I2C 恢复用的短延时 (只要能让从机跟上 SCL 边沿) */
static void i2c_bit_delay(void) {
    volatile uint32_t n = 840u;
    while (n-- != 0u) { }
}

/**
 * @brief I2C 总线恢复 —— 解决"热复位后屏幕不刷新, 必须断电"
 *
 * 机理: OLED 芯片不跟着 MCU 复位。上一次会话若在传输中途被打断,
 * SH1106 会一直握着 SDA 等一个 STOP; MCU 复位后 I2C1 是全新的,
 * 看不到那个 STOP → BUSY 标志永远置位 → OLED_Init 每条命令都超时
 * → hasOLED = 0 → GFX_Update 直接 return, 屏幕保留旧画面。
 *
 * 做法 (I2C 标准恢复流程):
 *   1. 把 PB8(SCL)/PB9(SDA) 切成开漏 GPIO, 释放 SDA
 *   2. SDA 仍为低就打 SCL 脉冲, 最多 9 个 (一个字节的位数),
 *      让从机把当前字节发完并释放 SDA
 *   3. 补一个 STOP: SDA 拉低 → SCL 拉高 → SDA 拉高
 *   4. 切回 AF4 (I2C1)
 *
 * 冷启动时 SDA 本来就是高的, 循环一次就退出, 代价可忽略。
 */
static void I2C_BusRecovery(void) {
    GPIO_InitTypeDef gpio;
    int i;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_8 | GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_OD;      /* 开漏 + 上拉, 与 I2C 电气一致 */
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &gpio);

    GPIO_SetBits(GPIOB, GPIO_Pin_9);      /* 先释放 SDA */
    i2c_bit_delay();

    for (i = 0; i < 9 && GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9) == Bit_RESET; i++) {
        GPIO_ResetBits(GPIOB, GPIO_Pin_8);   /* SCL low  */
        i2c_bit_delay();
        GPIO_SetBits(GPIOB, GPIO_Pin_8);     /* SCL high */
        i2c_bit_delay();
    }

    /* STOP: SDA 低 → SCL 高 → SDA 高 */
    GPIO_ResetBits(GPIOB, GPIO_Pin_9);
    i2c_bit_delay();
    GPIO_SetBits(GPIOB, GPIO_Pin_8);
    i2c_bit_delay();
    GPIO_SetBits(GPIOB, GPIO_Pin_9);
    i2c_bit_delay();

    /* 切回 I2C1 复用 (与 OLED_GPIO_Init 一致) */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_I2C1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource9, GPIO_AF_I2C1);
    gpio.GPIO_Mode = GPIO_Mode_AF;
    GPIO_Init(GPIOB, &gpio);
}

// Internal I2C GPIO and Peripheral Initialization
static void I2C_Configuration(void) {
    /* ★ 先恢复总线, 再初始化 I2C 外设 —— 顺序不能反:
     * 总线卡住时 I2C_Init 后的第一次传输就会全部超时。 */
    I2C_BusRecovery();

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    
    I2C_InitTypeDef I2C_InitStructure;
    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_InitStructure.I2C_OwnAddress1 = 0x00;           // Own address (not used in master mode)
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    // I2C_InitStructure.I2C_ClockSpeed = 400000;          // 400 KHz (Fast mode) , 840KHz max
    I2C_InitStructure.I2C_ClockSpeed = 800000;          // 400 KHz (Fast mode) , 840KHz max
    
    /* Initialize I2C peripheral */
    I2C_Init(I2C1, &I2C_InitStructure);

    /* Enable I2C */
    I2C_Cmd(I2C1, ENABLE);

    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = DMA1_Stream6_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 13;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

static uint16_t OLED_WriteCmd(uint8_t cmd) {
    uint16_t timeout;
    for (timeout = 0xFFFF; timeout > 0 && I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY); timeout--);
    I2C_GenerateSTART(I2C1, ENABLE);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT); timeout--);
    I2C_Send7bitAddress(I2C1, OLED_ADDRESS, I2C_Direction_Transmitter);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED); timeout--);
    I2C_SendData(I2C1, 0x00); // Co=0, D/C#=0 (Command)
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED); timeout--);
    I2C_SendData(I2C1, cmd);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED); timeout--);
    I2C_GenerateSTOP(I2C1, ENABLE);
    return timeout;
}

/* 返回最后一次轮询的剩余超时值: 0 = 该次传输没完成 (NACK / 总线卡住)。
 * 调用方必须检查 —— 否则失败时会静默跑满 0xFFFF 次轮询, 1056 次清屏
 * 调用累积起来能让启动卡住一分多钟。 */
static uint16_t OLED_WriteData(uint8_t data) {
    uint16_t timeout;
    for (timeout = 0xFFFF; timeout > 0 && I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY); timeout--);
    I2C_GenerateSTART(I2C1, ENABLE);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT); timeout--);
    I2C_Send7bitAddress(I2C1, OLED_ADDRESS, I2C_Direction_Transmitter);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED); timeout--);
    I2C_SendData(I2C1, 0x40); // Co=0, D/C#=1 (Data)
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED); timeout--);
    I2C_SendData(I2C1, data);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED); timeout--);
    I2C_GenerateSTOP(I2C1, ENABLE);
    return timeout;
}

void OLED_Init(void) {
    I2C_Configuration();
    
    // Send Initialization Sequence
    for (int i = 0; i < sizeof(OLED_Init_Cmds); i++) {
        uint16_t timeout = OLED_WriteCmd(OLED_Init_Cmds[i]);
        if (timeout == 0) {
            hasOLED = 0; // Mark OLED as not present if any command fails
            return;
        }
    }
    
    /* 清屏: 8 页 × 132 字节 = 1056 次传输。
     * 每一次都检查超时: 只要总线不通就立刻放弃并标记 OLED 缺席,
     * 否则 1056 × 最多 5 个 0xFFFF 轮询会把启动拖住几十秒。 */
    for (int i = 0; i < 8; i++) {
        if (OLED_WriteCmd(0xB0 + i) == 0) { hasOLED = 0; return; }
        if (OLED_WriteCmd(0x00) == 0)     { hasOLED = 0; return; }
        if (OLED_WriteCmd(0x10) == 0)     { hasOLED = 0; return; }

        for (int j = 0; j < 132; j++) {
            if (OLED_WriteData(0x00) == 0) { hasOLED = 0; return; }
        }
    }

    /* Enable I2C DMA Request feature */
    I2C_DMACmd(I2C1, ENABLE);
}

void OLED_UpdatePage_DMA(uint8_t pageIdx, uint8_t* pBuffer) {
    // 1. Set Page and Column Address (SH1106 specific offset 0x02)
    OLED_WriteCmd(0xB0 + pageIdx);
    OLED_WriteCmd(0x02); // Lower Column Start
    OLED_WriteCmd(0x10); // Higher Column Start

    // 2. Prepare I2C for Data Stream
    uint16_t timeout;
    for (timeout = 0xFFFF; timeout > 0 && I2C_GetFlagStatus(I2C1, I2C_FLAG_BUSY); timeout--);
    
    I2C_GenerateSTART(I2C1, ENABLE);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_MODE_SELECT); timeout--);
    
    I2C_Send7bitAddress(I2C1, OLED_ADDRESS, I2C_Direction_Transmitter);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED); timeout--);
    
    // Send Control Byte 0x40 (Data Stream follows)
    I2C_SendData(I2C1, 0x40);
    for (timeout = 0xFFFF; timeout > 0 && !I2C_CheckEvent(I2C1, I2C_EVENT_MASTER_BYTE_TRANSMITTED); timeout--);
    
    // 3. Trigger DMA for 128 bytes of pixel data
    // Note: Init_DMA_For_I2C1_TX must be defined in dma.c
    Init_DMA_For_I2C1_TX(pBuffer, 128);

    // Enable DMA TC interrupt to send STOP (handled in stm32f4xx_it.c)
    DMA_ITConfig(DMA1_Stream6, DMA_IT_TC, ENABLE);
    DMA_Cmd(DMA1_Stream6, ENABLE);
}

uint8_t OLED_IsDMABusy(void) {
    return (DMA_GetCmdStatus(DMA1_Stream6) != DISABLE);
}