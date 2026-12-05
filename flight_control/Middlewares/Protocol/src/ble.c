#include "ble.h"

uint8_t bleRxBuffer[BLE_RX_BUFFER_SIZE];
uint8_t bleTxBuffer[BLE_TX_BUFFER_SIZE];

__IO uint16_t bleRxIndexUart1;
__IO uint8_t bleRxStatusUart1;

void BLE_Init(uint32_t baudrate) {
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE); // Enable USART1 clock

    USART_InitTypeDef USART_InitStructure;
    USART_Cmd(USART1, DISABLE);
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART1, &USART_InitStructure);

    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 12;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);

    // Enable USART1 RX interrupt
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);
    USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE);
    USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE);
}

uint16_t BLE_ReadData(uint8_t* data) {
    uint16_t size;
    uint32_t primask;

    /* 与 ExtraSensor_ReadData 同款保护:
     * 若不关中断, memcpy 期间 USART1 ISR 更新索引会被随后的清零丢掉 */
    primask = __get_PRIMASK();
    __disable_irq();

    size = bleRxIndexUart1;
    if (size > 0) {
        memcpy(data, bleRxBuffer, size);
        data[size] = '\0'; // Null-terminate the string
        bleRxIndexUart1 = 0;
    }
    bleRxStatusUart1 = BLE_RX_STATE_IDLE;

    __set_PRIMASK(primask);
    return size;
}

/**
 * @brief 非阻塞发送: DMA 忙则直接丢弃本帧
 *
 * 原实现是 `for(timeout=0xFFFF; DMA busy; );` 忙等 —— 32 字节 @115200
 * 单包 2.78ms, 4 个遥测包在同一帧触发时合计阻塞约 8.3ms,
 * 超过 200Hz 主循环 5ms 预算 (重构前就是最大的抖动源)。
 *
 * 遥测本身是尽力而为的: 丢一帧无害, 阻塞控制环有害。
 */
void BLE_WriteData(uint8_t* data, uint16_t size) {
    uint16_t sendLen;

    if (size == 0) return;
    if (DMA_GetCmdStatus(DMA2_Stream7) != DISABLE) return;   /* 忙: 丢弃 */

    sendLen = (size > BLE_TX_BUFFER_SIZE) ? BLE_TX_BUFFER_SIZE : size;

    memcpy(bleTxBuffer, data, sendLen);

    DMA_ClearFlag(DMA2_Stream7, DMA_FLAG_TCIF7 | DMA_FLAG_HTIF7 | DMA_FLAG_TEIF7 | DMA_FLAG_DMEIF7 | DMA_FLAG_FEIF7);
    DMA_SetCurrDataCounter(DMA2_Stream7, sendLen);
    DMA_Cmd(DMA2_Stream7, ENABLE);
}