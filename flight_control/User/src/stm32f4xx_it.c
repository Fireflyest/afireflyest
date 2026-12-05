/**
  ******************************************************************************
  * @file    Project/STM32F4xx_StdPeriph_Templates/stm32f4xx_it.c 
  * @author  MCD Application Team
  * @version V1.8.0
  * @date    04-November-2016
  * @brief   Main Interrupt Service Routines.
  *          This file provides template for all exceptions handler and 
  *          peripherals interrupt service routine.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT 2016 STMicroelectronics</center></h2>
  *
  * Licensed under MCD-ST Liberty SW License Agreement V2, (the "License");
  * You may not use this file except in compliance with the License.
  * You may obtain a copy of the License at:
  *
  *        http://www.st.com/software_license_agreement_liberty_v2
  *
  * Unless required by applicable law or agreed to in writing, software 
  * distributed under the License is distributed on an "AS IS" BASIS, 
  * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  * See the License for the specific language governing permissions and
  * limitations under the License.
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_it.h"

#include "main.h"

extern void vPortSVCHandler(void);
extern void xPortPendSVHandler(void);
extern void xPortSysTickHandler(void);


/** @addtogroup Template_Project
  * @{
  */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M4 Processor Exceptions Handlers                         */
/******************************************************************************/

/**
  * @brief  This function handles NMI exception.
  * @param  None
  * @retval None
  */
void NMI_Handler(void)
{
}

/**
  * @brief  This function handles Hard Fault exception.
  * @param  None
  * @retval None
  */
void HardFault_Handler(void)
{
  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Memory Manage exception.
  * @param  None
  * @retval None
  */
void MemManage_Handler(void)
{
  /* Go to infinite loop when Memory Manage exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Bus Fault exception.
  * @param  None
  * @retval None
  */
void BusFault_Handler(void)
{
  /* Go to infinite loop when Bus Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Usage Fault exception.
  * @param  None
  * @retval None
  */
void UsageFault_Handler(void)
{
  /* Go to infinite loop when Usage Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles SVCall exception.
  * @param  None
  * @retval None
  */
void SVC_Handler(void)
{
  /* naked: 不生成 push/pop, 直接 b 过去, 保持 lr = EXC_RETURN 不被破坏。
   * vPortSVCHandler 内部 ldmia 恢复首任务现场后 bx lr 完成异常返回。 */
  __asm volatile ("b vPortSVCHandler");
}

/**
  * @brief  This function handles Debug Monitor exception.
  * @param  None
  * @retval None
  */
void DebugMon_Handler(void)
{
}

/**
  * @brief  This function handles PendSVC exception.
  * @param  None
  * @retval None
  */
void PendSV_Handler(void)
{
  /* ★ 关键: 必须 naked + b 直接跳转, 不能用普通 C 函数调用。
   * xPortPendSVHandler 是 naked, 用 stmdb {r4-r11, lr} 把 lr(EXC_RETURN)
   * 存进任务栈、恢复时 ldmia 取回再 bx lr 做异常返回。
   * 若此处 push{lr}/bl/pop{pc}: bl 会把 lr 改成返回地址 0x800c58f, 存进
   * 任务栈的就不是 EXC_RETURN; 恢复后经 pop{pc} 弹出的是"被切走的旧任务"
   * 的 EXC_RETURN。新旧任务帧长度不一致时 (用过 FPU=104B / 没用过=32B)
   * 按错误长度出栈 → 垃圾 xPSR(T=0) → INVSTATE → PC=0 → 全系统冻结。
   * 优先级由内核设为最低, 因此不会打断任何 ISR。 */
  __asm volatile ("b xPortPendSVHandler");
}

/**
  * @brief  This function handles SysTick Handler.
  * @param  None
  * @retval None
  */
void SysTick_Handler(void)
{
    /* FreeRTOS 的 1ms 时基 (必须, 否则 vTaskDelayUntil 不走) */
    xPortSysTickHandler();
    /* 项目自己的毫秒计数, 全工程 (GPS/光流/按键/窗口) 都在用 */
    systemTick++;
}

/******************************************************************************/
/*                 STM32F4xx Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f4xx.s).                                               */
/******************************************************************************/


void USART1_IRQHandler(void) {
    if (USART_GetITStatus(USART1, USART_IT_IDLE) != RESET) {
        volatile uint32_t temp;
        temp = USART1->SR;
        temp = USART1->DR;

        DMA_Cmd(DMA2_Stream2, DISABLE); 
        uint16_t timeout;
        for (timeout = 0xFFFF; DMA_GetCmdStatus(DMA2_Stream2) != DISABLE && timeout > 0; timeout--) ;

        bleRxIndexUart1 = sizeof(bleRxBuffer) - DMA_GetCurrDataCounter(DMA2_Stream2);
        bleRxStatusUart1 = BLE_RX_STATE_COMPLETE;

        DMA_ClearFlag(DMA2_Stream2, DMA_FLAG_TCIF2 | DMA_FLAG_HTIF2 | DMA_FLAG_TEIF2 | DMA_FLAG_DMEIF2 | DMA_FLAG_FEIF2);

        DMA_SetCurrDataCounter(DMA2_Stream2, sizeof(bleRxBuffer));
        DMA_Cmd(DMA2_Stream2, ENABLE);
    }
}

void USART2_IRQHandler(void) {
    /* ★ 关键: 先一次性快照 SR。
     * STM32 的 IDLE 标志清除序列是 “读 SR 再读 DR” —— 后续任何一次
     * SR+DR 读序列 (包括 USART_GetITStatus + USART_ReceiveData) 都会
     * 把它提前清掉。所以必须先记住 IDLE 是否置位, 再取字节。 */
    uint16_t sr = USART2->SR;
    int idle = (sr & USART_FLAG_IDLE) ? 1 : 0;

    /* 线路错误计数 (FE 帧错/NE 噪声/ORE 溢出/PE 校验) 与清除 */
    if (sr & (USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_ORE | USART_FLAG_PE)) {
        (void)USART2->SR;
        (void)USART2->DR;
        esUart2Err++;
    }

    if (sr & USART_FLAG_RXNE) {
        /* 取走字节: 读 DR 同时清 RXNE, 并顺带完成清 IDLE 的 SR+DR 序列 */
        uint8_t ch = (uint8_t)USART2->DR;
        LED_On();
        if (esRxIndexUart2 < ES_RX_BUFFER_SIZE - 1)
            esRxBuffer[esRxIndexUart2++] = ch;
        /* 缓冲满也必须读走, 否则 RXNE 不清会引发 ORE 风暴 */
    } else if (idle) {
        /* 只有 IDLE 没有字节: 补一次 SR+DR 读把 IDLE 清掉 */
        (void)USART2->SR;
        (void)USART2->DR;
    }

    if (idle)
        esRxStatusUart2 = ES_RX_STATE_COMPLETE;
}

/* USART6: GPS / 北斗模块 NMEA 接收 (PA11 TX / PA12 RX)
 * 只收字节进环形缓冲, 组句与解析都在主循环 GPS_Update() 里做。
 * 注意 DR 只读一次: 读 DR 会同时清 RXNE/ORE/FE/NE/PE,
 * 重复读会拿到旧数据 (USART2 里为了清 IDLE 才多读了那一次)。
 *
 * ORE 与其他错误要区别对待:
 *   ORE = 之前有字节被覆盖丢了 (主循环忙 OLED 刷屏), 现在 RDR 里这个
 *         字节本身仍可能是好的 → 必须保留, 否则整条数据流错位
 *   FE/NE/PE = 当前字节本身坏 (帧错/噪声/校验错) → 才丢弃 */
void USART6_IRQHandler(void) {
    uint16_t sr = USART6->SR;

    if (sr & USART_FLAG_RXNE) {
        uint8_t ch = (uint8_t)USART6->DR;   /* 读 DR: 清 RXNE 并顺带清 ORE */
        GPS_RawIsr();                       /* 线上真实到字节 (好坏都算) */
        if (sr & (USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)) {
            /* FE 且数据全 0: 这一帧的 8 个数据位和停止位都被采样为 0,
             * 即整个帧时间内 RX 引脚都是低电平 (UART 正常空闲应为高) */
            if ((sr & USART_FLAG_FE) && ch == 0x00u) {
                GPS_BreakIsr();
            }
            GPS_LineErrorIsr();
        } else {
            GPS_RxIsr(ch);
        }
        if (sr & USART_FLAG_ORE) {
            GPS_OverrunIsr();   /* 有字节丢了, 但 ch 已收下 */
        }
    } else if (sr & (USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_ORE | USART_FLAG_PE)) {
        /* 只有错误没有数据: 读 SR+DR 清标志 */
        (void)USART6->SR;
        (void)USART6->DR;
        GPS_LineErrorIsr();
    }
}

void DMA1_Stream6_IRQHandler(void) {
    if (DMA_GetITStatus(DMA1_Stream6, DMA_IT_TCIF6)) {
        DMA_ClearITPendingBit(DMA1_Stream6, DMA_IT_TCIF6);
        I2C_GenerateSTOP(I2C1, ENABLE);
        DMA_Cmd(DMA1_Stream6, DISABLE);
    }
}


void ADC_IRQHandler(void)
{
    if (ADC_GetITStatus(ADC1, ADC_IT_EOC))
    {
        pwr_adc_raw = ADC_GetConversionValue(ADC1);
        ADC_ClearITPendingBit(ADC1, ADC_IT_EOC);
        pwr_state = PWR_STATE_DISABLE;
    }
}


/* TIM4_IRQHandler 已移至 App/src/app.c —— 它是控制心跳 (TIM4 ISR →
 * 任务通知 → control_task), 与任务调度强相关, 所以归 App 而非外设 ISR 列表。
 * 原实现调用 ControlMotor_Loop(), 是 control0.c 时代的残留 (TIM4 从未使能)。 */

void TIM2_IRQHandler(void) {
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        if (spi2Occupied == 0) {
            spi2Occupied = 1;
            GPIO_ResetBits(GPIO_IMU_SPI, GPIO_IMU_SPI_CS_PIN);

            DMA_Cmd(DMA1_Stream3, ENABLE);
            DMA_Cmd(DMA1_Stream4, ENABLE);
        }
    }
}

void DMA1_Stream3_IRQHandler(void) {
    if (DMA_GetITStatus(DMA1_Stream3, DMA_IT_TCIF3)) {
        DMA_ClearITPendingBit(DMA1_Stream3, DMA_IT_TCIF3);
        
        GPIO_SetBits(GPIO_IMU_SPI, GPIO_IMU_SPI_CS_PIN);

        // 重置 DMA 计数器配合 Normal 模式使用，防止时序错位
        DMA_Cmd(DMA1_Stream3, DISABLE);
        DMA_Cmd(DMA1_Stream4, DISABLE);

        while (DMA_GetCmdStatus(DMA1_Stream3) != DISABLE);
        while (DMA_GetCmdStatus(DMA1_Stream4) != DISABLE);

        DMA_SetCurrDataCounter(DMA1_Stream3, 24);
        DMA_SetCurrDataCounter(DMA1_Stream4, 24);

        spi2Occupied = 0;
    }
}

/**
  * @brief  This function handles PPP interrupt request.
  * @param  None
  * @retval None
  */
/*void PPP_IRQHandler(void)
{
}*/


/**
  * @brief  This function handles TIM3 global interrupt request.
  * @param  None
  * @retval None
  */


//void TIM3_IRQHandler(void)
//{
//  if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
//  {
//    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
//    TIM3_IT_Update_Callback();
//  }
//  
//}

 
/**
  * @}
  */ 


/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/


