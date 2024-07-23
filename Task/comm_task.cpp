/**
 *******************************************************************************
 * @file      : comm_task.cpp
 * @brief     :
 * @history   :
 *  Version     Date            Author          Note
 *  V0.9.0      yyyy-mm-dd      <author>        1. <note>
 *******************************************************************************
 * @attention :
 *******************************************************************************
 *  Copyright (c) 2024 Hello World Team, Zhejiang University.
 *  All Rights Reserved.
 *******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "comm_task.hpp"

#include "DT7.hpp"
#include "can.h"
#include "init_task.hpp"
#include "iwdg.h"

#ifndef USE_UART_DMA
#define USE_UART_DMA
#endif  // !USE_UART_DMA

/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
uint8_t tx_dm_yaw_buffer[8] = {0};       ///< 用于gimbal上的yaw电机
uint8_t tx_dji_chassis_buffer[8] = {0};  ///< 用于底盘的dji电机
uint8_t tx_dji_buffer[8] = {0};          ///< 用于gimbal+dance的dji电机
uint8_t tx_comm_buffer[8] = {0};         ///< 用于两板通信

/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

/**
 * @brief
 * @arg         None
 * @retval       None
 * @note        None
 */
void CommTask()
{
    CreatCan1TxMgr()->setTransmitterNeedToTransmit(CreateMotorBeltLhs());
    CreatCan1TxMgr()->setTransmitterNeedToTransmit(CreateMotorBeltRhs());
    CreatCan1TxMgr()->setTransmitterNeedToTransmit(CreateMotorScrew());

    CreatCan1TxMgr()->startTransmit();
}
//* Can Rx Task */
/**
 * @brief       消息盒子0接收CAN1的信息，用于与底盘C板通信
 * @param        hcan:
 * @arg         None
 * @retval       None
 * @note        None
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    if (hcan == &hcan1) {
        CreatCan1RxMgr()->rxFifoMsgPendingCallback(hcan);
    }
}

//* Uart Task *//
//*接收图传的自定义控制器数据*//
uint8_t test_count = 0;
uint8_t test_custom_count = 0;
#ifdef USE_UART_DMA
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    test_count++;
    if (huart == referee_uart_ptr) {
        CreatRfrRxMgr()->rxEventCallback(huart, Size);
    } else if (huart == rc_uart_ptr) {
        HAL_IWDG_Refresh(&hiwdg);
        CreatRcRxMgr()->rxEventCallback(huart, Size);
    }
}

/* 错误回调 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    if (huart == rc_uart_ptr) {
        CreatRcRxMgr()->errorCallback(huart);
    } else if (huart == referee_uart_ptr) {
        CreatRfrRxMgr()->errorCallback(huart);
    }
}
#else
void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
}
#endif
