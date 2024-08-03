/**
 *******************************************************************************
 * @file      : basic_configs.hpp
 * @brief     :
 * @history   :
 *  Version     Date            Author          Note
 *  V0.9.0      yyyy-mm-dd      Immortal-Fates        1. <note>
 *******************************************************************************
 * @attention :
 *******************************************************************************
 *  Copyright (c) 2024 Hello World Team, Zhejiang University.
 *  All Rights Reserved.
 *******************************************************************************
 */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DART_CONFIGS_BASIC_CONFIGS_HPP_
#define DART_CONFIGS_BASIC_CONFIGS_HPP_

/* Includes ------------------------------------------------------------------*/
#include "can.h"
#include "gpio.h"
#include "stm32f4xx_hal.h"
#include "tim.h"
#include "usart.h"

/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
static const float kCtrlPeriod = 0.002f;     ///< 控制周期，单位 s;
static const float kCtrlPeriodTim2 = 0.05f;  ///< 控制周期，单位 s;

static const uint32_t kMotorOfflineTickThres = 50;   ///< 电机离线检测阈值，单位 ms
static const uint32_t kRfrOfflineTickThres = 1000;   ///< 裁判系统离线检测阈值，单位 ms
static const uint32_t kCommOfflineTickThres = 1000;  ///< 两板离线检测阈值，单位 ms

static const int kRfrDmaRxMax = 255;            // 裁判系统接收最大长度
static const int kNucRxMax = 50;                // NUC接收最大长度
static const int kLaserRxMax = 50;              // NUC接收最大长度
static const int kInterEngineerCmdLength = 19;  ///< 指令长度

static UART_HandleTypeDef* const referee_uart_ptr = &huart6;
static UART_HandleTypeDef* const rc_uart_ptr = &huart1;
static UART_HandleTypeDef* const nuc_uart_ptr = &huart7;
static UART_HandleTypeDef* const arm_uart_ptr = &huart8;
static UART_HandleTypeDef* const laser_uart_ptr = &huart4;  ///< 激光测距模块使用的串口

static const uint32_t kReviveTime = 10000u;

const uint8_t kCanBufLen = 8;

static GPIO_TypeDef* const kSteppingMotorGpio = GPIOE;
static const uint16_t kSteppingMotorPin = GPIO_PIN_4;
static TIM_HandleTypeDef* const kSteppingMotorTim = &htim4;
static const uint16_t kSteppingMotorTimChannel = TIM_CHANNEL_1;

static GPIO_TypeDef* const kLaserGpio = GPIOG;
static const uint16_t kLaserPin = GPIO_PIN_13;
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

#endif /* ENGINEER_CANOPY_ENGINEER_CONFIGS_BASIC_CONFIGS_HPP_ */
