/**
 *******************************************************************************
 * @file      : referee_ins.cpp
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
/* Includes ------------------------------------------------------------------*/
#include "referee_ins.hpp"

/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
hw_rfr::Referee unique_referee = hw_rfr::Referee();
/* External variables --------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
hw_rfr::Referee* CreateReferee(void)
{
    return &unique_referee;
}