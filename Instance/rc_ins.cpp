/**
 *******************************************************************************
 * @file      : rc_ins.cpp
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
#include "rc_ins.hpp"
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
hw_rc::DT7* unique_rc_ptr = new hw_rc::DT7;

/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
hw_rc::DT7* CreateRc(void)
{
    if (unique_rc_ptr == nullptr) {
        unique_rc_ptr = new hw_rc::DT7;
    }
    return unique_rc_ptr;
}
/* Private function prototypes -----------------------------------------------*/
