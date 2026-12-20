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
RcAdapter* unique_rc_ptr = new RcAdapter;

/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
RcAdapter* CreateRc(void)
{
    if (unique_rc_ptr == nullptr) {
        unique_rc_ptr = new RcAdapter;
    }
    return unique_rc_ptr;
}
/* Private function prototypes -----------------------------------------------*/
