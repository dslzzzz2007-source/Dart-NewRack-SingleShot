/**
 *******************************************************************************
 * @file      : main_task.cpp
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
#include "main_task.hpp"

#include "comm_task.hpp"
#include "init_task.hpp"
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/

void MainTask()
{
    HW_ASSERT(main_fsm_ptr != nullptr, "MainFsm is nullptr", main_fsm_ptr);
    main_fsm_ptr->update();
    main_fsm_ptr->genCmd();
    main_fsm_ptr->run();
    CommTask();
}

void MainTaskInit()
{
    InitTask();
}

uint32_t main_task_run_count = 0;
// 定时器回调函数
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    if (htim == &htim3) {
        // 500hz
        main_task_run_count++;
        MainTask();        
    } else if (htim == &htim2) {
        // OledDisp();
    }
}
