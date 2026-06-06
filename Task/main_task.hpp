/**
 *******************************************************************************
 * @file      : main_task.hpp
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ENGINEER_CHASSIS_TASK_COMM_TASK_HPP_
#define ENGINEER_CHASSIS_TASK_COMM_TASK_HPP_

#ifdef __cplusplus
extern "C" {
#endif
/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

void MainTaskInit();
void MainTask();

/* Exported macro ------------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
extern volatile uint32_t main_task_run_count;
#ifdef __cplusplus
}
#endif

#endif /* ENGINEER_CHASSIS_TASK_COMM_TASK_HPP_ */
