/**
 *******************************************************************************
 * @file      : init_task.hpp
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
#ifndef ENGINEER_CHASSIS_TASK_INIT_TASK_HPP_
#define ENGINEER_CHASSIS_TASK_INIT_TASK_HPP_

/* Includes ------------------------------------------------------------------*/
#include "basic_configs.hpp"
#include "buzzer_ins.hpp"
#include "comm_ins.hpp"
#include "fsm_ins.hpp"
#include "motor_configs.hpp"
#include "motor_ins.hpp"
#include "oled_disp.hpp"
#include "rc_ins.hpp"
#include "referee_ins.hpp"
#include "tim.h"

using dart::BeltFsm;
using dart::DartComm;
using dart::MainFsm;
using dart::ScrewFsm;
using dart::ShootFsm;
using dart::FeedFsm;
using hw_buzzer::Buzzer;
using hw_comm::CanRxMgr;
using hw_comm::CanTxMgr;
using hw_comm::UartRxMgr;
using hw_comm::UartTxMgr;
using hw_motor::Motor;
using hw_pid::MultiNodesPid;
using hw_rc::DT7;
using hw_rfr::Referee;
// using hw_rfr::kRefereeMaxFrameLength;

/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
const uint8_t kRcRxBufLen = hw_rc::DT7::kRcRxDataLen_;
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/
extern MainFsm* main_fsm_ptr;
extern Buzzer* buzzer_ptr;
// extern RfrComm* rfr_comm_ptr;
extern DartComm* dart_comm_ptr;
extern DT7* rc_ptr;

extern uint8_t rx_rfr_buffer[kRfrDmaRxMax];
extern uint8_t rx_rc_buf[kRcRxBufLen];
/* Exported function prototypes ----------------------------------------------*/
void InitTask(void);

#endif /* ENGINEER_CANOPY_TASK_INIT_TASK_HPP_ */
