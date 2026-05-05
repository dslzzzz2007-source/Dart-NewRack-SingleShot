/**
 *******************************************************************************
 * @file      : comm_ins.hpp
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
#ifndef DART_INSTANCE_COMM_INS_HPP_
#define DART_INSTANCE_COMM_INS_HPP_

/* Includes ------------------------------------------------------------------*/
#include "basic_configs.hpp"
#include "can.h"
#include "can_rx_mgr.hpp"
#include "can_tx_mgr.hpp"
#include "dart_comm.hpp"
#include "dist_measure.hpp"
#include "referee.hpp"
#include "uart_rx_mgr.hpp"
#include "uart_tx_mgr.hpp"
#include "usart.h"
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
namespace hw_comm = hello_world::comm;
namespace hw_dist_measure = hello_world::dist_measure;
namespace hw_rfr = hello_world::referee;
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
dart::DartComm *CreateDartComm(void);
hw_dist_measure::STP23 *CreateLaserDistMeasure(void);
hw_dist_measure::STP23 *CreateLaserComm(void);
hw_comm::CanRxMgr *CreateCan1RxMgr(void);
hw_comm::CanTxMgr *CreateCan1TxMgr(void);
hw_comm::UartRxMgr *CreateRcRxMgr(void);
hw_comm::UartRxMgr *CreateRfrRxMgr(void);
hw_comm::UartRxMgr *CreateNucRxMgr(void);
hw_comm::UartRxMgr *CreateLaserRxMgr(void);
#endif /* ENGINEER_CANOPY_INSTANCE_COMM_INS_HPP_ */
