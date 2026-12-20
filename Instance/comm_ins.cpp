/**
 *******************************************************************************
 * @file      : comm_ins.cpp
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
#include "comm_ins.hpp"

#include "basic_configs.hpp"
#include "rc_adapter.hpp"
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
dart::DartComm *unique_dart_comm = nullptr;
hw_dist_measure::STP23 *unique_laser_comm = nullptr;
hw_comm::CanTxMgr *unique_can1_tx_mgr = nullptr;
hw_comm::CanRxMgr *unique_can1_rx_mgr = nullptr;
hw_comm::UartRxMgr *unique_rc_rx_mgr = nullptr;
hw_comm::UartRxMgr *unique_rfr_rx_mgr = nullptr;
hw_comm::UartRxMgr *unique_nuc_rx_mgr = nullptr;
hw_comm::UartTxMgr *unique_nuc_tx_mgr = nullptr;
hw_comm::UartRxMgr *unique_laser_rx_mgr = nullptr;
/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
dart::DartComm *CreateDartComm(void)
{
    if (unique_dart_comm == nullptr) {
        unique_dart_comm = dart::DartComm::getInstance();
    }
    return unique_dart_comm;
}

hw_dist_measure::STP23 *CreateLaserDistMeasure(void)
{
    if (unique_laser_comm == nullptr) {
        unique_laser_comm = new hw_dist_measure::STP23(0.1f, 100);
    }
    return unique_laser_comm;
}

hw_dist_measure::STP23 *CreateLaserComm(void) { return CreateLaserDistMeasure(); }

hw_comm::CanRxMgr *CreateCan1RxMgr(void)
{
    if (unique_can1_rx_mgr == nullptr) {
        unique_can1_rx_mgr = new hw_comm::CanRxMgr(&hcan1, hw_comm::CanRxMgr::RxType::kFifo0);
    }
    return unique_can1_rx_mgr;
}
hw_comm::CanTxMgr *CreateCan1TxMgr(void)
{
    if (unique_can1_tx_mgr == nullptr) {
        unique_can1_tx_mgr = new hw_comm::CanTxMgr(&hcan1);
    }
    return unique_can1_tx_mgr;
}
hw_comm::UartRxMgr *CreateRcRxMgr(void)
{
    if (unique_rc_rx_mgr == nullptr) {
        unique_rc_rx_mgr = new hw_comm::UartRxMgr(rc_uart_ptr, hw_comm::UartRxMgr::EofType::kIdle,
                                                  hw_rc::ET08A::kRcRxDataLen_ + 1, hw_rc::ET08A::kRcRxDataLen_);
    }
    return unique_rc_rx_mgr;
}
hw_comm::UartRxMgr *CreateRfrRxMgr(void)
{
    if (unique_rfr_rx_mgr == nullptr) {
        unique_rfr_rx_mgr = new hw_comm::UartRxMgr(referee_uart_ptr, hw_comm::UartRxMgr::EofType::kIdle,
                                                   kRfrDmaRxMax + 1, kRfrDmaRxMax);
    }
    return unique_rfr_rx_mgr;
}
hw_comm::UartRxMgr *CreateNucRxMgr(void)
{
    if (unique_nuc_rx_mgr == nullptr) {
        unique_nuc_rx_mgr = new hw_comm::UartRxMgr(nuc_uart_ptr, hw_comm::UartRxMgr::EofType::kIdle,
                                                   kNucRxMax, kNucRxMax);
    }
    return unique_nuc_rx_mgr;
}
hw_comm::UartTxMgr *CreateNucTxMgr(void)
{
    if (unique_nuc_tx_mgr == nullptr) {
        unique_nuc_tx_mgr = new hw_comm::UartTxMgr(nuc_uart_ptr, dart::DartComm::kTxDataLen);
    }
    return unique_nuc_tx_mgr;
}
hw_comm::UartRxMgr *CreateLaserRxMgr(void)
{
    if (unique_laser_rx_mgr == nullptr) {
        unique_laser_rx_mgr = new hw_comm::UartRxMgr(laser_uart_ptr, hw_comm::UartRxMgr::EofType::kIdle,
                                                     hw_dist_measure::STP23::kRxDataLen + 1,
                                                     hw_dist_measure::STP23::kRxDataLen);
    }
    return unique_laser_rx_mgr;
}
/* Private function prototypes -----------------------------------------------*/
