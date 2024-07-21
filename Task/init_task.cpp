/**
 *******************************************************************************
 * @file      : init_task.cpp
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
#include "init_task.hpp"

#include <cstdlib>

/* External variables --------------------------------------------------------*/
Buzzer *buzzer_ptr = nullptr;
Referee *referee_ptr = nullptr;
DartComm *dart_comm_ptr = nullptr;
BeltFsm *belt_fsm_ptr = nullptr;
ScrewFsm *screw_fsm_ptr = nullptr;
ShootFsm *shoot_fsm_ptr = nullptr;
MainFsm *main_fsm_ptr = nullptr;
DT7 *rc_ptr = nullptr;
CanTxMgr *can1_tx_mgr_ptr = nullptr;
CanRxMgr *can1_rx_mgr_ptr = nullptr;
UartRxMgr *rc_mgr_ptr = nullptr, *rfr_mgr_ptr = nullptr;

uint8_t rx_rc_buf[kRcRxBufLen] = {0};
uint8_t rx_rfr_buffer[kRfrDmaRxMax] = {0};
uint8_t rx_comm_buffer[kRfrDmaRxMax] = {0};
/* Private function prototypes -----------------------------------------------*/
static void PrivatePointerInit();
static void MainFsmInit();
static void BeltFsmInit();
static void ScrewFsmInit();
static void ShootFsmInit();
static void RfrInit();
static void DartCommInit();
static void RcInit();
static void CommInit();
/* Exported function prototypes ----------------------------------------------*/
void InitTask(void)
{
    PrivatePointerInit();
    MainFsmInit();
    DartCommInit();
    CommInit();
    // 开启定时器，500hz
    HAL_TIM_Base_Start_IT(&htim5);
    HAL_TIM_Base_Start(&htim2);
}

static void PrivatePointerInit()
{
    main_fsm_ptr = CreateMainFsm();
    buzzer_ptr = CreateBuzzer();
    referee_ptr = CreateReferee();
    dart_comm_ptr = CreateDartComm();
    belt_fsm_ptr = CreateBeltFsm();
    screw_fsm_ptr = CreateScrewFsm();
    shoot_fsm_ptr = CreateShootFsm();
    rc_ptr = CreateRc();
    can1_tx_mgr_ptr = CreatCan1TxMgr();
    can1_rx_mgr_ptr = CreatCan1RxMgr();
    rc_mgr_ptr = CreatRcRxMgr();
    rfr_mgr_ptr = CreatRfrRxMgr();
}

static void MainFsmInit()
{
    HW_ASSERT(main_fsm_ptr != nullptr, "Main FSM pointer is nullptr", main_fsm_ptr);
    // 注册组件指针
    main_fsm_ptr->registerRfr(CreateReferee());
    main_fsm_ptr->registerBuzzer(CreateBuzzer());
    main_fsm_ptr->registerRc(CreateRc());
    main_fsm_ptr->registerDartComm(CreateDartComm());
}

static void DartCommInit()
{
    HW_ASSERT(dart_comm_ptr != nullptr, "DartComm pointer is nullptr", dart_comm_ptr);
}

static void BeltFsmInit()
{
    HW_ASSERT(belt_fsm_ptr != nullptr, "Belt FSM pointer is nullptr", belt_fsm_ptr);
    belt_fsm_ptr->registerMotor(BeltFsm::kMotorIdxBeltLhs, CreateMotorBeltLhs());
    belt_fsm_ptr->registerMotor(BeltFsm::kMotorIdxBeltRhs, CreateMotorBeltRhs());
    belt_fsm_ptr->registerMotorPid(BeltFsm::kMotorIdxBeltLhs, CreateMotorPidBeltLhs());
    belt_fsm_ptr->registerMotorPid(BeltFsm::kMotorIdxBeltRhs, CreateMotorPidBeltRhs());
}
static void ScrewFsmInit()
{
    HW_ASSERT(screw_fsm_ptr != nullptr, "Screw FSM pointer is nullptr", screw_fsm_ptr);
    screw_fsm_ptr->registerMotor(ScrewFsm::kMotorIdxScrew, CreateMotorScrew());
    screw_fsm_ptr->registerMotorPid(ScrewFsm::kMotorIdxScrew, CreateMotorPidScrew());
}
static void ShootFsmInit()
{
    HW_ASSERT(shoot_fsm_ptr != nullptr, "Shoot FSM pointer is nullptr", shoot_fsm_ptr);
}

static void RfrInit()
{
    HW_ASSERT(referee_ptr != nullptr, "Referee mgr pointer is nullptr", referee_ptr);

    // TODO: add pkg
    // referee_ptr->appendRxPkg(CreateInterCustomCtrlerPackage());
    rfr_mgr_ptr->addReceiver(referee_ptr);
    rfr_mgr_ptr->startReceive();
}

static void RcInit()
{
    HW_ASSERT(rc_ptr != nullptr, "Rc pointer is nullptr", rc_ptr);

    rc_mgr_ptr->addReceiver(rc_ptr);
    rc_mgr_ptr->startReceive();
}

static void CommInit()
{
    //* Rc Init *//
    RcInit();
    //* Rfr Init *//
    RfrInit();

    //* Can Init *//
    // CAN滤波器初始化+打开
    can1_rx_mgr_ptr->addReceiver(CreateMotorBeltLhs());
    can1_rx_mgr_ptr->addReceiver(CreateMotorBeltRhs());
    can1_rx_mgr_ptr->addReceiver(CreateMotorScrew());

    can1_rx_mgr_ptr->filterInit();
    can1_rx_mgr_ptr->startReceive();
    HAL_CAN_Start(&hcan1);
}
