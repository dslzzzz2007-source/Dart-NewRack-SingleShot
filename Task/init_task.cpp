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
FeedFsm *feed_fsm_ptr = nullptr;
MainFsm *main_fsm_ptr = nullptr;
RcAdapter *rc_ptr = nullptr;
CanTxMgr *can1_tx_mgr_ptr = nullptr;
CanRxMgr *can1_rx_mgr_ptr = nullptr;
UartRxMgr *rc_mgr_ptr = nullptr, *rfr_mgr_ptr = nullptr, *nuc_mgr_ptr = nullptr, *laser_mgr_ptr = nullptr;
UartTxMgr *nuc_tx_mgr_ptr = nullptr;

uint8_t rx_rc_buf[kRcRxBufLen] = {0};
uint8_t rx_rfr_buffer[kRfrDmaRxMax] = {0};
uint8_t rx_comm_buffer[kRfrDmaRxMax] = {0};
/* Private function prototypes -----------------------------------------------*/
static void PrivatePointerInit();
static void MainFsmInit();
static void BeltFsmInit();
static void ScrewFsmInit();
static void ShootFsmInit();
static void FeedFsmInit();
static void RfrInit();
static void DartCommInit();
static void RcInit();
static void NucInit();
static void LaserInit();
static void CommInit();
/* Exported function prototypes ----------------------------------------------*/
void InitTask(void)
{
    PrivatePointerInit();
    MainFsmInit();
    DartCommInit();
    BeltFsmInit();
    ScrewFsmInit();
    ShootFsmInit();
    FeedFsmInit();
    OledDispInit();
    CommInit();
    // 开启定时器，500hz
    HAL_TIM_Base_Start_IT(&htim3);
    
    HAL_TIM_Base_Start(&htim2);
    HAL_TIM_Base_Start(&htim5);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, __HAL_TIM_GET_AUTORELOAD(&htim8));
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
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
    feed_fsm_ptr = CreateFeedFsm();

    // comm pointer
    rc_ptr = CreateRc();
    can1_tx_mgr_ptr = CreateCan1TxMgr();
    can1_rx_mgr_ptr = CreateCan1RxMgr();
    rc_mgr_ptr = CreateRcRxMgr();
    rfr_mgr_ptr = CreateRfrRxMgr();
    nuc_mgr_ptr = CreateNucRxMgr();
    nuc_tx_mgr_ptr = CreateNucTxMgr();
    laser_mgr_ptr = CreateLaserRxMgr();

}

static void MainFsmInit()
{
    HW_ASSERT(main_fsm_ptr != nullptr, "Main FSM pointer is nullptr", main_fsm_ptr);
    // 注册组件指针
    main_fsm_ptr->registerRfr(CreateReferee());
    main_fsm_ptr->registerBuzzer(CreateBuzzer());
    main_fsm_ptr->registerRc(CreateRc());
    main_fsm_ptr->registerDartComm(CreateDartComm());
    main_fsm_ptr->registerLaserComm(CreateLaserDistMeasure());
    main_fsm_ptr->registerBeltFsm(CreateBeltFsm());
    main_fsm_ptr->registerScrewFsm(CreateScrewFsm());
    main_fsm_ptr->registerShootFsm(CreateShootFsm());
    main_fsm_ptr->registerFeedFsm(CreateFeedFsm());
    main_fsm_ptr->registerLaser(kLaserGpio, kLaserPin);
    // 注册数据包指针
    main_fsm_ptr->registerTeamDartStatusPkg(CreateTeamDartStatusPackage());
    main_fsm_ptr->registerRobotDartClientCmdPkg(CreateRobotDartClientCmdPackage());
    main_fsm_ptr->registerCompStatusPkg(CreateCompStatusPackage());
    main_fsm_ptr->registerArmUart(arm_uart_ptr);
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
    belt_fsm_ptr->registerResetPid(BeltFsm::kMotorIdxBeltLhs, CreateMotorPidBeltResetLhs());
    belt_fsm_ptr->registerResetPid(BeltFsm::kMotorIdxBeltRhs, CreateMotorPidBeltResetRhs());
    belt_fsm_ptr->registerSyncPid(CreateMotorPidBeltSync());  // 注册同步PID
}
static void ScrewFsmInit()
{
    HW_ASSERT(screw_fsm_ptr != nullptr, "Screw FSM pointer is nullptr", screw_fsm_ptr);
    screw_fsm_ptr->registerMotor(ScrewFsm::kMotorIdxScrew, CreateMotorScrew());
    screw_fsm_ptr->registerMotorPid(ScrewFsm::kMotorIdxScrew, CreateMotorPidScrew());
    screw_fsm_ptr->registerSteppingMotor(ScrewFsm::kSteppingMotorIdxYaw, CreateSteppingMotor());
}
static void ShootFsmInit()
{
    HW_ASSERT(shoot_fsm_ptr != nullptr, "Shoot FSM pointer is nullptr", shoot_fsm_ptr);

    shoot_fsm_ptr->registerServo(ShootFsm::kServoIdxShoot, CreateServoShoot());
}
static void FeedFsmInit()
{
    HW_ASSERT(feed_fsm_ptr != nullptr, "Feed FSM pointer is nullptr", feed_fsm_ptr);

    feed_fsm_ptr->registerServo(FeedFsm::kServoIdxFeedH, CreateServoFeedH());
    feed_fsm_ptr->registerServo(FeedFsm::kServoIdxFeedM, CreateServoFeedM());

    feed_fsm_ptr->registerMotor(FeedFsm::kMotorIdxFeedLeft, CreateMotorFeedLeft());
    feed_fsm_ptr->registerMotor(FeedFsm::kMotorIdxFeedRight, CreateMotorFeedRight());
    feed_fsm_ptr->registerMotorPid(FeedFsm::kMotorIdxFeedLeft, CreateMotorPidFeedLeft());
    feed_fsm_ptr->registerMotorPid(FeedFsm::kMotorIdxFeedRight, CreateMotorPidFeedRight());
    feed_fsm_ptr->registerResetPid(FeedFsm::kMotorIdxFeedLeft, CreateMotorPidFeedResetLeft());
    feed_fsm_ptr->registerResetPid(FeedFsm::kMotorIdxFeedRight, CreateMotorPidFeedResetRight());
}
static void RfrInit()
{
    HW_ASSERT(referee_ptr != nullptr, "Referee mgr pointer is nullptr", referee_ptr);

    // TODO: add pkg
    referee_ptr->appendRxPkg(CreateTeamDartStatusPackage());
    referee_ptr->appendRxPkg(CreateRobotDartClientCmdPackage());
    referee_ptr->appendRxPkg(CreateCompStatusPackage());
    referee_ptr->appendRxPkg(CreateRobotPerformancePackage());
    rfr_mgr_ptr->addReceiver(referee_ptr);
    rfr_mgr_ptr->startReceive();
}

static void RcInit()
{
    HW_ASSERT(rc_ptr != nullptr, "Rc pointer is nullptr", rc_ptr);

    rc_mgr_ptr->addReceiver(rc_ptr);
    rc_mgr_ptr->startReceive();
}

static void NucInit()
{
    HW_ASSERT(nuc_mgr_ptr != nullptr, "Nuc pointer is nullptr", nuc_mgr_ptr);
    HW_ASSERT(nuc_tx_mgr_ptr != nullptr, "Nuc tx pointer is nullptr", nuc_tx_mgr_ptr);

    nuc_mgr_ptr->addReceiver(dart_comm_ptr);
    nuc_mgr_ptr->startReceive();

    nuc_tx_mgr_ptr->addTransmitter(dart_comm_ptr);
}
static void LaserInit()
{
    HW_ASSERT(laser_mgr_ptr != nullptr, "Laser pointer is nullptr", laser_mgr_ptr);

    laser_mgr_ptr->addReceiver(CreateLaserDistMeasure());
    laser_mgr_ptr->startReceive();
}

static void CommInit()
{
    //* Rc Init *//
    RcInit();
    //* Rfr Init *//
    RfrInit();
    //* Nuc Init *//
    NucInit();
    //* Laser Init *//
    LaserInit();

    //* Can Init *//
    // CAN滤波器初始化+打开
    can1_rx_mgr_ptr->addReceiver(CreateMotorBeltLhs());
    can1_rx_mgr_ptr->addReceiver(CreateMotorBeltRhs());
    can1_rx_mgr_ptr->addReceiver(CreateMotorFeedLeft());
    can1_rx_mgr_ptr->addReceiver(CreateMotorFeedRight());
    can1_rx_mgr_ptr->addReceiver(CreateMotorScrew());

    can1_tx_mgr_ptr->addTransmitter(CreateMotorBeltLhs());
    can1_tx_mgr_ptr->addTransmitter(CreateMotorBeltRhs());
    can1_tx_mgr_ptr->addTransmitter(CreateMotorFeedLeft());
    can1_tx_mgr_ptr->addTransmitter(CreateMotorFeedRight());
    can1_tx_mgr_ptr->addTransmitter(CreateMotorScrew());

    can1_rx_mgr_ptr->filterInit();
    can1_rx_mgr_ptr->startReceive();
    HAL_CAN_Start(&hcan1);
}
