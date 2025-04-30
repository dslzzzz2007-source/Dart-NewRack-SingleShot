/**
 *******************************************************************************
 * @file      : gimbal_fsm.cpp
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
#include "feed_fsm.hpp"

#include "motor_configs.hpp"

namespace dart
{
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
//* 注册函数 *//
void FeedFsm::registerServo(ServoIdx idx, Servo *servo_ptr)
{
    HW_ASSERT(idx < kServoIdxNum, "Invalid servo index: %d", idx);
    HW_ASSERT(servo_ptr != nullptr, "Motor pointer is nullptr");

    servos_[idx] = servo_ptr;
    initFinishCheck();
}

//* 运行函数，按顺序定时调用 *//

void FeedFsm::update(void)
{
    updateData();
    updateWorkState();
    if (work_state_ == kWorkStateWorking) {
        updateWorkingMode();
    }
}

void FeedFsm::run(void)
{
    if (work_state_ == WorkState::kWorkStateWorking) {
        ctrl();
    }
}

void FeedFsm::genCmd(Cmd cmd)
{
    last_cmd_ = cmd_;
    cmd_ = cmd;
}

void FeedFsm::ctrl(void)
{
    HW_ASSERT(is_init_finished_, "Feed is not initialized");
    static const float kServoFeedStuckAngle = 90.0;  // 舵机转，卡住
    static const float kServoFeedResetAngle = 0.0;    // 舵机复位，供弹

    //   uint16_t num_CCR = ARR * 0.075 + angle * 200 / 180; // CCR=150->0°,CCR=250->90°,CCR=50->-90°

    switch (working_mode_) {
        case kFeedWorkingModeWorking:
            servos_[kServoIdxFeedLH]->enable();
            servos_[kServoIdxFeedLM]->enable();
            servos_[kServoIdxFeedLD]->enable();
            servos_[kServoIdxFeedRH]->enable();
            servos_[kServoIdxFeedRM]->enable();
            servos_[kServoIdxFeedRD]->enable();
            
            if (cmd_.is_feed_u) {
                servos_[kServoIdxFeedLH]->setAngle(kServoFeedResetAngle);
                servos_[kServoIdxFeedRH]->setAngle(kServoFeedResetAngle);
            } 
            else{
                servos_[kServoIdxFeedLH]->setAngle(kServoFeedStuckAngle);
                servos_[kServoIdxFeedRH]->setAngle(kServoFeedStuckAngle);
            }
            
            if(cmd_.is_feed_m)
            {
                servos_[kServoIdxFeedLM]->setAngle(kServoFeedResetAngle);
                servos_[kServoIdxFeedRM]->setAngle(kServoFeedResetAngle);
            }
            else{
                servos_[kServoIdxFeedLM]->setAngle(kServoFeedStuckAngle);
                servos_[kServoIdxFeedRM]->setAngle(kServoFeedStuckAngle);
            }
            
            if(cmd_.is_feed_d)
            {
                servos_[kServoIdxFeedLD]->setAngle(kServoFeedResetAngle);
                servos_[kServoIdxFeedRD]->setAngle(kServoFeedResetAngle);
            }
            else{
                servos_[kServoIdxFeedLD]->setAngle(kServoFeedStuckAngle);
                servos_[kServoIdxFeedRD]->setAngle(kServoFeedStuckAngle);
            }
            break;

        case kFeedWorkingModeStandby:
            // 待机模式下，电机不转
            // servos_[kServoIdxFeed]->disable();
            servos_[kServoIdxFeedLH]->setAngle(kServoFeedResetAngle);
            servos_[kServoIdxFeedLM]->setAngle(kServoFeedResetAngle);
            servos_[kServoIdxFeedLD]->setAngle(kServoFeedResetAngle);
            servos_[kServoIdxFeedRH]->setAngle(kServoFeedResetAngle);
            servos_[kServoIdxFeedRM]->setAngle(kServoFeedResetAngle);
            servos_[kServoIdxFeedRD]->setAngle(kServoFeedResetAngle);
            break;
        default:
            servos_[kServoIdxFeedLH]->disable();
            servos_[kServoIdxFeedLM]->disable();
            servos_[kServoIdxFeedLD]->disable();
            servos_[kServoIdxFeedRH]->disable();
            servos_[kServoIdxFeedRM]->disable();
            servos_[kServoIdxFeedRD]->disable();    
            break;
    }
}

//* update函数 *//
void FeedFsm::updateData()
{
    switch (working_mode_) {
        case FeedWorkingMode::kFeedWorkingModeStandby:
            break;

        case FeedWorkingMode::kFeedWorkingModeWorking:
            break;

        default:
            break;
    }
}
void FeedFsm::updateWorkState()
{
    WorkState current_state = work_state_;
    if (current_state == WorkState::kWorkStateDead) {
        // 主控板程序在跑就意味着有电，所以直接从死亡状态进入复活状态
        current_state = WorkState::kWorkStateResurrection;
    } else if (current_state == WorkState::kWorkStateResurrection) {
        // 工程无复活模式，直接进入工作状态
        current_state = WorkState::kWorkStateWorking;
    } else if (current_state == WorkState::kWorkStateWorking) {
        // 工作状态下，保持当前状态
    } else {
        // 其他状态，认为是死亡状态
        current_state = WorkState::kWorkStateDead;
    }
    if (current_state != work_state_) {
        work_state_ = current_state;
    }
}
void FeedFsm::updateWorkingMode()
{
    HW_ASSERT(is_init_finished_, "Feed is not initialized");

    last_working_mode_ = working_mode_;

    if (is_standby_) {
        working_mode_ = FeedWorkingMode::kFeedWorkingModeStandby;
    } else
        working_mode_ = FeedWorkingMode::kFeedWorkingModeWorking;
}

//* 状态设置 *//
void FeedFsm::reset(void)
{
    // reset status
    work_state_ = kWorkStateDead;
    last_work_state_ = kWorkStateDead;
    ctrl_mode_ = kCtrlModeManual;
    last_ctrl_mode_ = kCtrlModeManual;

    is_motor_offline_ = true;
}

void FeedFsm::setStandbyFlag(bool flag)
{
    is_standby_ = flag;
}

void FeedFsm::initFinishCheck(void)
{
    for (uint8_t i = 0; i < kServoIdxNum; i++) {
        if (servos_[i] == nullptr) {
            is_init_finished_ = false;
            return;
        }
    }

    is_init_finished_ = true;
}

/* Private function prototypes -----------------------------------------------*/

}  // namespace dart