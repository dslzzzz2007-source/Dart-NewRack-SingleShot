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
#include "shoot_fsm.hpp"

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
void ShootFsm::registerServo(ServoIdx idx, Servo *servo_ptr)
{
    HW_ASSERT(idx < kServoIdxNum, "Invalid servo index: %d", idx);
    HW_ASSERT(servo_ptr != nullptr, "Motor pointer is nullptr");

    servos_[idx] = servo_ptr;
    initFinishCheck();
}

//* 运行函数，按顺序定时调用 *//

void ShootFsm::update(void)
{
    updateData();
    updateWorkState();
    if (work_state_ == kWorkStateWorking) {
        updateWorkingMode();
    }
}

void ShootFsm::run(void)
{
    if (work_state_ == WorkState::kWorkStateWorking) {
        ctrl();
    }
}

void ShootFsm::genCmd(Cmd cmd)
{
    last_cmd_ = cmd_;
    cmd_ = cmd;
}

void ShootFsm::ctrl(void)
{
    HW_ASSERT(is_init_finished_, "Shoot is not initialized");
    static const float kServoShootAngle = 180.0;  // 扳机下拉，发射
    static const float kServoReadyAngle = 90.0;   // 扳机复位

    //   uint16_t num_CCR = ARR * 0.075 + angle * 200 / 180; // CCR=150->0°,CCR=250->90°,CCR=50->-90°

    switch (working_mode_) {
        case kShootWorkingModeWorking:
            servos_[kServoIdxShoot]->enable();
            if (cmd_.is_shoot) {
                servos_[kServoIdxShoot]->setAngle(kServoShootAngle);
            } else {
                servos_[kServoIdxShoot]->setAngle(kServoReadyAngle);
            }
            break;

        case kShootWorkingModeStandby:
            // 待机模式下，电机不转
            // servos_[kServoIdxShoot]->disable();
            servos_[kServoIdxShoot]->setAngle(kServoReadyAngle);
            break;
        default:
            servos_[kServoIdxShoot]->disable();
            break;
    }
}

//* update函数 *//
void ShootFsm::updateData()
{
    switch (working_mode_) {
        case ShootWorkingMode::kShootWorkingModeStandby:
            break;

        case ShootWorkingMode::kShootWorkingModeWorking:
            break;

        default:
            break;
    }
}
void ShootFsm::updateWorkState()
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
void ShootFsm::updateWorkingMode()
{
    HW_ASSERT(is_init_finished_, "Shoot is not initialized");

    last_working_mode_ = working_mode_;

    if (is_standby_) {
        working_mode_ = ShootWorkingMode::kShootWorkingModeStandby;
    } else
        working_mode_ = ShootWorkingMode::kShootWorkingModeWorking;
}

//* 状态设置 *//
void ShootFsm::reset(void)
{
    // reset status
    work_state_ = kWorkStateDead;
    last_work_state_ = kWorkStateDead;
    ctrl_mode_ = kCtrlModeManual;
    last_ctrl_mode_ = kCtrlModeManual;

    is_motor_offline_ = true;
}

void ShootFsm::setStandbyFlag(bool flag)
{
    is_standby_ = flag;
}

void ShootFsm::initFinishCheck(void)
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
