/**
 *******************************************************************************
 * @file      : uplift_fsm.cpp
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
#include "screw_fsm.hpp"

#include "stm32f4xx_ll_tim.h"

namespace dart
{
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

void SteppingMotor::update()
{
    static const float kThreshold = 0.0004f;
    is_at_pos_ = hello_world::IsInRange(target_angle_, -kThreshold, kThreshold);
}

void SteppingMotor::ctrl()
{
    static const uint32_t kMaxOutputFreq = 4200;
    static const uint32_t kMinOutputFreq = 500;

    // 实现自瞄时距离越远速度越快
    output_freq_ = (4200.0f - 500.0f) / (0.01 - 0.002) * (fabs(target_angle_) - 0.002) + 500;  // 线性关系，0.002rad->500hz,0.01rad->4200hz
    output_freq_ = hello_world::Bound(output_freq_, kMinOutputFreq, kMaxOutputFreq);           // 将输出频率限制在500-4200hz
    uint32_t auto_reload_value = __LL_TIM_CALC_ARR(84000000, 83, output_freq_);                // 根据希望的输出频率计算对应的arr值
    __HAL_TIM_SET_AUTORELOAD(htim_, auto_reload_value);        // 调整脉冲频率
    __HAL_TIM_SET_COMPARE(htim_, tim_channel_, auto_reload_value / 2);  // 约 50% 占空比，避免驱动器漏计数

    if (is_at_pos_) {
        HAL_TIM_PWM_Stop(htim_, tim_channel_);
    } else {
        if (target_angle_ > 0) {
            HAL_TIM_PWM_Start(htim_, tim_channel_);
            HAL_GPIO_WritePin(GPIOx_, GPIO_Pin_, GPIO_PIN_RESET);  // 正转
        } else if (target_angle_ < 0) {
            HAL_TIM_PWM_Start(htim_, tim_channel_);
            HAL_GPIO_WritePin(GPIOx_, GPIO_Pin_, GPIO_PIN_SET);  // 反转
        } else {
            HAL_TIM_PWM_Stop(htim_, tim_channel_);
        }
    }
}

void SteppingMotor::registerMotor(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, TIM_HandleTypeDef* htim, uint16_t tim_channel)
{
    GPIOx_ = GPIOx;
    GPIO_Pin_ = GPIO_Pin;
    htim_ = htim;
    tim_channel_ = tim_channel;
}

//* 注册函数 *//
void ScrewFsm::registerMotor(MotorIdx idx, Motor* motor_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(motor_ptr != nullptr, "Motor pointer is nullptr");

    motors_[idx] = motor_ptr;
    initFinishCheck();
}
void ScrewFsm::registerSteppingMotor(SteppingMotorIdx idx, SteppingMotor* motor_ptr)
{
    HW_ASSERT(idx < kSteppingMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(motor_ptr != nullptr, "Motor pointer is nullptr");

    stepping_motors_[idx] = motor_ptr;
}

void ScrewFsm::registerMotorPid(MotorIdx idx, MultiNodesPid* pid_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(pid_ptr != nullptr, "Motor PID pointer is nullptr");

    motor_pids_[idx] = pid_ptr;
    initFinishCheck();
}

//* 运行函数，按顺序定时调用 *//

void ScrewFsm::update(void)
{
    updateData();
    updateWorkState();
    if (work_state_ == kWorkStateWorking) {
        updateWorkingMode();
    }
}

void ScrewFsm::run(void)
{
    if (work_state_ == WorkState::kWorkStateWorking) {
        ctrl();
    }
}

void ScrewFsm::genCmd(Cmd cmd)
{
    last_cmd_ = cmd_;
    cmd_ = cmd;
    stepping_motors_[kSteppingMotorIdxYaw]->setTargetAngle(cmd_.yaw);
}

void ScrewFsm::ctrl(void)
{
    HW_ASSERT(is_init_finished_, "Screw is not initialized");

    pid_data_[0] = motor_pids_[kMotorIdxScrew]->getDatasAt(0);
    pid_data_[1] = motor_pids_[kMotorIdxScrew]->getDatasAt(1);

    if (last_work_mode_ != kScrewWorkingModeWorking && last_work_mode_ != kScrewWorkingModeStuck) {
        for (uint8_t i = 0; i < kMotorIdxNum; i++) {
            motor_pids_[i]->reset();
        }
    }
    for (uint8_t i = 0; i < kSteppingMotorIdxNum; i++) {
        stepping_motors_[i]->ctrl();
    }

    switch (work_mode_) {
        case kScrewWorkingModeWorking:
            // 电机PID控制
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                float ref_ls[1] = {cmd_.height * kHeight2Angle_};
                float fdb_ls[2] = {motors_[i]->angle(), motors_[i]->vel()};
                float ffd_ls[1] = {0};
                float out_ls[1] = {};

                motor_pids_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                motors_[i]->setInput(out_ls[0]);
            }
            break;
        case kScrewWorkingModeStandby:
            // 待机模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            break;
        case kScrewWorkingModeOffline:
            // 离线模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            break;
        case kScrewWorkingModeStuck:
            // 堵转模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            break;

        default:
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            break;
    }
}

//* update函数 *//
void ScrewFsm::updateData()
{
    offlineCheck();
    for (uint8_t i = 0; i < kSteppingMotorIdxNum; i++) {
        stepping_motors_[i]->update();
    }

    height_ = motors_[kMotorIdxScrew]->angle() / kHeight2Angle_;
    updateIsAtPos();
    switch (work_mode_) {
        case ScrewWorkingMode::kScrewWorkingModeStuck:
            // TODO: 堵转后的处理
            // 操作手自己判断
            break;

        case ScrewWorkingMode::kScrewWorkingModeStandby:
            break;

        case ScrewWorkingMode::kScrewWorkingModeWorking:
            stuckCheck();  // 堵转检测
            break;

        case ScrewWorkingMode::kScrewWorkingModeOffline:

            break;
        default:
            break;
    }
}
void ScrewFsm::updateWorkState()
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
void ScrewFsm::updateWorkingMode()
{
    HW_ASSERT(is_init_finished_, "Arm is not initialized");

    last_work_mode_ = work_mode_;

    if (is_standby_) {
        work_mode_ = ScrewWorkingMode::kScrewWorkingModeStandby;
    } else if (is_motor_offline_) {
        work_mode_ = ScrewWorkingMode::kScrewWorkingModeOffline;
    } else if (is_stuck_) {
        work_mode_ = ScrewWorkingMode::kScrewWorkingModeStuck;
    } else
        work_mode_ = ScrewWorkingMode::kScrewWorkingModeWorking;
}
void ScrewFsm::updateIsAtPos(void)
{
    static const float kAtPosThres_[1] = {1.0f};

    is_at_pos_ = false;
    if (abs(height_ - cmd_.height) < kAtPosThres_[0] && stepping_motors_[kSteppingMotorIdxYaw]->isAtPos()) {
        is_at_pos_ = true;
    }
}

//* 状态设置 *//
void ScrewFsm::reset(void)
{
    // reset status
    work_state_ = kWorkStateDead;
    last_work_state_ = kWorkStateDead;
    ctrl_mode_ = kCtrlModeManual;
    last_ctrl_mode_ = kCtrlModeManual;

    is_motor_offline_ = true;

    // reset pids
    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (motor_pids_[i] != nullptr) {
            motor_pids_[i]->reset();
        }
    }
}

void ScrewFsm::setStandbyFlag(bool flag)
{
    is_standby_ = flag;
}
bool ScrewFsm::isAtPos(Cmd& cmd)
{
    if (cmd == last_cmd_) {
        return is_at_pos_;
    } else {
        return false;
    }
}

void ScrewFsm::initFinishCheck(void)
{
    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (motors_[i] == nullptr || motor_pids_[i] == nullptr) {
            is_init_finished_ = false;
            return;
        }
    }

    is_init_finished_ = true;
}

void ScrewFsm::offlineCheck(void)
{
    ErrorCode err_code = kErrCodeNoErr;
    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (motors_[i]->isOffline()) {
            err_code = ErrorCode(err_code | (1 << i));
        }
    }

    error_code_ = err_code;
    is_motor_offline_ = (err_code != kErrCodeNoErr);
}

void ScrewFsm::stuckCheck(void)
{
    /* 首次进入清空数据 */
    if (last_work_mode_ != ScrewWorkingMode::kScrewWorkingModeWorking) {
        for (uint8_t i = 0; i < kMotorIdxNum; i++) {
            stuck_tick_[i] = 0;
            is_stuck_ = false;
        }
    }

    /* 堵转判断 */
    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (motors_[i]->curr() > kStuckCurrThres_[i]) {
            stuck_tick_[i]++;
            if (stuck_tick_[i] > kStuckTickThres_) {
                is_stuck_ = true;
            }
        }
    }
}
/* Private function prototypes -----------------------------------------------*/

}  // namespace dart
