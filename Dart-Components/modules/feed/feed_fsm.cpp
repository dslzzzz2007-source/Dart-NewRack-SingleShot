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

void FeedFsm::registerMotor(MotorIdx idx, Motor* motor_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(motor_ptr != nullptr, "Motor pointer is nullptr");

    motors_[idx] = motor_ptr;
    initFinishCheck();
}

void FeedFsm::registerMotorPid(MotorIdx idx, MultiNodesPid* pid_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(pid_ptr != nullptr, "Motor PID pointer is nullptr");

    motor_pids_[idx] = pid_ptr;
    initFinishCheck();
}

void FeedFsm::registerResetPid(MotorIdx idx, MultiNodesPid* reset_pid_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(reset_pid_ptr != nullptr, "Reset PID pointer is nullptr");

    reset_pid_[idx] = reset_pid_ptr;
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
    cmd.length = hello_world::Bound(cmd.length, kLengthMin_, kLengthMax_);
    cmd_ = cmd;
}

void FeedFsm::ctrl(void)
{
    HW_ASSERT(is_init_finished_, "Feed is not initialized");

    pid_data_[0] = motor_pids_[kMotorIdxFeedLeft]->getDatasAt(0);
    pid_data_[1] = motor_pids_[kMotorIdxFeedRight]->getDatasAt(1);

    if (last_working_mode_ != kFeedWorkingModeWorking && last_working_mode_ != kFeedWorkingModeStuck) {
        for (uint8_t i = 0; i < kMotorIdxNum; i++) {
            motor_pids_[i]->reset();
        }
    }

    switch (working_mode_) {
        case kFeedWorkingModeWorking:
            // 电机PID控制
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                float ref_ls[1] = {cmd_.length * kLength2Angle_};
                float fdb_ls[2] = {motors_[i]->angle(), motors_[i]->vel()};
                float ffd_ls[1] = {0};
                float out_ls[1] = {};

                motor_pids_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                motors_[i]->setInput(out_ls[0]);
            }

            servos_[kServoIdxFeedLH]->enable();
            servos_[kServoIdxFeedLM]->enable();

            servos_[kServoIdxFeedRH]->enable();
            servos_[kServoIdxFeedRM]->enable();
  
            
            if (cmd_.is_feed_u) {
                servos_[kServoIdxFeedLH]->setAngle(kServoFeedResetAngle);
                servos_[kServoIdxFeedRH]->setAngle(kServoFeedResetAngle);
            } 
            else{
                servos_[kServoIdxFeedLH]->setAngle(kServoFeedLhStuckAngle);
                servos_[kServoIdxFeedRH]->setAngle(kServoFeedRhStuckAngle);
            }
            
            if(cmd_.is_feed_m)
            {
                servos_[kServoIdxFeedLM]->setAngle(kServoFeedResetAngle); 
                servos_[kServoIdxFeedRM]->setAngle(kServoFeedResetAngle);
            }
            else{
                servos_[kServoIdxFeedLM]->setAngle(kServoFeedLmStuckAngle); 
                servos_[kServoIdxFeedRM]->setAngle(kServoFeedRmStuckAngle);
            }
            break;
        case kFeedWorkingModeReset:
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                if (is_motor_reset_finished_[i]) {
                    float ref_ls[1] = {-1};
                    float fdb_ls[2] = {motors_[i]->angle(), motors_[i]->vel()};
                    float ffd_ls[1] = {0};
                    float out_ls[1] = {};

                    motor_pids_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                    motors_[i]->setInput(out_ls[0]);
                } else {
                    float ref_ls[1] = {kResetSpd_};
                    float fdb_ls[1] = {motors_[i]->vel()};
                    float ffd_ls[1] = {0};
                    float out_ls[1] = {};

                    reset_pid_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                    motors_[i]->setInput(out_ls[0]);
                }
            }
            servos_[kServoIdxFeedLH]->disable();
            servos_[kServoIdxFeedLM]->disable();
            servos_[kServoIdxFeedRH]->disable();
            servos_[kServoIdxFeedRM]->disable();

            break;

        case kFeedWorkingModeStandby:
            // 待机模式下，电机不转

            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            servos_[kServoIdxFeedLH]->setAngle(kServoFeedLhStuckAngle);
            servos_[kServoIdxFeedLM]->setAngle(kServoFeedLmStuckAngle);
            servos_[kServoIdxFeedRH]->setAngle(kServoFeedRhStuckAngle);
            servos_[kServoIdxFeedRM]->setAngle(kServoFeedRmStuckAngle);
            break;
        case kFeedWorkingModeOffline:
            // 离线模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            servos_[kServoIdxFeedLH]->disable();
            servos_[kServoIdxFeedLM]->disable();
            servos_[kServoIdxFeedRH]->disable();
            servos_[kServoIdxFeedRM]->disable();
            break;
        case kFeedWorkingModeStuck:
            // 堵转模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            servos_[kServoIdxFeedLH]->disable();
            servos_[kServoIdxFeedLM]->disable();
            servos_[kServoIdxFeedRH]->disable();
            servos_[kServoIdxFeedRM]->disable();
            break;
        default:
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            servos_[kServoIdxFeedLH]->disable();
            servos_[kServoIdxFeedLM]->disable();
            servos_[kServoIdxFeedRH]->disable();
            servos_[kServoIdxFeedRM]->disable();
            break;
    }
}   

//* update函数 *//
void FeedFsm::updateData()
{
    offlineCheck();
    updateIsAtPos();
    switch (working_mode_) {
       case FeedWorkingMode::kFeedWorkingModeReset:
            resetCheck();
            break;

        case FeedWorkingMode::kFeedWorkingModeStuck:
            // TODO: 堵转后的处理
            // 操作手自己判断
            break;

        case FeedWorkingMode::kFeedWorkingModeStandby:
            is_reset_finished_ = false;
            break;

        case FeedWorkingMode::kFeedWorkingModeWorking:
            stuckCheck();  // 堵转检测
            break;

        case FeedWorkingMode::kFeedWorkingModeOffline:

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
        // 飞镖无复活模式，直接进入工作状态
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
    HW_ASSERT(is_init_finished_, "Arm is not initialized");

    last_working_mode_ = working_mode_;

    if (is_standby_) {
        working_mode_ = FeedWorkingMode::kFeedWorkingModeStandby;
    } else if (is_motor_offline_) {
        working_mode_ = FeedWorkingMode::kFeedWorkingModeOffline;
    } else if (!is_reset_finished_) {
        working_mode_ = FeedWorkingMode::kFeedWorkingModeReset;
    } else if (is_stuck_) {
        working_mode_ = FeedWorkingMode::kFeedWorkingModeStuck;
    } else
        working_mode_ = FeedWorkingMode::kFeedWorkingModeWorking;
}

void FeedFsm::updateIsAtPos(void)
{
    static const float kAtPosThres_[1] = {1.0f};

    is_at_pos_ = true;
    length_ = (motors_[kMotorIdxFeedLeft]->angle() + motors_[kMotorIdxFeedRight]->angle()) / 2.0f / kLength2Angle_;
    if (abs(length_ - cmd_.length) > kAtPosThres_[0]) {
        is_at_pos_ = false;
    }
}

//* 状态设置 *//
void FeedFsm::reset(void)
{
    // reset status
    work_state_ = kWorkStateDead;
    last_work_state_ = kWorkStateDead;
    ctrl_mode_ = kCtrlModeManual;
    last_ctrl_mode_ = kCtrlModeManual;

    is_reset_finished_ = false;
    is_motor_offline_ = true;

    // reset pids
    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (motor_pids_[i] != nullptr) {
            motor_pids_[i]->reset();
        }
    }

    if (reset_pid_[0] != nullptr) {
        reset_pid_[0]->reset();
    }
}

void FeedFsm::clearResetFlag(void)
{
    is_reset_finished_ = false;
}

void FeedFsm::setStandbyFlag(bool flag)
{
    is_standby_ = flag;
}

bool FeedFsm::isAtPos(Cmd& cmd)
{
    if (cmd == last_cmd_) {
        return is_at_pos_;
    } else {
        return false;
    }
}

void FeedFsm::initFinishCheck(void)
{
    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (motors_[i] == nullptr || motor_pids_[i] == nullptr) {
            is_init_finished_ = false;
            return;
        }
    }

    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (reset_pid_[i] == nullptr) {
            is_init_finished_ = false;
            return;
        }
    }

    for (uint8_t i = 0; i < kServoIdxNum; i++) {
        if (servos_[i] == nullptr) {
            is_init_finished_ = false;
            return;
        }
    }

    is_init_finished_ = true;
}

void FeedFsm::offlineCheck(void)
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

void FeedFsm::resetCheck(void)
{
    static const float kResetAngle[kMotorIdxNum] = {0, 0};
    /* 首次进入清空数据 */
    if (last_working_mode_ != FeedWorkingMode::kFeedWorkingModeReset) {
        for (uint8_t i = 0; i < kMotorIdxNum; i++) {
            is_motor_reset_finished_[i] = 0;
            reset_handle_tick_[i] = 0;
            reset_stuck_tick_[i] = 0;
        }
    }
    // // TODO:关掉复位
    // is_reset_finished_ = true;
    // for (uint8_t i = 0; i < kMotorIdxNum; i++) {
    //     motors_[i]->setAngleValue(0);
    // }

    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        reset_handle_tick_[i]++;
    }

    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (!is_motor_reset_finished_[i]) {
            // 使用速度判断
            if (fabsf(motors_[i]->vel()) < fabsf(kResetSpd_ * kResetStuckSpdPctThres_)) {
                reset_stuck_tick_[i]++;
            } else {
                // 连续堵转
                reset_stuck_tick_[i] = 0;
            }

            if (reset_handle_tick_[i] > kResetMaxHandleTickThres_ ||
                reset_stuck_tick_[i] > kResetStuckTickThres_) {
                is_motor_reset_finished_[i] = true;
                // 上复位

                motors_[i]->setAngleValue(kResetAngle[i]);
            }
        }
    }
    if (is_motor_reset_finished_[0] && is_motor_reset_finished_[1]) {
        is_reset_finished_ = true;
    }
}

void FeedFsm::stuckCheck(void)
{
    /* 首次进入清空数据 */
    if (last_working_mode_ != FeedWorkingMode::kFeedWorkingModeWorking) {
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