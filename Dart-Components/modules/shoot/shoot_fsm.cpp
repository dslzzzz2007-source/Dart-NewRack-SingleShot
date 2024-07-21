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
    HW_ASSERT(idx < kMotorIdxNum, "Invalid servo index: %d", idx);
    HW_ASSERT(servo_ptr != nullptr, "Motor pointer is nullptr");

    servos_[idx] = servo_ptr;
    initFinishCheck();
}
void ShootFsm::registerMotor(MotorIdx idx, Motor *motor_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(motor_ptr != nullptr, "Motor pointer is nullptr");

    motors_[idx] = motor_ptr;
    initFinishCheck();
}
void ShootFsm::registerMotorPid(MotorIdx idx, MultiNodesPid *pid_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(pid_ptr != nullptr, "Motor PID pointer is nullptr");

    motor_pids_[idx] = pid_ptr;
    initFinishCheck();
}

void ShootFsm::registerRepositionPid(MultiNodesPid *reposition_pid_ptr)
{
    HW_ASSERT(reposition_pid_ptr != nullptr, "Reposition PID pointer is nullptr");

    reset_pid_[0] = reposition_pid_ptr;
    initFinishCheck();
}

//* 检查是否能编码 *//
void ShootFsm::encodeCheck(void)
{
    HW_ASSERT(is_init_finished_, "Shoot is not initialized");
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
    cmd.height = hello_world::Bound(cmd.height + last_cmd_.height, kHeightMin_, kHeightMax_);
    cmd_ = cmd;
}

void ShootFsm::ctrl(void)
{
    HW_ASSERT(is_init_finished_, "Arm is not initialized");

    if (last_working_mode_ != kShootWorkingModeReset && last_working_mode_ != kShootWorkingModeWorking && last_working_mode_ != kShootWorkingModeStuck) {
        for (uint8_t i = 0; i < kMotorIdxNum; i++) {
            reset_pid_[0]->reset();
            motor_pids_[i]->reset();
        }
    }
    pid_data_[0] = motor_pids_[kMotorIdxUplift]->getDatasAt(0);
    pid_data_[1] = motor_pids_[kMotorIdxUplift]->getDatasAt(1);

    // TODO: 舵机没写，其他电机需修改
    switch (working_mode_) {
        case kShootWorkingModeWorking:
            if (servo_time_ == 10) {
                servos_[kServoIdxPitch]->setAngle(cmd_.pitch);
                servo_time_ = 0;
            } else
                servo_time_++;
            // 电机PID控制
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                if (i == kMotorIdxUplift) {
                    float ref_ls[1] = {cmd_.height * kHeight2Angle_};
                    float fdb_ls[2] = {motors_[i]->angle(), motors_[i]->vel()};
                    float ffd_ls[1] = {0};
                    float out_ls[1] = {};

                    motor_pids_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                    motors_[i]->setInput(out_ls[0]);
                } else if (i == kMotorIdxYaw) {
                    float ref_ls[1] = {cmd_.yaw};
                    float fdb_ls[2] = {motors_[i]->angle(), ref_vel_};
                    float ffd_ls[1] = {0};
                    float out_ls[1] = {};

                    motor_pids_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                    motors_[i]->setInput(out_ls[0]);
                }
            }
            break;
        case kShootWorkingModeReset:
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                if (i == kMotorIdxUplift) {
                    float ref_ls[1] = {kResetSpd_};
                    float fdb_ls[1] = {motors_[i]->vel()};
                    float ffd_ls[1] = {0};
                    float out_ls[1] = {};

                    reset_pid_[0]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                    motors_[i]->setInput(out_ls[0]);
                } else {
                    motors_[i]->setInput(0);
                }
            }

            break;
        case kShootWorkingModeStandby:
            // 待机模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            break;
        case kShootWorkingModeOffline:
            // 离线模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            break;
        case kShootWorkingModeStuck:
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

void ShootFsm::setServoAngle(float angle)
{
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, angle / 270 * 2000 + 500);
}

void ShootFsm::calcTd(void)
{
    float ref_vel = 0;
    float ref_angle = motors_[kMotorIdxYaw]->angle();
    motor_spd_td_ptr_[kMotorIdxYaw]->calc(&ref_angle, &ref_vel);

    if (isnanf(ref_vel)) {
        motor_spd_td_ptr_[kMotorIdxYaw]->reset();
        ref_vel = 0;
    }
    ref_vel_ = ref_vel;
}

//* update函数 *//
void ShootFsm::updateData()
{
    offlineCheck();

    // 云台yaw达妙td计算
    float ref_vel = 0;
    float ref_angle = motors_[kMotorIdxYaw]->angle();
    motor_spd_td_ptr_[kMotorIdxYaw]->calc(&ref_angle, &ref_vel);
    if (isnanf(ref_vel)) {
        motor_spd_td_ptr_[kMotorIdxYaw]->reset();
        ref_vel = 0;
    }

    height_ = motors_[kMotorIdxUplift]->angle() / kHeight2Angle_;
    switch (working_mode_) {
        case ShootWorkingMode::kShootWorkingModeReset:
            resetCheck();
            break;

        case ShootWorkingMode::kShootWorkingModeStuck:
            // TODO: 堵转后的处理
            // 操作手自己判断
            break;

        case ShootWorkingMode::kShootWorkingModeStandby:
            is_reset_finished_ = false;
            break;

        case ShootWorkingMode::kShootWorkingModeWorking:
            stuckCheck();  // 堵转检测
            break;

        case ShootWorkingMode::kShootWorkingModeOffline:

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
    } else if (is_motor_offline_) {
        working_mode_ = ShootWorkingMode::kShootWorkingModeOffline;
    } else if (!is_reset_finished_) {
        working_mode_ = ShootWorkingMode::kShootWorkingModeReset;
    } else if (is_stuck_) {
        working_mode_ = ShootWorkingMode::kShootWorkingModeStuck;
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

void ShootFsm::clearResetFlag(void)
{
    is_reset_finished_ = false;
}

void ShootFsm::setStandbyFlag(bool flag)
{
    is_standby_ = flag;
}

void ShootFsm::initFinishCheck(void)
{
    for (uint8_t i = 0; i < kMotorIdxNum; i++) {
        if (motors_[i] == nullptr || motor_pids_[i] == nullptr) {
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

    if (reset_pid_[0] == nullptr) {
        is_init_finished_ = false;
        return;
    }

    is_init_finished_ = true;
}

void ShootFsm::offlineCheck(void)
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

/**
 * @brief       复位检测
 * @arg         None
 * @retval       None
 * @note       reset mode 下调用
 */
void ShootFsm::resetCheck(void)
{
    /* 首次进入清空数据 */
    if (last_working_mode_ != ShootWorkingMode::kShootWorkingModeReset) {
        reset_handle_tick_ = 0;
        reset_stuck_tick_ = 0;
    }

    reset_handle_tick_++;
    // 使用速度判断
    if (abs(motors_[kMotorIdxUplift]->vel()) < abs(kResetSpd_ * kResetStuckSpdPctThres_)) {
        reset_stuck_tick_++;
    } else {
        // 连续堵转
        reset_stuck_tick_ = 0;
    }

    if (reset_handle_tick_ > kResetMaxHandleTickThres_ ||
        reset_stuck_tick_ > kResetStuckTickThres_) {
        is_reset_finished_ = true;
        motors_[kMotorIdxUplift]->setAngleValue(0);
    }
}

void ShootFsm::stuckCheck(void)
{
    /* 首次进入清空数据 */
    if (last_working_mode_ != ShootWorkingMode::kShootWorkingModeWorking) {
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