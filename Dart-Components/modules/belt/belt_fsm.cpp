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
#include "belt_fsm.hpp"

namespace dart
{
static constexpr float kBeltUpwardInputLimit = 10000.0f;   // 上行限扭，降低顶住时对机架的冲击
static constexpr float kBeltDownwardInputLimit = 16000.0f; // 下行保持原有拉力
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
//* 注册函数 *//
void BeltFsm::registerMotor(MotorIdx idx, Motor* motor_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(motor_ptr != nullptr, "Motor pointer is nullptr");

    motors_[idx] = motor_ptr;
    initFinishCheck();
}
void BeltFsm::registerMotorPid(MotorIdx idx, MultiNodesPid* pid_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(pid_ptr != nullptr, "Motor PID pointer is nullptr");

    motor_pids_[idx] = pid_ptr;
    initFinishCheck();
}

void BeltFsm::registerResetPid(MotorIdx idx, MultiNodesPid* reset_pid_ptr)
{
    HW_ASSERT(idx < kMotorIdxNum, "Invalid motor index: %d", idx);
    HW_ASSERT(reset_pid_ptr != nullptr, "Reset PID pointer is nullptr");

    reset_pid_[idx] = reset_pid_ptr;
    initFinishCheck();
}

void BeltFsm::registerSyncPid(MultiNodesPid* sync_pid_ptr)
{
    HW_ASSERT(sync_pid_ptr != nullptr, "Sync PID pointer is nullptr");
    sync_pid_ = sync_pid_ptr;
    initFinishCheck();
}

//* 运行函数，按顺序定时调用 *//

void BeltFsm::update(void)
{
    updateData();
    updateWorkState();
    if (work_state_ == kWorkStateWorking) {
        updateWorkingMode();
    }
}

void BeltFsm::run(void)
{
    if (work_state_ == WorkState::kWorkStateWorking) {
        ctrl();
    }
}

void BeltFsm::genCmd(Cmd cmd)
{
    last_cmd_ = cmd_;
    cmd.length = hello_world::Bound(cmd.length, kLengthMin_, kLengthMax_);
    cmd_ = cmd;
}
void BeltFsm::ctrl(void)
{
    HW_ASSERT(is_init_finished_, "Belt is not initialized");

    pid_data_[0] = &(sync_pid_->getParamsAt(0));
    // pid_data_[1] = motor_pids_[kMotorIdxBeltLhs]->getDatasAt(1);

    if (last_work_mode_ != kBeltWorkingModeReset && last_work_mode_ != kBeltWorkingModeWorking && last_work_mode_ != kBeltWorkingModeStuck) {
        for (uint8_t i = 0; i < kMotorIdxNum; i++) {
            motor_pids_[i]->reset();
        }
    }
    switch (work_mode_) {
        case kBeltWorkingModeWorking:
            // 同步控制 + 位置控制
            {
                // 计算同步误差 (左 - 右)
                float sync_error = motors_[kMotorIdxBeltLhs]->angle() - motors_[kMotorIdxBeltRhs]->angle();
                
                // 同步PID计算补偿量
                float sync_compensation = 0.0f;
                if (sync_pid_ != nullptr) {
                    float sync_ref_ls[1] = {0.0f};  // 期望同步误差为0
                    float sync_fdb_ls[1] = {sync_error};
                    float sync_ffd_ls[1] = {0};
                    float sync_out_ls[1] = {};
                    
                    sync_pid_->calc(sync_ref_ls, sync_fdb_ls, sync_ffd_ls, sync_out_ls);
                    sync_compensation = sync_out_ls[0];
                }
                
                // 电机PID控制，加入同步补偿
                for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                    float ref_ls[1] = {cmd_.length * kLength2Angle_};
                    float fdb_ls[2] = {motors_[i]->angle(), motors_[i]->vel()};
                    float ffd_ls[1] = {0};
                    float out_ls[1] = {};

                    motor_pids_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);

                    float compensation = (i == kMotorIdxBeltLhs) ? sync_compensation/2.0f : -sync_compensation/2.0f;
                    float motor_input = out_ls[0] + compensation;
                    motor_input = hello_world::Bound(motor_input, -kBeltUpwardInputLimit, kBeltDownwardInputLimit);
                    motors_[i]->setInput(motor_input);
                }
            }
            break;
        case kBeltWorkingModeReset:
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                if (is_motor_reset_finished_[i]) {
                    float ref_ls[1] = {-1};
                    float fdb_ls[2] = {motors_[i]->angle(), motors_[i]->vel()};
                    float ffd_ls[1] = {0};
                    float out_ls[1] = {};

                    motor_pids_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                    float reset_input = hello_world::Bound(out_ls[0], -kBeltUpwardInputLimit, kBeltDownwardInputLimit);
                    motors_[i]->setInput(reset_input);
                } else {
                    float ref_ls[1] = {kResetSpd_};
                    float fdb_ls[1] = {motors_[i]->vel()};
                    float ffd_ls[1] = {0};
                    float out_ls[1] = {};

                    reset_pid_[i]->calc(ref_ls, fdb_ls, ffd_ls, out_ls);
                    float reset_input = hello_world::Bound(out_ls[0], -kBeltUpwardInputLimit, kBeltDownwardInputLimit);
                    motors_[i]->setInput(reset_input);
                }
            }

            break;
        case kBeltWorkingModeStandby:
            // 待机模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            break;
        case kBeltWorkingModeOffline:
            // 离线模式下，电机不转
            for (uint8_t i = 0; i < kMotorIdxNum; i++) {
                motors_[i]->setInput(0);
            }
            break;
        case kBeltWorkingModeStuck:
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
void BeltFsm::updateData()
{
    offlineCheck();
    updateIsAtPos();
    updateIsInPos();
    switch (work_mode_) {
        case BeltWorkingMode::kBeltWorkingModeReset:
            resetCheck();
            break;

        case BeltWorkingMode::kBeltWorkingModeStuck:
            // TODO: 堵转后的处理
            // 操作手自己判断
            break;

        case BeltWorkingMode::kBeltWorkingModeStandby:
            is_reset_finished_ = false;
            break;

        case BeltWorkingMode::kBeltWorkingModeWorking:
            stuckCheck();  // 堵转检测
            break;

        case BeltWorkingMode::kBeltWorkingModeOffline:

            break;
        default:
            break;
    }
}
void BeltFsm::updateWorkState()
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
void BeltFsm::updateWorkingMode()
{
    HW_ASSERT(is_init_finished_, "Arm is not initialized");

    last_work_mode_ = work_mode_;

    if (is_standby_) {
        work_mode_ = BeltWorkingMode::kBeltWorkingModeStandby;
    } else if (is_motor_offline_) {
        work_mode_ = BeltWorkingMode::kBeltWorkingModeOffline;
    } else if (!is_reset_finished_) {
        work_mode_ = BeltWorkingMode::kBeltWorkingModeReset;
    } else if (is_stuck_) {
        work_mode_ = BeltWorkingMode::kBeltWorkingModeStuck;
    } else
        work_mode_ = BeltWorkingMode::kBeltWorkingModeWorking;
}
void BeltFsm::updateIsAtPos(void)
{
    static const float kAtPosThres_[1] = {1.0f};

    is_at_pos_ = true;
    length_ = (motors_[kMotorIdxBeltLhs]->angle() + motors_[kMotorIdxBeltRhs]->angle()) / 2.0f / kLength2Angle_;
    if (abs(length_ - cmd_.length) > kAtPosThres_[0]) {
        is_at_pos_ = false;
    }
}

void BeltFsm::updateIsInPos(void)
{
    static const float kInPosThres_[1] = {1.0f};

    is_in_pos_ = true;
    length_ = (motors_[kMotorIdxBeltLhs]->angle() + motors_[kMotorIdxBeltRhs]->angle()) / 2.0f / kLength2Angle_;
    if (abs(length_ - target_length_) > kInPosThres_[0]) {
        is_in_pos_ = false;
    }
}

void BeltFsm::SetTargetLength(float target_length)
{
    target_length_ = target_length;
}

//* 状态设置 *//
void BeltFsm::reset(void)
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

    // 重置同步PID
    if (sync_pid_ != nullptr) {
        sync_pid_->reset();
    }
}

void BeltFsm::clearResetFlag(void)
{
    is_reset_finished_ = false;
}
void BeltFsm::setStandbyFlag(bool flag)
{
    is_standby_ = flag;
}
bool BeltFsm::isAtPos(Cmd& cmd)
{
    if (cmd == last_cmd_) {
        return is_at_pos_;
    } else {
        return false;
    }
}

bool BeltFsm::isInPos(Cmd& cmd)
{
    return is_in_pos_;
}

void BeltFsm::initFinishCheck(void)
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

    // 检查同步PID
    if (sync_pid_ == nullptr) {
        is_init_finished_ = false;
        return;
    }

    is_init_finished_ = true;
}

void BeltFsm::offlineCheck(void)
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
void BeltFsm::resetCheck(void)
{
    static const float kResetAngle[kMotorIdxNum] = {0, 0};
    /* 首次进入清空数据 */
    if (last_work_mode_ != BeltWorkingMode::kBeltWorkingModeReset) {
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

void BeltFsm::stuckCheck(void)
{
    /* 首次进入清空数据 */
    if (last_work_mode_ != BeltWorkingMode::kBeltWorkingModeWorking) {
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
