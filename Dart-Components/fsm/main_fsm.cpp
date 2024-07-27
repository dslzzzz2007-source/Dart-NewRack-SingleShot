/**
 *******************************************************************************
 * @file      : main_fsm.cpp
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
#include "main_fsm.hpp"

#include "arm_configs.hpp"
#include "basic_configs.hpp"
#include "compensation_configs.hpp"
namespace dart
{
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* External functions prototypes---------------------------------------------------------*/
#pragma region update functions

    void MainFsm::update()
    {
        updateData();

        updateWorkState();
        updateWorkingMode();
        updateWorkingStep();
    }

    //  数据更新和工作状态更新，由 update 函数调用
    void MainFsm::updateData()
    {
        work_tick_ = getCurrentTickMs();
        updateIsShoot();
        updateDartData();
        updateRfrData();
    }
    void MainFsm::updateDartData()
    {
        updateDartIdx();
        updateDartGrabData();
    }

    void MainFsm::updateDartGrabData()
    {
        static float grab_tick = 0;
        static const float kGradTick[6] = {1.6f, 0.7, 0.9, 0.6, 0.6, 0.7};
        if (working_mode_ == kWorkingModeArmTest)
        {
            grab_tick += kCtrlPeriod;
            is_grab_ = false;
            if (grab_tick >= kGradTick[grab_step_]) // 0.5s
            {
                grab_step_++;
                grab_tick = 0;
            }
            if (grab_step_ == 6)
            {
                grab_step_ = 0;
            }
        }

        else
        {

            if (last_working_step_ == kWorkingStepReady && working_step_ == kWorkingStepPulldown)
            {
                grab_step_ = 0;
            }

            if (working_mode_ != kWorkingModeComp)
            {
                grab_step_ = 5;
                is_grab_ = false;
            }

            if (working_step_ == kWorkingStepPulldown && grab_step_ <= 2)
            {
                grab_tick += kCtrlPeriod;
                is_grab_ = false;
                if (grab_tick >= kGradTick[grab_step_]) // 0.5s
                {
                    grab_step_++;
                    grab_tick = 0;
                }
            }
            else
            {
                if (grab_step_ == 6)
                {
                    is_grab_ = true;
                }
            }

            if (working_step_ == kWorkingStepGrab && grab_step_ <= 5)
            {
                grab_tick += kCtrlPeriod;
                is_grab_ = false;
                if (grab_tick >= kGradTick[grab_step_]) // 0.5s
                {
                    grab_step_++;
                    grab_tick = 0;
                }
            }
            else
            {
                if (grab_step_ == 6)
                {
                    is_grab_ = true;
                }
            }
        }
    }

    void MainFsm::updateDartIdx()
    {

        last_dart_idx_ = dart_idx_;
        if (!is_shoot_)
        {
            working_step_ = kWorkingStepReady;
        }

        if(last_working_mode_ != kWorkingModeComp && working_mode_ == kWorkingModeComp)
        {
            dart_idx_ = kDartIdxDart1;
        }

        switch (working_mode_)
        {
        case kWorkingModeManual:
            // TODO: update dart_idx_(for test)
            switch (rc_ptr_->rc_r_switch())
            {
            case hw_rc::SwitchState::kUp:
                is_shoot_ = true;
                switch (dart_idx_)
                {
                case kDartIdxDart1:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart2;
                    }
                    break;
                case kDartIdxDart2:
                    dart_idx_ = kDartIdxDart2;
                    break;
                default:
                    dart_idx_ = kDartIdxDart1;
                    break;
                }

                break;
            case hw_rc::SwitchState::kMid:
                is_shoot_ = false;
                break;
            case hw_rc::SwitchState::kDown:
                is_shoot_ = true;
                switch (dart_idx_)
                {
                case kDartIdxDart3:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart4;
                    }
                    break;
                case kDartIdxDart4:
                    dart_idx_ = kDartIdxDart4;
                    break;
                default:
                    dart_idx_ = kDartIdxDart3;
                    break;
                }
                break;
            default:
                is_shoot_ = false;
                break;
            }
            break;

        case kWorkingModeComp:

            if (is_shoot_)
            {
                switch (dart_idx_)
                {
                case kDartIdxDart1:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart2;
                    }
                    break;
                case kDartIdxDart2:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart3;
                        is_shoot_ = false;
                    }
                    break;
                case kDartIdxDart3:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart4;
                    }
                    break;
                case kDartIdxDart4:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart1;
                        is_shoot_ = false;
                    }
                    break;
                default:
                    dart_idx_ = kDartIdxDart1;
                    break;
                }
            }
            break;
        case kWorkingModeArmTest:
            switch (rc_ptr_->rc_r_switch())
            {
            case hw_rc::SwitchState::kUp:
                dart_idx_ = kDartIdxDart2;
                break;
            case hw_rc::SwitchState::kMid:
                dart_idx_ = kDartIdxDart3;
                break;
            case hw_rc::SwitchState::kDown:
                dart_idx_ = kDartIdxDart4;
                break;
            default:
                break;
            }
            break;
            default:
                is_shoot_ = false;
                break;
        }
    }

    void MainFsm::updateIsShoot()
    {
        static uint32_t shoot_cnt = 0;
        if (working_mode_ == kWorkingModeComp)
        {
            if ((rc_ptr_->rc_lh() > 0.8) && (rc_ptr_->rc_lv() < -0.8) && (rc_ptr_->rc_rh() < -0.8) && (rc_ptr_->rc_rv() < -0.8))
            {
                shoot_cnt++;
            }
            else
            {
                shoot_cnt = 0;
            }
            if (shoot_cnt > 1.5f / kCtrlPeriod)
            {
                is_shoot_ = true;
            }
        }
        else
        {
            is_shoot_ = false;
        }
    }

    void MainFsm::updateRfrData()
    {
    }
    void MainFsm::updateWorkState()
    {
        static float resurrection_tick = 0;
        WorkState current_state = work_state_;
        if (current_state == WorkState::kWorkStateDead)
        {
            // 主控板程序在跑就意味着有电，所以直接从死亡状态进入复活状态
            current_state = WorkState::kWorkStateResurrection;
        }
        else if (current_state == WorkState::kWorkStateResurrection)
        {
            // 工程无复活模式，直接进入工作状态
            resurrection_tick += kCtrlPeriod;
            if (resurrection_tick >= 1.5f) // 1s
            {
                current_state = WorkState::kWorkStateWorking;
            }
        }
        else if (current_state == WorkState::kWorkStateWorking)
        {
            // 工作状态下，保持当前状态
        }
        else
        {
            // 其他状态，认为是死亡状态
            current_state = WorkState::kWorkStateDead;
        }
        work_state_ = current_state;
    }

    /**
     * @brief       更新工作模式和工作步骤
     * @arg         None
     * @retval       None
     * @note        None
     */
    void MainFsm::updateWorkingMode()
    {
        last_working_mode_ = working_mode_;
        switch (rc_ptr_->rc_l_switch())
        {
        case hw_rc::SwitchState::kUp:
            switch (rc_ptr_->rc_r_switch())
            {
            case hw_rc::SwitchState::kUp:
                working_mode_ = WorkingMode::kWorkingModeComp;
                break;
            case hw_rc::SwitchState::kMid:
                is_shoot_ = false;
                working_mode_ = WorkingMode::kWorkingModeCompPreparation;
                break;
            case hw_rc::SwitchState::kDown:
                is_shoot_ = false;
                working_mode_ = WorkingMode::kWorkingModeControlPose;
                break;
            case hw_rc::SwitchState::kErr:
                is_shoot_ = false;
                working_mode_ = WorkingMode::kWorkingModeStandby;
                break;
            }
            break;
        case hw_rc::SwitchState::kMid:
            switch (rc_ptr_->rc_r_switch())
            {
            case hw_rc::SwitchState::kUp:
                is_shoot_ = true;
                working_mode_ = WorkingMode::kWorkingModeShootOneTime;
                break;
            case hw_rc::SwitchState::kMid:
                is_shoot_ = false;
                working_mode_ = WorkingMode::kWorkingModeStandby;
                break;
            case hw_rc::SwitchState::kDown:
                is_shoot_ = false;
                break;
            case hw_rc::SwitchState::kErr:
                is_shoot_ = false;
                working_mode_ = WorkingMode::kWorkingModeStandby;
                break;
            }
            break;
        case hw_rc::SwitchState::kDown:
            switch (rc_ptr_->rc_r_switch())
            {
            case hw_rc::SwitchState::kUp:
                is_shoot_ = false;
                working_mode_ = WorkingMode::kWorkingModeArmTest;
                break;
            case hw_rc::SwitchState::kMid:
                is_shoot_ = false;
                working_mode_ = WorkingMode::kWorkingModeArmTest;
                break;
            case hw_rc::SwitchState::kDown:
                is_shoot_ = false;
                break;
            case hw_rc::SwitchState::kErr:
                is_shoot_ = false;
                working_mode_ = WorkingMode::kWorkingModeStandby;
                break;
            }
            break;
        default:
            working_mode_ = WorkingMode::kWorkingModeStandby;
            break;
        }
    }

    /**
     * @brief       update working_step_
     * @arg         None
     * @retval       None
     * @note        None
     */
    void MainFsm::updateWorkingStep()
    {
        static float shoot_cnt = 0;
        last_working_step_ = working_step_;
        switch (working_mode_)
        {
        case WorkingMode::kWorkingModeShootOneTime:
            working_step_ = kWorkingStepShoot;
            break;

        case WorkingMode::kWorkingModeComp:
            if (last_dart_idx_ != dart_idx_)
            {
                working_step_ = kWorkingStepReady;
                shoot_cnt = 0;
                return;
            }
            break;

        case WorkingMode::kWorkingModeStandby:
            working_step_ = kWorkingStepReady;
            break;

        default:
            working_step_ = kWorkingStepReady;
            break;
        }

        switch (working_step_)
        {
        case kWorkingStepReady:
            is_grab_ = false;
            shoot_cnt = 0;
            if (is_shoot_)
            {
                working_step_ = kWorkingStepPulldown;
            }
            break;

        case kWorkingStepPulldown:
            if (belt_fsm_ptr_->isAtPos(cmd_.belt_cmd))
            {
                working_step_ = kWorkingStepGrab;
            }
            break;
        case kWorkingStepGrab:
            if (is_grab_)
            {
                working_step_ = kWorkingStepPullup;
            }
            break;
        case kWorkingStepPullup:
            if (belt_fsm_ptr_->isAtPos(cmd_.belt_cmd))
            {
                working_step_ = kWorkingStepShoot;
            }
            break;

        case kWorkingStepShoot:
            shoot_cnt += kCtrlPeriod;
            if (shoot_cnt >= 1.0f)
            {
                working_step_ = kWorkingStepFinish;
            }
            break;

        case kWorkingStepFinish:
            break;
        }
    }

    /**
     *
     * @brief       更新指令
     * @arg         None
     * @retval       None
     * @note        None
     */
    void MainFsm::genCmd()
    {
        last_cmd_ = cmd_;
        is_laser_on_ = true;

        switch (working_mode_)
        {
        case WorkingMode::kWorkingModeStandby:
            belt_fsm_ptr_->setStandbyFlag(true);
            screw_fsm_ptr_->setStandbyFlag(true);
            shoot_fsm_ptr_->setStandbyFlag(true);
            break;
        default:
            belt_fsm_ptr_->setStandbyFlag(false);
            screw_fsm_ptr_->setStandbyFlag(false);
            shoot_fsm_ptr_->setStandbyFlag(false);
            break;
        }
        genScrewCmd();
        genBeltCmd();
        genShootCmd();
        genArmCmd();
    }

    void MainFsm::genScrewCmd()
    {
        // TODO:测试预紧力效果
        static const float kRc2Height = 10.0 * kCtrlPeriod;
        float rc_lv = rc_ptr_->rc_lv();
        float rc_lh = rc_ptr_->rc_lh();
        if (rc_lv < 0.1 && rc_lv > -0.1)
        {
            rc_lv = 0.0;
        }
        if (rc_lh < 0.1 && rc_lh > -0.1)
        {
            rc_lh = 0.0;
        }
        float rc_rv = rc_ptr_->rc_rv();
        float rc_rh = rc_ptr_->rc_rh();
        if (rc_rv < 0.1 && rc_rv > -0.1)
        {
            rc_rv = 0.0;
        }
        if (rc_rh < 0.1 && rc_rh > -0.1)
        {
            rc_rh = 0.0;
        }

        static float kScrewZero = 0;  ///< 记录当前为零点
        static float YawDartIdx1 = 0; ///< 第一发之前记录的自瞄回传yaw值
        static bool is_calibration = false;

        switch (working_mode_)
        {
        case WorkingMode::kWorkingModeManual:
            cmd_.screw_cmd.height += rc_lv * kRc2Height;

            if (dart_comm_ptr_->getTargetYaw() && is_calibration)
            {
                cmd_.screw_cmd.height = dart_comm_ptr_->getTargetYaw() / kMove2YawRhs * kRandomCompensation + kScrewZero;
                is_calibration = false;
            }

            if (!dart_comm_ptr_->isOffline() && !is_shoot_)
            {
                // 开启自瞄
                cmd_.screw_cmd.yaw = dart_comm_ptr_->getTargetYaw();
            }

            break;

        case WorkingMode::kWorkingModeCompPreparation:
            cmd_.screw_cmd.yaw = kCtrlPeriod * rc_lh;
            cmd_.screw_cmd.height += rc_lv * kRc2Height;
            break;

        case WorkingMode::kWorkingModeControlPose:
            if (!dart_comm_ptr_->isOffline() && !is_shoot_)
            {
                // 开启自瞄
                cmd_.screw_cmd.yaw = dart_comm_ptr_->getTargetYaw();
            }
            break;

        case WorkingMode::kWorkingModeComp:

            if (last_working_mode_ != kWorkingModeComp)
            {
                kScrewZero = cmd_.screw_cmd.height; ///< 记录当前为零点
                is_calibration = true;
            }
            if (dart_idx_ == DartIdx::kDartIdxDart1 && dart_comm_ptr_->getTargetYaw() && is_calibration)
            {
                cmd_.screw_cmd.height = dart_comm_ptr_->getTargetYaw() / kMove2YawRhs * kRandomCompensation + kScrewZero;
                YawDartIdx1 = dart_comm_ptr_->getTargetYaw();
                is_calibration = false;
            }
            if (dart_idx_ == DartIdx::kDartIdxDart3 && dart_comm_ptr_->getTargetYaw() && is_calibration)
            {
                float yaw_diff = dart_comm_ptr_->getTargetYaw() - YawDartIdx1;
                cmd_.screw_cmd.height = yaw_diff / kMove2YawLhs * kRandomCompensation + kScrewZero;
                is_calibration = false;
            }
            if (!dart_comm_ptr_->isOffline() && !is_shoot_)
            {
                // 开启自瞄
                cmd_.screw_cmd.yaw = dart_comm_ptr_->getTargetYaw();
            }
            break;

        default:
            break;
        }

        // 皮筋疲劳补偿
        if (dart_idx_ == kDartIdxDart1 && (last_dart_idx_ == kDartIdxDart2 || last_dart_idx_ == kDartIdxDart4))
        {
            cmd_.screw_cmd.height -= kScerwHeightCompensation;
        }
        else if (dart_idx_ == kDartIdxDart3 && (last_dart_idx_ == kDartIdxDart2 || last_dart_idx_ == kDartIdxDart4))
        {
            cmd_.screw_cmd.height -= kScerwHeightCompensation;
        }
        else if (last_dart_idx_ == kDartIdxDart1 && dart_idx_ == kDartIdxDart2)
        {
            cmd_.screw_cmd.height += kScerwHeightCompensation;
        }
        else if (last_dart_idx_ == kDartIdxDart3 && dart_idx_ == kDartIdxDart4)
        {
            cmd_.screw_cmd.height += kScerwHeightCompensation;
        }
    }
    void MainFsm::genBeltCmd()
    {
        static const float kPullDownLength = -600.0f;
        static const float kPullUpLength = -5.0f;

        switch (working_step_)
        {
        case kWorkingStepPulldown:
            cmd_.belt_cmd.length = kPullDownLength;
            break;

        case kWorkingStepPullup:
            cmd_.belt_cmd.length = kPullUpLength;
            break;

        default:
            cmd_.belt_cmd.length = kPullUpLength;
            break;
        }
    }

    void MainFsm::genShootCmd()
    {

        switch (working_step_)
        {
        case kWorkingStepShoot:
            cmd_.shoot_cmd.is_shoot = true;
            break;

        default:
            cmd_.shoot_cmd.is_shoot = false;
            break;
        }
    }
    void MainFsm::genArmCmd()
    {
        static uint8_t *move_buff = nullptr, *last_move_buff = nullptr;

        if (dart_idx_ < kDartIdxDartNum && grab_step_ < 6)
        {
            move_buff = (uint8_t *)GetMoveBuff(dart_idx_, grab_step_);
        }
        if (last_move_buff != move_buff)
        {
            HAL_UART_Transmit(arm_huart, (uint8_t *)GetMoveBuff(dart_idx_, grab_step_), strlen(GetMoveBuff(dart_idx_, grab_step_)), 50);
            last_move_buff = move_buff;
        }


        switch (working_mode_)
        {
        case WorkingMode::kWorkingModeComp:

            break;
        case WorkingMode::kWorkingModeArmTest:
            // TODO: add arm test mode
            break;

        default:
            break;
        }
    }

#pragma endregion

#pragma region run functions
    void MainFsm::run()
    {
        if (work_state_ == WorkState::kWorkStateDead)
        {
            runOnDead();
        }
        else if (work_state_ == WorkState::kWorkStateResurrection)
        {
            runOnResurrection();
        }
        else if (work_state_ == WorkState::kWorkStateWorking)
        {
            runOnWorking();
        }
        else
        {
            runOnDead();
        }
    }

    void MainFsm::runOnDead()
    {
        // 电机上电自动进入复活状态
        HW_ASSERT(belt_fsm_ptr_ != nullptr, "Belt FSM pointer is null", belt_fsm_ptr_);
        belt_fsm_ptr_->reset();
        belt_fsm_ptr_->update();

        HW_ASSERT(screw_fsm_ptr_ != nullptr, "Screw FSM pointer is null", screw_fsm_ptr_);
        screw_fsm_ptr_->reset();
        screw_fsm_ptr_->update();

        HW_ASSERT(shoot_fsm_ptr_ != nullptr, "Shoot FSM pointer is null", shoot_fsm_ptr_);
        shoot_fsm_ptr_->reset();
        shoot_fsm_ptr_->update();
    }
    void MainFsm::runOnResurrection()
    {
        // 电机上电自动进入复活状态
        HW_ASSERT(belt_fsm_ptr_ != nullptr, "Belt FSM pointer is null", belt_fsm_ptr_);
        belt_fsm_ptr_->reset();
        belt_fsm_ptr_->update();

        HW_ASSERT(screw_fsm_ptr_ != nullptr, "Screw FSM pointer is null", screw_fsm_ptr_);
        screw_fsm_ptr_->reset();
        screw_fsm_ptr_->update();

        HW_ASSERT(shoot_fsm_ptr_ != nullptr, "Shoot FSM pointer is null", shoot_fsm_ptr_);
        shoot_fsm_ptr_->reset();
        shoot_fsm_ptr_->update();
    }

    void MainFsm::runOnWorking()
    {
        HW_ASSERT(buzzer_ptr_ != nullptr, "Buzzer pointer is null", buzzer_ptr_);
        if (buzzer_ptr_->is_playing())
        {
            buzzer_ptr_->play();
        }

        HW_ASSERT(belt_fsm_ptr_ != nullptr, "Belt FSM pointer is null", belt_fsm_ptr_);
        belt_fsm_ptr_->update();
        belt_fsm_ptr_->genCmd(cmd_.belt_cmd);
        belt_fsm_ptr_->run();

        HW_ASSERT(screw_fsm_ptr_ != nullptr, "Screw FSM pointer is null", screw_fsm_ptr_);
        screw_fsm_ptr_->update();
        screw_fsm_ptr_->genCmd(cmd_.screw_cmd);
        screw_fsm_ptr_->run();

        HW_ASSERT(shoot_fsm_ptr_ != nullptr, "Shoot FSM pointer is null", shoot_fsm_ptr_);
        shoot_fsm_ptr_->update();
        shoot_fsm_ptr_->genCmd(cmd_.shoot_cmd);
        shoot_fsm_ptr_->run();

        if (is_laser_on_)
        {
            HAL_GPIO_WritePin(laser_gpiox_, laser_gpio_pin_, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(laser_gpiox_, laser_gpio_pin_, GPIO_PIN_RESET);
        }
    }

#pragma endregion

#pragma region reset functions
    void MainFsm::reset()
    {
    }
#pragma endregion

#pragma region register functions

    void MainFsm::registerDartComm(DartComm *dart_comm_ptr)
    {
        HW_ASSERT(dart_comm_ptr != nullptr, "DartComm pointer is nullptr");
        dart_comm_ptr_ = dart_comm_ptr;
    }
    void MainFsm::registerRfr(Rfr *rfr_ptr)
    {
        HW_ASSERT(rfr_ptr != nullptr, "Rfr pointer is nullptr");
        rfr_ptr_ = rfr_ptr;
    }
    void MainFsm::registerBuzzer(Buzzer *buzzer_ptr)
    {
        HW_ASSERT(buzzer_ptr != nullptr, "Buzzer pointer is nullptr");
        buzzer_ptr_ = buzzer_ptr;
    }
    void MainFsm::registerRc(DT7 *rc_ptr)
    {
        HW_ASSERT(rc_ptr != nullptr, "RC pointer is nullptr");
        rc_ptr_ = rc_ptr;
    }
    void MainFsm::registerBeltFsm(BeltFsm *belt_fsm_ptr)
    {
        HW_ASSERT(belt_fsm_ptr != nullptr, "Belt FSM pointer is nullptr");
        belt_fsm_ptr_ = belt_fsm_ptr;
    }

    void MainFsm::registerScrewFsm(ScrewFsm *screw_fsm_ptr)
    {
        HW_ASSERT(screw_fsm_ptr != nullptr, "Screw FSM pointer is nullptr");
        screw_fsm_ptr_ = screw_fsm_ptr;
    }

    void MainFsm::registerShootFsm(ShootFsm *shoot_fsm_ptr)
    {
        HW_ASSERT(shoot_fsm_ptr != nullptr, "Shoot FSM pointer is nullptr");
        shoot_fsm_ptr_ = shoot_fsm_ptr;
    }
    void MainFsm::registerTeamDartStatusPkg(hw_rfr::TeamDartStatusPackage *team_dart_status_pkg)
    {
        HW_ASSERT(team_dart_status_pkg != nullptr, "TeamDartStatusPackage pointer is nullptr");
        team_dart_status_pkg_ = team_dart_status_pkg;
    }
    void MainFsm::registerRobotDartClientCmdPkg(hw_rfr::RobotDartClientCmdPackage *robot_dart_client_cmd_pkg)
    {
        HW_ASSERT(robot_dart_client_cmd_pkg != nullptr, "RobotDartClientCmdPackage pointer is nullptr");
        robot_dart_client_cmd_pkg_ = robot_dart_client_cmd_pkg;
    }
    void MainFsm::registerCompStatusPkg(hw_rfr::CompStatusPackage *comp_status_pkg)
    {
        HW_ASSERT(comp_status_pkg != nullptr, "CompStatusPackage pointer is nullptr");
        comp_status_pkg_ = comp_status_pkg;
    }
    void MainFsm::registerLaser(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
    {
        HW_ASSERT(GPIOx != nullptr, "GPIOx pointer is nullptr");
        laser_gpiox_ = GPIOx;
        laser_gpio_pin_ = GPIO_Pin;
    }
    void MainFsm::registerLaserComm(LaserComm *laser_comm_ptr)
    {
        HW_ASSERT(laser_comm_ptr != nullptr, "laser comm pointer is nullptr");
        laser_comm_ptr_ = laser_comm_ptr;
    }
    void MainFsm::registerArmUart(UART_HandleTypeDef *huart)
    {
        HW_ASSERT(huart != nullptr, "UART_HandleTypeDef pointer is nullptr");
        arm_huart = huart;
    }

#pragma endregion

} // namespace dart