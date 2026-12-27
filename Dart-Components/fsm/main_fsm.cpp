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
#include "buzzer_ins.hpp"
#include "compensation_configs.hpp"
#include "iwdg.h"
#include "main_task.hpp"
#include "oled_disp.hpp"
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

    // 新镖架实测行程约 678 mm，下行目标预留约 20 mm，避免闭环顶住机械下限。
    static const float kBeltPullDownLength = -658.0f;
    static const float kBeltPullUpLength = -5.0f;
    static const float kBeltPullPeriod = 1.0f;
    static const float kAutoShootDoorOpenDistanceMm = 300.0f;
    // 单发演示时供弹机构尚未安装；装回后改为 true 即恢复原有等待逻辑。
    static constexpr bool kFeedHardwareInstalled = false;
    static float kBeltPullLength = kBeltPullUpLength;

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
        HAL_IWDG_Refresh(&hiwdg);
        work_tick_ = getCurrentTickMs();
        updateIsShoot();
        updateDartData();
        updateRfrData();
    }
    void MainFsm::updateDartData()
    {
        updateDartIdx();
        updateDartFeedData();
    }

    void MainFsm::updateDartFeedData() 
    {
        switch (working_mode_)
        {
        case kWorkingModeFeedTest:
            switch (rc_ptr_->rc_r_switch())
            {
            case hw_rc::SwitchState::kUp:
                feed_idx_ = kFeedIdxH;
                break;
            case hw_rc::SwitchState::kMid:
                feed_idx_ = kFeedIdxM;
                break;
            default:
                break;
            }
            break;
        default:
            break;
        }
    }

    void MainFsm::updateDartIdx()
    {
        if (comp_status_pkg_->getData().game_progress == static_cast<uint8_t>(hw_rfr::CompStage::kCalcResults)){
            dart_idx_ = kDartIdxDart1;
        }
        last_dart_idx_ = dart_idx_;
        switch (working_mode_)
        {
        case kWorkingModeComp:
            if (last_working_mode_ != kWorkingModeComp)
            {
                dart_idx_ = kDartIdxDart1;
            }

            if (is_shoot_)
            {
                switch (dart_idx_)
                {
                case kDartIdxDart1:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart2;
                        if (is_rc_inner_shoot_)
                        {
                            rc_inner_shoot_cnt_++;
                            if (rc_inner_shoot_cnt_ >= 2)
                            {
                                is_shoot_ = false;
                                is_rc_inner_shoot_ = false;
                            }
                        }
                        if (!DOUBLESHOOT && !QUADSHOOT && !TRIPSHOOT)
                        {
                            is_shoot_ = false;
                        }
                    }
                    break;
                case kDartIdxDart2:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart3;
                        if (is_rc_inner_shoot_)
                        {
                            rc_inner_shoot_cnt_++;
                            if (rc_inner_shoot_cnt_ >= 2)
                            {
                                is_shoot_ = false;
                                is_rc_inner_shoot_ = false;
                            }
                        }
                        if (!QUADSHOOT && !TRIPSHOOT)
                        {
                            is_shoot_ = false;
                        }
                    }
                    break;
                case kDartIdxDart3:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart4;
                        if (is_rc_inner_shoot_)
                        {
                            rc_inner_shoot_cnt_++;
                            if (rc_inner_shoot_cnt_ >= 2)
                            {
                                is_shoot_ = false;
                                is_rc_inner_shoot_ = false;
                            }
                        }
                        if (!DOUBLESHOOT && !QUADSHOOT)
                        {
                            is_shoot_ = false;
                        }
                    }
                    break;
                case kDartIdxDart4:
                    if (working_step_ == kWorkingStepFinish)
                    {
                        dart_idx_ = kDartIdxDart1;
                        is_all_shoot = true;
                        is_shoot_ = false;
                        is_rc_inner_shoot_ = false;
                        rc_inner_shoot_cnt_ = 0;
                    }
                    break;
                case kDartIdxDartNum:
                    is_shoot_ = false;
                    break;
                default:
                    dart_idx_ = kDartIdxDart1;
                    break;
                }
            }
            break;
        case kWorkingModeOneShoot:
            dart_idx_ = kDartIdxDart1;
            break;
        default:
            is_shoot_ = false;
            break;
        }
    }

    /**
     * @brief       更新is_shoot_ and is_auto_aim_
     * @arg         None
     * @retval       None
     * @note        None
     */
    void MainFsm::updateIsShoot()
    {
        static float shoot_cnt = 0;
        static float auto_aim_cnt = 0;
        static bool last_is_auto_aim = false;
        static bool single_shot_armed = true;
        bool trigger_requested = false;

        switch (working_mode_)
        {
        case kWorkingModeComp:
            if (last_working_mode_ != kWorkingModeComp)
            {
                is_all_shoot = false;
                is_shoot_ = false;
            }

            /**
             * @brief       手动内八发射
             * @arg         None
             * @retval       None
             * @note       人手动开始后不会松手，但是自动发射判断是一直为true即，is_shoot变为false后还会被置为true
             */
            if (rcInner() || autoShoot())
            {
                shoot_cnt += kCtrlPeriod;
                // auto_aim_cnt += kCtrlPeriod;
            }
            else
            {
                shoot_cnt = 0;
                // auto_aim_cnt = 0;
            }

            // 仅在自检阶段自瞄
            if (comp_status_pkg_->getData().game_progress == static_cast<uint8_t>(hw_rfr::CompStage::kInit))
            {
                is_auto_aim_ = true;
            }
            else
            {
                is_auto_aim_ = false;
            }

            // 3.1s发射
            if ((shoot_cnt > 1.0f && screw_fsm_ptr_->isAtPos(cmd_.screw_cmd)) || shoot_cnt > 2.1f)
            {
                is_shoot_ = true;
                if (rcInner())
                {
                    is_rc_inner_shoot_ = true;
                    rc_inner_shoot_cnt_ = 0;
                }
            }
            if (is_all_shoot)
            {
                is_shoot_ = false;
            }

            break;

        case kWorkingModeOneShoot:
            if (last_working_mode_ != kWorkingModeOneShoot)
            {
                is_all_shoot = false;
                is_shoot_ = false;
                single_shot_armed = true;
                shoot_cnt = 0;
            }

            /**
             * @brief       手动内八发射
             * @arg         None
             * @retval       None
             * @note       人手动开始后不会松手，但是自动发射判断是一直为true即，is_shoot变为false后还会被置为true
             */
            trigger_requested = rcInner() || autoShoot();
            if (!trigger_requested)
            {
                shoot_cnt = 0;
                if (!is_shoot_)
                {
                    single_shot_armed = true;
                }
            }
            else if (single_shot_armed)
            {
                shoot_cnt += kCtrlPeriod;
            }

            // 每次内八只触发一发，回中后才允许下一发。
            if (single_shot_armed &&
                ((shoot_cnt > 1.0f && screw_fsm_ptr_->isAtPos(cmd_.screw_cmd)) || shoot_cnt > 2.1f))
            {
                is_shoot_ = true;
                single_shot_armed = false;
                shoot_cnt = 0;
            }
            if (is_all_shoot)
            {
                is_shoot_ = false;
            }

            break;
        case kWorkingModeControlPose:
            is_auto_aim_ = true;
            break;
        case kWorkingModeManual:
            is_shoot_ = true;
            is_auto_aim_ = false;
            break;

        default:
            is_auto_aim_ = false;
            is_shoot_ = false;
            break;
        }

        if (is_auto_aim_ && !last_is_auto_aim) {
            PlayAutoAimStartMusic();
        }
        last_is_auto_aim = is_auto_aim_;

        // 开始射击后，关闭自瞄
        // if (is_start_shoot_) {
        //     is_auto_aim_ = false;
        // }
    }
    bool MainFsm::rcInner()
    {
        const float kRcThreshold = 0.8;
        return ((rc_ptr_->rc_lh() > kRcThreshold) && (rc_ptr_->rc_lv() < -kRcThreshold) &&
                (rc_ptr_->rc_rh() < -kRcThreshold) && (rc_ptr_->rc_rv() < -kRcThreshold));
    }

    /**
     * @brief       比赛模式下自动发射判断
     * @arg         None
     * @retval       None
     * @note        None
     */
    bool MainFsm::autoShoot()
    {
        static bool shoot_flag = false;                                ///< 是否auto发射
        static bool is_auto_shoot = false, last_is_auto_shoot = false; ///< 是否满足自动射击条件
        static bool is_first_shoot = false;
        const float kWaitTime = 20.0f;       ///< 比赛开始20s后才能开始发射
        const float kSecondWaitTime = 50.0f; ///< 第一二发镖发射30s后才开始进行检测
        static float shoot_wait;             ///< 比赛开始后的等待时间
        const float kGreenlightDoorOpenDelay = 5.0f;
        static float greenlight_detected_wait = 0.0f;
        static bool is_door_open_3 = false;
        bool is_door_open_2 = ((robot_dart_client_cmd_pkg_->dart_launch_opening_status() == hw_rfr::DartStationStatus::kStatusOpened));
        const bool is_door_open = laser_comm_ptr_->distance() > kAutoShootDoorOpenDistanceMm;
        const bool is_greenlight_detected = dart_comm_ptr_->isGreenlightDetected();
        if (is_greenlight_detected)
        {
            greenlight_detected_wait += kCtrlPeriod;
            if (greenlight_detected_wait >= kGreenlightDoorOpenDelay)
            {
                is_door_open_3 = true;
            }
        }
        else
        {
            greenlight_detected_wait = 0.0f;
            is_door_open_3 = false;
        }
        last_is_auto_shoot = is_auto_shoot;
        is_auto_shoot = ((comp_status_pkg_->getData().game_progress == static_cast<uint8_t>(hw_rfr::CompStage::kOngoing) || COMP_TESTING) &&
                         (is_door_open_2 || is_door_open_3));

        if (is_auto_shoot && !last_is_auto_shoot)
        {
            shoot_flag = true;
        }
        else if (!is_auto_shoot)
        {
            shoot_flag = false;
        }

        // 第一次发射后置位is_first_shoot;且消除shoot_flag
        if (is_shoot_)
        {
            shoot_flag = false;
            is_first_shoot = true;
        }

        if (shoot_wait < kWaitTime)
        {
            shoot_wait += kCtrlPeriod;
            shoot_flag = false;
        }
        if (is_first_shoot)
        {
            shoot_wait += kCtrlPeriod;
            if (shoot_wait < kSecondWaitTime)
            {
                shoot_flag = false;
            }
        }

        return shoot_flag;
    }

    void MainFsm::updateRfrData()
    {
    }

    void MainFsm::setVisionCommData(void)
    {
        HW_ASSERT(dart_comm_ptr_ != nullptr, "DartComm pointer is nullptr", dart_comm_ptr_);
        HW_ASSERT(comp_status_pkg_ != nullptr, "CompStatusPackage pointer is nullptr", comp_status_pkg_);
        HW_ASSERT(robot_dart_client_cmd_pkg_ != nullptr, "RobotDartClientCmdPackage pointer is nullptr", robot_dart_client_cmd_pkg_);
        HW_ASSERT(team_dart_status_pkg_ != nullptr, "TeamDartStatusPackage pointer is nullptr", team_dart_status_pkg_);

        dart_comm_ptr_->setRefereeData(
            static_cast<uint8_t>(comp_status_pkg_->game_progress()),
            static_cast<uint8_t>(robot_dart_client_cmd_pkg_->dart_launch_opening_status()),
            robot_dart_client_cmd_pkg_->latest_launch_cmd_time(),
            static_cast<uint8_t>(team_dart_status_pkg_->dart_remaining_time()),
            static_cast<uint8_t>(team_dart_status_pkg_->last_hit_target()),
            static_cast<uint8_t>(team_dart_status_pkg_->recent_hit_count()),
            static_cast<uint8_t>(team_dart_status_pkg_->selected_hit_target()));
    }

    void MainFsm::sendVisionData(void)
    {
        HW_ASSERT(dart_comm_ptr_ != nullptr, "DartComm pointer is nullptr", dart_comm_ptr_);
        dart_comm_ptr_->setNeedToTransmit();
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
            // 无复活模式，直接进入工作状态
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
                if (comp_status_pkg_->getData().game_progress == static_cast<uint8_t>(hw_rfr::CompStage::kOngoing) || comp_status_pkg_->getData().game_progress == static_cast<uint8_t>(hw_rfr::CompStage::kInit) || comp_status_pkg_->getData().game_progress == static_cast<uint8_t>(hw_rfr::CompStage::kCountdown) || COMP_TESTING)
                {
                    working_mode_ = WorkingMode::kWorkingModeComp;
                }
                else
                {
                    working_mode_ = WorkingMode::kWorkingModeStandby;
                }
                break;
            case hw_rc::SwitchState::kMid:
                working_mode_ = WorkingMode::kWorkingModeCompPreparation;
                break;
            case hw_rc::SwitchState::kDown:
                working_mode_ = WorkingMode::kWorkingModeControlPose;
                break;
            case hw_rc::SwitchState::kErr:
                working_mode_ = WorkingMode::kWorkingModeStandby;
                break;
            }
            break;
        case hw_rc::SwitchState::kMid:
            switch (rc_ptr_->rc_r_switch())
            {
            case hw_rc::SwitchState::kUp:
                working_mode_ = WorkingMode::kWorkingModeFeedTest;
                break;
            case hw_rc::SwitchState::kMid:
                working_mode_ = WorkingMode::kWorkingModeFeedTest;
                break;
            case hw_rc::SwitchState::kDown:
                working_mode_ = WorkingMode::kWorkingModeFeedTest;
                break;
            case hw_rc::SwitchState::kErr:
                working_mode_ = WorkingMode::kWorkingModeStandby;
                break;
            }
            break;
        case hw_rc::SwitchState::kDown:
            switch (rc_ptr_->rc_r_switch())
            {
            case hw_rc::SwitchState::kUp:
                is_shoot_ = true;
                working_mode_ = WorkingMode::kWorkingModeManual;
                break;
            case hw_rc::SwitchState::kMid:
                working_mode_ = WorkingMode::kWorkingModeStandby;
                break;
            case hw_rc::SwitchState::kDown:
                working_mode_ = WorkingMode::kWorkingModeOneShoot;
                break;
            case hw_rc::SwitchState::kErr:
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
        static float shoot_cnt = 0; ///< 记录射击时间
        static float LED_cnt = 0;   ///< 记录LED时间
        static float delay_cnt = 0; ///< 延时时间
        static float delay_thre = 0;

        last_working_step_ = working_step_;

        switch (working_mode_)
        {
        case WorkingMode::kWorkingModeManual:
            working_step_ = kWorkingStepManual;
            break;

        case WorkingMode::kWorkingModeFeedTest:
            working_step_ = kWorkingStepFeedTest;
            break;

        case WorkingMode::kWorkingModeComp:
            if (!is_shoot_)
            {
                working_step_ = kWorkingStepReady;
            }
            if (last_dart_idx_ != dart_idx_)
            {
                working_step_ = kWorkingStepReady;
                shoot_cnt = 0;
            }
            break;

        case WorkingMode::kWorkingModeOneShoot:
            if (!is_shoot_)
            {
                working_step_ = kWorkingStepReady;
            }
            if (working_step_ == kWorkingStepFinish)
            {
                working_step_ = kWorkingStepReady;
                is_shoot_ = false;
                shoot_cnt = 0;
            }
            break;

        case WorkingMode::kWorkingModeStandby:
            working_step_ = kWorkingStepReady;
            break;

        default:
            working_step_ = kWorkingStepReady;
            break;
        }
        // 保证working_step_只更新一次
        if (last_working_step_ != working_step_)
        {
            return;
        }

        switch (working_step_)
        {

        case kWorkingStepManual:
            if (last_working_mode_ != working_mode_)
            {
                working_step_ = kWorkingStepReady; // 只要不从此模式切换出去，step一直为Manual
            }
            break;

        case kWorkingStepFeedTest:
            if (last_working_mode_ != working_mode_)
            {
                working_step_ = kWorkingStepReady; // 只要不从此模式切换出去，step一直为FeedTest
            }
            break;

        case kWorkingStepReady:
            shoot_cnt = 0;
            LED_cnt = 0;
            delay_cnt = 0;
            // is_start_shoot_ = false;
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET);
            if (LEDON)
            {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_SET);
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET);
            }
            if (is_shoot_)
            {
                working_step_ = kWorkingStepDelay;
            }
            break;
        case kWorkingStepDelay:
            switch (dart_idx_)
            {
            case kDartIdxDart3:
                if (TRIPSHOOT)
                {
                    delay_thre = 5.0f;
                }
                else if (QUADSHOOT)
                {
                    delay_thre = 1.5f;
                }
                else
                {
                    delay_thre = 0.0f;
                }
                break;

            default:
                delay_thre = 0.0f;
                break;
            }
            delay_cnt += kCtrlPeriod;
            if (delay_cnt >= delay_thre)
            {
                delay_cnt = 0;
                working_step_ = kWorkingStepPulldown;
            }
            break;
        case kWorkingStepPulldown:
            if (belt_fsm_ptr_->isAtPos(cmd_.belt_cmd))
            {
                working_step_ = kWorkingStepPullup;
            }
            break;
        case kWorkingStepPullup:
        {
            LED_cnt += kCtrlPeriod;
            if (LED_cnt >= 0.9f)
            {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_SET);
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET);
            }

            const bool feed_ready =
                !kFeedHardwareInstalled || feed_fsm_ptr_->isAtPos(cmd_.feed_cmd);
            if (belt_fsm_ptr_->isAtPos(cmd_.belt_cmd) && feed_ready)
            {
                working_step_ = kWorkingStepShoot;
            }
            break;
        }

        case kWorkingStepShoot:
            shoot_cnt += kCtrlPeriod;
            // 等待1.0s后完成射击
            if (shoot_cnt >= 1.0f)
            {
                // is_start_shoot_ = true;
                working_step_ = kWorkingStepFeedup;
            }
            break;
        case kWorkingStepFeedup:
            if (!kFeedHardwareInstalled || feed_fsm_ptr_->isAtPos(cmd_.feed_cmd))
            {
                working_step_ = kWorkingStepFinish;
            }
            break;
        case kWorkingStepFinish:
            break;
        default:
            break;
        }
    }
#pragma endregion
#pragma region gencmd functions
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

        if (working_mode_ == kWorkingModeStandby)
        {
            belt_fsm_ptr_->setStandbyFlag(true);
            screw_fsm_ptr_->setStandbyFlag(true);
            shoot_fsm_ptr_->setStandbyFlag(true);
            feed_fsm_ptr_->setStandbyFlag(true);
            is_shoot_ = false;
        }
        else if (last_working_mode_ == kWorkingModeStandby && working_mode_ != kWorkingModeStandby)
        {
            belt_fsm_ptr_->setStandbyFlag(false);
            screw_fsm_ptr_->setStandbyFlag(false);
            shoot_fsm_ptr_->setStandbyFlag(false);
            feed_fsm_ptr_->setStandbyFlag(false);
        }

        genLaserCmd();
        genScrewCmd();
        genBeltCmd();
        genShootCmd();
        genFeedCmd();
        genArmCmd();
    }

    void MainFsm::genLaserCmd()
    {
        if (is_auto_aim_)
        {
            is_laser_on_ = false;
        }
        else
        {
            is_laser_on_ = true;
        }
        is_laser_on_ = true;
    }

    void MainFsm::genScrewCmd()
    {
        const float kHalfArmor = 0.0028f; ///<  半块装甲板
        const float kScrewMcZero = 0.0f;  ///<  机械标定零点 正右左负
        static float kScrewZero = 0;      ///< 记录当前为零点
        const float kYawSideOffset[2] = {kScrewMcZero, kScrewMcZero};
        ///< 红蓝双方不同yaw的偏差,red--0,blue--1 加正数往右偏 加负数往左偏
        static float yaw_offset[2] = {0};   ///< 记录两次的自瞄回传yaw值
        static bool is_calibration = false; ///< 是否已标定
        static bool is_shoot_first_time = false;
        static bool is_shoot_second_time = false;

        // TODO:测试预紧力效
        static const float kRc2Height = 10.0 * kCtrlPeriod;
        static const float kDeadZone = 0.2f;

        float rc_lv = hello_world::IsInRange(rc_ptr_->rc_lv(), -kDeadZone, kDeadZone) ? 0.0 : rc_ptr_->rc_lv();
        float rc_rh = hello_world::IsInRange(rc_ptr_->rc_rh(), -kDeadZone, kDeadZone) ? 0.0 : rc_ptr_->rc_rh();

        float target_angle = 0;
        cmd_.screw_cmd.yaw = 0.0f;

        // 手动模式下 yaw 随右摇杆水平量连续输出，回中即停止。
        const bool is_manual_yaw_mode =
            working_mode_ == WorkingMode::kWorkingModeCompPreparation ||
            working_mode_ == WorkingMode::kWorkingModeManual ||
            working_mode_ == WorkingMode::kWorkingModeFeedTest;
        const float manual_yaw_cmd =
            is_manual_yaw_mode ? 2 * kCtrlPeriod * rc_rh : 0.0f;

        if (dart_comm_ptr_->isGreenlightDetected())
        {
            target_angle = dart_comm_ptr_->getTargetYaw() + kYawSideOffset[dart_id_];
        }
        switch (working_mode_)
        {
        case WorkingMode::kWorkingModeCompPreparation:
            cmd_.screw_cmd.yaw = manual_yaw_cmd;
            cmd_.screw_cmd.height += rc_lv * kRc2Height;
            break;

        case WorkingMode::kWorkingModeControlPose:
            if (!dart_comm_ptr_->isOffline() && is_auto_aim_)
            {
                // 开启自瞄
                cmd_.screw_cmd.yaw = target_angle;
                // yaw_offset[0] = dart_comm_ptr_->getTargetYaw();
                yaw_offset[0] = target_angle;
            }
            break;

        case WorkingMode::kWorkingModeManual:
            cmd_.screw_cmd.yaw = manual_yaw_cmd;
            cmd_.screw_cmd.height += rc_lv * kRc2Height;
            break;

        case WorkingMode::kWorkingModeFeedTest:
            cmd_.screw_cmd.yaw = manual_yaw_cmd;
            break;

        case WorkingMode::kWorkingModeComp:
            // 首次进入comp模式，进行标定
            if (last_working_mode_ != kWorkingModeComp)
            {
                kScrewZero = cmd_.screw_cmd.height; ///< 记录当前为零点
                is_shoot_first_time = false;
                is_shoot_second_time = false;
                is_calibration = true;
            }
            //
            if (dart_idx_ == DartIdx::kDartIdxDart1 && dart_comm_ptr_->getTargetYaw() && is_calibration && is_shoot_ && !is_shoot_first_time)
            {
                /* 制导镖架不补偿 */
                // yaw_offset[0] = dart_comm_ptr_->getTargetYaw();
                // yaw_offset[0] = target_angle;
                // if (yaw_offset[0] > 0) {
                //     cmd_.screw_cmd.height = yaw_offset[0] / kMove2YawRhs * kRandomCompensation + kScrewZero;
                // } else if (yaw_offset[0] < 0) {
                //     cmd_.screw_cmd.height = yaw_offset[0] / kMove2YawLhs * kRandomCompensation + kScrewZero;
                // }
                is_shoot_first_time = true;
            }

            if (dart_idx_ == DartIdx::kDartIdxDart3 && dart_comm_ptr_->getTargetYaw() && is_calibration && is_shoot_ && !is_shoot_second_time)
            {
                // yaw_offset[1] = dart_comm_ptr_->getTargetYaw() - yaw_offset[0];
                // yaw_offset[1] = target_angle - yaw_offset[0];
                // if (yaw_offset[1] > 0) {
                //     cmd_.screw_cmd.height = yaw_offset[1] / kMove2YawRhs * kRandomCompensation + kScrewZero;
                // } else if (yaw_offset[1] < 0) {
                //     cmd_.screw_cmd.height = yaw_offset[1] / kMove2YawLhs * kRandomCompensation + kScrewZero;
                // }

                is_shoot_second_time = true;
            }
            if (!dart_comm_ptr_->isOffline() && is_auto_aim_)
            {
                // 开启自瞄
                cmd_.screw_cmd.yaw = target_angle;
            }
            else
            {
                // 防止丝杆爆转
                cmd_.screw_cmd.yaw = 0;
            }

            if (USEGRAD)
            {
                // TODO: 梯度测试 1.0
                cmd_.screw_cmd.height += (dart_idx_ - last_dart_idx_) * kGrad;
            }

            if (USECOMPEN)
            {
                // 皮筋疲劳补偿
                if (DOUBLESHOOT)
                {
                    if (dart_idx_ == kDartIdxDart1 && (last_dart_idx_ == kDartIdxDart2 || last_dart_idx_ == kDartIdxDart4))
                    {
                        cmd_.screw_cmd.height -= kScrewHeightCompensation;
                    }
                    else if (dart_idx_ == kDartIdxDart3 && (last_dart_idx_ == kDartIdxDart2 || last_dart_idx_ == kDartIdxDart4))
                    {
                        cmd_.screw_cmd.height -= kScrewHeightCompensation;
                    }
                    else if (last_dart_idx_ == kDartIdxDart1 && dart_idx_ == kDartIdxDart2)
                    {
                        cmd_.screw_cmd.height += kScrewHeightCompensation;
                    }
                    else if (last_dart_idx_ == kDartIdxDart3 && dart_idx_ == kDartIdxDart4)
                    {
                        cmd_.screw_cmd.height += kScrewHeightCompensation;
                    }
                }

                if (TRIPSHOOT)
                {
                    if ((last_dart_idx_ == kDartIdxDart2 || last_dart_idx_ == kDartIdxDart3) && (dart_idx_ == kDartIdxDart1 || dart_idx_ == kDartIdxDart4))
                    {
                        cmd_.screw_cmd.height -= kScrewHeightCompensation;
                    }
                    else if ((last_dart_idx_ == kDartIdxDart1 || last_dart_idx_ == kDartIdxDart4) && (dart_idx_ == kDartIdxDart2 || dart_idx_ == kDartIdxDart3))
                    {
                        cmd_.screw_cmd.height += kScrewHeightCompensation;
                    }
                }

                if (QUADSHOOT)
                {
                    cmd_.screw_cmd.height += (dart_idx_ - last_dart_idx_) * kScrewHeightCompensation;
                }
            }

            if (USENOWINGCOMPEN)
            {
                if (dart_idx_ == kDartIdxDart3 && last_dart_idx_ == kDartIdxDart2)
                {
                    if (USEGRAD)
                    {
                        cmd_.screw_cmd.height -= 2 * kGrad;
                    }
                    cmd_.screw_cmd.height -= kNoWing;
                }
            }
            break;

        default:
            break;
        }
    }

    void MainFsm::genBeltCmd()
    {
        switch (working_step_)
        {
        case kWorkingStepPulldown:
            cmd_.belt_cmd.length = kBeltPullDownLength;
            break;

        case kWorkingStepPullup:
            cmd_.belt_cmd.length = kBeltPullUpLength;
            break;

        case kWorkingStepManual:
            kBeltPullLength += (kBeltPullUpLength - kBeltPullDownLength) * rc_ptr_->rc_rv() / 1000.0f;
            kBeltPullLength = hello_world::Bound(kBeltPullLength, kBeltPullDownLength, kBeltPullUpLength);
            cmd_.belt_cmd.length = kBeltPullLength;
            break;

        default:
            kBeltPullLength = kBeltPullUpLength;
            cmd_.belt_cmd.length = kBeltPullUpLength;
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
        case kWorkingStepManual:
            static bool shoot_rc_ptr_flag, shoot_last_rc_ptr_flag;
            shoot_last_rc_ptr_flag = shoot_rc_ptr_flag;
            shoot_rc_ptr_flag = (rc_ptr_->rc_wheel() - 0.98f > 0) ? false : true;
            if (shoot_rc_ptr_flag != shoot_last_rc_ptr_flag && shoot_rc_ptr_flag == false)
            {
                cmd_.shoot_cmd.is_shoot = !cmd_.shoot_cmd.is_shoot;
            }
            break;
        default:
            cmd_.shoot_cmd.is_shoot = false;
            break;
        }
    }

    void MainFsm::genFeedCmd()
    {
        static const float kFeedPullDownLength = -457.0f;
        static const float kFeedPullUpLength = -10.0f;
        static const float kFeedCatchLength = -50.0f;
        static const float kFeedPullPeriod = 1.0f;
        static float kFeedPullLength = kFeedPullUpLength;

        switch (working_mode_)
        {
        case WorkingMode::kWorkingModeCompPreparation:
            cmd_.feed_cmd.is_feed_u = false;
            cmd_.feed_cmd.is_feed_m = false;
            break;
        default:
            break;
        }

        switch (working_step_)
        {
        /* 手动供弹 */
        case kWorkingStepFeedTest:
            static bool feed_rc_ptr_flag, feed_last_rc_ptr_flag;
            feed_last_rc_ptr_flag = feed_rc_ptr_flag;
            feed_rc_ptr_flag = (rc_ptr_->rc_wheel() - 0.98f > 0) ? false : true;
            if (feed_rc_ptr_flag != feed_last_rc_ptr_flag && feed_rc_ptr_flag == false)
            {
                switch (feed_idx_)
                {
                case kFeedIdxH:
                    cmd_.feed_cmd.is_feed_u = !cmd_.feed_cmd.is_feed_u;
                    break;
                case kFeedIdxM:
                    cmd_.feed_cmd.is_feed_m = !cmd_.feed_cmd.is_feed_m;
                    break;
                default:
                    break;
                }
            }

            kFeedPullLength += (kFeedPullUpLength - kFeedPullDownLength) * rc_ptr_->rc_rv() / 1000.0f;
            kFeedPullLength = hello_world::Bound(kFeedPullLength, kFeedPullDownLength, kFeedPullUpLength);
            cmd_.feed_cmd.length = kFeedPullLength;
            break;

        /* 自动供弹 */
        case kWorkingStepReady:
            if (dart_idx_ < kDartIdxDartNum)
            {
                switch (dart_idx_)
                {
                case kDartIdxDart1:
                    if (!is_all_shoot)
                    {
                        cmd_.feed_cmd.is_feed_u = false;
                        cmd_.feed_cmd.is_feed_m = false;
                    }
                    break;
                default:
                    break;
                };
            }

            kFeedPullLength = kFeedPullUpLength;
            cmd_.feed_cmd.length = kFeedPullUpLength;
            break;

        case kWorkingStepPulldown:
            if (dart_idx_ < kDartIdxDartNum)
            {
                switch (dart_idx_)
                {
                case kDartIdxDart1:
                    break;
                case kDartIdxDart2:
                    break;
                case kDartIdxDart3:
                    kFeedPullLength = kFeedCatchLength;
                    cmd_.feed_cmd.length = kFeedPullLength;
                    cmd_.feed_cmd.is_feed_m = true;
                    break;
                case kDartIdxDart4:
                    kFeedPullLength = kFeedCatchLength;
                    cmd_.feed_cmd.length = kFeedPullLength;
                    cmd_.feed_cmd.is_feed_m = true;
                    break;
                default:
                    break;
                };
            }
            break;

        case kWorkingStepPullup:
            if (dart_idx_ < kDartIdxDartNum && dart_idx_ != kDartIdxDart1)
            {
                kFeedPullLength -= kFeedPullPeriod;
                kFeedPullLength = hello_world::Bound(kFeedPullLength, kFeedPullDownLength, kFeedPullUpLength);
                cmd_.feed_cmd.length = kFeedPullLength;
            }
            if (dart_idx_ < kDartIdxDartNum)
            {
                switch (dart_idx_)
                {
                case kDartIdxDart3:
                    cmd_.feed_cmd.is_feed_m = false;
                    cmd_.feed_cmd.is_feed_u = true;
                    break;

                default:
                    break;
                };
            }
            break;

        case kWorkingStepFinish:
            break;
        case kWorkingStepFeedup:
            if (dart_idx_ < kDartIdxDartNum && dart_idx_ != kDartIdxDart1)
            {
                kFeedPullLength += kFeedPullPeriod;
                kFeedPullLength = hello_world::Bound(kFeedPullLength, kFeedPullDownLength, kFeedPullUpLength);
                cmd_.feed_cmd.length = kFeedPullLength;
            }
            break;
        default:
            break;
        }
    }
    void MainFsm::genArmCmd()
    {
        // static uint8_t *move_buff = nullptr, *last_move_buff = nullptr;

        // if (dart_idx_ < kDartIdxDartNum && grab_step_ < 6) {
        //     move_buff = (uint8_t *)GetMoveBuff(dart_idx_, grab_step_);
        // }
        // if (last_move_buff != move_buff) {
        //     HAL_UART_Transmit(arm_huart, (uint8_t *)GetMoveBuff(dart_idx_, grab_step_), strlen(GetMoveBuff(dart_idx_, grab_step_)), 50);
        //     last_move_buff = move_buff;
        // }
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
        setVisionCommData();
        static uint32_t last_vision_send_tick = 0;
        if (main_task_run_count - last_vision_send_tick >= 5)
        {
            last_vision_send_tick = main_task_run_count;
            sendVisionData();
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

        HW_ASSERT(feed_fsm_ptr_ != nullptr, "Feed FSM pointer is null", feed_fsm_ptr_);
        feed_fsm_ptr_->reset();
        feed_fsm_ptr_->update();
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

        HW_ASSERT(feed_fsm_ptr_ != nullptr, "Feed FSM pointer is null", feed_fsm_ptr_);
        feed_fsm_ptr_->reset();
        feed_fsm_ptr_->update();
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
        shoot_fsm_ptr_->run();
        shoot_fsm_ptr_->genCmd(cmd_.shoot_cmd);

        HW_ASSERT(feed_fsm_ptr_ != nullptr, "Feed FSM pointer is null", feed_fsm_ptr_);
        feed_fsm_ptr_->update();
        feed_fsm_ptr_->genCmd(cmd_.feed_cmd);
        feed_fsm_ptr_->run();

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
    void MainFsm::registerFeedFsm(FeedFsm *feed_fsm_ptr)
    {
        HW_ASSERT(feed_fsm_ptr != nullptr, "Feed FSM pointer is nullptr");
        feed_fsm_ptr_ = feed_fsm_ptr;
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
    void MainFsm::registerPerformancePkg(hw_rfr::RobotPerformancePackage *performance_pkg)
    {
        HW_ASSERT(robot_performance_pkg_ != nullptr, "CompStatusPackage pointer is nullptr");
        robot_performance_pkg_ = performance_pkg;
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
