/**
 *******************************************************************************
 * @file      : main_fsm.hpp
 * @brief     : 主要状态机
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DART_COMPONENTS_MAIN_FSM_HPP_
#define DART_COMPONENTS_MAIN_FSM_HPP_

/* Includes ------------------------------------------------------------------*/
#include <cstdint>

#include "rc_adapter.hpp"
#include "belt_fsm.hpp"
#include "buzzer.hpp"
#include "can.h"
#include "dart_comm.hpp"
#include "dist_measure.hpp"
#include "fsm.hpp"
#include "gpio.h"
#include "motor.hpp"
#include "referee.hpp"
#include "rfr_official_pkgs.hpp"
#include "screw_fsm.hpp"
#include "shoot_fsm.hpp"
#include "feed_fsm.hpp"

namespace hw_buzzer = hello_world::buzzer;
namespace hw_dist_measure = hello_world::dist_measure;
namespace hw_motor = hello_world::motor;
namespace hw_rc = hello_world::remote_control;
namespace hw_comm = hello_world::comm;
namespace hw_rfr = hello_world::referee;

namespace dart
{
    /* Exported macro ------------------------------------------------------------*/
    /* Exported constants --------------------------------------------------------*/
    /* Exported types ------------------------------------------------------------*/

    struct MainCmd
    {
        BeltCmd belt_cmd;
        ScrewCmd screw_cmd;
        ShootCmd shoot_cmd;
        FeedCmd feed_cmd;

        MainCmd &operator=(const MainCmd &other)
        {
            if (this != &other)
            { // 防止自赋值
                belt_cmd = other.belt_cmd;
                screw_cmd = other.screw_cmd;
                shoot_cmd = other.shoot_cmd;
                feed_cmd = other.feed_cmd;
            }
            return *this;
        }
        MainCmd operator+(const MainCmd &other) const
        {
            return {belt_cmd + other.belt_cmd, screw_cmd + other.screw_cmd, shoot_cmd + other.shoot_cmd, feed_cmd + other.feed_cmd};
        }
        MainCmd operator-(const MainCmd &other) const
        {
            return {belt_cmd - other.belt_cmd, screw_cmd - other.screw_cmd, shoot_cmd - other.shoot_cmd, feed_cmd - other.feed_cmd};
        }
        MainCmd operator*(float scalar) const
        {
            return {belt_cmd * scalar, screw_cmd * scalar, shoot_cmd * scalar, feed_cmd * scalar};
        }
        MainCmd &operator+=(const MainCmd &other)
        {
            belt_cmd += other.belt_cmd;
            screw_cmd += other.screw_cmd;
            shoot_cmd += other.shoot_cmd;
            feed_cmd += other.feed_cmd;
            return *this;
        }
        MainCmd &operator-=(const MainCmd &other)
        {
            belt_cmd -= other.belt_cmd;
            screw_cmd -= other.screw_cmd;
            shoot_cmd -= other.shoot_cmd;
            feed_cmd -= other.feed_cmd;
            return *this;
        }
        MainCmd &operator*=(float scalar)
        {
            belt_cmd *= scalar;
            screw_cmd *= scalar;
            return *this;
        }
        bool operator==(const MainCmd &other) const
        {
            return belt_cmd == other.belt_cmd && screw_cmd == other.screw_cmd && shoot_cmd == other.shoot_cmd && feed_cmd == other.feed_cmd;
        }
        bool operator!=(const MainCmd &other) const
        {
            return belt_cmd != other.belt_cmd || screw_cmd != other.screw_cmd || shoot_cmd != other.shoot_cmd || feed_cmd == other.feed_cmd;
        }
    };
    class MainFsm : public dart::Fsm
    {
    public:
        typedef dart::DartComm DartComm;
        typedef hw_dist_measure::STP23 LaserComm;
        typedef dart::MainCmd Cmd;
        typedef dart::BeltFsm BeltFsm;
        typedef dart::ScrewFsm ScrewFsm;
        typedef dart::ShootFsm ShootFsm;
        typedef dart::FeedFsm FeedFsm;
        typedef hw_rfr::Referee Rfr;
        typedef hw_buzzer::Buzzer Buzzer;
        typedef hw_motor::Motor Motor;
        typedef RcAdapter DT7;

        enum WorkingMode : uint8_t
        {
            kWorkingModeStandby,         ///< 待机模式
            kWorkingModeManual,          ///< 手动模式
            kWorkingModeComp,            ///< 比赛模式
            kWorkingModeCompPreparation, ///< 比赛准备模式
            kWorkingModeControlPose,     ///< 自瞄测试
            kWorkingModeFeedTest,        ///< 供弹测试
            kWorkingModeOneShoot,        ///< 单发射击
        };

        enum DartIdx : uint8_t
        {
            kDartIdxDart1,
            kDartIdxDart2,
            kDartIdxDart3,
            kDartIdxDart4,
            kDartIdxDartNum,
        };

        enum FeedIdx : uint8_t
        {
            kFeedIdxH = 0,
            kFeedIdxM,
        };

        enum DartId : uint8_t
        {
            kDartIdRed = 0,
            kDartIdBlue = 1,
        };
        enum WorkingStep : uint8_t
        {
            kWorkingStepManual = 0, ///< 手动调整状态，自循环
            kWorkingStepFeedTest,   ///< 供弹测试状态，自循环

            kWorkingStepReady,    ///< 准备状态
            kWorkingStepDelay,    ///< 延时等待状态
            kWorkingStepPulldown, ///< 拉下状态
            kWorkingStepPullup,   ///< 拉起状态
            kWorkingStepShoot,    ///< 射击状态
            kWorkingStepFeedup,   ///< 供弹复位状态
            kWorkingStepFinish,   ///< 完成状态
        };

        virtual std::string getWorkingModeStr() const
        {
            if (working_mode_ == WorkingMode::kWorkingModeStandby)
                return "Standing By";
            return "ErrWM";
        };
        explicit MainFsm() = default;
        ~MainFsm() = default;
        static MainFsm *getInstance()
        {
            static MainFsm main_fsm_ins;
            return &main_fsm_ins;
        }

        //* 状态机主要接口函数 *//
        void update();
        void genCmd();
        void run();
        void reset();

        //* 注册组件指针 *//
        void registerDartComm(DartComm *dart_comm_ptr);
        void registerRc(DT7 *rc_ptr);
        void registerRfr(Rfr *rfr_ptr);
        void registerBuzzer(Buzzer *buzzer_ptr);
        void registerBeltFsm(BeltFsm *belt_fsm_ptr);
        void registerScrewFsm(ScrewFsm *screw_fsm_ptr);
        void registerShootFsm(ShootFsm *shoot_fsm_ptr);
        void registerFeedFsm(FeedFsm *feed_fsm_ptr);
        void registerTeamDartStatusPkg(hw_rfr::TeamDartStatusPackage *team_dart_status_pkg);
        void registerRobotDartClientCmdPkg(hw_rfr::RobotDartClientCmdPackage *robot_dart_client_cmd_pkg);
        void registerCompStatusPkg(hw_rfr::CompStatusPackage *comp_status_pkg);
        void registerPerformancePkg(hw_rfr::RobotPerformancePackage *performance_pkg);
        void registerLaser(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
        void registerLaserComm(LaserComm *laser_comm_ptr);
        void registerArmUart(UART_HandleTypeDef *huart);

    private:
        //*  数据更新和工作状态更新，由 update 函数调用 *//
        void updateData();
        void updateDartData();
        void updateIsShoot();
        void updateDartIdx();
        void updateDartFeedData();
        void updateRfrData();
        void updateWorkState();
        void updateWorkingMode();
        void updateWorkingStep();

        //* 生成指令 *//
        void genScrewCmd();
        void genBeltCmd();
        void genShootCmd();
        void genFeedCmd();
        void genArmCmd();
        void genLaserCmd();
        void setVisionCommData(void);
        void sendVisionData(void);

        //* 手动控制 *//

        //* 状态设置 *//
        bool rcInner();
        bool autoShoot();

        // 各工作状态任务执行函数
        void runOnDead();
        void runOnResurrection();
        void runOnWorking();

        // 发送通讯组件数据函数

        // 在update中更新的数据
        Cmd cmd_, last_cmd_;                                              ///< 主要指令
        bool is_laser_on_ = false;                                        ///< 激光是否开启
        WorkingMode working_mode_ = WorkingMode::kWorkingModeManual;      ///< 工作模式
        WorkingMode last_working_mode_ = WorkingMode::kWorkingModeManual; ///< 上一次工作模式
        WorkingStep working_step_ = kWorkingStepReady;                    ///< 工作步骤
        WorkingStep last_working_step_ = kWorkingStepReady;               ///< 工作步骤
        uint32_t work_tick_ = 0;                                          ///< 记录模块的运行时间，单位为 ms 【reset 无效】
        DartIdx dart_idx_ = kDartIdxDart1;                                ///< 当前需要发射的飞镖id
        DartIdx last_dart_idx_ = kDartIdxDart1;                           ///< 当前需要发射的飞镖i
        FeedIdx feed_idx_ = kFeedIdxH;                                    ///< 当前供弹的飞镖id
        DartId dart_id_ = kDartIdBlue;                                    ///< 飞镖当前是哪方

        // 状态
        bool is_shoot_ = false;       ///< 是否射击
        bool is_start_shoot_ = false; ///< 开始射击
        bool is_next_ = false;        ///< update是否进入下一步
        bool is_all_shoot = false;    ///< 是否全部射击
        uint8_t feed_step_ = 0;       ///< 供弹工作步骤
        bool is_feed_ = false;        ///< 供弹是否完成
        bool is_auto_aim_ = false;    ///< 是否自瞄

        bool is_rc_inner_shoot_ = false;
        uint8_t rc_inner_shoot_cnt_ = 0;

        uint8_t rfr_tx_data_[255] = {0}; ///< 机器人交互数据包发送缓存
        size_t rfr_tx_data_len_ = 0;     ///< 机器人交互数据包发送缓存长度

        // 主要模块指针
        Rfr *rfr_ptr_ = nullptr;
        DT7 *rc_ptr_ = nullptr;
        BeltFsm *belt_fsm_ptr_ = nullptr;
        ScrewFsm *screw_fsm_ptr_ = nullptr;
        ShootFsm *shoot_fsm_ptr_ = nullptr;
        FeedFsm *feed_fsm_ptr_ = nullptr;
        GPIO_TypeDef *laser_gpiox_ = nullptr;
        uint16_t laser_gpio_pin_ = 0;
        UART_HandleTypeDef *arm_huart = nullptr;
        // 无通信功能指针
        Buzzer *buzzer_ptr_ = nullptr;

        // 裁判系统包
        hw_rfr::TeamDartStatusPackage *team_dart_status_pkg_;          ///< 飞镖机器人状态数据包
        hw_rfr::RobotDartClientCmdPackage *robot_dart_client_cmd_pkg_; ///< 飞镖机器人客户端命令数据包
        hw_rfr::RobotPerformancePackage *robot_performance_pkg_;       ///< 机器人性能体系数据包
        hw_rfr::CompStatusPackage *comp_status_pkg_;                   ///< 比赛状态数据包

        // 既发送又接收数据的组件指针
        DartComm *dart_comm_ptr_ = nullptr;
        LaserComm *laser_comm_ptr_ = nullptr;
    };

    /* Exported variables --------------------------------------------------------*/
    /* Exported function prototypes ----------------------------------------------*/

} // namespace dart
#endif /* ENGINEER_CANOPY_ENGINEER_COMPONENTS_MAIN_FSM_HPP_ */  
