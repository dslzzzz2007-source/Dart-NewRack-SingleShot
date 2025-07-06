/**
 *******************************************************************************
 * @file      : gimbal_fsm.hpp
 * @brief     :
 * @history   :
 *  Version     Date            Author          Note
 *  V0.9.0      yyyy-mm-dd      <author>        1. <note>
 *******************************************************************************
 * @attention :
 *******************************************************************************
 *  Copyright (c) 2024 Hello World Team, Zhejiang University.
 *  All Rights Reserved.
 *******************************************************************************
 */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DART_COMPONENTS_FEED_FSM_HPP_
#define DART_COMPONENTS_FEED_FSM_HPP_

/* Includes ------------------------------------------------------------------*/
#include "allocator.hpp"
#include "fsm.hpp"
#include "motor.hpp"
#include "pid.hpp"
#include "servo.hpp"
#include "td.hpp"
#include "tim.h"

namespace hw_comm = hello_world::comm;

namespace dart
{
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
union FeedCmd {
    // TODO:
    struct {
        bool is_feed_u;
        bool is_feed_m;
        bool is_feed_d;
        float length;
    };
    
    FeedCmd& operator=(const FeedCmd& other)
    {
        if (this != &other) {  // 防止自赋值
            is_feed_u = other.is_feed_u;
            is_feed_m = other.is_feed_m;
            is_feed_d = other.is_feed_d;
            length = other.length;
        }
        return *this;
    }

    FeedCmd operator+(const FeedCmd& other) const
    {
        return {
            is_feed_u || other.is_feed_u,
            is_feed_m || other.is_feed_m,
            is_feed_d || other.is_feed_d,
            length + other.length};
    }

    FeedCmd operator-(const FeedCmd& other) const
    {
        return {
            is_feed_u && !other.is_feed_u,
            is_feed_m && !other.is_feed_m,
            is_feed_d && !other.is_feed_d,
            length - other.length};
    }

    FeedCmd operator*(float scalar) const
    {
        return {is_feed_u,
            is_feed_m,
            is_feed_d,
            length * scalar};
    }

    FeedCmd& operator+=(const FeedCmd& other)
    {
        is_feed_u = is_feed_u || other.is_feed_u;
        is_feed_m = is_feed_m || other.is_feed_m;
        is_feed_d = is_feed_d || other.is_feed_d;
        length += other.length;
        return *this;
    }

    FeedCmd& operator-=(const FeedCmd& other)
    {
        is_feed_u = is_feed_u && !other.is_feed_u;
        is_feed_m = is_feed_m && !other.is_feed_m;
        is_feed_d = is_feed_d && !other.is_feed_d;
        length -= other.length;
        return *this;
    }

    bool operator==(const FeedCmd& other) const
    {
        return is_feed_u == other.is_feed_u &&
               is_feed_m == other.is_feed_m &&
               is_feed_d == other.is_feed_d &&
               length == other.length;
    }
};

class FeedFsm : public dart::Fsm
{
   public:
    typedef hello_world::servo::Servo Servo;
    typedef hello_world::motor::Motor Motor;
    typedef hello_world::pid::BasicPid BasicPid;
    typedef hello_world::pid::MultiNodesPid MultiNodesPid;
    typedef FeedCmd Cmd;

    enum FeedWorkingMode : uint8_t {
        kFeedWorkingModeStandby,  // 待机状态
        kFeedWorkingModeWorking,  // 工作状态
        kFeedWorkingModeReset,    // 复位状态
        kFeedWorkingModeOffline,  // 离线状态
        kFeedWorkingModeStuck,    // 堵转状态
        kFeedWorkingModeNum,      // 状态数量
    };

    enum MotorIdx : uint8_t {
        kMotorIdxFeedLeft = 0,
        kMotorIdxFeedRight,
        kMotorIdxNum,
    };

    enum ServoIdx : uint8_t {
        kServoIdxFeedLH = 0,
        kServoIdxFeedLM,
        kServoIdxFeedRH,
        kServoIdxFeedRM,
        kServoIdxNum,
    };

    enum ErrorCode {
        kErrCodeNoErr = 0,         ///< 无错误
        kErrCodeOffline = 1 << 0,  ///< 离线
    };

    explicit FeedFsm() = default;
    ~FeedFsm() = default;
    static FeedFsm* getInstance()
    {
        static FeedFsm feed_fsm_ins;
        return &feed_fsm_ins;
    }

    //* 注册函数 *//
    void registerServo(ServoIdx idx, Servo* servo_ptr);
    void registerMotor(MotorIdx idx, Motor* motor_ptr);
    void registerMotorPid(MotorIdx idx, MultiNodesPid* pid_ptr);
    void registerResetPid(MotorIdx idx, MultiNodesPid* reset_pid_ptr);

    //* 运行函数，按顺序定时调用 *//

    void update(void);

    void genCmd(Cmd cmd);

    void run(void);

    //* 状态设置 *//
    void reset(void);
    void setStandbyFlag(bool flag);
    void clearResetFlag(void);
    bool isAtPos(Cmd& cmd);

   private:
    //* update函数 *//
    void updateData();
    void updateWorkState();
    void updateWorkingMode();
    void updateIsAtPos(void);

    //* 控制函数 *//
    void ctrl(void);

    //* 检测函数 *//
    void initFinishCheck(void);
    void offlineCheck(void);
    void resetCheck(void);
    void stuckCheck(void);

    //* 电机模块 *//
    Servo* servos_[kServoIdxNum] = {nullptr};
    uint16_t servo_time_ = 0;
    
    MultiNodesPid* motor_pids_[kMotorIdxNum] = {nullptr};
    MultiNodesPid::Datas pid_data_[2];
    MultiNodesPid* reset_pid_[kMotorIdxNum] = {nullptr};  ///< 同步带复位 PID 控制器
    Motor* motors_[kMotorIdxNum] = {nullptr};

    //* 同步带参数 *//
    float kLength2Angle_ = 1.0 / 16.8f;  //
    const float kLengthMax_ = -0.1f;     ///< 最高抬升高度
    const float kLengthMin_ = -850.0f;   ///< 最低抬升高度
    float length_ = 0.0f;                ///< 当前抬升高度

    //* 离线检测相关 *//
    bool is_motor_offline_ = true;

//* 复位相关 *//
    /* 复位最大处理时间，超过该时间则认为已经复位，单位 ms */
    uint16_t kResetMaxHandleTickThres_ = 5000;
    uint16_t kResetStuckTickThres_ = 30;  ///< 复位堵转时间阈值，单位 ms
    float kResetSpd_ = 8.0f;              ///< 复位速度，单位 rad/s
    /* 复位堵转速度百分比阈值，实际转速/期望转速小于该值并持续一段时间认为复位完成 */
    float kResetStuckSpdPctThres_ = 0.1;
    uint16_t reset_handle_tick_[kMotorIdxNum] = {0};  ///< 复位处理时间，单位 ms
    uint16_t reset_stuck_tick_[kMotorIdxNum] = {0};   ///< 复位堵转时间，单位 ms

    //* 堵转相关 */
    /* 堵转电流阈值 */
    float kStuckCurrThres_[kMotorIdxNum] = {20.0, 20.0};
    float kStuckTickThres_ = 50;  ///< 堵转检测阈值
    uint16_t stuck_tick_[kMotorIdxNum] = {0};

    //* 状态 *//
    Cmd cmd_, last_cmd_;
    bool is_init_finished_ = false;   ///< 初始化完成
    bool is_reset_finished_ = false;  ///< 复位完成
    bool is_motor_reset_finished_[kMotorIdxNum] = {false, false};
    bool is_stuck_ = false;    ///< 是否堵转
    bool is_standby_ = false;  ///< 是否待机
    bool is_at_pos_ = false;   ///< 是否到位
    FeedWorkingMode working_mode_ = kFeedWorkingModeStandby;
    FeedWorkingMode last_working_mode_ = kFeedWorkingModeStandby;
    ErrorCode error_code_ = ErrorCode(kErrCodeNoErr | kErrCodeOffline);
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart

#endif /* dart_CHASSIS_dart_COMPONENTS_GIMBAL_FSM_HPP_ */
