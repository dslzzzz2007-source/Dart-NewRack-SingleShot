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
    };
    bool data[3];
    FeedCmd& operator=(const FeedCmd& other)
    {
        if (this != &other) {  // 防止自赋值
            is_feed_u = other.is_feed_u;
            is_feed_m = other.is_feed_m;
            is_feed_d = other.is_feed_d;
        }
        return *this;
    }

    FeedCmd operator+(const FeedCmd& other) const
    {
        return {
            is_feed_u || other.is_feed_u,
            is_feed_m || other.is_feed_m,
            is_feed_d || other.is_feed_d};
    }

    FeedCmd operator-(const FeedCmd& other) const
    {
        return {
            is_feed_u && !other.is_feed_u,
            is_feed_m && !other.is_feed_m,
            is_feed_d && !other.is_feed_d};
    }

    FeedCmd operator*(float scalar) const
    {
        return {is_feed_u,
            is_feed_m,
            is_feed_d};
    }

    FeedCmd& operator+=(const FeedCmd& other)
    {
        is_feed_u = is_feed_u || other.is_feed_u;
        is_feed_m = is_feed_m || other.is_feed_m;
        is_feed_d = is_feed_d || other.is_feed_d;
        return *this;
    }

    FeedCmd& operator-=(const FeedCmd& other)
    {
        is_feed_u = is_feed_u && !other.is_feed_u;
        is_feed_m = is_feed_m && !other.is_feed_m;
        is_feed_d = is_feed_d && !other.is_feed_d;
        return *this;
    }

    bool operator==(const FeedCmd& other) const
    {
        return is_feed_u == other.is_feed_u && 
               is_feed_m == other.is_feed_m && 
               is_feed_d == other.is_feed_d;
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
        kFeedWorkingModeNum,      // 状态数量
    };

    enum ServoIdx : uint8_t {
        kServoIdxFeedLH = 0,
        kServoIdxFeedLM,
        kServoIdxFeedLD,
        kServoIdxFeedRH,
        kServoIdxFeedRM,
        kServoIdxFeedRD,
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

    //* 运行函数，按顺序定时调用 *//

    void update(void);

    void genCmd(Cmd cmd);

    void run(void);

    //* 状态设置 *//
    void reset(void);
    void setStandbyFlag(bool flag);

   private:
    //* update函数 *//
    void updateData();
    void updateWorkState();
    void updateWorkingMode();

    //* 控制函数 *//
    void ctrl(void);

    //* 检测函数 *//
    void initFinishCheck(void);

    //* 电机模块 *//
    Servo* servos_[kServoIdxNum] = {nullptr};

    uint16_t servo_time_ = 0;

    //* 离线检测相关 *//
    bool is_motor_offline_ = true;

    //* 堵转相关 */

    // TODO: 修改参数
    float kStuckTickThres_ = 10;  ///< 堵转检测阈值

    //* 状态 *//
    Cmd cmd_, last_cmd_;
    bool is_init_finished_ = false;  ///< 初始化完成
    bool is_standby_ = true;         ///< 是否待机
    FeedWorkingMode working_mode_ = kFeedWorkingModeStandby;
    FeedWorkingMode last_working_mode_ = kFeedWorkingModeStandby;
    ErrorCode error_code_ = ErrorCode(kErrCodeNoErr | kErrCodeOffline);
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart

#endif /* dart_CHASSIS_dart_COMPONENTS_GIMBAL_FSM_HPP_ */
