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
#ifndef DART_COMPONENTS_SHOOT_FSM_HPP_
#define DART_COMPONENTS_SHOOT_FSM_HPP_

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
union ShootCmd {
    // TODO:
    struct {
        bool is_shoot;
    };
    bool data[1];

    ShootCmd& operator=(const ShootCmd& other)
    {
        if (this != &other) {  // 防止自赋值
            is_shoot = other.is_shoot;
        }
        return *this;
    }

    ShootCmd operator+(const ShootCmd& other) const
    {
        return {is_shoot || other.is_shoot};
    }

    ShootCmd operator-(const ShootCmd& other) const
    {
        return {is_shoot && !other.is_shoot};
    }

    ShootCmd operator*(float scalar) const
    {
        return {is_shoot};
    }

    ShootCmd& operator+=(const ShootCmd& other)
    {
        is_shoot = is_shoot || other.is_shoot;
        return *this;
    }

    ShootCmd& operator-=(const ShootCmd& other)
    {
        is_shoot = is_shoot && !other.is_shoot;
        return *this;
    }

    bool operator==(const ShootCmd& other) const
    {
        return is_shoot == other.is_shoot;
    }
};

class ShootFsm : public dart::Fsm
{
   public:
    typedef hello_world::servo::Servo Servo;
    typedef hello_world::motor::Motor Motor;
    typedef hello_world::pid::BasicPid BasicPid;
    typedef hello_world::pid::MultiNodesPid MultiNodesPid;
    typedef ShootCmd Cmd;

    enum ShootWorkingMode : uint8_t {
        kShootWorkingModeStandby,  // 待机状态
        kShootWorkingModeWorking,  // 工作状态
        kShootWorkingModeNum,      // 状态数量
    };

    enum ServoIdx : uint8_t {
        kServoIdxShoot = 0,
        kServoIdxNum,
    };

    enum ErrorCode {
        kErrCodeNoErr = 0,         ///< 无错误
        kErrCodeOffline = 1 << 0,  ///< 离线
    };

    explicit ShootFsm() = default;
    ~ShootFsm() = default;
    static ShootFsm* getInstance()
    {
        static ShootFsm shoot_fsm_ins;
        return &shoot_fsm_ins;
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
    ShootWorkingMode working_mode_ = kShootWorkingModeStandby;
    ShootWorkingMode last_working_mode_ = kShootWorkingModeStandby;
    ErrorCode error_code_ = ErrorCode(kErrCodeNoErr | kErrCodeOffline);
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart

#endif /* dart_CHASSIS_dart_COMPONENTS_GIMBAL_FSM_HPP_ */
