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
        float yaw;
        float pitch;
        float height;
    };
    float data[3];

    ShootCmd& operator=(const ShootCmd& other)
    {
        if (this != &other) {  // 防止自赋值
            yaw = other.yaw;
            pitch = other.pitch;
            height = other.height;
        }
        return *this;
    }

    ShootCmd operator+(const ShootCmd& other) const
    {
        return {yaw + other.yaw, pitch + other.pitch, height + other.height};
    }

    ShootCmd operator-(const ShootCmd& other) const
    {
        return {yaw - other.yaw, pitch - other.pitch, height - other.height};
    }

    ShootCmd operator*(float scalar) const
    {
        return {yaw * scalar, pitch * scalar, height * scalar};
    }

    ShootCmd operator+=(const ShootCmd& other)
    {
        yaw += other.yaw;
        pitch += other.pitch;
        height += other.height;
        return *this;
    }

    ShootCmd operator-=(const ShootCmd& other)
    {
        yaw -= other.yaw;
        pitch -= other.pitch;
        height -= other.height;
        return *this;
    }

    ShootCmd operator*=(float scalar)
    {
        yaw *= scalar;
        pitch *= scalar;
        height *= scalar;
        return *this;
    }

    friend bool operator==(const ShootCmd& lhs, const ShootCmd& rhs)
    {
        return lhs.yaw == rhs.yaw && lhs.pitch == rhs.pitch && lhs.height == rhs.height;
    }
};

inline ShootCmd operator*(float scalar, const ShootCmd& cmd)
{
    return cmd * scalar;
}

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
    void setServoAngle(float angle);

    //* 检测函数 *//
    void initFinishCheck(void);

    //* 电机模块 *//
    Servo* servos_[kServoIdxNum] = {nullptr};

    // TODO: 设置kHeight2Angle_的值
    float kHeight2Angle_ = 1.0 / 16.5f;  //
    const float kHeightMax_ = 240.0f;    ///< 最高抬升高度
    const float kHeightMin_ = 0.1f;      ///< 最低抬升高度
    float height_ = 0.0f;                ///< 当前抬升高度
    uint16_t servo_time_ = 0;

    //* 离线检测相关 *//
    bool is_motor_offline_ = true;

    //* 堵转相关 */
    /* 堵转电流阈值 */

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
