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
        kShootWorkingModeReset,    // 复位状态
        kShootWorkingModeStuck,    // 堵转状态
        kShootWorkingModeOffline,  // 离线状态
        kShootWorkingModeNum,      // 状态数量
    };

    enum MotorIdx : uint8_t {
        kMotorIdxYaw = 0,
        kMotorIdxUplift,  ///< 自带抬升
        kMotorIdxNum,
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
        static ShootFsm gimbal_fsm_ins;
        return &gimbal_fsm_ins;
    }

    //* 注册函数 *//
    void registerServo(ServoIdx idx, Servo* servo_ptr);
    void registerMotor(MotorIdx idx, Motor* motor_ptr);
    void registerMotorPid(MotorIdx idx, MultiNodesPid* pid_ptr);
    void registerRepositionPid(MultiNodesPid* reposition_pid_ptr);

    //* 检查是否能编码 *//
    void encodeCheck(void);
    //* 达妙计算Td *//
    void calcTd(void);
    //* 运行函数，按顺序定时调用 *//

    void update(void);

    void genCmd(Cmd cmd);

    void run(void);

    //* 状态设置 *//
    void reset(void);
    bool isAtHeight(void);
    void clearResetFlag(void);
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

    void offlineCheck(void);

    void resetCheck(void);

    void stuckCheck(void);

    //* 电机模块 *//
    MultiNodesPid* motor_pids_[kMotorIdxNum] = {nullptr};
    MultiNodesPid::Datas pid_data_[2];
    MultiNodesPid* reset_pid_[1] = {nullptr};  ///< 抬升复位 PID 控制器
    Motor* motors_[kMotorIdxNum] = {nullptr};
    Servo* servos_[kServoIdxNum] = {nullptr};

    // TODO: 设置kHeight2Angle_的值
    float kHeight2Angle_ = 1.0 / 16.5f;  //
    const float kHeightMax_ = 240.0f;    ///< 最高抬升高度
    const float kHeightMin_ = 0.1f;      ///< 最低抬升高度
    float height_ = 0.0f;                ///< 当前抬升高度

    //* 离线检测相关 *//
    bool is_motor_offline_ = true;

    //* 复位相关 *//
    /* 抬升复位最大处理时间，超过该时间则认为已经复位，单位 ms */
    uint16_t kResetMaxHandleTickThres_ = 5000;
    uint16_t kResetStuckTickThres_ = 30;  ///< 抬升复位堵转时间阈值，单位 2ms
    float kResetSpd_ = -5.0f;             ///< 抬升复位速度，单位 rad/s
    /* 抬升复位堵转速度百分比阈值，实际转速/期望转速小于该值并持续一段时间认为复位完成 */
    float kResetStuckSpdPctThres_ = 0.1;
    uint16_t reset_handle_tick_ = 0;  ///< 抬升复位处理时间，单位 ms
    uint16_t reset_stuck_tick_ = 0;   ///< 抬升复位堵转时间，单位 ms
    uint16_t servo_time_ = 0;

    //* 堵转相关 */
    /* 堵转电流阈值 */

    // TODO: 修改参数
    float kStuckCurrThres_[kMotorIdxNum] = {15.0, 15.0};
    float kStuckTickThres_ = 10;  ///< 堵转检测阈值
    uint16_t stuck_tick_[kMotorIdxNum] = {0};

    //* 状态 *//
    Cmd cmd_, last_cmd_;
    bool is_init_finished_ = false;   ///< 初始化完成
    bool is_reset_finished_ = false;  ///< 复位完成
    bool is_stuck_ = false;           ///< 是否堵转
    bool is_standby_ = true;          ///< 是否待机
    ShootWorkingMode working_mode_ = kShootWorkingModeStandby;
    ShootWorkingMode last_working_mode_ = kShootWorkingModeStandby;
    ErrorCode error_code_ = ErrorCode(kErrCodeNoErr | kErrCodeOffline);
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart

#endif /* dart_CHASSIS_dart_COMPONENTS_GIMBAL_FSM_HPP_ */
