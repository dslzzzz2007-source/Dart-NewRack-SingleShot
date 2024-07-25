/**
 *******************************************************************************
 * @file      : screw.hpp
 * @brief     : 发射舵机+步进电机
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
#ifndef DART_COMPONENTS_SCREW_FSM_HPP_
#define DART_COMPONENTS_SCREW_FSM_HPP_

/* Includes ------------------------------------------------------------------*/
#include "allocator.hpp"
#include "fsm.hpp"
#include "motor.hpp"
#include "pid.hpp"
#include "tim.h"

namespace hw_comm = hello_world::comm;
namespace dart
{
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
union ScrewCmd {
    struct {
        float height;
        float yaw;
    };
    float data[2];

    ScrewCmd& operator=(const ScrewCmd& other)
    {
        if (this != &other) {  // 防止自赋值
            height = other.height;
        }
        return *this;
    }

    ScrewCmd operator+(const ScrewCmd& other) const
    {
        return {height + other.height};
    }

    ScrewCmd operator-(const ScrewCmd& other) const
    {
        return {height - other.height};
    }

    ScrewCmd operator*(float scalar) const
    {
        return {height * scalar};
    }

    ScrewCmd& operator+=(const ScrewCmd& other)
    {
        height += other.height;
        return *this;
    }

    ScrewCmd& operator-=(const ScrewCmd& other)
    {
        height -= other.height;
        return *this;
    }

    ScrewCmd& operator*=(float scalar)
    {
        height *= scalar;
        return *this;
    }

    // 比较是否相等
    bool operator==(const ScrewCmd& other) const
    {
        if (data[0] != other.data[0]) {
            return false;  // 如果有任何一个不相等，返回 false
        }
        return true;  // 全部相等，返回 true
    }

    // 比较是否不等
    bool operator!=(const ScrewCmd& other) const
    {
        return !(*this == other);  // 直接使用已定义的 == 操作符
    }

    // 定义一个友元函数允许标量先乘
    friend ScrewCmd operator*(float scalar, const ScrewCmd& cmd);
};

inline ScrewCmd operator*(float scalar, const ScrewCmd& cmd)
{
    return cmd * scalar;
}

class SteppingMotor
{
   public:
    SteppingMotor() = default;
    ~SteppingMotor() = default;

    //* 更新函数 *//
    void update();
    //* 注册函数 *//
    void registerMotor(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, TIM_HandleTypeDef* htim, uint16_t tim_channel);

    //* 状态设置 *//
    void setVel(float vel)
    {
        vel_ = vel;
    }
    void setTargetAngle(float angle)
    {
        target_angle_ = angle;
    }

    //* 控制函数 *//
    void ctrl();

   private:
    float vel_ = 0;
    float target_angle_ = 0;
    bool is_at_pos_ = false;
    GPIO_TypeDef* GPIOx_;      ///< 控制串口引脚
    uint16_t GPIO_Pin_;        ///< 控制串口引脚
    TIM_HandleTypeDef* htim_;  ///< 定时器句柄
    uint16_t tim_channel_;     ///< 定时器通道
    uint32_t output_freq_;     ///< 期望输出频率
};

class ScrewFsm : public dart::Fsm
{
   public:
    typedef hello_world::motor::Motor Motor;
    typedef hello_world::pid::BasicPid BasicPid;
    typedef hello_world::pid::MultiNodesPid MultiNodesPid;
    typedef ScrewCmd Cmd;

    enum ScrewWorkingMode : uint8_t {
        kScrewWorkingModeStandby,  // 待机状态
        kScrewWorkingModeWorking,  // 工作状态
        kScrewWorkingModeStuck,    // 堵转状态
        kScrewWorkingModeOffline,  // 错误状态
        kScrewWorkingModeNum,      // 状态数量
    };

    enum MotorIdx : uint8_t {
        kMotorIdxScrew = 0,
        kMotorIdxNum,
    };
    enum SteppingMotorIdx : uint8_t {
        kSteppingMotorIdxYaw = 0,
        kSteppingMotorIdxNum,
    };

    enum ErrorCode {
        kErrCodeNoErr = 0,         ///< 无错误
        kErrCodeOffline = 1 << 0,  ///< 离线
    };

    explicit ScrewFsm() = default;
    ~ScrewFsm() = default;
    static ScrewFsm* getInstance()
    {
        static ScrewFsm screw_fsm_ins;
        return &screw_fsm_ins;
    }

    //* 注册函数 *//
    void registerMotor(MotorIdx idx, Motor* motor_ptr);
    void registerMotorPid(MotorIdx idx, MultiNodesPid* pid_ptr);
    void registerSteppingMotor(SteppingMotorIdx idx, SteppingMotor* motor_ptr);

    //* 运行函数，按顺序定时调用 *//

    void update(void);

    void genCmd(Cmd cmd);

    void run(void);

    //* 状态设置 *//
    void reset(void);
    void setStandbyFlag(bool flag);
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

    void stuckCheck(void);

    //* 电机模块 *//
    MultiNodesPid* motor_pids_[kMotorIdxNum] = {nullptr};
    MultiNodesPid::Datas pid_data_[2];
    Motor* motors_[kMotorIdxNum] = {nullptr};
    SteppingMotor* stepping_motors_[kSteppingMotorIdxNum] = {nullptr};

    //* 预警参数 *//
    float kHeight2Angle_ = 1.0 / 22.5f;
    const float kHeightMax_ = 240.0f;  ///< 最高长度
    const float kHeightMin_ = -20.0f;  ///< 最低长度
    float height_ = 0.0f;              ///< 当前长度

    //* 离线检测相关 *//
    bool is_motor_offline_ = true;

    //* 堵转相关 */
    /* 堵转电流阈值 */
    float kStuckCurrThres_[kMotorIdxNum] = {15.0};
    float kStuckTickThres_ = 50;  ///< 堵转检测阈值
    uint16_t stuck_tick_[kMotorIdxNum] = {0};

    //* 状态 *//
    Cmd cmd_, last_cmd_;
    bool is_init_finished_ = false;  ///< 初始化完成
    bool is_stuck_ = false;          ///< 是否堵转
    bool is_standby_ = false;        ///< 是否待机
    bool is_at_pos_ = false;         ///< 是否到位
    ScrewWorkingMode work_mode_ = kScrewWorkingModeStandby;
    ScrewWorkingMode last_work_mode_ = kScrewWorkingModeStandby;
    ErrorCode error_code_ = ErrorCode(kErrCodeNoErr | kErrCodeOffline);
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart

#endif /* DART_COMPONENTS_SCREW_FSM_HPP_ */
