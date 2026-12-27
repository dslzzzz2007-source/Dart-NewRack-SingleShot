/**
 *******************************************************************************
 * @file      : uplift.hpp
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DART_COMPONENTS_BELT_FSM_HPP_
#define DART_COMPONENTS_BELT_FSM_HPP_

/* Includes ------------------------------------------------------------------*/
#include "allocator.hpp"
#include "fsm.hpp"
#include "motor.hpp"
#include "pid.hpp"

namespace hw_comm = hello_world::comm;
namespace dart
{
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
union BeltCmd {
    struct {
        float length;
    };
    float data[1];

    BeltCmd& operator=(const BeltCmd& other)
    {
        if (this != &other) {  // 防止自赋值
            length = other.length;
        }
        return *this;
    }

    BeltCmd operator+(const BeltCmd& other) const
    {
        return {length + other.length};
    }

    BeltCmd operator-(const BeltCmd& other) const
    {
        return {length - other.length};
    }

    BeltCmd operator*(float scalar) const
    {
        return {length * scalar};
    }

    BeltCmd& operator+=(const BeltCmd& other)
    {
        length += other.length;
        return *this;
    }

    BeltCmd& operator-=(const BeltCmd& other)
    {
        length -= other.length;
        return *this;
    }

    BeltCmd& operator*=(float scalar)
    {
        length *= scalar;
        return *this;
    }

    // 比较是否相等
    bool operator==(const BeltCmd& other) const
    {
        if (data[0] != other.data[0]) {
            return false;  // 如果有任何一个不相等，返回 false
        }
        return true;  // 全部相等，返回 true
    }

    // 比较是否不等
    bool operator!=(const BeltCmd& other) const
    {
        return !(*this == other);  // 直接使用已定义的 == 操作符
    }

    // 定义一个友元函数允许标量先乘
    friend BeltCmd operator*(float scalar, const BeltCmd& cmd);
};

inline BeltCmd operator*(float scalar, const BeltCmd& cmd)
{
    return cmd * scalar;
}

class BeltFsm : public dart::Fsm
{
   public:
    typedef hello_world::motor::Motor Motor;
    typedef hello_world::pid::BasicPid BasicPid;
    typedef hello_world::pid::MultiNodesPid MultiNodesPid;
    typedef BeltCmd Cmd;

    enum BeltWorkingMode : uint8_t {
        kBeltWorkingModeStandby,  // 待机状态
        kBeltWorkingModeWorking,  // 工作状态
        kBeltWorkingModeReset,    // 复位状态
        kBeltWorkingModeStuck,    // 堵转状态
        kBeltWorkingModeOffline,  // 错误状态
        kBeltWorkingModeNum,      // 状态数量
    };

    enum MotorIdx : uint8_t {
        kMotorIdxBeltLhs = 0,
        kMotorIdxBeltRhs,
        kMotorIdxNum,
    };

    enum ErrorCode {
        kErrCodeNoErr = 0,         ///< 无错误
        kErrCodeOffline = 1 << 0,  ///< 离线
    };

    explicit BeltFsm() = default;
    ~BeltFsm() = default;
    static BeltFsm* getInstance()
    {
        static BeltFsm belt_fsm_ins;
        return &belt_fsm_ins;
    }

    //* 注册函数 *//
    void registerMotor(MotorIdx idx, Motor* motor_ptr);
    void registerMotorPid(MotorIdx idx, MultiNodesPid* pid_ptr);
    void registerResetPid(MotorIdx idx, MultiNodesPid* reset_pid_ptr);
    void registerSyncPid(MultiNodesPid* sync_pid_ptr);  // 注册同步PID

    //* 运行函数，按顺序定时调用 *//

    void update(void);

    void genCmd(Cmd cmd);

    void run(void);

    void SetTargetLength(float target_length);

    //* 状态设置 *//
    void reset(void);
    void clearResetFlag(void);
    void setStandbyFlag(bool flag);
    bool isAtPos(Cmd& cmd);
    bool isInPos(Cmd& cmd);

   private:
    //* update函数 *//
    void updateData();
    void updateWorkState();
    void updateWorkingMode();
    void updateIsAtPos(void);
    void updateIsInPos(void);

    //* 控制函数 *//
    void ctrl(void);

    //* 检测函数 *//
    void initFinishCheck(void);

    void offlineCheck(void);

    void resetCheck(void);

    void stuckCheck(void);

    //* 电机模块 *//
    MultiNodesPid* motor_pids_[kMotorIdxNum] = {nullptr};
    MultiNodesPid::Params* pid_data_[2] = {nullptr};
    MultiNodesPid* reset_pid_[kMotorIdxNum] = {nullptr};  ///< 同步带复位 PID 控制器
    MultiNodesPid* sync_pid_ = nullptr;                    ///< 同步带差分 PID 控制器
    Motor* motors_[kMotorIdxNum] = {nullptr};

    //* Belt参数 *//
    float kLength2Angle_ = 1.0 / 16.8f;  //
    const float kLengthMax_ = -0.1f;     ///< 最高抬升高度
    const float kLengthMin_ = -678.0f;   ///< 新架实测 678 mm 行程对应的最小软限位
    float length_ = 0.0f;                ///< 当前抬升高度
    float target_length_ = 0.0f;         ///< 目标抬升高度

    //* 离线检测相关 *//
    bool is_motor_offline_ = true;

    //* 复位相关 *//
    /* 复位最大处理时间，超过该时间则认为已经复位，单位 ms */
    uint16_t kResetMaxHandleTickThres_ = 5000;
    uint16_t kResetStuckTickThres_ = 30;  ///< 复位堵转时间阈值，单位 ms
    float kResetSpd_ = 8.0f;              ///< 复位速度，单位 rad/s
    /* 复位堵转速度百分比阈值，实际转速/期望转速小于该值并持续一段时间认为复位完成 */
    float kResetStuckSpdPctThres_ = 0.05f;  ///< 低于复位速度的 5% 才认为到顶，避免跳齿或瞬态减速误判
    uint16_t reset_handle_tick_[kMotorIdxNum] = {0};  ///< 复位处理时间，单位 ms
    uint16_t reset_stuck_tick_[kMotorIdxNum] = {0};   ///< 复位堵转时间，单位 ms

    //* 堵转相关 */
    /* 堵转电流阈值 */
    float kStuckCurrThres_[kMotorIdxNum] = {20.0, 20.0};
    float kStuckTickThres_ = 200;  ///< 堵转检测阈值
    uint16_t stuck_tick_[kMotorIdxNum] = {0};

    //* 状态 *//
    Cmd cmd_, last_cmd_;
    bool is_init_finished_ = false;   ///< 初始化完成
    bool is_reset_finished_ = false;  ///< 复位完成
    bool is_motor_reset_finished_[kMotorIdxNum] = {false, false};
    bool is_stuck_ = false;    ///< 是否堵转
    bool is_standby_ = false;  ///< 是否待机
    bool is_at_pos_ = false;   ///< 是否到位
    bool is_in_pos_ = false;   ///< 是否到位
    BeltWorkingMode work_mode_ = kBeltWorkingModeStandby;
    BeltWorkingMode last_work_mode_ = kBeltWorkingModeStandby;
    ErrorCode error_code_ = ErrorCode(kErrCodeNoErr | kErrCodeOffline);
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart

#endif /* dart_CANOPY_dart_COMPONENTS_CANOPY_UPLIFT_FSM_HPP_ */
