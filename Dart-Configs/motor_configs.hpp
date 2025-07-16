/**
 *******************************************************************************
 * @file      : motor_configs.hpp
 * @brief     : 电机配置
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
#ifndef ENGINEER_CHASSIS_ENGINEER_CONFIGS_MOTOR_CONFIGS_HPP_
#define ENGINEER_CHASSIS_ENGINEER_CONFIGS_MOTOR_CONFIGS_HPP_

/* Includes ------------------------------------------------------------------*/
#include "base.hpp"
#include "chassis_iksolver.hpp"
#include "motor.hpp"
#include "pid.hpp"
#include "servo.hpp"

namespace hw_pid = hello_world::pid;
namespace hw_motor = hello_world::motor;
namespace hw_servo = hello_world::servo;
namespace hw_iksolver = hello_world::chassis_ik_solver;
/* Exported macro ------------------------------------------------------------*/
static const float kServoFeedResetAngle = 120.0f;    // 舵机复位，供弹
static const float kServoFeedStuckAngle = 55.0f;

static const float kServoFeedhStuckAngle = kServoFeedResetAngle + kServoFeedStuckAngle -2.0f; //舵机初始位置与此处耦合，需调整

static const float kServoFeedmStuckAngle = kServoFeedResetAngle + kServoFeedStuckAngle;

/* Exported constants --------------------------------------------------------*/
const hw_pid::OutLimit kC620OutLimit = hw_pid::OutLimit(true, -16000.0f, 16000.0f);
const hw_pid::OutLimit kC610OutLimit = hw_pid::OutLimit(true, -10000.0f, 10000.0f);

//* 舵机相关配置 *//
#pragma region servo configs

const hw_servo::ServoInfo kServoShoot{
    .operating_freq = 200.0f,
    .min_pulse_duration = 50,
    .max_pulse_duration = 250,
    .angle_range = 180.0f,
};

const hw_servo::ServoInfo kServoFeed{
    .operating_freq = 50.0f,
    .min_pulse_duration = 500,
    .max_pulse_duration = 2500,
    .angle_range = 180.0f,
};
#pragma endregion

// TODO: 这里的 MotorParams 需要按照实际情况修改
//* 电机相关配置 *//
#pragma region motor configs

// 电机都采用电流输入控制
//  底盘初始化,根据自己车的设置方向来设置
const hw_motor::OptionalParams kMotorParamsFeedRight{
    .input_type = hw_motor::InputType::kRaw,
    .angle_range = hw_motor::AngleRange::kNegInfToPosInf,
    .dir = hw_motor::kDirRev,
    /** 是否移除电机自带的减速器 */
    .remove_build_in_reducer = false,
    /** 电机输出端实际角度与规定角度的差值 */
    .angle_offset = 0,
    .offline_tick_thres = 300,
};

const hw_motor::OptionalParams kMotorParamsFeedLeft{
    .input_type = hw_motor::InputType::kRaw,
    .angle_range = hw_motor::AngleRange::kNegInfToPosInf,
    .dir = hw_motor::kDirFwd,
    /** 是否移除电机自带的减速器 */
    .remove_build_in_reducer = false,
    /** 电机输出端实际角度与规定角度的差值 */
    .angle_offset = 0,
    .offline_tick_thres = 300,
};

const hw_motor::OptionalParams kMotorParamsBeltRhs{
    .input_type = hw_motor::InputType::kRaw,
    .angle_range = hw_motor::AngleRange::kNegInfToPosInf,
    .dir = hw_motor::kDirFwd,
    /** 是否移除电机自带的减速器 */
    .remove_build_in_reducer = false,
    /** 电机输出端实际角度与规定角度的差值 */
    .angle_offset = 0,
    .offline_tick_thres = 300,
};

const hw_motor::OptionalParams kMotorParamsBeltLhs{
    .input_type = hw_motor::InputType::kRaw,
    .angle_range = hw_motor::AngleRange::kNegInfToPosInf,
    .dir = hw_motor::kDirRev,
    /** 是否移除电机自带的减速器 */
    .remove_build_in_reducer = false,
    /** 电机输出端实际角度与规定角度的差值 */
    .angle_offset = 0,
    .offline_tick_thres = 300,
};

const hw_motor::OptionalParams kMotorParamsScrew{
    .input_type = hw_motor::InputType::kRaw,
    .angle_range = hw_motor::AngleRange::kNegInfToPosInf,
    .dir = hw_motor::kDirRev,
    /** 是否移除电机自带的减速器 */
    .remove_build_in_reducer = false,
    /** 电机输出端实际角度与规定角度的差值 */
    .angle_offset = 0,
};

#pragma endregion

// TODO: 这里的 PID params 需要按照实际情况修改
//* 电机PID相关配置 *//
#pragma region pid configs
const hw_pid::MultiNodesPid::ParamsList kPidParamsFeedReset = {
    {
        .auto_reset = true,
        .kp = 600,
        .ki = 0.0,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(false, -0.5f, 0.5f),
        .inte_separation = hw_pid::InteSeparation(false, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -10000.0f, 10000.0f),
    },
};

const hw_pid::MultiNodesPid::ParamsList kPidParamsFeedRight = {
    {
        .auto_reset = true,
        .kp = 15,
        .ki = 0.02,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(true, -1.0f, 1.0f),
        .inte_separation = hw_pid::InteSeparation(true, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -60.0f, 60.0f),
    },
    {
        .auto_reset = true,
        .kp = 600,
        .ki = 0.0,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(true, -0.5f, 0.5f),
        .inte_separation = hw_pid::InteSeparation(true, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -10000.0f, 10000.0f),
    },
};

const hw_pid::MultiNodesPid::ParamsList kPidParamsFeedLeft = {
    {
        .auto_reset = true,
        .kp = 15,
        .ki = 0.02,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(true, -1.0f, 1.0f),
        .inte_separation = hw_pid::InteSeparation(false, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),

        .out_limit = hw_pid::OutLimit(true, -60.0f, 60.0f),
    },
    {
        .auto_reset = true,
        .kp = 600,
        .ki = 0.0,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(false, -0.5f, 0.5f),
        .inte_separation = hw_pid::InteSeparation(false, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -10000.0f, 10000.0f),
    },
};

const hw_pid::MultiNodesPid::ParamsList kPidParamsBeltReset = {
    {
        .auto_reset = true,
        .kp = 600,
        .ki = 0.0,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(false, -0.5f, 0.5f),
        .inte_separation = hw_pid::InteSeparation(false, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -16000.0f, 16000.0f),
    },
};

const hw_pid::MultiNodesPid::ParamsList kPidParamsBeltRhs = {
    {
        .auto_reset = true,
        .kp = 50,
        .ki = 0.02,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(true, -1.0f, 1.0f),
        .inte_separation = hw_pid::InteSeparation(true, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -30.0f, 30.0f),
    },
    {
        .auto_reset = true,
        .kp = 600,
        .ki = 0.0,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(true, -0.5f, 0.5f),
        .inte_separation = hw_pid::InteSeparation(true, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -16000.0f, 16000.0f),
    },
};

const hw_pid::MultiNodesPid::ParamsList kPidParamsBeltLhs = {
    {
        .auto_reset = true,
        .kp = 50,
        .ki = 0.02,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(true, -1.0f, 1.0f),
        .inte_separation = hw_pid::InteSeparation(false, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),

        .out_limit = hw_pid::OutLimit(true, -30.0f, 30.0f),
    },
    {
        .auto_reset = true,
        .kp = 600,
        .ki = 0.0,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(false, -0.5f, 0.5f),
        .inte_separation = hw_pid::InteSeparation(false, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -16000.0f, 16000.0f),
    },
};

const hw_pid::MultiNodesPid::ParamsList kPidParamsScrew = {
    {
        .auto_reset = true,
        .kp = 30.0,
        .ki = 0.1,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(true, -0.5f, 0.5f),
        .inte_separation = hw_pid::InteSeparation(true, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -60.0f, 60.0f),
    },
    {
        .auto_reset = true,
        .kp = 2000,
        .ki = 0.0,
        .kd = 0,
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(false, -0.5f, 0.5f),
        .inte_separation = hw_pid::InteSeparation(false, -0.1f, 0.1f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -10000.0f, 10000.0f),
    },

};  ///< 输出限制 @see OutLimit

// 同步带差分PID参数 - 用于保持两个同步带转角相同
const hw_pid::MultiNodesPid::ParamsList kPidParamsBeltSync = {
    {
        .auto_reset = true,
        .kp = 5000.0,                  // 同步控制比例增益
        .ki = 0.0,                  // 积分增益，消除稳态同步误差
        .kd = 0.0,                   // 微分增益，提高同步响应速度
        .setpoint_ramping = hw_pid::SetpointRamping(false, -0.1, 0.1, 0.1),
        .period_sub = hw_pid::PeriodSub(false, 2 * PI),
        .inte_anti_windup = hw_pid::InteAntiWindup(true, -0.2f, 0.2f),
        .inte_separation = hw_pid::InteSeparation(true, -0.05f, 0.05f),
        .diff_filter = hw_pid::DiffFilter(true, -0.0f, 0.0f, 0.0f),
        .out_limit = hw_pid::OutLimit(true, -1600.0f, 1600.0f),  // 同步补偿输出限制
    },
};
#pragma endregion

/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

#endif /* ENGINEER_CANOPY_ENGINEER_CONFIGS_MOTOR_CONFIGS_HPP_ */
