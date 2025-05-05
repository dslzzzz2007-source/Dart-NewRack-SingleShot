/**
 *******************************************************************************
 * @file      : motor_ins.cpp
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
#include "motor_ins.hpp"

#include "basic_configs.hpp"
#include "motor_configs.hpp"

const hw_pid::MultiNodesPid::Type kPidTypeCascade = hw_pid::MultiNodesPid::Type::kMultiNodesPidTypeCascade;
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/

// TODO: 根据实际情况修改电机ID+type
hw_motor::M3508 unique_motor_belt_lhs = hw_motor::M3508(2, kMotorParamsBeltLhs);
hw_motor::M3508 unique_motor_belt_rhs = hw_motor::M3508(1, kMotorParamsBeltRhs);
hw_motor::M2006 unique_motor_screw = hw_motor::M2006(3, kMotorParamsScrew);
hw_servo::Servo *unique_servo_shoot = nullptr;

hw_servo::Servo *unique_servo_feed_lh = nullptr;
hw_servo::Servo *unique_servo_feed_lm = nullptr;
hw_servo::Servo *unique_servo_feed_ld = nullptr;
hw_servo::Servo *unique_servo_feed_rh = nullptr;
hw_servo::Servo *unique_servo_feed_rm = nullptr;
hw_servo::Servo *unique_servo_feed_rd = nullptr;

dart::SteppingMotor unique_stepping_motor;
// TODO: 差一个步进电机

hw_pid::MultiNodesPid unique_motor_pid_belt_lhs(kPidTypeCascade, kC620OutLimit, kPidParamsBeltLhs);
hw_pid::MultiNodesPid unique_motor_pid_belt_rhs(kPidTypeCascade, kC620OutLimit, kPidParamsBeltRhs);
hw_pid::MultiNodesPid unique_motor_pid_belt_reset_lhs(kPidTypeCascade, kC620OutLimit, kPidParamsBeltReset);
hw_pid::MultiNodesPid unique_motor_pid_belt_reset_rhs(kPidTypeCascade, kC620OutLimit, kPidParamsBeltReset);
hw_pid::MultiNodesPid unique_motor_pid_screw(kPidTypeCascade, kC620OutLimit, kPidParamsScrew);

/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
//* 电机实例化 *//
hw_motor::Motor *CreateMotorBeltLhs() { return &unique_motor_belt_lhs; }
hw_motor::Motor *CreateMotorBeltRhs() { return &unique_motor_belt_rhs; }
hw_motor::Motor *CreateMotorScrew() { return &unique_motor_screw; }
hw_servo::Servo *CreateServoShoot()
{
    if (unique_servo_shoot == nullptr) {
        unique_servo_shoot = new hw_servo::Servo(&htim2, TIM_CHANNEL_3, kServoShoot, 0);
    }
    return unique_servo_shoot;
}
hw_servo::Servo *CreateServoFeedLh() //D
{
    if (unique_servo_feed_lh == nullptr) {
        unique_servo_feed_lh = new hw_servo::Servo(&htim5, TIM_CHANNEL_1, kServoFeed, kServoFeedLhStuckAngle);
    }
    return unique_servo_feed_lh;
} //wtu

hw_servo::Servo *CreateServoFeedLm() //C
{
    if (unique_servo_feed_lm == nullptr) {
        unique_servo_feed_lm = new hw_servo::Servo(&htim5, TIM_CHANNEL_2, kServoFeed, kServoFeedLmStuckAngle);
    }
    return unique_servo_feed_lm;
} //wtu

hw_servo::Servo *CreateServoFeedLd() //B
{
    if (unique_servo_feed_ld == nullptr) {
        unique_servo_feed_ld = new hw_servo::Servo(&htim5, TIM_CHANNEL_3, kServoFeed, kServoFeedLdStuckAngle);
    }
    return unique_servo_feed_ld;
} //wtu
hw_servo::Servo *CreateServoFeedRh() //W
{
    if (unique_servo_feed_rh == nullptr) {
        unique_servo_feed_rh = new hw_servo::Servo(&htim8, TIM_CHANNEL_1, kServoFeed, kServoFeedRhStuckAngle);
    }
    return unique_servo_feed_rh;
} //wtu

hw_servo::Servo *CreateServoFeedRm() //X
{
    if (unique_servo_feed_rm == nullptr) {
        unique_servo_feed_rm = new hw_servo::Servo(&htim8, TIM_CHANNEL_2, kServoFeed, kServoFeedRmStuckAngle);
    }
    return unique_servo_feed_rm;
} //wtu

hw_servo::Servo *CreateServoFeedRd() //Y
{
    if (unique_servo_feed_rd == nullptr) {
        unique_servo_feed_rd = new hw_servo::Servo(&htim8, TIM_CHANNEL_3, kServoFeed, kServoFeedRdStuckAngle);
    }
    return unique_servo_feed_rd;
} //wtu

dart::SteppingMotor *CreateSteppingMotor()
{
    unique_stepping_motor.registerMotor(kSteppingMotorGpio, kSteppingMotorPin, kSteppingMotorTim, kSteppingMotorTimChannel);
    return &unique_stepping_motor;
}

//* 电机PID实例化 *//
hw_pid::MultiNodesPid *CreateMotorPidBeltLhs() { return &unique_motor_pid_belt_lhs; }
hw_pid::MultiNodesPid *CreateMotorPidBeltRhs() { return &unique_motor_pid_belt_rhs; }
hw_pid::MultiNodesPid *CreateMotorPidBeltResetLhs() { return &unique_motor_pid_belt_reset_lhs; }
hw_pid::MultiNodesPid *CreateMotorPidBeltResetRhs() { return &unique_motor_pid_belt_reset_rhs; }
hw_pid::MultiNodesPid *CreateMotorPidScrew() { return &unique_motor_pid_screw; }

/* Private function prototypes -----------------------------------------------*/
