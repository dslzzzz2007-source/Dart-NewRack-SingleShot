/**
 *******************************************************************************
 * @file      : motor_ins.hpp
 * @brief     : 电机实例化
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
#ifndef ENGINEER_CANOPY_INSTANCE_MOTOR_INS_HPP_
#define ENGINEER_CANOPY_INSTANCE_MOTOR_INS_HPP_

/* Includes ------------------------------------------------------------------*/
#include "motor.hpp"
#include "pid.hpp"
#include "screw_fsm.hpp"
#include "servo.hpp"
#include "tim.h"

namespace hw_motor = hello_world::motor;
namespace hw_servo = hello_world::servo;
namespace hw_pid = hello_world::pid;
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
// extern hw_servo::Servo* unique_servo_gimbal_pitch;
//* 电机实例化 *//
hw_motor::Motor *CreateMotorBeltLhs();
hw_motor::Motor *CreateMotorBeltRhs();
hw_motor::Motor *CreateMotorScrew();
hw_servo::Servo *CreateServoShoot();

hw_motor::Motor *CreateMotorFeedLeft();
hw_motor::Motor *CreateMotorFeedRight();
hw_servo::Servo *CreateServoFeedLh();
hw_servo::Servo *CreateServoFeedLm();
hw_servo::Servo *CreateServoFeedRh();
hw_servo::Servo *CreateServoFeedRm();
dart::SteppingMotor *CreateSteppingMotor();

//* 电机PID实例化 *//
hw_pid::MultiNodesPid *CreateMotorPidBeltLhs();
hw_pid::MultiNodesPid *CreateMotorPidBeltRhs();
hw_pid::MultiNodesPid *CreateMotorPidBeltResetLhs();
hw_pid::MultiNodesPid *CreateMotorPidBeltResetRhs();

hw_pid::MultiNodesPid *CreateMotorPidFeedLeft();
hw_pid::MultiNodesPid *CreateMotorPidFeedRight();
hw_pid::MultiNodesPid *CreateMotorPidFeedResetLeft();
hw_pid::MultiNodesPid *CreateMotorPidFeedResetRight();

hw_pid::MultiNodesPid *CreateMotorPidScrew();

#endif /* ENGINEER_CANOPY_INSTANCE_MOTOR_INS_HPP_ */
