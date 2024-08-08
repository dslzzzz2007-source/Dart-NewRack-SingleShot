/**
 *******************************************************************************
 * @file      : referee_ins.cpp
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
#include "referee_ins.hpp"

/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
hw_rfr::Referee unique_referee = hw_rfr::Referee();
// rfr pkg
hw_rfr::TeamDartStatusPackage unique_team_dart_status_pkg = hw_rfr::TeamDartStatusPackage();
hw_rfr::RobotDartClientCmdPackage unique_robot_dart_client_cmd_pkg = hw_rfr::RobotDartClientCmdPackage();
hw_rfr::CompStatusPackage unique_comp_status_pkg = hw_rfr::CompStatusPackage();
hw_rfr::RobotPerformancePackage unique_performance_pkg = hw_rfr::RobotPerformancePackage();

// pkg data
/* External variables --------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
hw_rfr::Referee* CreateReferee(void)
{
    return &unique_referee;
}
hw_rfr::TeamDartStatusPackage* CreateTeamDartStatusPackage(void)
{
    return &unique_team_dart_status_pkg;
}
hw_rfr::RobotDartClientCmdPackage* CreateRobotDartClientCmdPackage(void)
{
    return &unique_robot_dart_client_cmd_pkg;
}
hw_rfr::CompStatusPackage* CreateCompStatusPackage(void)
{
    return &unique_comp_status_pkg;
}
hw_rfr::RobotPerformancePackage* CreateRobotPerformancePackage(void)
{
    return &unique_performance_pkg;
}

