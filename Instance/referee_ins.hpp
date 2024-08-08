/**
 *******************************************************************************
 * @file      : referee_ins.hpp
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
#ifndef DART_INSTANCE_REFEREE_INS_HPP_
#define DART_INSTANCE_REFEREE_INS_HPP_

/* Includes ------------------------------------------------------------------*/
#include "basic_configs.hpp"
#include "referee.hpp"
#include "rfr_official_pkgs.hpp"

namespace hw_rfr = hello_world::referee;
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
hw_rfr::Referee* CreateReferee(void);
hw_rfr::TeamDartStatusPackage* CreateTeamDartStatusPackage(void);
hw_rfr::RobotDartClientCmdPackage* CreateRobotDartClientCmdPackage(void);
hw_rfr::CompStatusPackage* CreateCompStatusPackage(void);
hw_rfr::RobotPerformancePackage* CreateRobotPerformancePackage(void);

#endif /* ENGINEER_CANOPY_INSTANCE_REFEREE_INS_HPP_ */
