/**
 *******************************************************************************
 * @file      : fsm_ins.hpp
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
#ifndef DART_INSTANCE_FSM_INS_HPP_
#define DART_INSTANCE_FSM_INS_HPP_

/* Includes ------------------------------------------------------------------*/
#include "belt_fsm.hpp"
#include "main_fsm.hpp"
#include "screw_fsm.hpp"
#include "shoot_fsm.hpp"
#include "feed_fsm.hpp"
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
dart::MainFsm* CreateMainFsm(void);
dart::BeltFsm* CreateBeltFsm(void);
dart::ScrewFsm* CreateScrewFsm(void);
dart::ShootFsm* CreateShootFsm(void);
dart::FeedFsm* CreateFeedFsm(void);

#endif /* ENGINEER_CHASSIS_INSTANCE_FSM_INS_HPP_ */
