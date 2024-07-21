/**
 *******************************************************************************
 * @file      : rc_ins.hpp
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
#ifndef DART_INSTANCE_RC_INS_HPP_
#define DART_INSTANCE_RC_INS_HPP_

/* Includes ------------------------------------------------------------------*/
#include "DT7.hpp"

namespace hw_rc = hello_world::remote_control;
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
hw_rc::DT7* CreateRc(void);

#endif /* ENGINEER_CHASSIS_INSTANCE_RC_INS_HPP_ */
