/**
 *******************************************************************************
 * @file      : fsm_ins.cpp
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
#include "fsm_ins.hpp"
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
dart::MainFsm* unique_main_fsm_ptr = nullptr;
dart::BeltFsm* unique_belt_fsm_ptr = nullptr;
dart::ScrewFsm* unique_screw_fsm_ptr = nullptr;
dart::ShootFsm* unique_shoot_fsm_ptr = nullptr;
dart::FeedFsm* unique_feed_fsm_ptr = nullptr;

/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
dart::MainFsm* CreateMainFsm(void)
{
    if (unique_main_fsm_ptr == nullptr) {
        unique_main_fsm_ptr = dart::MainFsm::getInstance();
    }
    return unique_main_fsm_ptr;
}
dart::BeltFsm* CreateBeltFsm(void)
{
    if (unique_belt_fsm_ptr == nullptr) {
        unique_belt_fsm_ptr = dart::BeltFsm::getInstance();
    }
    return unique_belt_fsm_ptr;
}
dart::ScrewFsm* CreateScrewFsm(void)
{
    if (unique_screw_fsm_ptr == nullptr) {
        unique_screw_fsm_ptr = dart::ScrewFsm::getInstance();
    }
    return unique_screw_fsm_ptr;
}
dart::ShootFsm* CreateShootFsm(void)
{
    if (unique_shoot_fsm_ptr == nullptr) {
        unique_shoot_fsm_ptr = dart::ShootFsm::getInstance();
    }
    return unique_shoot_fsm_ptr;
}
dart::FeedFsm* CreateFeedFsm(void)
{
    if (unique_feed_fsm_ptr == nullptr) {
        unique_feed_fsm_ptr = dart::FeedFsm::getInstance();
    }
    return unique_feed_fsm_ptr;
}

/* Private function prototypes -----------------------------------------------*/
