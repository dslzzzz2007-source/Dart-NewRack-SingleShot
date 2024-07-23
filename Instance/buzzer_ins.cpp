/**
 *******************************************************************************
 * @file      : buzzer_ins.cpp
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
#include "buzzer_ins.hpp"

#include "buzzer.hpp"
#include "tim.h"

/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
// 小白船，3/4拍，共16音节，48拍，384音符
static const hw_buzzer::TuneListInfo startup_music = {
    .intensity_scale = 0.1f,
    .tune_duration = 60,
    .list = {
        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5,

        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,

        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,
        hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,

        hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4,
        hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4,
        hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneRst,

        hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4,
        hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4,
        hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,

        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,
        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,

        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,
        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,
        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,

        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,
        hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst,

        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5,

        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,

        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,
        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,
        hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,

        hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4,
        hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4,
        hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneRst,

        hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4,
        hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4,
        hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,

        hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4,
        hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4, hw_buzzer::kTuneG4,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,

        hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,
        hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,
        hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,

        hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,
        hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst,

        hw_buzzer::kTuneEnd}};
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
static hw_buzzer::Buzzer* unique_buzzer_ptr = nullptr;
/* External variables --------------------------------------------------------*/
/* Exported function definitions ---------------------------------------------*/
hw_buzzer::Buzzer* CreateBuzzer(void)
{
    // method 1: use point
    if (unique_buzzer_ptr == nullptr) {
        unique_buzzer_ptr = new hw_buzzer::Buzzer(&htim12, TIM_CHANNEL_1, hw_buzzer::PlayConfig::kSinglePlayback, &startup_music);
    }
    return unique_buzzer_ptr;
}
/* Private function prototypes -----------------------------------------------*/