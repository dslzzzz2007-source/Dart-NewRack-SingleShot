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
static const hw_buzzer::TuneListInfo startup_music = {

    .intensity_scale = 1.0f,
    .tune_duration = 80,
    .list = {
        hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneRst, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,

        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,

        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneRst, hw_buzzer::kTuneE5, hw_buzzer::kTuneRst, hw_buzzer::kTuneE5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneC5, hw_buzzer::kTuneRst, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,

        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,

        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneRst, hw_buzzer::kTuneE5, hw_buzzer::kTuneRst, hw_buzzer::kTuneE5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneC5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneA4, hw_buzzer::kTuneA4, hw_buzzer::kTuneC5, hw_buzzer::kTuneC5,

        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneG5, hw_buzzer::kTuneRst, hw_buzzer::kTuneG5, hw_buzzer::kTuneRst, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5,

        hw_buzzer::kTuneB5F, hw_buzzer::kTuneB5F, hw_buzzer::kTuneB5F, hw_buzzer::kTuneRst, hw_buzzer::kTuneB5F, hw_buzzer::kTuneRst, hw_buzzer::kTuneB5F, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,

        hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5,
        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5,

        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneRst, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneC5S, hw_buzzer::kTuneC5S, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5,
        hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5,
        hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,

        hw_buzzer::kTuneA6, hw_buzzer::kTuneF6, hw_buzzer::kTuneD6, hw_buzzer::kTuneA5, hw_buzzer::kTuneF5, hw_buzzer::kTuneD5, hw_buzzer::kTuneA4, hw_buzzer::kTuneF4,
        hw_buzzer::kTuneD4, hw_buzzer::kTuneA3, hw_buzzer::kTuneF3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneF3, hw_buzzer::kTuneA3,
        hw_buzzer::kTuneD4, hw_buzzer::kTuneF4, hw_buzzer::kTuneA4, hw_buzzer::kTuneD5, hw_buzzer::kTuneF5, hw_buzzer::kTuneA5, hw_buzzer::kTuneD6, hw_buzzer::kTuneF6,

        hw_buzzer::kTuneB6F, hw_buzzer::kTuneF6, hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F, hw_buzzer::kTuneF5, hw_buzzer::kTuneD5, hw_buzzer::kTuneB4F, hw_buzzer::kTuneF4,
        hw_buzzer::kTuneD4, hw_buzzer::kTuneB3F, hw_buzzer::kTuneF3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneF3, hw_buzzer::kTuneB3F,
        hw_buzzer::kTuneD4, hw_buzzer::kTuneF4, hw_buzzer::kTuneB4F, hw_buzzer::kTuneD5, hw_buzzer::kTuneF5, hw_buzzer::kTuneB5F, hw_buzzer::kTuneD6, hw_buzzer::kTuneF6,

        hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst, hw_buzzer::kTuneD5, hw_buzzer::kTuneRst,
        hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneE5, hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneF5, hw_buzzer::kTuneF5,
        hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneF5, hw_buzzer::kTuneRst, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5, hw_buzzer::kTuneG5,

        hw_buzzer::kTuneA5, hw_buzzer::kTuneRst, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneA5, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6,
        hw_buzzer::kTuneC6S, hw_buzzer::kTuneC6S, hw_buzzer::kTuneC6S, hw_buzzer::kTuneC6S, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6,
        hw_buzzer::kTuneD6, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6, hw_buzzer::kTuneD6,

        hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F, hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F, hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F, hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F,
        hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F, hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F, hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F, hw_buzzer::kTuneD6, hw_buzzer::kTuneB5F,
        hw_buzzer::kTuneD6, hw_buzzer::kTuneA6, hw_buzzer::kTuneD6, hw_buzzer::kTuneA5, hw_buzzer::kTuneD5, hw_buzzer::kTuneA4, hw_buzzer::kTuneD4, hw_buzzer::kTuneA3,

        hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3,
        hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3,
        hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3, hw_buzzer::kTuneD3,

        hw_buzzer::kTuneEnd}};

// 两只老虎：1 2 3 1 | 1 2 3 1 | 3 4 5 | 3 4 5 |
//           5 6 5 4 3 1 | 5 6 5 4 3 1 | 1 5 1 | 1 5 1
static const hw_buzzer::SimplifiedTuneListInfo auto_aim_start_music = {
    .intensity_scale = 1.0f,
    .tune_duration = 150,
    .tonic = hw_buzzer::kTuneC5,
    .list = {
        hw_buzzer::kM1, hw_buzzer::kM2, hw_buzzer::kM3, hw_buzzer::kM1,
        hw_buzzer::kM1, hw_buzzer::kM2, hw_buzzer::kM3, hw_buzzer::kM1,
        hw_buzzer::kM3, hw_buzzer::kM4, hw_buzzer::kM5,
        hw_buzzer::kM3, hw_buzzer::kM4, hw_buzzer::kM5,
        hw_buzzer::kM5, hw_buzzer::kM6, hw_buzzer::kM5,
        hw_buzzer::kM4, hw_buzzer::kM3, hw_buzzer::kM1,
        hw_buzzer::kM5, hw_buzzer::kM6, hw_buzzer::kM5,
        hw_buzzer::kM4, hw_buzzer::kM3, hw_buzzer::kM1,
        hw_buzzer::kM1, hw_buzzer::kM5, hw_buzzer::kM1,
        hw_buzzer::kM1, hw_buzzer::kM5, hw_buzzer::kM1,
        hw_buzzer::kEnd}};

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

void PlayAutoAimStartMusic(void)
{
    if (unique_buzzer_ptr != nullptr) {
        unique_buzzer_ptr->setNewTune(&auto_aim_start_music);
        // 简谱版 setNewTune 不会重新启动 PWM；开机曲结束后通道可能已停止。
        unique_buzzer_ptr->initHardWare();
    }
}
/* Private function prototypes -----------------------------------------------*/
