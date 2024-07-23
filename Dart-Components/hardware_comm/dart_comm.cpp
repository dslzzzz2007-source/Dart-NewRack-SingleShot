/**
 *******************************************************************************
 * @file      : dart_comm.cpp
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
#include "dart_comm.hpp"

namespace dart
{
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
bool DartComm::encode(size_t& len, uint8_t* data)
{
/* 变量检查 */
#pragma region
    HW_ASSERT(data, "data is nullptr");
    HW_ASSERT(len, "len is nullptr");
#pragma endregion

    if (len < 8) {
        encode_fail_cnt_++;
        return false;
    }

    encode_success_cnt_++;
    is_update_ = true;
    return true;
}
bool DartComm::decode(size_t len, const uint8_t* data)
{
    /* 变量检查 */
#pragma region
    HW_ASSERT(data, "data is nullptr");
    HW_ASSERT(len, "len is nullptr");
#pragma endregion
    if (data == nullptr || len != 8) {
        decode_fail_cnt_++;
        return false;
    }

    decode_success_cnt_++;

    oc_.update();
    return true;
}
}  // namespace dart