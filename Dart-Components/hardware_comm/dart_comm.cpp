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

    encode_success_cnt_++;
    is_update_ = true;
    return true;
}
bool DartComm::decode(size_t len, const uint8_t* data, uint32_t rx_id)
{
    /* 变量检查 */
#pragma region
    HW_ASSERT(data, "data is nullptr");
    HW_ASSERT(len, "len is nullptr");
#pragma endregion
    static const uint8_t kFrameHeader[3] = {0xaa, 0xbb, 0xcc};
    static const uint8_t kFrameTailer[1] = {0xff};

    if (std::memcmp(data, kFrameHeader, sizeof(kFrameHeader))) {
        decode_fail_cnt_++;
        return false;
    }
    static const float kRaw2Angle = 12500.0;
    target_yaw_ = static_cast<float>((static_cast<int16_t>((data[3] << 8) | data[4])) / kRaw2Angle);
    target_pitch_ = static_cast<float>((static_cast<int16_t>((data[5] << 8) | data[6])) / kRaw2Angle);
    is_greenlight_detected_ = static_cast<bool>(data[7]);

    decode_success_cnt_++;

    oc_.update();
    return true;
}
}  // namespace dart