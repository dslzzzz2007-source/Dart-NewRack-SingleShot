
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
#include "laser_comm.hpp"

namespace dart
{
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* External variables --------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
bool LaserComm::encode(size_t& len, uint8_t* data)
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
bool LaserComm::decode(size_t len, const uint8_t* data, uint32_t rx_id)
{
    /* 变量检查 */
#pragma region
    HW_ASSERT(data, "data is nullptr");
    HW_ASSERT(len, "len is nullptr");
#pragma endregion
    static const uint8_t kFrameHeader[2] = {0x59, 0x59};

    if (std::memcmp(data, kFrameHeader, sizeof(kFrameHeader))) {
        decode_fail_cnt_++;
        return false;
    }
    dist_ = static_cast<uint16_t>((data[3] << 8) | data[2]);
    amp_ = static_cast<uint16_t>((data[5] << 8) | data[4]);
    temp_ = static_cast<uint16_t>((data[7] << 8) | data[6]);

    updateDoorStatus();
    decode_success_cnt_++;

    oc_.update();
    return true;
}
void LaserComm::updateDoorStatus()
{
    if (amp_ > 100 && temp_ > 30 && dist_ > 1000) {
        is_door_open_ = true;
    } else if (amp_ > 100 && temp_ > 30 && dist_ < 1000) {
        is_door_open_ = false;
    } else if (amp_ < 100) {
        is_door_open_ = true;
    }
}

}  // namespace dart