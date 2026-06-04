/*
 * @Author: miunoki 13567781025@163.com
 * @Date: 2026-05-31 01:07:31
 * @LastEditors: miunoki 13567781025@163.com
 * @LastEditTime: 2026-06-04 02:43:35
 * @FilePath: \Dart2025\Dart-Components\hardware_comm\dart_comm.cpp
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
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

#include <cstring>
 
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
#pragma region
    HW_ASSERT(data, "data is nullptr");
#pragma endregion
    if (len < kTxDataLen) {
        encode_fail_cnt_++;
        return false;
    }

    tx_data_buffer_[0] = 0x3F;
    tx_data_buffer_[1] = 0xD5;
    tx_data_buffer_[2] = game_progress_;
    tx_data_buffer_[3] = dart_launch_opening_status_;
    tx_data_buffer_[4] = latest_launch_cmd_time_ >> 8;
    tx_data_buffer_[5] = latest_launch_cmd_time_;
    tx_data_buffer_[6] = dart_remaining_time_;
    tx_data_buffer_[7] = last_hit_target_;
    tx_data_buffer_[8] = recent_hit_count_;
    tx_data_buffer_[9] = selected_hit_target_;
    tx_data_buffer_[10] = 0;
    tx_data_buffer_[11] = crc8_.getCrc8CheckNum(tx_data_buffer_ + 2, 9, 0);

    std::memcpy(data, tx_data_buffer_, kTxDataLen);
    len = kTxDataLen;

    encode_success_cnt_++;
    is_update_ = true;
    return true;
}

void DartComm::setRefereeData(uint8_t game_progress,
                              uint8_t dart_launch_opening_status,
                              uint16_t latest_launch_cmd_time,
                              uint8_t dart_remaining_time,
                              uint8_t last_hit_target,
                              uint8_t recent_hit_count,
                              uint8_t selected_hit_target)
{
    game_progress_ = game_progress;
    dart_launch_opening_status_ = dart_launch_opening_status;
    latest_launch_cmd_time_ = latest_launch_cmd_time;
    dart_remaining_time_ = dart_remaining_time;
    last_hit_target_ = last_hit_target;
    recent_hit_count_ = recent_hit_count;
    selected_hit_target_ = selected_hit_target;
}

bool DartComm::decode(size_t len, const uint8_t* data, uint32_t rx_id)
{
#pragma region
    HW_ASSERT(data, "data is nullptr");
    HW_ASSERT(len, "len is nullptr");
#pragma endregion
    static const uint8_t kFrameHeader[3] = {0xaa, 0xbb, 0xcc};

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
