/**
 *******************************************************************************
 * @file      : canopy_comm.hpp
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
#ifndef HARDWARE_COMM_DART_COMM_HPP_
#define HARDWARE_COMM_DART_COMM_HPP_

/* Includes ------------------------------------------------------------------*/
#include <cstddef>
#include <cstdint>

#include "DT7.hpp"
#include "allocator.hpp"
#include "assert.hpp"
#include "base.hpp"
#include "crc8.hpp"
#include "offline_checker.hpp"
#include "rfr_official_pkgs.hpp"
#include "transmitter.hpp"

namespace hw_rc = hello_world::remote_control;
namespace hw_comm = hello_world::comm;
namespace dart
{

/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
class DartComm : public hw_comm::Transmitter, public hw_comm::Receiver
{
   public:
    typedef hello_world::OfflineChecker OfflineChecker;
    static constexpr size_t kTxDataLen = 12;

    explicit DartComm(uint32_t offline_thres = 100) : oc_(offline_thres) {};
    ~DartComm() = default;
    static DartComm* getInstance()
    {
        static DartComm dart_comm_ins;
        return &dart_comm_ins;
    }

    virtual uint32_t txId(void) const override { return kTxID; };
    virtual uint32_t rxId(void) const override { return kRxID; };
    virtual void txSuccessCb(void) override { encode_success_cnt_++; }
    virtual bool encode(size_t& len, uint8_t* data) override;
    virtual bool decode(size_t len, const uint8_t* data, uint32_t rx_id) override;
    bool isOffline(void) { return oc_.isOffline(); }
    bool isValid(void) { return is_valid_; }
    virtual void txCpltCb(void) {};
    virtual bool isUpdate(void) const { return is_update_; };
    virtual void clearUpdateFlag(void) { is_update_ = false; };
    virtual void registerUpdateCallback(pUpdateCallback cb) {};
    virtual const RxIds &rxIds(void) const override {return rx_ids_;}

    //* get data *//
    float getTargetYaw(void) const { return target_yaw_; }
    float getTargetPitch(void) const { return target_pitch_; }
    bool isGreenlightDetected(void) const { return is_greenlight_detected_; }

    void setRefereeData(uint8_t game_progress,
                        uint8_t dart_launch_opening_status,
                        uint16_t latest_launch_cmd_time,
                        uint8_t dart_remaining_time,
                        uint8_t last_hit_target,
                        uint8_t recent_hit_count,
                        uint8_t selected_hit_target);

   private:
    const uint32_t kRxID = 0x0;
    const uint32_t kTxID = 0x0;
    RxIds rx_ids_ = {0};
    uint8_t low_working_mode_ = 0;
    size_t len_ = 8;
    uint8_t encode_fail_cnt_ = 0;
    uint32_t encode_success_cnt_ = 0;
    uint8_t decode_fail_cnt_ = 0;
    uint32_t decode_success_cnt_ = 0;
    OfflineChecker oc_ = OfflineChecker(100);
    bool is_greenlight_detected_ = false;
    bool is_update_ = false;
    bool is_valid_ = false;
    float target_yaw_ = 0;
    float target_pitch_ = 0;

    uint8_t tx_data_buffer_[kTxDataLen] = {0};
    uint8_t game_progress_ = 0;
    uint8_t dart_launch_opening_status_ = 1;
    uint16_t latest_launch_cmd_time_ = 0;
    uint8_t dart_remaining_time_ = 0;
    uint8_t last_hit_target_ = 0;
    uint8_t recent_hit_count_ = 0;
    uint8_t selected_hit_target_ = 0;
    hello_world::tools::crc8_check crc8_;
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart
#endif /* ENGINEER_CANOPY_ENGINEER_COMPONENTS_HARDWARE_COMM_CANOPY_COMM_HPP_ */
