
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
#ifndef HARDWARE_COMM_LASER_COMM_HPP_
#define HARDWARE_COMM_LASER_COMM_HPP_

/* Includes ------------------------------------------------------------------*/
#include <cstdint>

#include "DT7.hpp"
#include "allocator.hpp"
#include "assert.hpp"
#include "base.hpp"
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
class LaserComm : public hw_comm::Transmitter, public hw_comm::Receiver
{
   public:
    typedef hello_world::OfflineChecker OfflineChecker;

    explicit LaserComm(uint32_t offline_thres = 10) : oc_(offline_thres) {};
    ~LaserComm() = default;
    static LaserComm* getInstance()
    {
        static LaserComm laser_comm_ins;
        return &laser_comm_ins;
    }

    virtual uint32_t txId(void) const override { return kCanTxID; };
    virtual uint32_t rxId(void) const override { return kCanRxID; };
    virtual void txSuccessCb(void) override { encode_success_cnt_++; }
    virtual bool encode(size_t& len, uint8_t* data) override;
    virtual bool decode(size_t len, const uint8_t* data) override;
    bool isOffline(void) { return oc_.isOffline(); }
    virtual void txCpltCb(void) {};
    virtual bool isUpdate(void) const { return is_update_; };
    virtual void clearUpdateFlag(void) { is_update_ = false; };
    virtual void registerUpdateCallback(pUpdateCallback cb) {};

    //* update *//
    void updateDoorStatus();

    //* get data *//
    bool isGreenlightDetected(void) const { return is_greenlight_detected_; }
    bool isDoorOpen(void) const { return is_door_open_; }

   private:
    const uint32_t kCanRxID = 0x301;
    const uint32_t kCanTxID = 0x300;
    uint8_t low_working_mode_ = 0;
    size_t len_ = 8;
    uint8_t encode_fail_cnt_ = 0;
    uint8_t encode_success_cnt_ = 0;
    uint8_t decode_fail_cnt_ = 0;
    uint8_t decode_success_cnt_ = 0;
    OfflineChecker oc_;
    bool is_greenlight_detected_ = false;
    bool is_update_ = false;
    bool is_door_open_ = false;
    uint16_t dist_ = 0;  ///< 距离函数
    uint16_t amp_ = 0;   ///< 信号强度
    uint16_t temp_ = 0;  ///< 温度
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart
#endif /* ENGINEER_CANOPY_ENGINEER_COMPONENTS_HARDWARE_COMM_CANOPY_COMM_HPP_ */
