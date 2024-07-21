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
class DartComm : public hw_comm::Transmitter, public hw_comm::Receiver
{
   public:
    typedef hello_world::OfflineChecker OfflineChecker;

    explicit DartComm(uint32_t offline_thres = 10) : oc_(offline_thres) {};
    ~DartComm() = default;
    static DartComm* getInstance()
    {
        static DartComm dart_comm_ins;
        return &dart_comm_ins;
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

    /// @brief 需要自己转换为WorkingMode
    uint8_t getLowWorkingMode(void) const { return low_working_mode_; }
    hw_rc::SwitchState rc_l_switch(void) { return rc_l_switch_; }
    hw_rc::SwitchState rc_r_switch(void) { return rc_r_switch_; }
    //* update data *//
    void updateWorkingStep(uint8_t working_step) { working_step_ = working_step; }

   private:
    const uint32_t kCanRxID = 0x301;
    const uint32_t kCanTxID = 0x300;
    uint8_t low_working_mode_ = 0;
    uint8_t working_step_ = 0;
    size_t len_ = 8;
    uint8_t encode_fail_cnt_ = 0;
    uint8_t encode_success_cnt_ = 0;
    OfflineChecker oc_;
    hw_rc::SwitchState rc_l_switch_ = hw_rc::SwitchState::kErr;
    hw_rc::SwitchState rc_r_switch_ = hw_rc::SwitchState::kErr;
    bool is_pump_open_ = false;
    bool mouse_l_btn_ = false;
    bool is_ore_catched_ = false;
    bool mouse_r_btn_ = false;
    bool is_update_ = false;
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart
#endif /* ENGINEER_CANOPY_ENGINEER_COMPONENTS_HARDWARE_COMM_CANOPY_COMM_HPP_ */
