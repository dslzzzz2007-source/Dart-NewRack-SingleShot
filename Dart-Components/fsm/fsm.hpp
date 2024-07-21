/**
 *******************************************************************************
 * @file      : fsm.hpp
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
#ifndef DART_COMPONENTS_FSM_HPP_
#define DART_COMPONENTS_FSM_HPP_

/* Includes ------------------------------------------------------------------*/
#include <cstdint>
#include <string>

#include "allocator.hpp"
#include "tick.hpp"
namespace dart
{
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
class Fsm : public hello_world::MemMgr
{
   public:
    // 整车状态
    enum WorkState : uint8_t {
        kWorkStateDead,          ///< 死亡状态
        kWorkStateResurrection,  ///< 复活状态
        kWorkStateWorking,       ///< 工作状态
    };

    // 控制模式
    enum CtrlMode : uint8_t {
        kCtrlModeManual,  ///< 手动控制模式
        kCtrlModeAuto,    ///< 自动控制模式
    };

    // 手动控制源
    // TODO:
    enum ManualCtrlSrc : uint8_t {
        kManualCtrlByRc,  ///< 遥控器操控
        kManualCtrlByKb,  ///< 键盘操控
    };
    static std::string WorkStateToStr(WorkState state)
    {
        if (state == WorkState::kWorkStateDead)
            return "Dead";
        if (state == WorkState::kWorkStateResurrection)
            return "Resurrection";
        if (state == WorkState::kWorkStateWorking)
            return "Working";
        return "ErrWS";
    };

    static std::string CtrlModeToStr(CtrlMode mode)
    {
        if (mode == CtrlMode::kCtrlModeManual)
            return "Manual";
        if (mode == CtrlMode::kCtrlModeAuto)
            return "Auto";
        return "ErrCM";
    };

    static std::string ManualCtrlSrcToStr(ManualCtrlSrc src)
    {
        if (src == kManualCtrlByRc)
            return "Rc";
        if (src == kManualCtrlByKb)
            return "Kb";
        return "ErrMCS";
    };

    static std::string CtrlModeSrcToStr(CtrlMode mode, ManualCtrlSrc src)
    {
        if (mode == CtrlMode::kCtrlModeManual)
            return ManualCtrlSrcToStr(src);
        if (mode == CtrlMode::kCtrlModeAuto)
            return CtrlModeToStr(mode);
        return "ErrCM";
    };

    std::string getWorkStateStr() const { return WorkStateToStr(work_state_); };
    std::string getCtrlModeStr() const { return CtrlModeToStr(ctrl_mode_); };
    std::string getManualCtrlSrcStr() const { return ManualCtrlSrcToStr(manual_ctrl_src_); };
    std::string getCtrlModeSrcStr() const { return CtrlModeSrcToStr(ctrl_mode_, manual_ctrl_src_); };
    virtual std::string getWorkingModeStr() const { return "ErrWM"; };

    WorkState getWorkState() { return work_state_; };
    CtrlMode getCtrlMode() { return ctrl_mode_; };
    ManualCtrlSrc getManualCtrlSrc() { return manual_ctrl_src_; };

    // 接口函数
    virtual WorkState work_state() const { return work_state_; };
    virtual CtrlMode ctrl_mode() const { return ctrl_mode_; };
    virtual ManualCtrlSrc manual_ctrl_src() const { return manual_ctrl_src_; };
    virtual WorkState last_work_state() const { return last_work_state_; };
    virtual CtrlMode last_ctrl_mode() const { return last_ctrl_mode_; };
    virtual ManualCtrlSrc last_manual_ctrl_src() const { return last_manual_ctrl_src_; };

    // 工具函数
    uint32_t getCurrentTickMs() const { return hello_world::tick::GetTickMs(); };

   protected:
    // 工具函数
    void setWorkState(WorkState state)
    {
        if (state != work_state_) {
            last_work_state_ = work_state_;
            work_state_ = state;
        }
    };

    void setCtrlMode(CtrlMode mode)
    {
        if (mode != ctrl_mode_) {
            last_ctrl_mode_ = ctrl_mode_;
            ctrl_mode_ = mode;
        }
    };

    void setManualCtrlSrc(ManualCtrlSrc src)
    {
        if (src != manual_ctrl_src_) {
            last_manual_ctrl_src_ = manual_ctrl_src_;
            manual_ctrl_src_ = src;
        }
    };

    WorkState work_state_ = WorkState::kWorkStateDead;       ///< 工作状态
    WorkState last_work_state_ = WorkState::kWorkStateDead;  ///< 上一工作状态
    CtrlMode ctrl_mode_ = CtrlMode::kCtrlModeManual;         ///< 控制模式
    CtrlMode last_ctrl_mode_ = CtrlMode::kCtrlModeManual;    ///< 上一控制模式
    ManualCtrlSrc manual_ctrl_src_ = kManualCtrlByRc;        ///< 手动控制源
    ManualCtrlSrc last_manual_ctrl_src_ = kManualCtrlByRc;   ///< 上一手动控制源
    static constexpr float kCtrlPeriod = 0.002f;             ///< 控制周期，单位 s;
};

/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/

}  // namespace dart

#endif /* ENGINEER_CANOPY_ENGINEER_COMPONENTS_FSM_HPP_ */
