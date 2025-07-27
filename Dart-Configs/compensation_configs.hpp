/*
 * @Author: distroyer of the world 3210101752@zju.edu.cn
 * @Date: 2024-07-27 01:24:52
 * @LastEditors: distroyer of the world 3210101752@zju.edu.cn
 * @LastEditTime: 2024-07-28 01:50:14
 * @FilePath: \Dart2024\Dart-Configs\compensation_configs.hpp
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/**
 *******************************************************************************
 * @file      : compensation_configs.hpp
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
#ifndef DART_CONFIGS_COMPENSATION_CONFIGS_HPP_
#define DART_CONFIGS_COMPENSATION_CONFIGS_HPP_

#ifndef USEGRAD
#define USEGRAD 0
#define USECOMPEN 1
#define NOWING_TEST 0

#define DOUBLESHOOT 1
#define TRIPSHOOT 0
#define QUADSHOOT 0

#define COMP_TESTING 1

#define LEDON 0
#endif // !USEGRAD

/* Includes ------------------------------------------------------------------*/
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/

static const float kGrad = 2.5f;                    ///< 梯度测试补偿 (单位mm)
static const float kScrewHeightCompensation = 4.0f; ///< 皮筋疲劳补偿 (单位mm)

static const float kNowingCompensation = 60.0f;       ///< 无控镖补偿 (单位mm)
static const float kNowingGrad = 10.0f;       ///< 无控镖梯度 (单位mm)

static const float kRandomCompensation = 2.5f;      ///< 随机靶补偿
static const float kMove2YawLhs = 0.01183;          ///< 随机靶移动到左边yaw的偏差值
static const float kMove2YawRhs = 0.01111;          ///< 随机靶移动到右边yaw的偏差值

/* Exported function prototypes ----------------------------------------------*/

#endif /* DART_CONFIGS_COMPENSATION_CONFIGS_HPP_ */
