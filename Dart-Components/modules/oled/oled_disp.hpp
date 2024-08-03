/**
 *******************************************************************************
 * @file      : oled_disp.hpp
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
#ifndef DART_COMPONENTS_OLED_DISP_HPP_
#define DART_COMPONENTS_OLED_DISP_HPP_

/* Includes ------------------------------------------------------------------*/
#include "adc.h"
#include "oled.hpp"
#include "oled_font.hpp"
#include "stm32f4xx_hal.h"
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
typedef enum {
    UNPRESSED = 0,
    BUTTON_MID,
    BUTTON_UP,
    BUTTON_DOWN,
    BUTTON_LEFT,
    BUTTON_RIGHT
} OLED_Button_t;

typedef enum {
    OLED_MAIN_CHECKOUT = 0,
    OLED_SETUP_LIST,
    OLED_SET_OUTPOST_SPEED,
    OLED_SET_OUTPOST_ANGLE,
    OLED_SET_BASE_SPEED,
    OLED_SET_BASE_ANGLE,
    OLED_FACTORY_RESET,
    OLED_SETUP_ERROR,
    OLED_SETUP_SUCCESS
} OLED_Page_t;

typedef enum {
    OLED_MODE_CHECKOUT = 0,
    OLED_MODE_SETUP
} OLED_Mode_t;

typedef struct {
    // 按键
    OLED_Button_t button, last_button, last_valid_button;
    uint16_t button_count;
    // 屏幕
    OLED_Page_t page, last_page;
    uint16_t page_count;
    uint16_t refresh_count;
    uint8_t cursor_row;
    uint8_t cursor_colum;
    OLED_Mode_t mode;
    uint16_t state_count;
} OLED_t;

/* Exported variables --------------------------------------------------------*/
extern OLED_t oled;
/* Exported function prototypes ----------------------------------------------*/
void OledDispInit(void);
void OledDisp(void);

#endif /* DART_COMPONENTS_OLED_DISP_HPP_ */