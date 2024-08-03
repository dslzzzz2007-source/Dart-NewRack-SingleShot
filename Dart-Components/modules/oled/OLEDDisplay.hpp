/*
 * @Author: distroyer of the world 3210101752@zju.edu.cn
 * @Date: 2024-07-19 07:50:25
 * @LastEditors: distroyer of the world 3210101752@zju.edu.cn
 * @LastEditTime: 2024-07-19 08:41:54
 * @FilePath: \dartrack1\Resources\oled\inc\OLEDDisplay.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef _OLEDDISPLAY_H_
#define _OLEDDISPLAY_H_

#include "stm32f4xx_hal.h"
#include "oled.hpp"
#include "oledfont.hpp"
#include "adc.h"

#define OLED_BUTTON_UNPRESSED_UPPER 4135
#define OLED_BUTTON_UNPRESSED_LOWER 3935
#define OLED_BUTTON_MID_UPPER 200
#define OLED_BUTTON_MID_LOWER 0
#define OLED_BUTTON_UP_UPPER 2560
#define OLED_BUTTON_UP_LOWER 2360
#define OLED_BUTTON_DOWN_UPPER 3469
#define OLED_BUTTON_DOWN_LOWER 3069
#define OLED_BUTTON_LEFT_UPPER 971
#define OLED_BUTTON_LEFT_LOWER 771
#define OLED_BUTTON_RIGHT_UPPER 1829
#define OLED_BUTTON_RIGHT_LOWER 1629

#define OLED_REFRESH_PERIOD 2       // 刷新周期
#define OLED_BUTTON_CHANGE_PERIOD 40// 防抖时间
#define OLED_PAGE_PERIOD 2000        // 非查看界面停留时间
#define OLED_SETMODE_PERIOD 2000     // 进入设置界面按键时间
#define OLED_COMMIT_FACTORY_RESET_PERIOD 1000  // 确认恢复出厂设置按键时间
#define OLED_LASER_PERIOD 100       // 激光操作按键时间
#define OLED_STATE_PERIOD 500       // 报错时间

#define OLED_PERIOD_UPPER_LIMIT 32767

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

extern OLED_t oled;

#ifdef __cplusplus 
extern "C" {
#endif  //__cplusplus

void OLEDDisplayInit(void);
void OLEDDisplay(void);
void OLED_ReadButton(void);
void OLED_TimIsr(void);

#ifdef __cplusplus
}
#endif  //__cplusplus

#endif
