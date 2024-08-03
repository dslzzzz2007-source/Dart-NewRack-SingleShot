/**
 *******************************************************************************
 * @file      : oled_disp.cpp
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
#include "oled_disp.hpp"

#include "basic_configs.hpp"
#include "dart_comm.hpp"
/* Private macro -------------------------------------------------------------*/
/* Private constants ---------------------------------------------------------*/
/* Private types -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
OLED_t oled;
static uint8_t oled_str[9] = {" 0000.00"};
extern dart::DartComm *dart_comm_ptr;
/* External variables --------------------------------------------------------*/
/* Exported function prototypes ----------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
static void _floatToString(float input, uint8_t *str);

/**
 * @brief       oled init
 * @arg         None
 * @retval       None
 * @note        None
 */
void OledDispInit(void)
{
    oled.button = oled.last_button = UNPRESSED;
    oled.button_count = 0;
    oled.page = oled.last_page = OLED_MAIN_CHECKOUT;
    oled.page_count = 0;
    oled.cursor_row = 0;    // TODO
    oled.cursor_colum = 0;  // TODO
    oled.mode = OLED_MODE_CHECKOUT;
    oled.state_count = 0;
    oled_init();
    oled_clear(Pen_Clear);
    oled_LOGO();
    oled_refresh_gram();
}

void OledDisp(void)
{
    const float kRefreshPeriod = 0.10;

    static float refresh_tick = 0;
    refresh_tick += kCtrlPeriodTim2;

    if (refresh_tick >= kRefreshPeriod) {
        refresh_tick = 0;
        oled_clear(Pen_Clear);
        oled_showstring(1, 1, (uint8_t *)"Yaw:");
        if (dart_comm_ptr) {
            _floatToString(dart_comm_ptr->getTargetYaw() * 1000, oled_str);
        } else {
            _floatToString(0.0f, oled_str);
        }
        oled_showstring(1, 11, oled_str);

        oled_refresh_gram();
    }
}

static void _floatToString(float input, uint8_t *str)
{
    if (input >= 10000 || input <= -10000) {
        str[0] = 'e';
        str[1] = 'x';
        str[2] = 'c';
        str[3] = 'e';
        str[4] = 'e';
        str[5] = 'd';
        str[6] = 'e';
        str[7] = 'd';
    } else {
        int a;
        char flag = 0;
        if (input < 0) {
            str[0] = '-';
            input = -input;
            flag = 1;
        } else
            str[0] = ' ';
        a = (int)input;
        str[1] = a / 1000 == 0 ? ' ' : a / 1000 + '0';
        str[2] = a % 1000 / 100 == 0 && str[1] == ' ' ? ' ' : a % 1000 / 100 + '0';
        str[3] = a % 100 / 10 == 0 && str[2] == ' ' ? ' ' : a % 100 / 10 + '0';
        str[4] = a % 10 + '0';
        str[5] = '.';
        str[6] = (int)((input - a) * 10) + '0';
        str[7] = (int)((input - a) * 100) % 10 + '0';
        if (flag == 1) {
            for (int i = 1; i < 4; i++) {
                if (str[i] == ' ') {
                    str[i - 1] = ' ';
                    str[i] = '-';
                } else
                    break;
            }
        }
    }
}
