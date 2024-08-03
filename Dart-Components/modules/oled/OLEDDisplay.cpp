#include "OLEDDisplay.hpp"
#include "dart_comm.hpp"

static void _floatToString(float input, uint8_t *str);
static void _oledMainCheckoutCall(void);
static void _oledSetupListCall(void);
static void _oledSetOutpostSpeedCall(void);
static void _oledSetOutpostAngleCall(void);
static void _oledSetBaseSpeedCall(void);
static void _oledSetBasesAngleCall(void);
static void _oledFactoryResetCall(void);
static void _oledErrorCall(void);
static void _oledSuccessCall(void);

OLED_t oled;
static uint8_t oled_str[9] = {" 0000.00"};
uint32_t oled_button_raw, oled_logo_count;
uint8_t oled_button_debug, oled_page_debug;
float tmp_data;
extern dart::DartComm *dart_comm_ptr;

/***********************************************************************************/
enum Stage_t
{
    ORIGIN = 0,
    TRANS1ST,
    LAUNCH1ST,
    TRANS2ND,
    LAUNCH2ND,
    BACK,
    CHANGE,
    TRANS3RD,
    LAUNCH3RD,
    TRANS4TH,
    LAUNCH4TH,
    BACK1,
    END
};

enum TarObj_t
{
    OUTPOST = 0,
    BASE
};

float tar_outpost_speed, tar_base_speed;
float friction_pulley_tarspeed;
float friction_pulley_output[6];
uint16_t friction_pulley_count = 0; // 发射完持续一段时间后摩擦轮停转
uint8_t friction_pulley_flag = 0;   // 发射完开始计时标志，1为开始计时，0为不计时

enum TarObj_t tar_obj;
enum Stage_t stage, laststage;
/***********************************************************************************/

void OLEDDisplayInit(void)
{
    oled.button = oled.last_button = UNPRESSED;
    oled.button_count = 0;
    oled.page = oled.last_page = OLED_MAIN_CHECKOUT;
    oled.page_count = 0;
    oled.cursor_row = 0;   // TODO
    oled.cursor_colum = 0; // TODO
    oled.mode = OLED_MODE_CHECKOUT;
    oled.state_count = 0;
    oled_logo_count = 0;
    oled_init();
    oled_clear(Pen_Clear);
    oled_LOGO();
    oled_refresh_gram();
}

void OLEDDisplay(void)
{
    if (oled_logo_count < 200)
    {
        oled_logo_count++;
        oled_clear(Pen_Clear);
        oled_LOGO();
        oled_refresh_gram();
        return;
    } // 初始化显示RoboMaster logo
    oled_page_debug = (uint8_t)oled.page;

    if (oled.page != oled.last_page)
        oled.page_count = 0;
    // else if(oled.page_count < OLED_PERIOD_UPPER_LIMIT && oled.page != OLED_MAIN_CHECKOUT)
    //     oled.page_count ++;

    switch (oled.page)
    {
    case OLED_MAIN_CHECKOUT:
        _oledMainCheckoutCall();
        break;

    case OLED_SETUP_LIST:
        _oledSetupListCall();
        break;

    case OLED_SET_OUTPOST_SPEED:
        _oledSetOutpostSpeedCall();
        break;

    case OLED_SET_OUTPOST_ANGLE:
        _oledSetOutpostAngleCall();
        break;

    case OLED_SET_BASE_SPEED:
        _oledSetBaseSpeedCall();
        break;

    case OLED_SET_BASE_ANGLE:
        _oledSetBasesAngleCall();
        break;

    case OLED_FACTORY_RESET:
        _oledFactoryResetCall();
        break;

    case OLED_SETUP_ERROR:
        _oledErrorCall();
        break;

    case OLED_SETUP_SUCCESS:
        _oledSuccessCall();
        break;
    }
}

void OLED_ReadButton(void)
{
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 100);
    if (HAL_IS_BIT_SET(HAL_ADC_GetState(&hadc1), HAL_ADC_STATE_REG_EOC))
    {
        oled_button_raw = HAL_ADC_GetValue(&hadc1);
        oled.last_button = oled.button;
        if (oled.button_count > OLED_BUTTON_CHANGE_PERIOD)
            oled.last_valid_button = oled.button;
        if (oled_button_raw < OLED_BUTTON_MID_UPPER && oled_button_raw >= OLED_BUTTON_MID_LOWER)
        {
            oled.button = BUTTON_MID;
        }
        else if (oled_button_raw < OLED_BUTTON_UP_UPPER && oled_button_raw > OLED_BUTTON_UP_LOWER)
        {
            oled.button = BUTTON_UP;
        }
        else if (oled_button_raw < OLED_BUTTON_DOWN_UPPER && oled_button_raw > OLED_BUTTON_DOWN_LOWER)
        {
            oled.button = BUTTON_DOWN;
        }
        else if (oled_button_raw < OLED_BUTTON_LEFT_UPPER && oled_button_raw > OLED_BUTTON_LEFT_LOWER)
        {
            oled.button = BUTTON_LEFT;
        }
        else if (oled_button_raw < OLED_BUTTON_RIGHT_UPPER && oled_button_raw > OLED_BUTTON_RIGHT_LOWER)
        {
            oled.button = BUTTON_RIGHT;
        }
        else
        {
            oled.button = UNPRESSED;
        }
        if (oled.button != oled.last_button)
            oled.button_count = 0;
        else if (oled.button_count < OLED_PERIOD_UPPER_LIMIT)
            oled.button_count++;

        oled_button_debug = (uint8_t)oled.button;
    }
}

static void _floatToString(float input, uint8_t *str)
{
    if (input >= 10000 || input <= -10000)
    {
        str[0] = 'e';
        str[1] = 'x';
        str[2] = 'c';
        str[3] = 'e';
        str[4] = 'e';
        str[5] = 'd';
        str[6] = 'e';
        str[7] = 'd';
    }
    else
    {
        int a;
        char flag = 0;
        if (input < 0)
        {
            str[0] = '-';
            input = -input;
            flag = 1;
        }
        else
            str[0] = ' ';
        a = (int)input;
        str[1] = a / 1000 == 0 ? ' ' : a / 1000 + '0';
        str[2] = a % 1000 / 100 == 0 && str[1] == ' ' ? ' ' : a % 1000 / 100 + '0';
        str[3] = a % 100 / 10 == 0 && str[2] == ' ' ? ' ' : a % 100 / 10 + '0';
        str[4] = a % 10 + '0';
        str[5] = '.';
        str[6] = (int)((input - a) * 10) + '0';
        str[7] = (int)((input - a) * 100) % 10 + '0';
        if (flag == 1)
        {
            for (int i = 1; i < 4; i++)
            {
                if (str[i] == ' ')
                {
                    str[i - 1] = ' ';
                    str[i] = '-';
                }
                else
                    break;
            }
        }
    }
}

static void _oledMainCheckoutCall(void)
{
    if (oled.page != oled.last_page)
    {
        // Init todo
        oled.mode = OLED_MODE_CHECKOUT;
        oled.last_page = oled.page;
        oled.button_count = 0;
    }

    // 屏幕显示
    if (!oled.refresh_count)
    {
        oled.refresh_count = OLED_REFRESH_PERIOD;

        oled_clear(Pen_Clear);
        // if(tar_obj == OUTPOST){
        //     oled_showstring(0, 1, (uint8_t*)"O_Speed:");
        //     _floatToString(tar_outpost_speed, oled_str);
        // }
        // else {
        //     oled_showstring(0, 1, (uint8_t*)"B_Speed:");
        //     _floatToString(tar_base_speed, oled_str);
        // }
        // oled_showstring(0, 11, oled_str);

        oled_showstring(1, 1, (uint8_t *)"Yaw:");
        if (dart_comm_ptr)
        {
            _floatToString(dart_comm_ptr->getTargetYaw() * 100.0f, oled_str);
        }
        else
        {
            _floatToString(0.0f, oled_str);
        }
        oled_showstring(1, 11, oled_str);

        // oled_showstring(2, 1, (uint8_t*)"greenlight detected:");
        // _floatToString(greenlight_detected_flag, oled_str);
        // oled_showstring(2, 11, oled_str);

        // oled_showstring(3, 1, (uint8_t*)"Distance:");
        // //_floatToString(field_distance, oled_str);
        // oled_showstring(3, 11, oled_str);

        // oled_showstring(4, 1, (uint8_t*)"x_off:");
        // //_floatToString(x_offset, oled_str);
        // oled_showstring(4, 11, oled_str);

        oled_refresh_gram();
    }
    else
    {
        oled.refresh_count--;
    }

    // if(oled.button_count >= OLED_LASER_PERIOD){
    //     if(oled_button_debug == 2)
    //         HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, GPIO_PIN_SET); // 向上拨开启红点激光器
    //     else if(oled_button_debug == 3)
    //         HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, GPIO_PIN_RESET); // 向下拨关闭红点激光器
    // }

    // 等待切换
    if (oled.button_count >= OLED_SETMODE_PERIOD && oled.button == BUTTON_MID)
    {
        oled.page = OLED_SETUP_LIST;
    }
}

static void _oledSetupListCall(void)
{
    if (oled.page != oled.last_page)
    {
        // Init todo
        oled.mode = OLED_MODE_CHECKOUT;
        oled.button_count = 0;
        if (oled.last_page == OLED_MAIN_CHECKOUT)
            oled.cursor_row = 0;
        oled.last_page = oled.page;
    }

    oled_clear(Pen_Clear);
    oled_showstring(0, 1, (uint8_t *)"OutPost Speed");
    oled_showstring(1, 1, (uint8_t *)"OutPost Angle");
    oled_showstring(2, 1, (uint8_t *)"Base Speed");
    oled_showstring(3, 1, (uint8_t *)"Base Angle");
    oled_showstring(4, 1, (uint8_t *)"Factory Reset");
    oled_showstring(oled.cursor_row, 18, (uint8_t *)"<<");
    oled_refresh_gram();

    if (oled.button_count > OLED_BUTTON_CHANGE_PERIOD && oled.button != oled.last_valid_button)
    {
        if (oled.button == BUTTON_UP)
        {
            if (oled.cursor_row > 0)
                oled.cursor_row--;
        }
        else if (oled.button == BUTTON_DOWN)
        {
            if (oled.cursor_row < 4)
                oled.cursor_row++;
        }
        else if (oled.last_valid_button != BUTTON_MID && oled.button == BUTTON_MID)
        {
            switch (oled.cursor_row)
            {
            case 0:
                oled.page = OLED_SET_OUTPOST_SPEED;
                break;
            case 1:
                oled.page = OLED_SET_OUTPOST_ANGLE;
                break;
            case 2:
                oled.page = OLED_SET_BASE_SPEED;
                break;
            case 3:
                oled.page = OLED_SET_BASE_ANGLE;
                break;
            case 4:
                oled.page = OLED_FACTORY_RESET;
                break;
            default:
                break;
            }
            oled.mode = OLED_MODE_SETUP;
        }
    }
    else if (oled.button_count > OLED_PAGE_PERIOD && oled.button == UNPRESSED)
    {
        oled.page = OLED_MAIN_CHECKOUT;
    }
}

static void _oledSetOutpostSpeedCall(void)
{
    if (oled.page != oled.last_page)
    {
        // Init todo
        tmp_data = tar_outpost_speed;
        oled.button_count = 0;
        oled.last_page = oled.page;
    }

    oled_clear(Pen_Clear);

    oled_showstring(0, 1, (uint8_t *)"Outpost Speed:");
    if (tar_obj == OUTPOST)
        oled_drawline(5, 15, 70, 15, Pen_Write);
    //_floatToString(tar_outpost_speed, oled_str);
    oled_showstring(2, 5, oled_str);

    oled_showstring(4, 1, (uint8_t *)"Distance:");
    //_floatToString(field_distance, oled_str);
    oled_showstring(4, 11, oled_str);

    oled_refresh_gram();

    //     if(oled.button_count >= OLED_BUTTON_CHANGE_PERIOD) {
    //         if(oled.button == BUTTON_UP) {
    //             if(tar_outpost_speed < FRICTION_PULLEY_UPPER) tar_outpost_speed += 0.01;
    //         }
    //         else if(oled.button == BUTTON_DOWN) {
    //             if(tar_outpost_speed > FRICTION_PULLEY_LOWER) tar_outpost_speed -= 0.01;
    //         }
    //         else if(oled.last_valid_button != oled.button && oled.button == BUTTON_MID){
    //             if(1
    // #ifdef USE_FLASH
    //             &&DartFlashWrite(tar_outpost_speed, FLASH_OUTPOST_SPEED) != -1
    // #endif
    //             ){
    //                 oled.state_count = OLED_STATE_PERIOD;
    //                 oled.page = OLED_SETUP_SUCCESS;
    //             }
    //             else {
    //                 oled.state_count = OLED_STATE_PERIOD;
    //                 oled.page = OLED_SETUP_ERROR;
    //             }
    //         }

    //         else if(oled.button_count > OLED_SETMODE_PERIOD && oled.button == UNPRESSED){
    //             tar_outpost_speed = tmp_data;
    //             oled.page = OLED_SETUP_LIST;
    //         }
    //     }
}

static void _oledSetOutpostAngleCall(void)
{
    if (oled.page != oled.last_page)
    {
        // Init todo
        // tmp_data = pose_yaw_outpost_tarangle;
        oled.button_count = 0;
        oled.last_page = oled.page;
    }

    oled_clear(Pen_Clear);

    oled_showstring(0, 1, (uint8_t *)"Outpost Angle:");
    if (tar_obj == OUTPOST)
        oled_drawline(5, 15, 70, 15, Pen_Write);
    //_floatToString(pose_yaw_outpost_tarangle, oled_str);
    oled_showstring(2, 5, oled_str);

    oled_showstring(4, 1, (uint8_t *)"x_off:");
    //_floatToString(x_offset, oled_str);
    oled_showstring(4, 11, oled_str);

    oled_refresh_gram();

    // if(oled.button_count >= OLED_BUTTON_CHANGE_PERIOD) {
    //     if(rc.sw1 == 2) pose_yaw_outpost_tarangle = pose_yaw_tarangle;

    //     if(oled.last_valid_button != oled.button && oled.button == BUTTON_MID){
    //         if(1){
    //             oled.state_count = OLED_STATE_PERIOD;
    //             oled.page = OLED_SETUP_SUCCESS;
    //         }
    //         else {
    //             oled.state_count = OLED_STATE_PERIOD;
    //             oled.page = OLED_SETUP_ERROR;
    //         }
    //     }

    //     else if(rc.sw1 == 3 && rc.last_sw1 == 2){
    //         pose_yaw_outpost_tarangle = tmp_data;
    //         // yaw_manual_pid_2_loop.resetData(&yaw_manual_pid_2_loop);
    //         oled.page = OLED_SETUP_LIST;
    //         // pose_yaw_output = 0;
    //     }
    // }
}

static void _oledSetBaseSpeedCall(void)
{
    if (oled.page != oled.last_page)
    {
        // Init todo
        tmp_data = tar_base_speed;
        oled.button_count = 0;
        oled.last_page = oled.page;
    }

    oled_clear(Pen_Clear);

    oled_showstring(0, 1, (uint8_t *)"Base Speed:");
    if (tar_obj == BASE)
        oled_drawline(5, 15, 70, 15, Pen_Write);
    _floatToString(tar_base_speed, oled_str);
    oled_showstring(2, 5, oled_str);

    oled_showstring(4, 1, (uint8_t *)"Distance:");
    //_floatToString(field_distance, oled_str);
    oled_showstring(4, 11, oled_str);

    oled_refresh_gram();

    //     if(oled.button_count >= OLED_BUTTON_CHANGE_PERIOD) {
    //         if(oled.button == BUTTON_UP) {
    //             if(tar_base_speed < FRICTION_PULLEY_UPPER) tar_base_speed += 0.01;
    //         }
    //         else if(oled.button == BUTTON_DOWN) {
    //             if(tar_base_speed > FRICTION_PULLEY_LOWER) tar_base_speed -= 0.01;
    //         }
    //         else if(oled.last_valid_button != oled.button && oled.button == BUTTON_MID){
    //             if(1
    // #ifdef USE_FLASH
    //             && DartFlashWrite(tar_base_speed, FLASH_BASE_SPEED) != -1
    // #endif
    //             ){
    //                 oled.state_count = OLED_STATE_PERIOD;
    //                 oled.page = OLED_SETUP_SUCCESS;
    //             }
    //             else {
    //                 oled.state_count = OLED_STATE_PERIOD;
    //                 oled.page = OLED_SETUP_ERROR;
    //             }
    //         }

    //         else if(oled.button_count > OLED_SETMODE_PERIOD && oled.button == UNPRESSED){
    //             tar_base_speed = tmp_data;
    //             oled.page = OLED_SETUP_LIST;
    //         }
    //     }
}

static void _oledSetBasesAngleCall(void)
{
    if (oled.page != oled.last_page)
    {
        // Init todo
        oled.button_count = 0;
        oled.last_page = oled.page;
        // tmp_data = pose_yaw_base_tarangle;
    }

    oled_clear(Pen_Clear);

    oled_showstring(0, 1, (uint8_t *)"Base Angle:");
    if (tar_obj == BASE)
        oled_drawline(5, 15, 70, 15, Pen_Write);
    //_floatToString(pose_yaw_base_tarangle, oled_str);
    oled_showstring(2, 5, oled_str);

    oled_showstring(4, 1, (uint8_t *)"x_off:");
    //_floatToString(x_offset, oled_str);
    oled_showstring(4, 11, oled_str);

    oled_refresh_gram();

    //     if(rc.sw1 == 2) pose_yaw_base_tarangle = pose_yaw_tarangle;

    //     if(oled.button_count >= OLED_BUTTON_CHANGE_PERIOD) {
    //         if((oled.last_valid_button != oled.button && oled.button == BUTTON_MID)){
    //             if(1
    // #ifdef USE_FLASH
    //             && DartFlashWrite(pose_yaw_base_tarangle, FLASH_BASE_ANGLE) != -1
    // #endif
    //             ){
    //                 oled.state_count = OLED_STATE_PERIOD;
    //                 oled.page = OLED_SETUP_SUCCESS;
    //             }
    //             else {
    //                 oled.state_count = OLED_STATE_PERIOD;
    //                 oled.page = OLED_SETUP_ERROR;
    //             }
    //         }

    //         else if(rc.sw1 == 3 && rc.last_sw1 == 2){
    //             pose_yaw_base_tarangle = tmp_data;
    //             oled.page = OLED_SETUP_LIST;
    //             // yaw_manual_pid_2_loop.resetData(&yaw_manual_pid_2_loop);
    //             // pose_yaw_output = 0;
    //         }
    //     }
}

static void _oledFactoryResetCall(void)
{
    if (oled.page != oled.last_page)
    {
        // Init todo
        oled.button_count = 0;
        oled.last_page = oled.page;
    }

    oled_clear(Pen_Clear);
    oled_showstring(1, 2, (uint8_t *)"Sure to restore");
    oled_showstring(2, 2, (uint8_t *)"default setup ?");
    oled_refresh_gram();

    //     if(oled.button_count >= OLED_COMMIT_FACTORY_RESET_PERIOD && oled.button == BUTTON_MID){
    //         tar_outpost_speed = TAR_OUTPOST_VEL;
    //         pose_yaw_outpost_tarangle = YAW_OUTPOST_DEFAULT_ANGLE;
    //         tar_base_speed = TAR_BASE_VEL;
    //         pose_yaw_base_tarangle = YAW_BASE_DEFAULT_ANGLE;

    //         if(1
    // #ifdef USE_FLASH
    //         && DartFlashWrite(tar_outpost_speed, FLASH_OUTPOST_SPEED) != -1
    //         && DartFlashWrite(pose_yaw_outpost_tarangle, FLASH_OUTPOST_ANGLE) != -1
    //         && DartFlashWrite(tar_base_speed, FLASH_BASE_SPEED) != -1
    //         && DartFlashWrite(pose_yaw_base_tarangle, FLASH_BASE_ANGLE) != -1
    // #endif
    //         ){
    //             oled.state_count = OLED_STATE_PERIOD;
    //             oled.page = OLED_SETUP_SUCCESS;
    //         }
    //         else {
    //             oled.state_count = OLED_STATE_PERIOD;
    //             oled.page = OLED_SETUP_ERROR;
    //         }
    //     }
    //     else if(oled.button_count >= OLED_SETMODE_PERIOD && oled.button == UNPRESSED){
    //         oled.page = OLED_SETUP_LIST;
    //     }
}

static void _oledErrorCall(void)
{
    oled_clear(Pen_Clear);
    if (oled.state_count > 0)
    {
        oled_showstring(2, 5, (uint8_t *)"Flash Error");
        oled_drawline(16, 20, 106, 20, Pen_Write);
        oled_drawline(106, 20, 106, 40, Pen_Write);
        oled_drawline(106, 40, 16, 40, Pen_Write);
        oled_drawline(16, 40, 16, 20, Pen_Write);
        oled.state_count--;
    }
    else
        oled.page = OLED_SETUP_LIST;
    oled_refresh_gram();
}

static void _oledSuccessCall(void)
{
    oled_clear(Pen_Clear);
    if (oled.state_count > 0)
    {
        oled_showstring(2, 5, (uint8_t *)"Setup Success");
        oled_drawline(22, 20, 112, 20, Pen_Write);
        oled_drawline(112, 20, 112, 40, Pen_Write);
        oled_drawline(112, 40, 22, 40, Pen_Write);
        oled_drawline(22, 40, 22, 20, Pen_Write);
        oled.state_count--;
    }
    else
        oled.page = OLED_SETUP_LIST;
    oled_refresh_gram();
}

void OLED_TimIsr(void)
{
}
