#include "remote_control.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#define REMOTE_CONTROL_FRAME_SIZE 18u // 遥控器接收的buffer大小

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位
static uint8_t rc_frame_valid; // 只在通过完整帧校验后置位
static uint32_t rc_session;

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

/**
 * @brief 矫正遥控器摇杆的值,超过660或者小于-660的值都认为是无效值,置0
 *
 */
static int16_t RectifyRCjoystick(int16_t value)
{
    return abs(value) < 10 ? 0 : value;
}

// DBUS 没有帧头/CRC；长度、全部通道及两只三档开关是发布前必须做的检查。
static uint8_t RCFrameIsValid(const uint8_t *buf)
{
    uint16_t channels[5] = {
        (buf[0] | (buf[1] << 8)) & 0x07ff,
        ((buf[1] >> 3) | (buf[2] << 5)) & 0x07ff,
        ((buf[2] >> 6) | (buf[3] << 2) | (buf[4] << 10)) & 0x07ff,
        ((buf[4] >> 1) | (buf[5] << 7)) & 0x07ff,
        (buf[16] | (buf[17] << 8)) & 0x07ff,
    };
    for (uint8_t i = 0; i < 5; ++i)
        if (channels[i] < RC_CH_VALUE_MIN || channels[i] > RC_CH_VALUE_MAX)
            return 0;
    uint8_t right = (buf[5] >> 4) & 3u;
    uint8_t left = (buf[5] >> 6) & 3u;
    return right >= RC_SW_UP && right <= RC_SW_MID &&
           left >= RC_SW_UP && left <= RC_SW_MID &&
           buf[12] <= 1u && buf[13] <= 1u;
}

/**
 * @brief 遥控器数据解析
 *
 * @param sbus_buf 接收buffer
 */
static void sbus_to_rc(const uint8_t *sbus_buf)
{
    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
    // 摇杆,直接解算时减去偏置
    rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
    rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
    rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
    rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
    rc_ctrl[TEMP].rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET;  
    
    // 左侧拨轮
    rc_ctrl[TEMP].rc.rocker_l_ = RectifyRCjoystick(rc_ctrl[TEMP].rc.rocker_l_);
    rc_ctrl[TEMP].rc.rocker_l1 = RectifyRCjoystick(rc_ctrl[TEMP].rc.rocker_l1);
    rc_ctrl[TEMP].rc.rocker_r_ = RectifyRCjoystick(rc_ctrl[TEMP].rc.rocker_r_);
    rc_ctrl[TEMP].rc.rocker_r1 = RectifyRCjoystick(rc_ctrl[TEMP].rc.rocker_r1);
    rc_ctrl[TEMP].rc.dial = RectifyRCjoystick(rc_ctrl[TEMP].rc.dial);
    // 开关,0左1右
    rc_ctrl[TEMP].rc.switch_right = ((sbus_buf[5] >> 4) & 0x0003);     //!< Switch right
    rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    rc_ctrl[TEMP].key[KEY_PRESS].keys = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    rc_ctrl[TEMP].rc_update_flag = 1;
}

/**
 * @brief 对sbus_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void RemoteControlRxCallback()
{
    if (rc_usart_instance->recv_len != REMOTE_CONTROL_FRAME_SIZE ||
        !RCFrameIsValid(rc_usart_instance->recv_buff)) {
        rc_frame_valid = 0;
        memset(&rc_ctrl[TEMP], 0, sizeof(rc_ctrl[TEMP]));
        return;
    }
    if (!RemoteControlIsOnline()) ++rc_session;
    sbus_to_rc(rc_usart_instance->recv_buff);
    rc_ctrl[TEMP].received_ms = HAL_GetTick();
    rc_ctrl[TEMP].session_id = rc_session;
    rc_frame_valid = 1;
    DaemonReload(rc_daemon_instance); // 只有完整、合法报文才能延续在线状态
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    (void)id;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    // 检查离线到进入回调之间可能已被 RX ISR 更新的状态。
    if (DaemonIsOnline(rc_daemon_instance)) {
        __set_PRIMASK(irq_state);
        return;
    }
    uint8_t was_valid = rc_frame_valid;
    rc_frame_valid = 0;
    memset(rc_ctrl, 0, sizeof(rc_ctrl)); // 清空遥控器数据
    __set_PRIMASK(irq_state);
    if (rc_usart_instance->usart_handle->RxState == HAL_UART_STATE_READY)
        USARTServiceInit(rc_usart_instance);
    if (was_valid) LOGWARNING("[rc] remote control lost");
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    memset(rc_ctrl, 0, sizeof(rc_ctrl));
    rc_frame_valid = 0;
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);
    
    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = RC_OFFLINE_TIMEOUT_MS, // 本工程 DaemonTask 每 1 ms 执行
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_init_flag = 1;
    return rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    if (rc_init_flag && rc_frame_valid)
        return DaemonIsOnline(rc_daemon_instance) &&
               HAL_GetTick() - rc_ctrl[TEMP].received_ms < RC_OFFLINE_TIMEOUT_MS;
    return 0;
}

uint8_t RemoteControlGetSnapshot(RC_ctrl_t *snapshot)
{
    if (snapshot == NULL)
        return 0;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint8_t online = RemoteControlIsOnline();
    if (online)
        *snapshot = rc_ctrl[TEMP];
    else
        memset(snapshot, 0, sizeof(*snapshot));
    __set_PRIMASK(irq_state);
    return online;
}
