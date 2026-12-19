#ifndef BT_RC_H
#define BT_RC_H

#include <stdint.h>
#include "main.h"
#include "usart.h"
#include "remote_control.h"
#include "bt_rc_protocol.h"

/* Ozone 实时观察结构体，用于确认蓝牙串口收发、波特率匹配与安全解锁状态。 */
typedef struct {
    uint8_t initialized;
    uint8_t online;
    uint8_t safe_armed;
    uint8_t estop_active;
    uint8_t last_seq;
    uint8_t switch_right;
    uint8_t switch_left;
    uint8_t auto_state;
    uint8_t auto_fault;
    uint8_t completed_cycles;
    int16_t rocker_r_;
    int16_t rocker_r1;
    int16_t rocker_l_;
    int16_t rocker_l1;
    int16_t dial;
    uint32_t baudrate;
    uint32_t rx_bytes;           // 串口收到的总字节数；为 0 通常查接线/供电
    uint32_t rx_valid_ctrl;      // 校验通过的控制帧计数
    uint32_t rx_valid_ping;      // 校验通过的链路测试帧计数
    uint32_t rx_bad_frames;      // 帧头命中但 CRC/范围非法计数；持续增长通常查波特率
    uint32_t rx_disarmed_ignored;// 上电/超时后未先收到下档就被忽略的高/中档帧
    uint32_t rx_overflow;        // 环形缓冲区溢出计数
    uint32_t tx_status_frames;   // 已发出的周期状态帧计数
    uint32_t tx_pong_frames;     // 已发出的 PING 回显帧计数
    uint32_t rx_age_ms;          // 距上次合法控制帧经过的毫秒数
} BtRcDebug;

extern volatile BtRcDebug bt_rc;

/**
 * @brief 注册蓝牙串口（默认 C 板 4-pin 口 J30 / 外壳丝印 UART2 / USART1）并启动离线看门狗。
 */
RC_ctrl_t *BtRcInit(UART_HandleTypeDef *bt_usart_handle);

/**
 * @brief 更新要随周期 STATUS 帧回传给上位机的自动发射状态信息。
 */
void BtRcSetAutoStatus(uint8_t auto_state, uint8_t auto_fault, uint8_t completed_cycles);

/**
 * @brief 任务上下文轮询：解析接收环形缓冲区并按周期向 Mac 回传状态帧/PONG 帧。
 *        建议每 1 ms 调用一次（如 StartDefaultTask 或 DartCmdTask）。
 */
void BtRcPoll(uint32_t now_ms);

/**
 * @brief 蓝牙控制链路是否在线且已安全解锁、未处于急停状态。
 */
uint8_t BtRcIsOnline(void);

/**
 * @brief 原子读取当前蓝牙映射出的 RC_ctrl_t 快照；离线/未解锁/急停时清零并返回 0。
 */
uint8_t BtRcGetSnapshot(RC_ctrl_t *snapshot);

#endif
