#ifndef DART_CMD_H
#define DART_CMD_H

#include "robot_def.h"

/**
 * @brief 初始化遥控器到飞镖发射命令的转换应用。
 */
void DartCmdInit(void);
extern volatile uint32_t dart_last_input_ms;

/**
 * @brief 读取遥控器输入并发布飞镖发射命令。
 */
void DartCmdTask(void);

/**
 * @brief 当前编译期选定的控制输入源（DBUS 或蓝牙）是否在线且有效。
 */
uint8_t DartControlSourceIsOnline(void);
uint32_t DartCmdEnableEpoch(void);

/**
 * @brief 构造 1/2/3 回到已记录相对零点、yaw 目标为 0 度的内部命令。
 * @note 仅构造命令，调用方仍需发布并刷新时间戳；不会重建失效零位。
 *       当前两种拨杆流程均未调用该接口。
 */
void DartCmdReturnHome(DartLaunch_Ctrl_Cmd_s *cmd);

#endif
