/**
 * @file dji_motor.h
 * @author neozng
 * @brief DJI智能电机头文件
 * @version 0.2
 * @date 2022-11-01
 *
 * @todo  1. 给不同的电机设置不同的低通滤波器惯性系数而不是统一使用宏
          2. 为M2006和M3508增加开环的零位校准函数,并在初始化时调用(根据用户配置决定是否调用)

 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 */

#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"
#include "power_calc.h"

#define DJI_MOTOR_CNT 12

/* 滤波系数设置为1的时候即关闭滤波 */
#define SPEED_SMOOTH_COEF 0.85f      // 最好大于0.85
#define CURRENT_SMOOTH_COEF 0.9f     // 必须大于0.9
#define ECD_ANGLE_COEF_DJI (360.0f / 8192.0f)
#define DJI_FEEDBACK_TIMEOUT_MS 20u // DaemonTask 周期 1 ms，同时用 HAL 时钟复核


// extern int DM_enable_flag;//dm电机使能指令


/* DJI电机CAN反馈信息*/
typedef struct
{
    uint16_t last_ecd;        // 上一次读取的编码器值
    uint16_t ecd;             // 0-8191,刻度总共有8192格
    float angle_single_round; // 单圈角度
    float speed_aps;          // 角速度,单位为:度/秒
    float speed_rpm;          // 角速度,单位为:转/分钟
    int16_t real_current;     // 实际电流
    uint8_t temperature;      // 温度 Celsius

    float total_angle;   // 总角度,注意方向
    int32_t total_round; // 总圈数,注意方向
} DJI_Motor_Measure_s;

typedef struct {
    float kp, ki, kd, integral_limit;
} DJISpeedGains;

// 双机共用一个提交时刻。执行任务写入，电机任务在计算任一轴之前成对取样。
typedef struct {
    struct DJIMotorInstance *peer;
    uint32_t epoch;
    uint32_t issued_ms;
    Closeloop_Type_e outer_loop;
    float reference; // 角度环用逻辑转子度，直接速度环用逻辑转子度/秒
    float angle_deg;
    float correction_limit_dps;
    float speed_ff_dps;
    float current_ff;
    float brake_direction; // 原始转子方向，0 关闭顺向超速保护
    const DJISpeedGains *return_gains;
} DJIMotorTrajectory;

/**
 * @brief DJI intelligent motor typedef
 *
 */
typedef struct DJIMotorInstance
{
    DJI_Motor_Measure_s measure;            // 电机测量值
    Motor_Control_Setting_s motor_settings; // 电机设置
    Motor_Controller_s motor_controller;    // 电机控制器

    CANInstance *motor_can_instance; // 电机CAN实例
    // 分组发送设置
    uint8_t sender_group;
    uint8_t message_num;

    Motor_Type_e motor_type;        // 电机类型
    Motor_Working_Type_e stop_flag; // 启停标志

    DaemonInstance* daemon;
    uint32_t feed_cnt;
    float dt;
    uint8_t feedback_received; // 至少收到过一帧有效 CAN 反馈，才能建立位置零点
    volatile uint32_t feedback_epoch; // 丢失反馈后首次重连递增，多圈位置已不可追溯
    volatile uint32_t last_feedback_ms;
    volatile uint32_t feedback_sequence; // Ozone 采集时识别重复/缺失反馈
    uint32_t command_timeout_ms; // 0 保持旧模块兼容；飞镖实例设 20 ms
    uint32_t last_command_ms;
    uint32_t command_feedback_epoch; // 指令所依据的反馈周期；重连后旧参考不能恢复输出
    uint8_t control_active;
    uint8_t frame_ready; // 本轮 PID 完成且电流有限，双机须同时满足
    uint8_t check_half_turn; // 启用高速多圈位置连续性校验
    float last_raw_speed_dps;
    volatile uint8_t encoder_ambiguous;
    volatile uint32_t max_feedback_gap_ms;
    DJIMotorTrajectory trajectory;
    DJIMotorTrajectory running_trajectory;
    DJISpeedGains normal_gains;
    uint8_t return_gains_active;
    uint8_t brake_saturated;
    uint32_t brake_updated_ms;
    uint32_t brake_saturation_ms;
} DJIMotorInstance;

/* Ozone 全局观察副本，按电机注册顺序排列；只读诊断，不参与控制。
 * 当前飞镖项目 [0]/[1] 为 CAN1 的 1/2 号，仍以 can_bus/motor_id 核对。
 * 电流保留 C620 原始单位，速度为减速箱前转子度/秒。
 */
typedef struct
{
    uint32_t can_bus;
    uint32_t motor_id;
    uint32_t update_count;
    uint32_t feedback_sequence;
    uint8_t feedback_received; // 是否曾收到反馈
    uint8_t feedback_ready;    // 当前反馈是否有效；失效时下面反馈值可能是旧值
    uint8_t control_ready;     // 当前指令、使能、反馈是否满足驱动执行条件
    float speed_ref_dps;       // 速度 PID 的参考，含反装方向；未执行控制时为 0
    float speed_dps;           // 实际转子速度，含原始方向
    float speed_pid_output;    // 速度 PID 输出；未执行控制时为 0
    float speed_integral;
    uint32_t last_feedback_ms;
    float current_ff_raw;      // 当前电流前馈
    int16_t current_feedback_raw;
    int16_t current_command_raw; // 最终打包的指令；不是实际送达/执行的证明
} DJIMotorDebug;
extern volatile DJIMotorDebug g_dji_motor_debug[DJI_MOTOR_CNT];

typedef struct {
    uint32_t success_count; // HAL 接受入邮箱的次数
    uint32_t fail_count;
    uint32_t consecutive_fail;
    uint32_t last_success_ms;
    uint32_t last_fail_ms;
} DJICanTxDebug;
extern volatile DJICanTxDebug g_dji_can_tx[6]; // CAN1 的 0x200 使用下标 1

uint8_t DJIMotorFeedbackReady(DJIMotorInstance *motor);

/**
 * @brief 调用此函数注册一个DJI智能电机,需要传递较多的初始化参数,请在application初始化的时候调用此函数
 *        推荐传参时像标准库一样构造initStructure然后传入此函数.
 *        recommend: type xxxinitStructure = {.member1=xx,
 *                                            .member2=xx,
 *                                             ....};
 *        请注意不要在一条总线上挂载过多的电机(超过6个),若一定要这么做,请降低每个电机的反馈频率(设为500Hz),
 *        并减小DJIMotorControl()任务的运行频率.
 *
 * @attention M3508和M2006的反馈报文都是0x200+id,而GM6020的反馈是0x204+id,请注意前两者和后者的id不要冲突.
 *            如果产生冲突,在初始化电机的时候会进入IDcrash_Handler(),可以通过debug来判断是否出现冲突.
 *
 * @param config 电机初始化结构体,包含了电机控制设置,电机PID参数设置,电机类型以及电机挂载的CAN设置
 *
 * @return DJIMotorInstance*
 */
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config);

/**
 * @brief 被application层的应用调用,给电机设定参考值.
 *        对于应用,可以将电机视为传递函数为1的设备,不需要关心底层的闭环
 *
 * @param motor 要设置的电机
 * @param ref 设定参考值
 */
void DJIMotorSetRef(DJIMotorInstance *motor, float ref);
// 有相对机械零位的应用必须传入建立该零位时的 epoch；失败时停止该电机。
uint8_t DJIMotorSetRefForEpoch(DJIMotorInstance *motor, float ref, uint32_t epoch);

/**
 * @brief 切换反馈的目标来源,如将角速度和角度的来源换为IMU(小陀螺模式常用)
 *
 * @param motor 要切换反馈数据来源的电机
 * @param loop  要切换反馈数据来源的控制闭环
 * @param type  目标反馈模式
 */
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type);

/**
 * @brief 该函数被motor_task调用运行在rtos上,motor_stask内通过osDelay()确定控制频率
 */
void DJIMotorControl();

/**
 * @brief 停止电机,注意不是将设定值设为零,而是直接给电机发送的电流值置零
 *
 */
void DJIMotorStop(DJIMotorInstance *motor);

/**
 * @brief 启动电机,此时电机会响应设定值
 *        初始化时不需要此函数,因为stop_flag的默认值为0
 *
 */
void DJIMotorEnable(DJIMotorInstance *motor);

/**
 * @brief 修改电机闭环目标(外层闭环)
 *
 * @param motor  要修改的电机实例指针
 * @param outer_loop 外层闭环类型
 */
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop);
extern float cym;          
#endif // !DJI_MOTOR_H
