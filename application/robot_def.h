#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H
#include "stdint.h"
#include "ins_task.h"
#include "bsp_can.h"
#include "motor_def.h"

//#define CHASSIS_BOARD //底盘板
#define GIMBAL_BOARD  //云台板

/* ==================== 飞镖控制模式 0/1 开关 ====================
 * 1：右摇杆纵向控制 1、2 号速度，左摇杆横向每拨一次控制 3 号移动一步。
 *    右拨杆上档使能，中档/下档停机；3 号回中后才能再次步进。
 *    右摇杆横向调 yaw；左摇杆纵向选择舵机 52/33 度。
 * 0：自动单发：1/2 到位 -> 3 微调与 yaw 同时到位 -> 舵机释放。
 *    右三档开关先中/下再上启动一发，中/下立即取消；不会自动循环。
 * 改完重新编译、下载并重启。
 */
#ifndef DART_REMOTE_CONTROL_MODE
#define DART_REMOTE_CONTROL_MODE 1
#endif
#if DART_REMOTE_CONTROL_MODE != 0 && DART_REMOTE_CONTROL_MODE != 1
#error "DART_REMOTE_CONTROL_MODE must be 0 or 1"
#endif
// 遥控速度 = 摇杆值 × 系数；单位：转子度/秒。摇杆满量程为 ±660。
#define DART_REMOTE_SPEED_SCALE 7.0f             // 1、2 号满杆 ±3300 度/秒
#define DART_MOTOR_REMOTE_FULL_SCALE 660
#define DART_MOTOR_REMOTE_DEADBAND 10
#define DART_COMMAND_TIMEOUT_MS 20u // 控制指令过期后零电流停机；HAL 毫秒时基

/* USB 视觉 yaw：默认手动。侧拨轮回中后拨正端进入视觉，负端回手动；
 * 右摇杆横向越过死区立即接管，禁能/失联复位为手动。 */
#define DART_VISION_DIAL_TRIGGER 400
#define DART_VISION_DIAL_CENTER 100
#define DART_VISION_LINK_TIMEOUT_MS 500u
#define DART_VISION_TICKET_TIMEOUT_MS 500u
#define DART_VISION_SETTLE_MS 200u
#define DART_VISION_SETTLE_ANGLE_DEG 0.03f
#define DART_VISION_SETTLE_RATE_DPS 0.02f
#define DART_VISION_DEADBAND_DEG 0.02f
#define DART_VISION_CORRECTION_GAIN 0.7f
#define DART_VISION_MAX_STEP_DEG 0.25f
#define DART_VISION_MAX_ERROR_MDEG 10000
#define DART_VISION_STATUS_PERIOD_MS 20u

/* ==================== 3 号丝杆手动步进：常改这里 ====================
 * 左摇杆左右：每次从中位拨出移动一个 STEP_MM，持续拨住不连走。
 * 必须回中后才能再次触发，直接从一侧拨到另一侧不会触发第二步。
 * 原装 3508 减速箱输出轴直连丝杆，导程 2 mm/圈。
 * 每步转子角度 = STEP_MM / SCREW_LEAD_MM * MOTOR_REDUCTION_RATIO * 360。
 * 首次使能建立相对零位；禁能取消未完成目标，重新使能从当前位置开始。
 */
#define DART_MOTOR_3_STEP_MM 10.0f              // <<< 每拨一次的滑块位移，单位 mm，填正数
#define DART_MOTOR_3_SCREW_LEAD_MM 2.0f
#define DART_MOTOR_3_MOTOR_REDUCTION_RATIO (3591.0f / 187.0f)
#define DART_MOTOR_3_STEP_TRIGGER 200         // 摇杆越过 +/-200 触发一步
#define DART_MOTOR_3_STEP_CENTER 50           // 回到 +/-50 内才允许下一步
// 步进速度上限复用下面的 DART_MOTOR_3_MOVE_SPEED_DPS，单位转子度/秒。

/* Ozone -> MATLAB 被动采集；1/2 联动时默认只记录 1 号。
 * 8000 点，1 ms 周期约 8 秒；紧凑记录放在 CCMRAM，不占普通 RAM。
 * 不产生激励、不修改 PID/前馈；Ozone 写 request=1 开始，=2 冻结。
 */
#define DART_PID_CAPTURE_CAPACITY 8000u
#define DART_PID_CAPTURE_DEFAULT_BUS 1u
#define DART_PID_CAPTURE_DEFAULT_MOTOR_ID DART_MOTOR_1_CAN_ID

/* ============== 1、2 号线性电流前馈：在这里改 K ==============
 * 逻辑前馈 = K × 相对首次有效使能零点的实际转子角度（有正负）。
 * K 单位：C620 原始电流指令 / 转子度；不是安培 / 度。
 * 例如 K=0.05f，角度=-36000 度时，逻辑前馈=-1800。
 * 程序自动补偿各电机 NORMAL/REVERSE；两台 K 可单独修改。
 * K=0 关闭该台前馈。到位保持、回程和遥控模式也参与补偿。
 * PID+前馈的最终输出仍受各台 SPEED_MAX_OUT 限制。
 */
#define DART_MOTOR_1_ANGLE_CURRENT_FF_K 0.0f   // <<< 1 号前馈 K
#define DART_MOTOR_2_ANGLE_CURRENT_FF_K 0.0f   // <<< 2 号前馈 K
/* ========================================================== */

/* ==================== 1、2 号电机常改参数 ====================
 * 转动幅度：改下面 TARGET_ANGLE_DEG 的数字，单位是转子度。
 * 360.0f = 转子 1 圈；3600.0f = 转子 10 圈；输出轴角度还需除以减速比。
 * 零点是本次启动后首次有效使能的位置；目标为负数时两台一起反向。
 * 单台方向：将对应电机的 NORMAL / REVERSE 互换。
 * 改完需要重新编译、下载并重启。
 */
#define DART_MOTOR_12_TARGET_ANGLE_DEG -36000.0f             // 1、2 号共同目标角度
#define DART_MOTOR_1_REVERSE MOTOR_DIRECTION_REVERSE    // 1 号方向
#define DART_MOTOR_2_REVERSE MOTOR_DIRECTION_NORMAL    // 2 号方向
/* ========================================================== */

/* 飞镖发射机构配置。 */
#define DART_CAN_HANDLE hcan1
#define DART_MOTOR_1_CAN_ID 1u
#define DART_MOTOR_2_CAN_ID 2u
#define DART_MOTOR_3_CAN_ID 3u
#define DART_MOTOR_4_CAN_ID 4u

#define DART_MOTOR_3_REVERSE MOTOR_DIRECTION_NORMAL

// 相对首次有效使能位置的转子目标角度，支持多圈和负方向。
// 示例初值：转子转一圈；不是减速箱输出轴转一圈。
#define DART_MOTOR_3_TARGET_ANGLE_DEG 360.0f
// 正数，单位为转子度/秒；1800 度/秒 = 转子 300 rpm。
// 这是运行速度上限，临近目标时角度环自动减速。
#define DART_MOTOR_12_MOVE_SPEED_DPS 1800.0f
#define DART_MOTOR_3_MOVE_SPEED_DPS 7200.0f // <<< 3 号步进速度上限；约 2.08 mm/s（理论换算）
// 回到已记录零点时的独立速度上限，单位为转子度/秒。
#define DART_MOTOR_12_RETURN_SPEED_DPS 1800.0f
#define DART_MOTOR_3_RETURN_SPEED_DPS 1800.0f
#define DART_TENSION_STOP_THRESHOLD 1.0f

// 飞镖发射舵机：PE9 / TIM1_CH1，定时器计数 1 MHz，PWM 周期 20 ms。
// DG-995 按 90 度行程控制；脉宽端点为初始值，需根据实际舵机校准。
#define DART_SERVO_TIM_HANDLE htim1
#define DART_SERVO_TIM_CHANNEL TIM_CHANNEL_1
#define DART_SERVO_MAX_ANGLE_DEG 90u
#define DART_SERVO_PULSE_MIN_US 1000u
#define DART_SERVO_PULSE_MAX_US 2000u
// 左拨杆：上档时向上选高位、向下选低位；中档保持目标角度，下档关闭 PWM。
// 只允许在下面两个角度之间切换；需要调整舵机位置时修改这两个值。
#define DART_SERVO_HIGH_ANGLE_DEG 51u
#define DART_SERVO_LOW_ANGLE_DEG 29u
#define DART_SERVO_INITIAL_ANGLE_DEG DART_SERVO_HIGH_ANGLE_DEG
#define DART_SERVO_READY_ANGLE_DEG DART_SERVO_HIGH_ANGLE_DEG // 51 度扣住
#define DART_SERVO_FIRE_ANGLE_DEG DART_SERVO_LOW_ANGLE_DEG   // 29 度释放
#define DART_SERVO_REMOTE_FULL_SCALE 660
#define DART_SERVO_REMOTE_DEADBAND 10

// 1 号电机：角度环输出速度，速度环输出 C620 电流指令。
// 角度环参数为初始值，需要结合实际负载调参。
#define DART_MOTOR_1_ANGLE_KP 6.0f
#define DART_MOTOR_1_ANGLE_KI 0.0f
#define DART_MOTOR_1_ANGLE_KD 0.0f
#define DART_MOTOR_1_ANGLE_INTEGRAL_LIMIT 0.0f
#define DART_MOTOR_1_ANGLE_DEADBAND_DEG 1.0f
#define DART_MOTOR_1_ANGLE_MAX_SPEED_DPS 4000.0f

#define DART_MOTOR_1_SPEED_KP 4.0f
#define DART_MOTOR_1_SPEED_KI 1.0f
#define DART_MOTOR_1_SPEED_KD 0.0f
#define DART_MOTOR_1_SPEED_INTEGRAL_LIMIT 3000.0f
#define DART_MOTOR_1_SPEED_MAX_OUT 14000.0f

// 2 号电机：角度环 / 速度环，独立调参。
#define DART_MOTOR_2_ANGLE_KP 6.0f
#define DART_MOTOR_2_ANGLE_KI 0.0f
#define DART_MOTOR_2_ANGLE_KD 0.0f
#define DART_MOTOR_2_ANGLE_INTEGRAL_LIMIT 0.0f
#define DART_MOTOR_2_ANGLE_DEADBAND_DEG 1.0f
#define DART_MOTOR_2_ANGLE_MAX_SPEED_DPS 4000.0f

#define DART_MOTOR_2_SPEED_KP 4.0f
#define DART_MOTOR_2_SPEED_KI 1.0f
#define DART_MOTOR_2_SPEED_KD 0.0f
#define DART_MOTOR_2_SPEED_INTEGRAL_LIMIT 3000.0f
#define DART_MOTOR_2_SPEED_MAX_OUT 14000.0f

// 3 号电机：角度环 / 速度环，独立调参。
#define DART_MOTOR_3_ANGLE_KP 6.0f
#define DART_MOTOR_3_ANGLE_KI 1.0f
#define DART_MOTOR_3_ANGLE_KD 0.0f
#define DART_MOTOR_3_ANGLE_INTEGRAL_LIMIT 0.0f
#define DART_MOTOR_3_ANGLE_DEADBAND_DEG 1.0f
#define DART_MOTOR_3_ANGLE_MAX_SPEED_DPS 30000.0f

#define DART_MOTOR_3_SPEED_KP 4.0f
#define DART_MOTOR_3_SPEED_KI 0.0f
#define DART_MOTOR_3_SPEED_KD 0.0f
#define DART_MOTOR_3_SPEED_INTEGRAL_LIMIT 3000.0f
#define DART_MOTOR_3_SPEED_MAX_OUT 12000.0f

/* ==================== 4 号丝杆 yaw：常改参数 ====================
 * 条件模型：后端转轴 + 前端横向导轨，连接允许相对滑动，x=L*tan(yaw)。
 * L 是转轴到导轨直线的垂直距离。600 mm 暂估，装配后必须测量。
 * 丝杆直径 10 mm 不参与换算；导程 2 mm/圈；3508 减速箱输出直连。
 * 反馈位于减速箱前：原装减速比 3591/187；更换减速箱时改实际值。
 * 首次使能将当前位置作为相对零，必须先人工对正；不是自动机械回零。
 */
#define DART_YAW_PIVOT_DISTANCE_MM 450.0f // <<< 测量后改这里，单位 mm
#define DART_YAW_SCREW_LEAD_MM 2.0f
#define DART_YAW_MOTOR_REDUCTION_RATIO (3591.0f / 187.0f)
#define DART_YAW_EXTERNAL_RATIO 1.0f
#define DART_MOTOR_4_REVERSE MOTOR_DIRECTION_NORMAL
// 以下行程是待实机核实的初值，不能代替物理限位开关。
#define DART_YAW_MIN_ANGLE_DEG (-6.0f)
#define DART_YAW_MAX_ANGLE_DEG 6.0f
#define DART_YAW_MIN_TRAVEL_MM (-70.0f)
#define DART_YAW_MAX_TRAVEL_MM 70.0f
#define DART_YAW_MAX_RATE_DPS 3.0f       // 镖架 deg/s，还受下面转子速度限制
#define DART_YAW_MAX_ACCEL_DPSS 2.0f    // 镖架 deg/s^2
#define DART_YAW_MAX_LEAD_DEG 0.1f      // 规划位置最多领先实际角度
#define DART_YAW_MAX_UPDATE_DT_S 0.05f
#define DART_YAW_ZERO_MAX_MOTOR_SPEED_DPS 30.0f

/* 4 号 M3508：手动/自动 yaw 共用角度环 + 速度环。
 * 角度环输入为相对转子度，输出为转子度/秒；速度环输出 C620 原始电流指令。
 * 先调速度环，再调角度环；以下保留原 P 控制初值，I/D 默认关闭，需实机调参。
 * 启用 KI 时同时设置对应 INTEGRAL_LIMIT；角度环积分限幅单位为转子度/秒，
 * 速度环积分限幅单位为 C620 原始电流指令。改完重新编译、下载并重启。
 */
#define DART_MOTOR_4_ANGLE_KP 6.0f
#define DART_MOTOR_4_ANGLE_KI 1.0f
#define DART_MOTOR_4_ANGLE_KD 0.0f
#define DART_MOTOR_4_ANGLE_INTEGRAL_LIMIT 0.0f
#define DART_MOTOR_4_ANGLE_DEADBAND_DEG 0.0f // 转子角度死区；不是镖架 yaw 角度
#define DART_MOTOR_4_ANGLE_MAX_SPEED_DPS 27000.0f // 转子速度上限；当前约限制 yaw 为 0.05 deg/s

#define DART_MOTOR_4_SPEED_KP 3.0f
#define DART_MOTOR_4_SPEED_KI 0.0f
#define DART_MOTOR_4_SPEED_KD 0.0f
#define DART_MOTOR_4_SPEED_INTEGRAL_LIMIT 1000.0f
#define DART_MOTOR_4_SPEED_MAX_OUT 10000.0f // C620 指令单位；待负载调参

/* ==================== 自动单发参数 ====================
 * 1/2、3 号目标使用上面的 DART_MOTOR_*_TARGET_ANGLE_DEG，单位转子度。
 * 自动运行前检查实际机构行程；Ozone 的 dart_auto_config 可在线改目标，
 * 每发开始时快照，修改只在下一发采用。拉力和光电门仅供观察。
 */
#define DART_AUTO_YAW_TARGET_DEG 0.0f // <<< 目标镖架角，单位 deg
#define DART_AUTO_PREPARE_MS 250u
#define DART_AUTO_RELEASE_MS 300u
#define DART_AUTO_SETTLE_MS 100u
#define DART_AUTO_STAGE_TIMEOUT_MS 120000u
#define DART_AUTO_MOTOR_TOLERANCE_DEG 5.0f
#define DART_AUTO_MOTOR_STOP_SPEED_DPS 30.0f
#define DART_AUTO_YAW_TOLERANCE_DEG 0.03f
#define DART_AUTO_YAW_STOP_SPEED_DPS 0.03f

#define YAW_K                  0.00025f
#define PITCH_K                0.00025f

#define YAW_CHASSIS_ALIGN_ECD     3566 // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 0    // ALIGN_ECD算云台偏转角度

#define PITCH_ECD_UP_ADD    1 // 云台抬升时编码器变化趋势,增为1,减为0 (陀螺仪变化方向应相同)

#define WHEEL_BASE             414.5   // 320.5   // 纵向轴距(前进后退方向)
#define TRACK_WIDTH            361   // 320.5   // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0     // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0     // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL           77   // 轮子半径
#define REDUCTION_RATIO_WHEEL  19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

#define INS_YAW_ADDRESS_OFFSET   2 // 陀螺仪数据相较于云台的yaw的方向
#define INS_PITCH_ADDRESS_OFFSET 0 // 陀螺仪数据相较于云台的pitch的方向
#define INS_ROLL_ADDRESS_OFFSET  1 // 陀螺仪数据相较于云台的roll的方向

typedef enum {
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
    CHASSIS_REVERSE_ROTATE,    // 反方向小陀螺
} Chassis_Mode_e;

typedef enum {
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
    GIMBAL_MOTOR_MODE,     //编码器反馈模式，英雄部署模式可用
} Gimbal_Mode_e;

typedef enum {
    SHOOT_OFF = 0,
    SHOOT_ON,
} Shoot_Mode_e;

typedef enum {
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} Friction_Mode_e;

typedef enum {
    LOAD_STOP = 0,  // 停止发射
    LOAD_1_BULLET,  // 单发
    LOAD_BURSTFIRE, // 连发
} Loader_Mode_e;

typedef enum {
    SUPERCAP_UNUSE = 0,
    SUPERCAP_USE
} SuperCap_Mode_e;

typedef enum {
    DART_LAUNCH_DISABLED = 0,
    DART_LAUNCH_ENABLED,
} Dart_Launch_State_e;

typedef enum {
    DART_MOVE_TO_TARGET = 0,
    DART_RETURN_HOME,
    DART_REMOTE_SPEED,
    DART_AUTO_SEQUENCE,
} Dart_Motion_Mode_e;

typedef struct {
    Dart_Launch_State_e enable;
    Dart_Motion_Mode_e motion_mode;
    float motor_12_target_angle_deg; // 相对首次有效使能位置，转子角度
    float motor_3_target_angle_deg;
    float motor_12_speed_limit_dps; // 正数，角度环输出速度的上限
    float motor_3_speed_limit_dps;
    float motor_12_speed; // 遥控速度模式的带符号转子速度，度/秒
    int16_t motor_3_step_input; // 左摇杆横向原始值；执行层做回中再触发的单步判定
    uint8_t servo_enable;
    uint16_t servo_angle_deg;
    float yaw_target_deg; // 镖架角度，不是电机转子角度
    float yaw_rate_dps;   // 遥控模式的镖架角速度
    uint8_t yaw_vision;   // 0 手动 yaw；1 USB 视觉 yaw，仅在遥控运动模式有效
    uint32_t auto_cycle_id; // 每次有效启动沿递增；0 不启动
    uint32_t issued_ms;
} DartLaunch_Ctrl_Cmd_s;

#define DART_LAUNCH_CMD_TOPIC "dart_launch_cmd"

typedef enum{
    AUTO_AIM_OFF = 0,
    AUTO_AIM_ON
} Auto_Aim_Mode_e;

typedef struct
{
    float vx;                        // 前进方向速度
    float vy;                        // 横移方向速度
    float wz;                        // 旋转速度
    float offset_angle;              // 底盘和归中位置的夹角
    Chassis_Mode_e chassis_mode;
    SuperCap_Mode_e supercap_flag;  // 超电的标志位

    uint16_t power_buffer;           // 60焦耳缓冲能量
    uint16_t power_limit;            // 底盘功率限制
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    float yaw_target_angle;
    float yaw_target_speed;
    float yaw_actual_angle;
    float yaw_actual_speed;
    float pitch_target_angle;
    float pitch_target_speed;
    Auto_Aim_Mode_e auto_aim_mode; 
    Gimbal_Mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    Shoot_Mode_e shoot_mode;
    Loader_Mode_e load_mode;
    Friction_Mode_e friction_mode;
    uint16_t shooter_referee_heat;
} Shoot_Ctrl_Cmd_s;

typedef struct
{
    uint8_t ui_refresh_flag;
    Chassis_Mode_e chassis_mode;
    Gimbal_Mode_e gimbal_mode;
    Friction_Mode_e friction_mode;
    SuperCap_Mode_e supercap_mode;
    float chassis_attitude_angle;
    float chassis_real_power;
    float supercap_voltage;
    uint8_t cap_online_flag;
    uint16_t shooter_referee_heat;
} UI_Cmd_s;

typedef struct
{
    float real_vx;
    float real_vy;
    float real_wz;

    float chassis_real_power; // 底盘实际功率
    float cap_voltage;        // 超电电压
    uint8_t cap_online_flag; // 超电在线标志位

} Chassis_Upload_Data_s;

typedef struct
{
    uint16_t yaw_ecd;
    float yaw_motor_single_round_angle;
    uint16_t pitch_ecd;
    attitude_t *gimbal_imu_data;
} Gimbal_Upload_Data_s;

typedef struct
{

} Shoot_Upload_Data_s;

typedef struct
{

} UI_Upload_Data_s;

#pragma pack(1)
typedef struct
{
    uint8_t header; // 数据包头
    //裁判系统反馈
    float bullet_speed;
    uint8_t enermy_color;

    uint8_t tail; // 数据包尾
} Chassis_Board_Send_Packet_s;

typedef struct 
{
    uint8_t header; // 数据包头
    //底盘控制部分
    float cmd_vx;
    float cmd_vy;
    float cmd_wz;
    Chassis_Mode_e chassis_mode;
    SuperCap_Mode_e supercap_flag;

    //云台控制部分
    float yaw_actual_angle;
    float yaw_actual_speed;
    float yaw_target_angle;
    float yaw_target_speed;
    Gimbal_Mode_e gimbal_mode;
    Auto_Aim_Mode_e auto_aim_mode;

    //发射控制部分
    Shoot_Mode_e shoot_mode;
    Loader_Mode_e load_mode;
    Friction_Mode_e friction_mode;

    // UI控制部分
    uint8_t ui_refresh_flag;

    uint8_t tail; // 数据包尾
} Gimbal_Board_Send_Packet_s;

typedef struct {
    uint8_t header[2]; // 数据包头
    uint8_t mode;
    float q[4];
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
    uint16_t bullet_count;
    uint8_t tail; // 数据包尾
}NUC_Send_Packet_s;

typedef struct {
    uint8_t header[2]; // 数据包头
    uint8_t mode; //0:不控制，1:控制云台不开火,2:控制云台开火
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint8_t tail;
}NUC_Receive_Packet_s;
#pragma pack()

#endif
