#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H
#include "stdint.h"
#include "ins_task.h"
#include "bsp_can.h"
#include "motor_def.h"

//#define CHASSIS_BOARD //底盘板
#define GIMBAL_BOARD  //云台板

/* ==================== 控制模式：只改下面这一行，重新编译、烧录并重启 ==================== */
#ifndef DART_CONTROL_MODE
#define DART_CONTROL_MODE 0 // 0 = 遥控器手动，1 = 遥控器自动，2 = 蓝牙自动
#endif

#if DART_CONTROL_MODE != 0 && DART_CONTROL_MODE != 1 && DART_CONTROL_MODE != 2
#error "DART_CONTROL_MODE must be 0 (DBUS manual), 1 (DBUS auto) or 2 (Bluetooth auto)"
#endif

// 输入源和手动标志由控制模式派生，供串口、指令处理和电机 PID 共用。
#if defined(DART_CTRL_SRC) || defined(DART_REMOTE_CONTROL_MODE)
#error "Replace DART_CTRL_SRC and DART_REMOTE_CONTROL_MODE with DART_CONTROL_MODE"
#endif
#define DART_REMOTE_CONTROL_MODE (DART_CONTROL_MODE == 0)
#define DART_CTRL_SRC_DBUS      0
#define DART_CTRL_SRC_BLUETOOTH 1
#if DART_CONTROL_MODE == 2
#define DART_CTRL_SRC DART_CTRL_SRC_BLUETOOTH
#else
#define DART_CTRL_SRC DART_CTRL_SRC_DBUS
#endif

// 日常固件留出 RAM；Ozone 完整波形采集时设为 1，也可从 CMake 指定。
#ifndef DART_PID_CAPTURE_ENABLE
#define DART_PID_CAPTURE_ENABLE 0
#endif
#if DART_PID_CAPTURE_ENABLE != 0 && DART_PID_CAPTURE_ENABLE != 1
#error "DART_PID_CAPTURE_ENABLE must be 0 or 1"
#endif

#include "config/dart_comm_config.h"  // 控制源超时、遥控倍率、蓝牙、视觉
#include "config/dart_motor_config.h" // 1/2 手动、自动、回程 PID，3 号丝杆行程与步长
#include "config/dart_servo_config.h" // 扳机和供镖三舵机标定
#include "config/dart_yaw_config.h"   // 4 号丝杆几何、行程和 PID
#include "config/dart_auto_config.h"  // 自动行程、速度、时间及保护

/* Ozone -> MATLAB 被动采集；1/2 联动时默认只记录 1 号。
 * 8000 点，1 ms 周期约 8 秒。电机记录放在 CCMRAM，参考值记录占普通 RAM。
 * 不产生激励、不修改 PID/前馈；Ozone 写 request=1 开始，=2 冻结。
 */
#define DART_PID_CAPTURE_CAPACITY 8000u
#define DART_PID_CAPTURE_DEFAULT_BUS 1u
#define DART_PID_CAPTURE_DEFAULT_MOTOR_ID DART_MOTOR_1_CAN_ID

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
    uint8_t feed_enable;
    uint8_t feed_raised; // 手动平台目标：1上升；执行层等待上升时间后才释放供镖舵机3
    uint16_t feed_angle_deg[3]; // [0/1]平台角度，[2]供镖扣紧/释放舵机；与3号电机无关
    float yaw_target_deg; // 镖架角度，不是电机转子角度
    float yaw_rate_dps;   // 遥控模式的镖架角速度
    uint8_t yaw_vision;   // 0 右中档手动 yaw；1 右上档 USB 视觉 yaw，仅在遥控运动模式有效
    uint8_t switch_down;  // 有效下档指令，供人工确认机械零位
    uint32_t auto_cycle_id; // 每次有效启动沿递增；一次启动内可循环，0 不启动
    uint32_t auto_release_id; // 左拨杆上档时，每次新的手动释放操作递增
    uint32_t enable_epoch; // 使能或下档状态变化时递增，防止旧指令覆盖停机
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
