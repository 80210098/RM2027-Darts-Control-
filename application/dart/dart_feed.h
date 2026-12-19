#ifndef DART_FEED_H
#define DART_FEED_H

#include <stdint.h>

typedef struct {
    uint16_t angle_deg[3]; // 最近成功下发的角度，不是舵机位置反馈；下标2为扣紧舵机
    uint32_t pulse_us[3]; // 已写入比较寄存器的脉宽，禁能时为0
    uint32_t angle_change_count[3]; // 成功使能/角度变化计数，便于捕获短暂目标跳变
    uint32_t start_count; // 三路成功启动次数，持续输出时不增长
    uint32_t stop_count; // 从输出到停止的次数，重复禁能不增长
    uint32_t fault_count; // 非法角度或PWM启动失败次数
    uint8_t enabled; // 最近一次驱动更新成功且三路已启动；不是实测信号
} DartFeedDebug;
extern volatile DartFeedDebug dart_feed_state;

// 管理供镖平台两舵机及扣紧/释放舵机；初始化及禁能均不输出 PWM。
void DartFeedInit(void);
// 同次更新三路独立角度。非法角度/任一路启动失败会关闭三路并返回0。
// enable=0 关闭三路并返回1；停止脉冲不保证保持力矩。
uint8_t DartFeedUpdate(uint8_t enable, uint16_t angle_1_deg, uint16_t angle_2_deg,
                       uint16_t angle_3_deg);

#endif
