#include "dart_feed.h"
#include "robot_def.h"
#include "tim.h"

#include <assert.h>
#include <stdio.h>

TIM_HandleTypeDef htim1, htim8;
static int fail_channel = -1;
static unsigned start_count;

int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    ++start_count;
    if ((int)channel == fail_channel)
        return 1;
    timer->active[channel] = 1;
    return HAL_OK;
}

int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{
    timer->active[channel] = 0;
    return HAL_OK;
}

static void Stopped(void)
{
    assert(!htim8.active[TIM_CHANNEL_2] && !htim8.active[TIM_CHANNEL_3]);
    assert(htim8.compare[TIM_CHANNEL_2] == 0 && htim8.compare[TIM_CHANNEL_3] == 0);
    assert(!htim1.active[TIM_CHANNEL_4] && htim1.compare[TIM_CHANNEL_4] == 0);
    assert(!dart_feed_state.enabled);
    for (unsigned i = 0; i < 3; ++i) assert(dart_feed_state.pulse_us[i] == 0);
    assert(htim8.compare[TIM_CHANNEL_1] == 42); // 未使用通道不能被改变
    assert(htim1.compare[TIM_CHANNEL_1] == 1500 && htim1.active[TIM_CHANNEL_1]); // 原发射舵机保持
}

int main(void)
{
    htim8.compare[TIM_CHANNEL_1] = 42;
    htim1.compare[TIM_CHANNEL_1] = 1500;
    htim1.active[TIM_CHANNEL_1] = 1;
    DartFeedInit();
    Stopped();
    assert(start_count == 0);
    assert(dart_feed_state.start_count == 0 && dart_feed_state.stop_count == 0);
    assert(DartFeedUpdate(1, 0, DART_FEED_SERVO_2_MAX_ANGLE_DEG, 0));
    assert(htim8.active[TIM_CHANNEL_2] && htim8.active[TIM_CHANNEL_3]);
    assert(htim8.compare[TIM_CHANNEL_2] == DART_FEED_SERVO_1_PULSE_MIN_US);
    assert(htim8.compare[TIM_CHANNEL_3] == DART_FEED_SERVO_2_PULSE_MAX_US);
    assert(htim1.active[TIM_CHANNEL_4] && htim1.compare[TIM_CHANNEL_4] == DART_FEED_SERVO_3_PULSE_MIN_US);
    assert(dart_feed_state.enabled && dart_feed_state.start_count == 1);
    assert(DartFeedUpdate(1, DART_FEED_SERVO_1_MAX_ANGLE_DEG, 0, DART_FEED_SERVO_3_MAX_ANGLE_DEG));
    assert(htim8.compare[TIM_CHANNEL_2] == DART_FEED_SERVO_1_PULSE_MAX_US);
    assert(htim8.compare[TIM_CHANNEL_3] == DART_FEED_SERVO_2_PULSE_MIN_US);
    assert(htim1.compare[TIM_CHANNEL_4] == DART_FEED_SERVO_3_PULSE_MAX_US);
    assert(start_count == 3); // 持续更新角度不会反复启动PWM
    assert(DartFeedUpdate(1, DART_FEED_SERVO_1_UP_ANGLE_DEG, DART_FEED_SERVO_2_UP_ANGLE_DEG,
                          DART_FEED_SERVO_3_RELEASE_ANGLE_DEG));
    assert(htim8.compare[TIM_CHANNEL_2] > DART_FEED_SERVO_1_PULSE_MIN_US);
    assert(htim8.compare[TIM_CHANNEL_3] > DART_FEED_SERVO_2_PULSE_MIN_US);
    assert(htim1.compare[TIM_CHANNEL_4] == DART_FEED_SERVO_3_PULSE_MIN_US +
        (DART_FEED_SERVO_3_PULSE_MAX_US - DART_FEED_SERVO_3_PULSE_MIN_US) *
        DART_FEED_SERVO_3_RELEASE_ANGLE_DEG / DART_FEED_SERVO_3_MAX_ANGLE_DEG);
    unsigned changes = dart_feed_state.angle_change_count[2];
    for (unsigned i = 0; i < 1000; ++i)
        assert(DartFeedUpdate(1, DART_FEED_SERVO_1_UP_ANGLE_DEG, DART_FEED_SERVO_2_UP_ANGLE_DEG,
                             DART_FEED_SERVO_3_RELEASE_ANGLE_DEG));
    assert(dart_feed_state.start_count == 1 && dart_feed_state.stop_count == 0);
    assert(dart_feed_state.angle_change_count[2] == changes);
    assert(dart_feed_state.angle_deg[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    assert(dart_feed_state.pulse_us[2] == htim1.compare[TIM_CHANNEL_4]);
    assert(DartFeedUpdate(1, DART_FEED_SERVO_1_DOWN_ANGLE_DEG, DART_FEED_SERVO_2_DOWN_ANGLE_DEG,
                          DART_FEED_SERVO_3_LOCK_ANGLE_DEG));
    assert(htim1.compare[TIM_CHANNEL_4] == DART_FEED_SERVO_3_PULSE_MIN_US +
        (DART_FEED_SERVO_3_PULSE_MAX_US - DART_FEED_SERVO_3_PULSE_MIN_US) *
        DART_FEED_SERVO_3_LOCK_ANGLE_DEG / DART_FEED_SERVO_3_MAX_ANGLE_DEG);
    assert(!DartFeedUpdate(1, DART_FEED_SERVO_1_MAX_ANGLE_DEG + 1, 0, 0));
    Stopped();
    assert(dart_feed_state.stop_count == 1 && dart_feed_state.fault_count == 1);
    assert(!DartFeedUpdate(1, 0, DART_FEED_SERVO_2_MAX_ANGLE_DEG + 1, 0));
    Stopped();
    assert(dart_feed_state.stop_count == 1 && dart_feed_state.fault_count == 2);
    assert(!DartFeedUpdate(1, 0, 0, DART_FEED_SERVO_3_MAX_ANGLE_DEG + 1));
    Stopped();
    assert(dart_feed_state.stop_count == 1 && dart_feed_state.fault_count == 3);
    for (unsigned channel = TIM_CHANNEL_2; channel <= TIM_CHANNEL_4; ++channel) {
        fail_channel = (int)channel;
        unsigned faults = dart_feed_state.fault_count;
        assert(!DartFeedUpdate(1, 90, 90, 90));
        assert(dart_feed_state.fault_count == faults + 1);
        Stopped(); // 其中一路启动失败，三路都要停止
        fail_channel = -1;
        assert(DartFeedUpdate(1, 90, 90, 90));
        assert(DartFeedUpdate(0, 0, 0, 0));
        Stopped();
    }
    puts("dart_feed: three independent PWM channels, latch endpoints, no boot pulse, grouped stop, start failure and launch channel isolation passed");
    return 0;
}
