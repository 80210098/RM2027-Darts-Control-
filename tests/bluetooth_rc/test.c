#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "main.h"
#include "usart.h"
#include "bsp_usart.h"
#include "daemon.h"
#include "message_center.h"
#include "robot_def.h"
#include "bt_rc.h"
#include "dart_auto.h"
#include "dart_cmd.h"

UART_HandleTypeDef huart1, huart3, huart6;

static uint8_t *rx_buffer;
static uint16_t rx_capacity;
static uint32_t irq_mask;
static uint32_t now_ms;
static unsigned dma_rx_starts;
static unsigned dma_tx_count;
static uint8_t last_tx[64];
static uint16_t last_tx_len;
static uint8_t tx_queue[16][BT_RC_BOARD_FRAME_SIZE];
static unsigned tx_queue_len;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1u; }
void __set_PRIMASK(uint32_t state) { irq_mask = state; }

int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{
    if (uart == &huart1) {
        rx_buffer = data;
        rx_capacity = size;
        uart->RxState = HAL_UART_STATE_BUSY_RX;
        ++dma_rx_starts;
    }
    return 0;
}

int HAL_UART_Transmit(UART_HandleTypeDef *u, uint8_t *p, uint16_t n, uint32_t t)
{
    (void)u; (void)p; (void)n; (void)t;
    return 0;
}

int HAL_UART_Transmit_IT(UART_HandleTypeDef *u, uint8_t *p, uint16_t n)
{
    (void)u; (void)p; (void)n;
    return 0;
}

int HAL_UART_Transmit_DMA(UART_HandleTypeDef *u, uint8_t *p, uint16_t n)
{
    assert(u == &huart1);
    assert(n <= sizeof(last_tx));
    memcpy(last_tx, p, n);
    last_tx_len = n;
    ++dma_tx_count;
    if (n == BT_RC_BOARD_FRAME_SIZE && tx_queue_len < 16u) {
        memcpy(tx_queue[tx_queue_len++], p, n);
    }
    u->gState = HAL_UART_STATE_READY;
    return 0;
}

static void feed_uart1_bytes(const uint8_t *data, size_t len)
{
    assert(rx_buffer != NULL);
    size_t pos = 0;
    while (pos < len) {
        size_t chunk = len - pos;
        if (chunk > rx_capacity)
            chunk = rx_capacity;
        memcpy(rx_buffer, data + pos, chunk);
        HAL_UARTEx_RxEventCallback(&huart1, (uint16_t)chunk);
        pos += chunk;
    }
}

static void feed_uart1_byte_by_byte(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i)
        feed_uart1_bytes(data + i, 1u);
}

static void send_ctrl_frame(uint8_t seq, uint8_t sw_r, uint8_t sw_l, int16_t rocker_l1, uint8_t estop)
{
    BtRcHostFrame f = {
        .type = BT_RC_TYPE_CTRL,
        .seq = seq,
        .rocker_l1 = rocker_l1,
        .switch_right = sw_r,
        .switch_left = sw_l,
        .estop = estop,
    };
    uint8_t pkt[BT_RC_HOST_FRAME_SIZE];
    BtRcEncodeCtrl(&f, pkt);
    feed_uart1_bytes(pkt, sizeof(pkt));
}

static void advance_ms(uint32_t delta)
{
    for (uint32_t i = 0; i < delta; ++i) {
        ++now_ms;
        DaemonTask();
        BtRcPoll(now_ms);
    }
}

static void test_protocol_and_auto_single_shot(void)
{
    huart1.gState = HAL_UART_STATE_READY;
    huart1.RxState = HAL_UART_STATE_READY;

    /* 1. RobotInit 关中断上下文下初始化不得意外打开中断，上电默认离线安全。 */
    irq_mask = 1u;
    DartAutoInit();
    DartCmdInit();
    assert(irq_mask == 1u);
    assert(dma_rx_starts == 1u);
    assert(rx_capacity == 64u);
    assert(!BtRcIsOnline());
    assert(!DartControlSourceIsOnline());
    RC_ctrl_t snap;
    memset(&snap, 0xA5, sizeof(snap));
    assert(!BtRcGetSnapshot(&snap));
    assert(irq_mask == 1u);
    RC_ctrl_t zero = {0};
    assert(memcmp(&snap, &zero, sizeof(snap)) == 0);
    irq_mask = 0u;

    /* 2. PING 帧触发 PONG 回显，但绝不能使能控制或喂狗。 */
    uint8_t ping_pkt[BT_RC_HOST_FRAME_SIZE];
    BtRcEncodePing(7u, (const uint8_t *)"hello-01", 8u, ping_pkt);
    tx_queue_len = 0u;
    feed_uart1_byte_by_byte(ping_pkt, sizeof(ping_pkt));
    now_ms = 10u;
    BtRcPoll(now_ms);
    assert(!BtRcIsOnline());
    assert(bt_rc.rx_valid_ping == 1u);
    assert(bt_rc.tx_pong_frames == 1u);
    assert(tx_queue_len == 1u);
    BtRcBoardFrame reply;
    assert(BtRcDecodeBoard(tx_queue[0], &reply));
    assert(reply.type == BT_RC_TYPE_PONG);
    assert(reply.seq == 7u);
    assert(memcmp(reply.pong_tag, "hello-01\0\0", BT_RC_PONG_TAG_SIZE) == 0);

    /* 3. 上电未先收到 DOWN 之前，直接发 UP 控制帧必须被拒绝（防止开机/重连突动）。 */
    send_ctrl_frame(1u, RC_SW_UP, RC_SW_UP, 0, 0u);
    now_ms = 20u;
    BtRcPoll(now_ms);
    assert(!BtRcIsOnline());
    assert(!bt_rc.safe_armed);
    assert(bt_rc.rx_disarmed_ignored == 1u);

    /* 4. 杂音 + 粘包解析测试：发杂音 + 安全 DOWN 帧解锁。 */
    uint8_t noise[] = {0x00, 0xAA, 0xAA, 0x01, 0x55, 0xFF, 0xAA, 0x55, 0x01, 0x99};
    feed_uart1_bytes(noise, sizeof(noise));
    send_ctrl_frame(2u, RC_SW_DOWN, RC_SW_DOWN, 0, 0u);
    now_ms = 30u;
    Subscriber_t *sub = SubRegister(DART_LAUNCH_CMD_TOPIC, sizeof(DartLaunch_Ctrl_Cmd_s));
    DartCmdTask();
    assert(BtRcIsOnline());
    assert(bt_rc.safe_armed == 1u);

    DartLaunch_Ctrl_Cmd_s cmd = {0};
    assert(SubGetMessage(sub, &cmd));
    assert(cmd.motion_mode == DART_AUTO_SEQUENCE);
    assert(cmd.enable == DART_LAUNCH_DISABLED);

    /* 5. 完整蓝牙自动单发闭环：
     *    按 1 (UP) -> PREPARE -> FEED_UP -> LOAD -> COCK -> RETURN_HOME -> WAIT_RELEASE
     *    -> 提前按 2 被丢弃 -> WAIT_RELEASE 下按 2 (rocker_l1=+400) -> RELEASE
     *    -> 300ms 后停回 IDLE（绝不自动开始下一发上弹！）-> 回 DOWN 再按 1 开始第 2 发。 */
    DartAutoFeedback fb = { .ready = 1u };
    DartAutoOutput out = {0};
    uint8_t seq = 10u;

    /* 按 1：发 UP（右/左均 UP，rocker_l1=0） */
    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0u);
    for (unsigned ms = 0; ms < 25000u; ++ms) {
        ++now_ms;
        DaemonTask();
        if (ms % 50u == 0u) {
            /* 在 LOAD 途中刻意夹带一次提前按 2 (+400)，验证回程后不会误发射。 */
            int16_t l1 = (dart_auto.state == DART_AUTO_LOAD && ms % 100u == 0u) ? 400 : 0;
            send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, l1, 0u);
        }
        DartCmdTask();
        assert(SubGetMessage(sub, &cmd));
        assert(cmd.enable == DART_LAUNCH_ENABLED);
        fb.manual_release_id = cmd.auto_release_id;
        DartAutoUpdate(1u, cmd.auto_cycle_id, &fb, now_ms, &out);
        /* 理想位置跟随模型 */
        for (unsigned i = 0; i < 2u; ++i)
            fb.motor_angle_deg[i] = out.motor_target_deg[i];
        if (dart_auto.state == DART_AUTO_WAIT_RELEASE)
            break;
    }
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE);
    assert(out.enable == 1u);
    assert(out.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);

    /* 验证 STATUS 帧已正确编码 WAIT_RELEASE 阶段 */
    tx_queue_len = 0u;
    for (unsigned ms = 0; ms < DART_BT_STATUS_PERIOD_MS + 5u; ++ms) {
        ++now_ms;
        DaemonTask();
        if (ms % 50u == 0u)
            send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0u);
        DartCmdTask();
        assert(SubGetMessage(sub, &cmd));
        fb.manual_release_id = cmd.auto_release_id;
        DartAutoUpdate(1u, cmd.auto_cycle_id, &fb, now_ms, &out);
    }
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE); /* 提前按 2 绝不能导致自动误发 */
    assert(tx_queue_len >= 1u);
    BtRcBoardFrame st_wait;
    assert(BtRcDecodeBoard(tx_queue[tx_queue_len - 1u], &st_wait));
    assert(st_wait.type == BT_RC_TYPE_STATUS);
    assert((st_wait.flags & BT_RC_STATUS_MANUAL) == 0u);
    assert(st_wait.auto_state == DART_AUTO_WAIT_RELEASE);
    assert(st_wait.auto_fault == DART_AUTO_FAULT_NONE);

    /* 按 2：发一次 rocker_l1 = +400 脉冲，随后回 0 */
    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 400, 0u);
    ++now_ms;
    DaemonTask();
    DartCmdTask();
    assert(SubGetMessage(sub, &cmd));
    fb.manual_release_id = cmd.auto_release_id;
    DartAutoUpdate(1u, cmd.auto_cycle_id, &fb, now_ms, &out);
    assert(dart_auto.state == DART_AUTO_RELEASE);
    assert(out.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);

    /* 保持释放 300 ms + 额外 200 ms（仍未切 DOWN），确认发射完毕后停回 IDLE 且不自动续弹 */
    for (unsigned ms = 0; ms < DART_AUTO_RELEASE_MS + 200u; ++ms) {
        ++now_ms;
        DaemonTask();
        if (ms % 50u == 0u)
            send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0u);
        DartCmdTask();
        assert(SubGetMessage(sub, &cmd));
        fb.manual_release_id = cmd.auto_release_id;
        DartAutoUpdate(1u, cmd.auto_cycle_id, &fb, now_ms, &out);
    }
    assert(dart_auto.state == DART_AUTO_IDLE);
    assert(dart_auto.completed_cycles == 1u);
    assert(out.enable == 0u);

    /* Mac 收到 IDLE 后自动回 DOWN 待机，随后用户再次按 1 (UP) 应顺利开始第 2 发上弹 */
    send_ctrl_frame(seq++, RC_SW_DOWN, RC_SW_DOWN, 0, 0u);
    ++now_ms; DaemonTask(); DartCmdTask();
    assert(SubGetMessage(sub, &cmd));
    assert(cmd.enable == DART_LAUNCH_DISABLED);
    DartAutoUpdate(0u, cmd.auto_cycle_id, NULL, now_ms, &out);

    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0u);
    ++now_ms; DaemonTask(); DartCmdTask();
    assert(SubGetMessage(sub, &cmd));
    assert(cmd.enable == DART_LAUNCH_ENABLED);
    fb.manual_release_id = cmd.auto_release_id;
    DartAutoUpdate(1u, cmd.auto_cycle_id, &fb, now_ms, &out);
    assert(dart_auto.state == DART_AUTO_PREPARE);
    assert(out.enable == 1u);

    /* 第二轮在等待释放阶段断联。即使重新 DOWN / UP，也必须保持故障锁定。 */
    for (unsigned ms = 0; ms < 25000 && dart_auto.state != DART_AUTO_WAIT_RELEASE; ++ms) {
        ++now_ms;
        DaemonTask();
        if (ms % 50 == 0) send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0);
        DartCmdTask();
        assert(SubGetMessage(sub, &cmd) && cmd.enable);
        DartAutoUpdate(1, cmd.auto_cycle_id, &fb, now_ms, &out);
        for (unsigned i = 0; i < 2; ++i) fb.motor_angle_deg[i] = out.motor_target_deg[i];
    }
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE);
    for (unsigned ms = 0; ms <= DART_BT_OFFLINE_TIMEOUT_MS; ++ms) {
        ++now_ms;
        DaemonTask();
        DartCmdTask();
        assert(SubGetMessage(sub, &cmd));
        DartAutoUpdate(cmd.enable, cmd.auto_cycle_id, &fb, now_ms, &out);
    }
    assert(!cmd.enable && !out.enable && dart_auto.recovery_required);
    send_ctrl_frame(seq++, RC_SW_DOWN, RC_SW_DOWN, 0, 0);
    DartCmdTask();
    assert(SubGetMessage(sub, &cmd) && !cmd.enable && cmd.switch_down);
    DartAutoUpdate(0, cmd.auto_cycle_id, NULL, now_ms, &out);
    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0);
    DartCmdTask();
    assert(SubGetMessage(sub, &cmd) && cmd.enable);
    DartAutoUpdate(1, cmd.auto_cycle_id, &fb, now_ms, &out);
    assert(!out.enable && dart_auto.fault == DART_AUTO_FAULT_RECOVERY_REQUIRED);

    /* 6. ESTOP 与超时断联立即停机且不打断 BUSY_RX DMA */
    send_ctrl_frame(seq++, RC_SW_DOWN, RC_SW_DOWN, 0, 1u);
    send_ctrl_frame(seq++, RC_SW_DOWN, RC_SW_DOWN, 0, 0u);
    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0u);
    ++now_ms; DaemonTask(); DartCmdTask();
    assert(!BtRcIsOnline());
    assert(bt_rc.estop_active == 1u);
    assert(bt_rc.safe_armed == 0u);

    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0u);
    DartCmdTask();
    assert(bt_rc.estop_active && !BtRcIsOnline());

    send_ctrl_frame(seq++, RC_SW_DOWN, RC_SW_DOWN, 0, 0u);
    ++now_ms; DaemonTask(); DartCmdTask();
    assert(BtRcIsOnline());

    unsigned rx_starts_before_timeout = dma_rx_starts;
    advance_ms(DART_BT_OFFLINE_TIMEOUT_MS + 50u);
    assert(!BtRcIsOnline());
    assert(!bt_rc.safe_armed);
    assert(dma_rx_starts == rx_starts_before_timeout);

    huart1.RxState = HAL_UART_STATE_READY;
    advance_ms(2u);
    assert(dma_rx_starts == rx_starts_before_timeout + 1u);

    now_ms = UINT32_MAX - 100u;
    send_ctrl_frame(seq++, RC_SW_DOWN, RC_SW_DOWN, 0, 0u);
    DartCmdTask();
    assert(BtRcIsOnline());
    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0u);
    now_ms += DART_BT_OFFLINE_TIMEOUT_MS;
    DartCmdTask(); // 过期的积压帧不能按本次轮询时间续命。
    assert(!BtRcIsOnline() && !bt_rc.safe_armed);
    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0u);
    DartCmdTask();
    assert(!BtRcIsOnline());
    send_ctrl_frame(seq++, RC_SW_DOWN, RC_SW_DOWN, 0, 0u);
    DartCmdTask();
    assert(BtRcIsOnline());
    now_ms += DART_BT_OFFLINE_TIMEOUT_MS;
    assert(!BtRcIsOnline());

    BtRcHostFrame split = {.seq = seq++, .type = BT_RC_TYPE_CTRL,
        .switch_right = RC_SW_DOWN, .switch_left = RC_SW_DOWN};
    uint8_t packet[BT_RC_HOST_FRAME_SIZE];
    BtRcEncodeCtrl(&split, packet);
    feed_uart1_bytes(packet, 8);
    DartCmdTask();
    now_ms += DART_BT_OFFLINE_TIMEOUT_MS;
    feed_uart1_bytes(packet + 8, sizeof(packet) - 8);
    DartCmdTask();
    assert(!BtRcIsOnline());
    send_ctrl_frame(seq++, RC_SW_DOWN, RC_SW_DOWN, 0, 0);
    send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0);
    DartCmdTask();
    assert(BtRcIsOnline() && SubGetMessage(sub, &cmd) && cmd.switch_down && !cmd.enable);
    for (unsigned i = 0; i < 20; ++i) send_ctrl_frame(seq++, RC_SW_UP, RC_SW_UP, 0, 0);
    assert(!BtRcIsOnline());
    DartCmdTask();
    assert(!bt_rc.safe_armed && bt_rc.rx_overflow);

    /* 7. 导出 C 编码的 PONG 和含自动状态的 STATUS 十六进制供 Python 互通校验。 */
    uint8_t py_pong[BT_RC_BOARD_FRAME_SIZE];
    uint8_t py_status[BT_RC_BOARD_FRAME_SIZE];
    BtRcEncodePong(42u, (const uint8_t *)"hello-02\0\0", py_pong);
    BtRcBoardFrame sample_st = {
        .type = BT_RC_TYPE_STATUS,
        .seq = 99u,
        .flags = BT_RC_STATUS_ONLINE | BT_RC_STATUS_ARMED | BT_RC_STATUS_SW_EN,
        .switch_right = RC_SW_UP,
        .switch_left = RC_SW_UP,
        .auto_state = DART_AUTO_WAIT_RELEASE,
        .auto_fault = DART_AUTO_FAULT_NONE,
        .completed_cycles = 3u,
        .rx_valid_frames = 1234u,
        .rx_bad_frames = 5u,
        .rx_age_ms = 22u,
        .uptime_10ms = 5678u,
    };
    BtRcEncodeStatus(&sample_st, py_status);
    printf("VECTOR_PONG=");
    for (size_t i = 0; i < sizeof(py_pong); ++i) printf("%02x", py_pong[i]);
    printf("\nVECTOR_STATUS=");
    for (size_t i = 0; i < sizeof(py_status); ++i) printf("%02x", py_status[i]);
    printf("\nPASS: bt_rc auto 1-load/2-fire single-shot, early-2 guard, status telemetry, estop, timeout, DMA guard\n");
}

int main(int argc, char **argv)
{
    test_protocol_and_auto_single_shot();
    if (argc == 3 && strcmp(argv[1], "--verify-ctrl-hex") == 0) {
        const char *hex = argv[2];
        assert(strlen(hex) == BT_RC_HOST_FRAME_SIZE * 2u);
        uint8_t raw[BT_RC_HOST_FRAME_SIZE];
        for (size_t i = 0; i < BT_RC_HOST_FRAME_SIZE; ++i) {
            unsigned v = 0;
            assert(sscanf(hex + i * 2u, "%2x", &v) == 1);
            raw[i] = (uint8_t)v;
        }
        BtRcHostFrame dec;
        assert(BtRcDecodeHost(raw, &dec));
        assert(dec.type == BT_RC_TYPE_CTRL);
        assert(dec.seq == 77u);
        assert(dec.rocker_r_ == -321 && dec.rocker_r1 == 456);
        assert(dec.rocker_l_ == 250 && dec.rocker_l1 == -400 && dec.dial == 123);
        assert(dec.switch_right == RC_SW_MID && dec.switch_left == RC_SW_UP && dec.estop == 0u);
        puts("PASS: Python->C CTRL frame byte-for-byte interop");
    }
    return 0;
}
