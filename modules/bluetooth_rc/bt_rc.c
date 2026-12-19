#include "bt_rc.h"

#include <stdlib.h>
#include <string.h>
#include "bsp_log.h"
#include "bsp_usart.h"
#include "daemon.h"
#include "robot_def.h"

#define BT_RC_DMA_RX_SIZE    64u
#define BT_RC_RING_CAPACITY  256u /* 必须为 2 的幂 */
#define BT_RC_RING_MASK      (BT_RC_RING_CAPACITY - 1u)
#define BT_RC_STICK_DEADBAND 10

_Static_assert((BT_RC_RING_CAPACITY & BT_RC_RING_MASK) == 0u,
               "BT_RC_RING_CAPACITY must be a power of two");

volatile BtRcDebug bt_rc;

static RC_ctrl_t bt_rc_ctrl[2];
static uint8_t bt_init_flag;
static uint8_t bt_ctrl_valid;
static uint8_t bt_safe_armed;
static uint8_t bt_estop_active;
static uint8_t bt_have_ctrl_rx;
static uint32_t bt_last_ctrl_rx_ms;
static uint32_t bt_session;
static uint32_t bt_last_status_tx_ms;

static USARTInstance *bt_usart_instance;
static DaemonInstance *bt_daemon_instance;

static uint8_t rx_ring[BT_RC_RING_CAPACITY];
static uint32_t rx_time_ms[BT_RC_RING_CAPACITY];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint32_t rx_overflow_isr;
static volatile uint32_t rx_bytes_isr;
static uint32_t rx_overflow_seen;

static BtRcHostParser host_parser;
static uint32_t frame_started_ms;
static uint8_t tx_buf[BT_RC_BOARD_FRAME_SIZE];
static uint8_t pending_pong;
static uint8_t pending_pong_seq;
static uint8_t pending_pong_tag[BT_RC_PONG_TAG_SIZE];
static uint8_t reported_auto_state;
static uint8_t reported_auto_fault;
static uint8_t reported_completed_cycles;

static int16_t RectifyBtAxis(int16_t value)
{
    if (value > BT_RC_AXIS_LIMIT)
        value = BT_RC_AXIS_LIMIT;
    else if (value < -BT_RC_AXIS_LIMIT)
        value = -BT_RC_AXIS_LIMIT;
    return (value > -BT_RC_STICK_DEADBAND && value < BT_RC_STICK_DEADBAND) ? 0 : value;
}

static void BtRcRxCallback(void)
{
    if (bt_usart_instance == NULL)
        return;

    uint16_t len = bt_usart_instance->recv_len;
    const uint8_t *buf = bt_usart_instance->recv_buff;
    rx_bytes_isr += len;
    uint32_t received_ms = HAL_GetTick();

    for (uint16_t i = 0; i < len; ++i) {
        uint16_t next = (uint16_t)((rx_head + 1u) & BT_RC_RING_MASK);
        if (next == rx_tail) {
            ++rx_overflow_isr;
            break;
        }
        rx_ring[rx_head] = buf[i];
        rx_time_ms[rx_head] = received_ms;
        rx_head = next;
    }
}

static uint8_t RingPop(uint8_t *byte, uint32_t *received_ms)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint8_t ok = rx_tail != rx_head;
    if (ok) {
        *byte = rx_ring[rx_tail];
        *received_ms = rx_time_ms[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) & BT_RC_RING_MASK);
    }
    __set_PRIMASK(irq_state);
    return ok;
}

static void BtRcLostCallback(void *id)
{
    (void)id;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (bt_daemon_instance != NULL && DaemonIsOnline(bt_daemon_instance)) {
        __set_PRIMASK(irq_state);
        return;
    }
    uint8_t was_online = bt_ctrl_valid;
    bt_ctrl_valid = 0u;
    bt_safe_armed = 0u;
    memset(bt_rc_ctrl, 0, sizeof(bt_rc_ctrl));
    __set_PRIMASK(irq_state);

    /* DaemonTask 超时后每 1 ms 会重复触发回调；切勿在 BUSY_RX 时频繁重启 DMA，
     * 否则 9600 bps 下单帧传输需 ~18 ms，会被反复打断导致永远收不齐一帧。 */
    if (bt_usart_instance != NULL &&
        bt_usart_instance->usart_handle != NULL &&
        bt_usart_instance->usart_handle->RxState == HAL_UART_STATE_READY) {
        USARTServiceInit(bt_usart_instance);
    }
    if (was_online)
        LOGWARNING("[bt_rc] bluetooth control lost");
}

static void ApplyCtrlFrame(const BtRcHostFrame *frame, uint32_t received_ms)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (bt_have_ctrl_rx && (received_ms - bt_last_ctrl_rx_ms >= DART_BT_OFFLINE_TIMEOUT_MS ||
                            !DaemonIsOnline(bt_daemon_instance))) {
        bt_ctrl_valid = 0;
        bt_safe_armed = 0;
    }
    bt_last_ctrl_rx_ms = received_ms;
    bt_have_ctrl_rx = 1u;

    if (frame->estop) {
        bt_estop_active = 1u;
        bt_safe_armed = 0u;
        bt_ctrl_valid = 0u;
        memset(bt_rc_ctrl, 0, sizeof(bt_rc_ctrl));
        __set_PRIMASK(irq_state);
        return;
    }

    if (!bt_safe_armed) {
        if (frame->switch_right != RC_SW_DOWN) {
            ++bt_rc.rx_disarmed_ignored;
            bt_ctrl_valid = 0u;
            __set_PRIMASK(irq_state);
            return;
        }
        bt_safe_armed = 1u;
        ++bt_session;
    }
    bt_estop_active = 0u;

    memcpy(&bt_rc_ctrl[LAST], &bt_rc_ctrl[TEMP], sizeof(RC_ctrl_t));
    memset(&bt_rc_ctrl[TEMP], 0, sizeof(RC_ctrl_t));
    bt_rc_ctrl[TEMP].rc.rocker_r_ = RectifyBtAxis(frame->rocker_r_);
    bt_rc_ctrl[TEMP].rc.rocker_r1 = RectifyBtAxis(frame->rocker_r1);
    bt_rc_ctrl[TEMP].rc.rocker_l_ = RectifyBtAxis(frame->rocker_l_);
    bt_rc_ctrl[TEMP].rc.rocker_l1 = RectifyBtAxis(frame->rocker_l1);
    bt_rc_ctrl[TEMP].rc.dial = RectifyBtAxis(frame->dial);
    bt_rc_ctrl[TEMP].rc.switch_right = frame->switch_right;
    bt_rc_ctrl[TEMP].rc.switch_left = frame->switch_left;
    bt_rc_ctrl[TEMP].rc_update_flag = 1u;
    bt_rc_ctrl[TEMP].received_ms = received_ms;
    bt_rc_ctrl[TEMP].session_id = bt_session;
    bt_ctrl_valid = 1u;
    DaemonReload(bt_daemon_instance);
    __set_PRIMASK(irq_state);
}

static void RefreshDebugState(uint32_t now_ms)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint8_t online = BtRcIsOnline();
    uint8_t armed = bt_safe_armed;
    uint8_t estop = bt_estop_active;
    uint8_t have_rx = bt_have_ctrl_rx;
    uint32_t last_ms = bt_last_ctrl_rx_ms;
    RC_ctrl_t cur = bt_rc_ctrl[TEMP];
    uint32_t total_bytes = rx_bytes_isr;
    uint32_t total_ovf = rx_overflow_isr;
    __set_PRIMASK(irq_state);

    bt_rc.online = online;
    bt_rc.safe_armed = armed;
    bt_rc.estop_active = estop;
    bt_rc.rx_bytes = total_bytes;
    bt_rc.rx_overflow = total_ovf;
    bt_rc.rx_age_ms = have_rx ? (uint32_t)(now_ms - last_ms) : 0xFFFFu;
    if (online) {
        bt_rc.switch_right = cur.rc.switch_right;
        bt_rc.switch_left = cur.rc.switch_left;
        bt_rc.rocker_r_ = cur.rc.rocker_r_;
        bt_rc.rocker_r1 = cur.rc.rocker_r1;
        bt_rc.rocker_l_ = cur.rc.rocker_l_;
        bt_rc.rocker_l1 = cur.rc.rocker_l1;
        bt_rc.dial = cur.rc.dial;
    } else {
        bt_rc.switch_right = RC_SW_DOWN;
        bt_rc.switch_left = RC_SW_DOWN;
        bt_rc.rocker_r_ = 0;
        bt_rc.rocker_r1 = 0;
        bt_rc.rocker_l_ = 0;
        bt_rc.rocker_l1 = 0;
        bt_rc.dial = 0;
    }
}

static void TryTransmitTelemetry(uint32_t now_ms)
{
    if (bt_usart_instance == NULL || !USARTIsReady(bt_usart_instance))
        return;

    if (pending_pong) {
        BtRcEncodePong(pending_pong_seq, pending_pong_tag, tx_buf);
        pending_pong = 0u;
        USARTSend(bt_usart_instance, tx_buf, BT_RC_BOARD_FRAME_SIZE, USART_TRANSFER_DMA);
        ++bt_rc.tx_pong_frames;
        return;
    }

    if ((uint32_t)(now_ms - bt_last_status_tx_ms) < DART_BT_STATUS_PERIOD_MS)
        return;

    bt_last_status_tx_ms = now_ms;
    BtRcBoardFrame st;
    memset(&st, 0, sizeof(st));
    st.type = BT_RC_TYPE_STATUS;
    st.seq = bt_rc.last_seq;
    st.flags = 0u;
    if (bt_rc.online)
        st.flags |= BT_RC_STATUS_ONLINE;
    if (bt_rc.safe_armed)
        st.flags |= BT_RC_STATUS_ARMED;
    if (bt_rc.estop_active)
        st.flags |= BT_RC_STATUS_ESTOP;
#if DART_REMOTE_CONTROL_MODE
    st.flags |= BT_RC_STATUS_MANUAL;
#endif
    if (bt_rc.online && bt_rc.switch_right != RC_SW_DOWN)
        st.flags |= BT_RC_STATUS_SW_EN;

    st.switch_right = bt_rc.switch_right;
    st.switch_left = bt_rc.switch_left;
    st.auto_state = reported_auto_state;
    st.auto_fault = reported_auto_fault;
    st.completed_cycles = reported_completed_cycles;
    st.rx_valid_frames = (uint16_t)(bt_rc.rx_valid_ctrl + bt_rc.rx_valid_ping);
    st.rx_bad_frames = (uint16_t)(bt_rc.rx_bad_frames > 0xFFu ? 0xFFu : bt_rc.rx_bad_frames);
    st.rx_age_ms = bt_rc.rx_age_ms > 0xFFFFu ? 0xFFFFu : (uint16_t)bt_rc.rx_age_ms;
    st.uptime_10ms = (uint16_t)(now_ms / 10u);

    BtRcEncodeStatus(&st, tx_buf);
    USARTSend(bt_usart_instance, tx_buf, BT_RC_BOARD_FRAME_SIZE, USART_TRANSFER_DMA);
    ++bt_rc.tx_status_frames;
}

RC_ctrl_t *BtRcInit(UART_HandleTypeDef *bt_usart_handle)
{
    memset(bt_rc_ctrl, 0, sizeof(bt_rc_ctrl));
    memset((void *)&bt_rc, 0, sizeof(bt_rc));
    memset(&host_parser, 0, sizeof(host_parser));
    bt_ctrl_valid = 0u;
    bt_safe_armed = 0u;
    bt_estop_active = 0u;
    bt_have_ctrl_rx = 0u;
    bt_last_ctrl_rx_ms = 0u;
    bt_last_status_tx_ms = 0u;
    rx_head = 0u;
    rx_tail = 0u;
    rx_overflow_isr = 0u;
    rx_overflow_seen = 0u;
    rx_bytes_isr = 0u;
    pending_pong = 0u;
    reported_auto_state = 0u;
    reported_auto_fault = 0u;
    reported_completed_cycles = 0u;
    bt_rc.baudrate = DART_BT_BAUDRATE;
    bt_rc.rx_age_ms = 0xFFFFu;
    bt_rc.switch_right = RC_SW_DOWN;
    bt_rc.switch_left = RC_SW_DOWN;

    USART_Init_Config_s conf;
    conf.module_callback = BtRcRxCallback;
    conf.usart_handle = bt_usart_handle;
    conf.recv_buff_size = BT_RC_DMA_RX_SIZE;
    bt_usart_instance = USARTRegister(&conf);

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = DART_BT_OFFLINE_TIMEOUT_MS,
        .init_count = DART_BT_OFFLINE_TIMEOUT_MS,
        .callback = BtRcLostCallback,
        .owner_id = NULL,
    };
    bt_daemon_instance = DaemonRegister(&daemon_conf);

    bt_init_flag = 1u;
    bt_rc.initialized = 1u;
    return bt_rc_ctrl;
}

void BtRcSetAutoStatus(uint8_t auto_state, uint8_t auto_fault, uint8_t completed_cycles)
{
    reported_auto_state = auto_state;
    reported_auto_fault = auto_fault;
    reported_completed_cycles = completed_cycles;
    bt_rc.auto_state = auto_state;
    bt_rc.auto_fault = auto_fault;
    bt_rc.completed_cycles = completed_cycles;
}

void BtRcPoll(uint32_t now_ms)
{
    if (!bt_init_flag)
        return;

    /* 若串口 DMA 因错误或其他原因停回 READY，补启接收。 */
    if (bt_usart_instance != NULL &&
        bt_usart_instance->usart_handle != NULL &&
        bt_usart_instance->usart_handle->RxState == HAL_UART_STATE_READY) {
        USARTServiceInit(bt_usart_instance);
    }

    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint32_t ovf = rx_overflow_isr;
    if (ovf != rx_overflow_seen) {
        rx_overflow_seen = ovf;
        rx_tail = rx_head;
        host_parser.count = 0u;
        bt_ctrl_valid = bt_safe_armed = 0;
    }
    if (bt_ctrl_valid && !BtRcIsOnline()) bt_ctrl_valid = bt_safe_armed = 0;
    __set_PRIMASK(irq_state);

    uint8_t byte;
    uint32_t received_ms;
    BtRcHostFrame frame;
    unsigned budget = BT_RC_RING_CAPACITY;
    uint8_t saw_estop = 0;
    uint8_t saw_down = 0;
    while (budget-- > 0u && RingPop(&byte, &received_ms)) {
        uint32_t now = HAL_GetTick();
        if (host_parser.count && now - frame_started_ms >= DART_BT_OFFLINE_TIMEOUT_MS)
            host_parser.count = 0u;
        if (now - received_ms >= DART_BT_OFFLINE_TIMEOUT_MS) {
            host_parser.count = 0u;
            continue;
        }
        if (!host_parser.count) frame_started_ms = received_ms;
        BtRcParseResult res = BtRcPushHostByte(&host_parser, byte, &frame);
        if (res == BT_RC_PARSE_BAD_FRAME) {
            ++bt_rc.rx_bad_frames;
        } else if (res == BT_RC_PARSE_OK) {
            bt_rc.last_seq = frame.seq;
            if (frame.type == BT_RC_TYPE_PING) {
                ++bt_rc.rx_valid_ping;
                pending_pong = 1u;
                pending_pong_seq = frame.seq;
                memcpy(pending_pong_tag, frame.ping_tag, BT_RC_PONG_TAG_SIZE);
            } else if (frame.type == BT_RC_TYPE_CTRL) {
                ++bt_rc.rx_valid_ctrl;
                // 一批粘包只向命令层发布一次。急停优先，其次下档，避免后帧覆盖停机。
                if (!frame.estop && (saw_estop || (saw_down && frame.switch_right != RC_SW_DOWN)))
                    continue;
                saw_estop |= frame.estop;
                saw_down |= frame.switch_right == RC_SW_DOWN;
                ApplyCtrlFrame(&frame, received_ms);
            }
        }
    }

    RefreshDebugState(HAL_GetTick());
    TryTransmitTelemetry(now_ms);
}

uint8_t BtRcIsOnline(void)
{
    if (bt_init_flag && bt_ctrl_valid && bt_safe_armed && !bt_estop_active && rx_overflow_seen == rx_overflow_isr &&
        bt_daemon_instance != NULL) {
        return DaemonIsOnline(bt_daemon_instance) &&
               HAL_GetTick() - bt_last_ctrl_rx_ms < DART_BT_OFFLINE_TIMEOUT_MS;
    }
    return 0u;
}

uint8_t BtRcGetSnapshot(RC_ctrl_t *snapshot)
{
    if (snapshot == NULL)
        return 0u;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint8_t online = BtRcIsOnline();
    if (online)
        *snapshot = bt_rc_ctrl[TEMP];
    else
        memset(snapshot, 0, sizeof(*snapshot));
    __set_PRIMASK(irq_state);
    return online;
}
