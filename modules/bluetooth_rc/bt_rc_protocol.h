#ifndef BT_RC_PROTOCOL_H
#define BT_RC_PROTOCOL_H

/* 蓝牙 SPP 替代遥控器二进制协议（小端序，无结构体直接拷贝）。
 *
 * 上位机(Mac) -> C板（固定 17 字节）：
 *   [0..1]   帧头: 0xAA 0x55
 *   [2]      帧类型: 0x01=控制帧(CTRL), 0x02=链路测试帧(PING，绝不使能机构)
 *   [3]      序列号 seq (0..255)
 *   [4..14]  负载 11 字节：
 *              CTRL: rocker_r_(i16), rocker_r1(i16), rocker_l_(i16),
 *                    rocker_l1(i16), dial(i16), switches_and_flags(u8)
 *                    其中 switches_and_flags:
 *                      bit[1:0] = switch_right (1=UP, 2=DOWN, 3=MID)
 *                      bit[3:2] = switch_left  (1=UP, 2=DOWN, 3=MID)
 *                      bit[4]   = estop (1=立即急停停机)
 *                      bit[7:5] = 保留，必须为 0
 *              PING: 最多 11 字节测试标签（如 "hello-01"），仅用于回显测通
 *   [15..16] CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF) 覆盖 [0..14]
 *
 * C板 -> 上位机(Mac)（固定 16 字节）：
 *   [0..1]   帧头: 0x55 0xAA（与上行不同，可区分真实 C 板回复与硬件短接环回）
 *   [2]      帧类型: 0x81=周期状态帧(STATUS), 0x82=测试回显帧(PONG)
 *   [3]      echo_seq（最近收到的合法帧序列号）
 *   [4..13]  负载 10 字节：
 *              STATUS:
 *                [4]    flags: bit0=online, bit1=safe_armed, bit2=estop_active,
 *                              bit3=mode_manual, bit4=sw_right_enabled
 *                [5]    bit[1:0]=switch_right, bit[3:2]=switch_left, bit[7:4]=auto_state(0..15)
 *                [6..7] rx_valid_frames (u16 回绕计数)
 *                [8]    rx_bad_frames   (u8 饱和计数，最大 255)
 *                [9]    bit[3:0]=auto_fault(0..15), bit[7:4]=completed_cycles(低4位)
 *                [10..11] rx_age_ms     (u16，未收过有效控制帧时为 0xFFFF)
 *                [12..13] uptime_10ms   (u16，每 10 ms 递增，用于确认 MCU 存活)
 *              PONG:
 *                [4..13] 原样回显 PING 负载前 10 字节
 *   [14..15] CRC-16/CCITT-FALSE 覆盖 [0..13]
 */

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define BT_RC_HOST_HDR0 0xAAu
#define BT_RC_HOST_HDR1 0x55u
#define BT_RC_BOARD_HDR0 0x55u
#define BT_RC_BOARD_HDR1 0xAAu

#define BT_RC_TYPE_CTRL   0x01u
#define BT_RC_TYPE_PING   0x02u
#define BT_RC_TYPE_STATUS 0x81u
#define BT_RC_TYPE_PONG   0x82u

#define BT_RC_HOST_FRAME_SIZE   17u
#define BT_RC_BOARD_FRAME_SIZE  16u
#define BT_RC_PING_TAG_MAX      11u
#define BT_RC_PONG_TAG_SIZE     10u

#define BT_RC_AXIS_LIMIT        660

#define BT_RC_SW_UP             1u
#define BT_RC_SW_DOWN           2u
#define BT_RC_SW_MID            3u

#define BT_RC_CTRL_FLAG_ESTOP   (1u << 4)
#define BT_RC_CTRL_FLAG_RESV    0xE0u

#define BT_RC_STATUS_ONLINE     (1u << 0)
#define BT_RC_STATUS_ARMED      (1u << 1)
#define BT_RC_STATUS_ESTOP      (1u << 2)
#define BT_RC_STATUS_MANUAL     (1u << 3)
#define BT_RC_STATUS_SW_EN      (1u << 4)

typedef struct {
    uint8_t type;
    uint8_t seq;
    int16_t rocker_r_;
    int16_t rocker_r1;
    int16_t rocker_l_;
    int16_t rocker_l1;
    int16_t dial;
    uint8_t switch_right;
    uint8_t switch_left;
    uint8_t estop;
    uint8_t ping_tag[BT_RC_PING_TAG_MAX];
} BtRcHostFrame;

typedef struct {
    uint8_t type;
    uint8_t seq;
    uint8_t flags;
    uint8_t switch_right;
    uint8_t switch_left;
    uint8_t auto_state;
    uint8_t auto_fault;
    uint8_t completed_cycles;
    uint16_t rx_valid_frames;
    uint16_t rx_bad_frames;
    uint16_t rx_age_ms;
    uint16_t uptime_10ms;
    uint8_t pong_tag[BT_RC_PONG_TAG_SIZE];
} BtRcBoardFrame;

typedef struct {
    uint8_t bytes[BT_RC_HOST_FRAME_SIZE];
    size_t count;
} BtRcHostParser;

typedef enum {
    BT_RC_PARSE_NONE = 0,
    BT_RC_PARSE_OK = 1,
    BT_RC_PARSE_BAD_FRAME = -1,
} BtRcParseResult;

static inline uint16_t BtRcReadU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline int16_t BtRcReadI16(const uint8_t *p)
{
    return (int16_t)BtRcReadU16(p);
}

static inline void BtRcWriteU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void BtRcWriteI16(uint8_t *p, int16_t v)
{
    BtRcWriteU16(p, (uint16_t)v);
}

/* CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin/refout=false, xorout=0x0000. */
static inline uint16_t BtRcCRC16(const uint8_t *p, size_t size)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)p[i] << 8;
        for (unsigned b = 0; b < 8u; ++b) {
            crc = (uint16_t)((crc & 0x8000u) ? (((uint32_t)crc << 1) ^ 0x1021u)
                                             : ((uint32_t)crc << 1));
        }
    }
    return crc;
}

static inline uint8_t BtRcSwitchValid(uint8_t sw)
{
    return sw == BT_RC_SW_UP || sw == BT_RC_SW_DOWN || sw == BT_RC_SW_MID;
}

static inline uint8_t BtRcAxisValid(int16_t v)
{
    return v >= -BT_RC_AXIS_LIMIT && v <= BT_RC_AXIS_LIMIT;
}

static inline void BtRcEncodeCtrl(const BtRcHostFrame *f, uint8_t out[BT_RC_HOST_FRAME_SIZE])
{
    out[0] = BT_RC_HOST_HDR0;
    out[1] = BT_RC_HOST_HDR1;
    out[2] = BT_RC_TYPE_CTRL;
    out[3] = f->seq;
    BtRcWriteI16(out + 4, f->rocker_r_);
    BtRcWriteI16(out + 6, f->rocker_r1);
    BtRcWriteI16(out + 8, f->rocker_l_);
    BtRcWriteI16(out + 10, f->rocker_l1);
    BtRcWriteI16(out + 12, f->dial);
    out[14] = (uint8_t)((f->switch_right & 0x03u) |
                        ((f->switch_left & 0x03u) << 2) |
                        (f->estop ? BT_RC_CTRL_FLAG_ESTOP : 0u));
    BtRcWriteU16(out + 15, BtRcCRC16(out, 15u));
}

static inline void BtRcEncodePing(uint8_t seq, const uint8_t *tag, size_t tag_len,
                                  uint8_t out[BT_RC_HOST_FRAME_SIZE])
{
    memset(out, 0, BT_RC_HOST_FRAME_SIZE);
    out[0] = BT_RC_HOST_HDR0;
    out[1] = BT_RC_HOST_HDR1;
    out[2] = BT_RC_TYPE_PING;
    out[3] = seq;
    if (tag != NULL && tag_len > 0u) {
        size_t n = tag_len > BT_RC_PING_TAG_MAX ? BT_RC_PING_TAG_MAX : tag_len;
        memcpy(out + 4, tag, n);
    }
    BtRcWriteU16(out + 15, BtRcCRC16(out, 15u));
}

static inline int BtRcDecodeHost(const uint8_t raw[BT_RC_HOST_FRAME_SIZE], BtRcHostFrame *out)
{
    if (raw[0] != BT_RC_HOST_HDR0 || raw[1] != BT_RC_HOST_HDR1)
        return 0;
    if (BtRcReadU16(raw + 15) != BtRcCRC16(raw, 15u))
        return 0;

    memset(out, 0, sizeof(*out));
    out->type = raw[2];
    out->seq = raw[3];

    if (out->type == BT_RC_TYPE_CTRL) {
        out->rocker_r_ = BtRcReadI16(raw + 4);
        out->rocker_r1 = BtRcReadI16(raw + 6);
        out->rocker_l_ = BtRcReadI16(raw + 8);
        out->rocker_l1 = BtRcReadI16(raw + 10);
        out->dial = BtRcReadI16(raw + 12);
        uint8_t sw_flags = raw[14];
        if ((sw_flags & BT_RC_CTRL_FLAG_RESV) != 0u)
            return 0;
        out->switch_right = sw_flags & 0x03u;
        out->switch_left = (sw_flags >> 2) & 0x03u;
        out->estop = (sw_flags & BT_RC_CTRL_FLAG_ESTOP) ? 1u : 0u;
        if (!BtRcAxisValid(out->rocker_r_) || !BtRcAxisValid(out->rocker_r1) ||
            !BtRcAxisValid(out->rocker_l_) || !BtRcAxisValid(out->rocker_l1) ||
            !BtRcAxisValid(out->dial) ||
            !BtRcSwitchValid(out->switch_right) || !BtRcSwitchValid(out->switch_left))
            return 0;
        return 1;
    }

    if (out->type == BT_RC_TYPE_PING) {
        memcpy(out->ping_tag, raw + 4, BT_RC_PING_TAG_MAX);
        return 1;
    }

    return 0;
}

static inline BtRcParseResult BtRcPushHostByte(BtRcHostParser *p, uint8_t byte, BtRcHostFrame *out)
{
    if (p->count == 0u) {
        if (byte == BT_RC_HOST_HDR0)
            p->bytes[p->count++] = byte;
        return BT_RC_PARSE_NONE;
    }
    if (p->count == 1u) {
        if (byte == BT_RC_HOST_HDR1) {
            p->bytes[p->count++] = byte;
        } else if (byte == BT_RC_HOST_HDR0) {
            p->bytes[0] = byte;
        } else {
            p->count = 0u;
        }
        return BT_RC_PARSE_NONE;
    }

    p->bytes[p->count++] = byte;
    if (p->count < BT_RC_HOST_FRAME_SIZE)
        return BT_RC_PARSE_NONE;

    if (BtRcDecodeHost(p->bytes, out)) {
        p->count = 0u;
        return BT_RC_PARSE_OK;
    }

    /* 帧头命中但校验/内容非法：在剩余字节中重新寻找下一个 0xAA 0x55 帧头。 */
    size_t shift = 1u;
    while (shift < BT_RC_HOST_FRAME_SIZE) {
        if (p->bytes[shift] == BT_RC_HOST_HDR0 &&
            (shift + 1u == BT_RC_HOST_FRAME_SIZE || p->bytes[shift + 1u] == BT_RC_HOST_HDR1)) {
            break;
        }
        ++shift;
    }
    size_t remain = BT_RC_HOST_FRAME_SIZE - shift;
    if (remain > 0u)
        memmove(p->bytes, p->bytes + shift, remain);
    p->count = remain;
    return BT_RC_PARSE_BAD_FRAME;
}

static inline void BtRcEncodeStatus(const BtRcBoardFrame *f, uint8_t out[BT_RC_BOARD_FRAME_SIZE])
{
    out[0] = BT_RC_BOARD_HDR0;
    out[1] = BT_RC_BOARD_HDR1;
    out[2] = BT_RC_TYPE_STATUS;
    out[3] = f->seq;
    out[4] = f->flags;
    out[5] = (uint8_t)((f->switch_right & 0x03u) |
                       ((f->switch_left & 0x03u) << 2) |
                       ((f->auto_state & 0x0Fu) << 4));
    BtRcWriteU16(out + 6, f->rx_valid_frames);
    out[8] = f->rx_bad_frames > 0xFFu ? 0xFFu : (uint8_t)f->rx_bad_frames;
    out[9] = (uint8_t)((f->auto_fault & 0x0Fu) | ((f->completed_cycles & 0x0Fu) << 4));
    BtRcWriteU16(out + 10, f->rx_age_ms);
    BtRcWriteU16(out + 12, f->uptime_10ms);
    BtRcWriteU16(out + 14, BtRcCRC16(out, 14u));
}

static inline void BtRcEncodePong(uint8_t seq, const uint8_t tag[BT_RC_PONG_TAG_SIZE],
                                  uint8_t out[BT_RC_BOARD_FRAME_SIZE])
{
    out[0] = BT_RC_BOARD_HDR0;
    out[1] = BT_RC_BOARD_HDR1;
    out[2] = BT_RC_TYPE_PONG;
    out[3] = seq;
    if (tag != NULL)
        memcpy(out + 4, tag, BT_RC_PONG_TAG_SIZE);
    else
        memset(out + 4, 0, BT_RC_PONG_TAG_SIZE);
    BtRcWriteU16(out + 14, BtRcCRC16(out, 14u));
}

static inline int BtRcDecodeBoard(const uint8_t raw[BT_RC_BOARD_FRAME_SIZE], BtRcBoardFrame *out)
{
    if (raw[0] != BT_RC_BOARD_HDR0 || raw[1] != BT_RC_BOARD_HDR1)
        return 0;
    if (BtRcReadU16(raw + 14) != BtRcCRC16(raw, 14u))
        return 0;

    memset(out, 0, sizeof(*out));
    out->type = raw[2];
    out->seq = raw[3];
    if (out->type == BT_RC_TYPE_STATUS) {
        out->flags = raw[4];
        out->switch_right = raw[5] & 0x03u;
        out->switch_left = (raw[5] >> 2) & 0x03u;
        out->auto_state = (raw[5] >> 4) & 0x0Fu;
        out->rx_valid_frames = BtRcReadU16(raw + 6);
        out->rx_bad_frames = raw[8];
        out->auto_fault = raw[9] & 0x0Fu;
        out->completed_cycles = (raw[9] >> 4) & 0x0Fu;
        out->rx_age_ms = BtRcReadU16(raw + 10);
        out->uptime_10ms = BtRcReadU16(raw + 12);
        return 1;
    }
    if (out->type == BT_RC_TYPE_PONG) {
        memcpy(out->pong_tag, raw + 4, BT_RC_PONG_TAG_SIZE);
        return 1;
    }
    return 0;
}

#endif
