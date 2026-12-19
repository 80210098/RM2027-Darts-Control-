#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "remote_control.h"
#include "bsp_usart.h"
#include "daemon.h"
#include "message_center.h"

UART_HandleTypeDef huart1, huart3, huart6;
static uint8_t *rx_buffer;
static uint16_t rx_capacity;
static uint32_t irq_mask;
static uint32_t now_ms;
uint32_t HAL_GetTick(void) { return now_ms; }
static unsigned dma_restarts, callback_count;
static USARTInstance *extra_uart;
static unsigned pending_copy_interrupt;
static void (*interrupt_callback)(void);

uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t state)
{
    irq_mask = state;
    if (!state && pending_copy_interrupt && interrupt_callback) {
        pending_copy_interrupt = 0;
        interrupt_callback();
    }
}

void *TestMemcpy(void *dest, const void *src, size_t size)
{
    unsigned char *d = dest;
    const unsigned char *s = src;
    for (size_t i = 0; i < size; ++i) {
        d[i] = s[i];
        if (i == size / 2 && pending_copy_interrupt && !irq_mask && interrupt_callback) {
            pending_copy_interrupt = 0;
            interrupt_callback();
        }
    }
    return dest;
}

int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{
    if (uart == &huart3) { rx_buffer = data; rx_capacity = size; }
    ++dma_restarts;
    return 0;
}
int HAL_UART_Transmit(UART_HandleTypeDef *u, uint8_t *p, uint16_t n, uint32_t t)
{ (void)u; (void)p; (void)n; (void)t; return 0; }
int HAL_UART_Transmit_IT(UART_HandleTypeDef *u, uint8_t *p, uint16_t n)
{ (void)u; (void)p; (void)n; return 0; }
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *u, uint8_t *p, uint16_t n)
{ (void)u; (void)p; (void)n; return 0; }

static void pack_frame(uint8_t *buf, int right_x, int right_y, int left_x, int left_y,
                       int dial, uint8_t right_switch, uint8_t left_switch)
{
    unsigned ch[4] = {right_x + 1024, right_y + 1024, left_x + 1024, left_y + 1024};
    memset(buf, 0, 18);
    for (unsigned channel = 0; channel < 4; ++channel)
        for (unsigned bit = 0; bit < 11; ++bit)
            buf[(11 * channel + bit) / 8] |=
                ((ch[channel] >> bit) & 1u) << ((11 * channel + bit) % 8);
    buf[5] |= right_switch << 4 | left_switch << 6;
    unsigned wheel = dial + 1024;
    buf[16] = wheel & 255;
    buf[17] = wheel >> 8;
}

static void valid_frame(void)
{
    pack_frame(rx_buffer, -660, 660, 123, -321, 9, RC_SW_UP, RC_SW_MID);
    HAL_UARTEx_RxEventCallback(&huart3, 18);
}

static void expect_offline(void)
{
    RC_ctrl_t snapshot;
    memset(&snapshot, 0xa5, sizeof(snapshot));
    assert(!RemoteControlGetSnapshot(&snapshot));
    assert(!RemoteControlIsOnline());
    RC_ctrl_t blank = {0};
    assert(!memcmp(&snapshot, &blank, sizeof(snapshot)));
}

static void test_remote(void)
{
    irq_mask = 1; // RobotInit 原来已关中断，快照不得意外开中断。
    RemoteControlInit(&huart3);
    assert(rx_capacity == 18);
    expect_offline();
    assert(irq_mask == 1);
    irq_mask = 0;
    valid_frame();
    RC_ctrl_t snapshot;
    assert(RemoteControlGetSnapshot(&snapshot));
    assert(!irq_mask);
    assert(snapshot.rc.rocker_r_ == -660 && snapshot.rc.rocker_r1 == 660);
    assert(snapshot.rc.rocker_l_ == 123 && snapshot.rc.rocker_l1 == -321);
    assert(snapshot.rc.dial == 0 && snapshot.rc.switch_right == RC_SW_UP);
    assert(snapshot.rc.switch_left == RC_SW_MID);

    // 短帧含一份看似合法的 buffer，也不能被解析或延续在线状态。
    pack_frame(rx_buffer, 100, 100, 100, 100, 0, RC_SW_UP, RC_SW_UP);
    HAL_UARTEx_RxEventCallback(&huart3, 6);
    expect_offline();
    valid_frame();
    pack_frame(rx_buffer, 661, 0, 0, 0, 0, RC_SW_UP, RC_SW_UP);
    HAL_UARTEx_RxEventCallback(&huart3, 18);
    expect_offline();
    valid_frame();
    pack_frame(rx_buffer, 0, 0, 0, 0, -661, RC_SW_UP, RC_SW_UP);
    HAL_UARTEx_RxEventCallback(&huart3, 18);
    expect_offline();
    valid_frame();
    pack_frame(rx_buffer, 0, 0, 0, 0, 0, 0, RC_SW_UP);
    HAL_UARTEx_RxEventCallback(&huart3, 18);
    expect_offline();
    valid_frame();
    pack_frame(rx_buffer, 0, 0, 0, 0, 0, RC_SW_UP, 0);
    HAL_UARTEx_RxEventCallback(&huart3, 18);
    expect_offline();
    valid_frame();
    for (unsigned i = 0; i < RC_OFFLINE_TIMEOUT_MS; ++i)
        DaemonTask();
    expect_offline();
    unsigned old_restarts = dma_restarts;
    huart3.RxState = HAL_UART_STATE_READY;
    DaemonTask();
    assert(dma_restarts > old_restarts);
    old_restarts = dma_restarts;
    huart3.RxState = HAL_UART_STATE_BUSY_RX;
    DaemonTask();
    assert(dma_restarts == old_restarts);
    valid_frame();
    assert(RemoteControlGetSnapshot(&snapshot));
    assert(!RemoteControlGetSnapshot(NULL));

    now_ms = UINT32_MAX - 5;
    valid_frame();
    now_ms += RC_OFFLINE_TIMEOUT_MS - 1;
    assert(RemoteControlGetSnapshot(&snapshot));
    ++now_ms;
    expect_offline(); // 守护任务尚未执行，也须按接收时间失效。

    // 持续非法帧绝不能喂狗；超时后需执行离线恢复。
    for (unsigned i = 0; i <= RC_OFFLINE_TIMEOUT_MS; ++i) {
        memset(rx_buffer, 0, 18);
        HAL_UARTEx_RxEventCallback(&huart3, 18);
        DaemonTask();
    }
    expect_offline();
    puts("PASS: DBUS frame length/ranges/switches, snapshot, startup and timeout");
}

typedef struct { unsigned first, second, third, fourth; } Payload;
static Publisher_t *race_pub;
static Payload next_payload;
static void publish_interrupt(void) { PubPushMessage(race_pub, &next_payload); }

static void test_queue(void)
{
    Publisher_t *pub = PubRegister("control", sizeof(Payload));
    assert(pub->pub_registered_flag == 1);
    Subscriber_t *first = SubRegister("control", sizeof(Payload));
    Subscriber_t *second = SubRegister("control", sizeof(Payload));
    Payload out = {0};
    assert(!SubGetMessage(first, &out));
    for (unsigned i = 0; i < QUEUE_SIZE + 2; ++i) {
        Payload in = {i, i + 10, i + 20, i + 30};
        assert(PubPushMessage(pub, &in) == 2);
    }
    for (unsigned i = 2; i < QUEUE_SIZE + 2; ++i) {
        assert(SubGetMessage(first, &out));
        assert(out.first == i && out.second == i + 10 && out.fourth == i + 30);
        assert(SubGetMessage(second, &out) && out.first == i);
    }
    assert(!SubGetMessage(first, &out));
    assert(!SubGetMessage(second, &out));
    assert(!PubPushMessage(NULL, &out));
    assert(!SubGetMessage(NULL, &out));

    // 模拟 memcpy 中间高优先级发布者抢占。临界区应将该发布推迟到完整读取之后。
    Payload current = {11, 22, 33, 44};
    next_payload = (Payload){55, 66, 77, 88};
    PubPushMessage(pub, &current);
    race_pub = pub;
    interrupt_callback = publish_interrupt;
    pending_copy_interrupt = 1;
    assert(SubGetMessage(first, &out));
    assert(!memcmp(&out, &current, sizeof(out)));
    assert(!pending_copy_interrupt);
    assert(SubGetMessage(first, &out));
    assert(!memcmp(&out, &next_payload, sizeof(out)));
    interrupt_callback = NULL;

    irq_mask = 1;
    PubPushMessage(pub, &current);
    assert(irq_mask == 1);
    SubGetMessage(first, &out);
    assert(irq_mask == 1);
    irq_mask = 0;
    printf("PASS: queue depth %u, FIFO/drop-oldest, subscribers, atomic copy and IRQ restore\n", QUEUE_SIZE);
}

static void extra_callback(void)
{
    assert(extra_uart->recv_len == 4);
    assert(extra_uart->recv_buff[0] == 0x5a);
    ++callback_count;
}

static void test_usart_compatibility(void)
{
    USART_Init_Config_s config = {
        .recv_buff_size = 16, .usart_handle = &huart1, .module_callback = extra_callback,
    };
    extra_uart = USARTRegister(&config);
    memset(extra_uart->recv_buff, 0xa5, 16);
    extra_uart->recv_buff[0] = 0x5a;
    HAL_UARTEx_RxEventCallback(&huart1, 4);
    assert(callback_count == 1 && extra_uart->recv_len == 4);
    for (unsigned i = 0; i < 16; ++i) assert(extra_uart->recv_buff[i] == 0);
    HAL_UARTEx_RxEventCallback(&huart1, 500);
    assert(callback_count == 1); // 异常长度不回调、也不能越界清空。
    huart1.gState = HAL_UART_STATE_READY;
    assert(USARTIsReady(extra_uart));
    huart1.gState = HAL_UART_STATE_BUSY_TX;
    assert(!USARTIsReady(extra_uart));
    puts("PASS: existing no-argument USART callbacks, actual length and buffer bounds");
}

int main(void)
{
    test_remote();
    test_queue();
    test_usart_compatibility();
    return 0;
}
