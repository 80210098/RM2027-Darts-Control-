#!/usr/bin/env python3
"""Host regression for Bluetooth RC firmware + Python macOS controller interop."""
import os
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import bt_remote  # noqa: E402


def run_c_firmware_tests() -> dict[str, bytes]:
    with tempfile.TemporaryDirectory(prefix="dart-bt-rc-") as tmp_dir:
        tmp = Path(tmp_dir)
        stubs = {
            "main.h": """#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { unsigned unused; } DMA_HandleTypeDef;
typedef struct {
    unsigned gState, RxState;
    DMA_HandleTypeDef *hdmarx;
} UART_HandleTypeDef;
#define DMA_IT_HT 1u
#define HAL_UART_STATE_READY 0x20u
#define HAL_UART_STATE_BUSY_RX 0x22u
#define HAL_UART_STATE_BUSY_TX 0x21u
#define __HAL_DMA_DISABLE_IT(dma, flags) ((void)(dma), (void)(flags))
#define __HAL_UNLOCK(uart) ((void)(uart))
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t state);
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *, uint16_t);
""",
            "usart.h": "#pragma once\n#include \"main.h\"\nextern UART_HandleTypeDef huart1, huart3, huart6;\n",
            "bsp_log.h": "#pragma once\n#define LOGWARNING(...) ((void)0)\n#define LOGERROR(...) ((void)0)\n",
            "bsp_dwt.h": "#pragma once\n",
            "buzzer.h": "#pragma once\n",
            "ins_task.h": "#pragma once\ntypedef struct { float unused; } attitude_t;\n",
            "bsp_can.h": "#pragma once\n",
            "motor_def.h": "#pragma once\n#define MOTOR_DIRECTION_NORMAL 0\n#define MOTOR_DIRECTION_REVERSE 1\n",
        }
        for name, content in stubs.items():
            (tmp / name).write_text(content)

        exe = tmp / "bt-rc-test"
        includes = [
            tmp,
            ROOT / "application",
            ROOT / "application/dart",
            ROOT / "modules/bluetooth_rc",
            ROOT / "modules/remote",
            ROOT / "modules/daemon",
            ROOT / "modules/message_center",
            ROOT / "bsp/usart",
        ]
        sources = [
            ROOT / "tests/bluetooth_rc/test.c",
            ROOT / "modules/bluetooth_rc/bt_rc.c",
            ROOT / "application/dart/dart_cmd.c",
            ROOT / "application/dart/dart_auto.c",
            ROOT / "bsp/usart/bsp_usart.c",
            ROOT / "modules/daemon/daemon.c",
            ROOT / "modules/message_center/message_center.c",
        ]
        cmd = [
            os.environ.get("CC", "cc"),
            "-std=gnu17",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-fsanitize=address,undefined",
            "-fno-omit-frame-pointer",
            "-DDART_CONTROL_MODE=2",
            *[f"-I{p}" for p in includes],
            *[str(s) for s in sources],
            "-lm",
            "-o",
            str(exe),
        ]
        subprocess.run(cmd, check=True)
        py_ctrl = bt_remote.encode_ctrl_frame(
            seq=77,
            rocker_r_=-321,
            rocker_r1=456,
            rocker_l_=250,
            rocker_l1=-400,
            dial=123,
            switch_right=bt_remote.SW_MID,
            switch_left=bt_remote.SW_UP,
            estop=False,
        )
        res = subprocess.run(
            [str(exe), "--verify-ctrl-hex", py_ctrl.hex()],
            check=True,
            capture_output=True,
            text=True,
            env={**os.environ, "ASAN_OPTIONS": "detect_leaks=0"},
        )
        print(res.stdout.strip())
        vectors: dict[str, bytes] = {}
        for line in res.stdout.splitlines():
            if "=" in line and line.startswith("VECTOR_"):
                k, v = line.split("=", 1)
                vectors[k] = bytes.fromhex(v.strip())
        return vectors


def run_python_interop_tests(vectors: dict[str, bytes]) -> None:
    dec = bt_remote.StreamDecoder()
    events = dec.feed(b"\x01\x02" + vectors["VECTOR_PONG"] + vectors["VECTOR_STATUS"])
    assert len(events) == 2
    pong, st = events
    assert isinstance(pong, bt_remote.BoardPong)
    assert pong.seq == 42 and pong.tag.startswith(b"hello-02")
    assert isinstance(st, bt_remote.BoardStatus)
    assert st.seq == 99 and st.online and st.armed and (not st.manual_mode) and st.sw_enabled
    assert st.switch_right == bt_remote.SW_UP and st.switch_left == bt_remote.SW_UP
    assert st.auto_state == bt_remote.AUTO_WAIT_RELEASE and st.auto_fault == 0 and st.completed_cycles == 3
    assert st.rx_valid == 1234 and st.rx_bad == 5 and st.rx_age_ms == 22 and st.uptime_10ms == 5678
    assert dec.take_garbage() == b"\x01\x02"

    # Loopback frame detection (0xAA 0x55 echoed directly back)
    ping_pkt = bt_remote.encode_ping_frame(11, "hello-01")
    lb_events = dec.feed(ping_pkt)
    assert len(lb_events) == 1 and isinstance(lb_events[0], bt_remote.LoopbackEcho)
    assert lb_events[0].seq == 11 and lb_events[0].frame_type == bt_remote.TYPE_PING

    # AutoControlState: 1=上弹, 2=发射（仅 WAIT_RELEASE 放行）, 发射后自动回待机, SPACE 急停
    acs = bt_remote.AutoControlState()
    idle_st = bt_remote.BoardStatus(
        seq=1, flags=bt_remote.STATUS_ONLINE | bt_remote.STATUS_ARMED,
        switch_right=bt_remote.SW_DOWN, switch_left=bt_remote.SW_DOWN,
        rx_valid=1, rx_bad=0, rx_age_ms=10, uptime_10ms=100,
        auto_state=bt_remote.AUTO_IDLE, auto_fault=0, completed_cycles=0,
    )
    acs.on_board_status(idle_st, 1.0)
    acs.handle_key(ord("2"), 1.05)  # 未上弹完毕时按 2 必须被拦截
    assert acs.rocker_l1 == 0 and acs.switch_right == bt_remote.SW_DOWN
    acs.handle_key(ord("1"), 1.1)  # 按 1 启动上弹
    assert acs.switch_right == bt_remote.SW_UP and acs.switch_left == bt_remote.SW_UP
    wait_st = bt_remote.BoardStatus(
        seq=2, flags=bt_remote.STATUS_ONLINE | bt_remote.STATUS_ARMED | bt_remote.STATUS_SW_EN,
        switch_right=bt_remote.SW_UP, switch_left=bt_remote.SW_UP,
        rx_valid=2, rx_bad=0, rx_age_ms=10, uptime_10ms=200,
        auto_state=bt_remote.AUTO_WAIT_RELEASE, auto_fault=0, completed_cycles=0,
    )
    acs.on_board_status(wait_st, 2.0)
    acs.handle_key(ord("2"), 2.1)  # 上弹完毕按 2 发射
    assert acs.rocker_l1 == 400
    acs.tick(2.4)
    assert acs.rocker_l1 == 0
    rel_st = bt_remote.BoardStatus(
        seq=3, flags=bt_remote.STATUS_ONLINE | bt_remote.STATUS_ARMED | bt_remote.STATUS_SW_EN,
        switch_right=bt_remote.SW_UP, switch_left=bt_remote.SW_UP,
        rx_valid=3, rx_bad=0, rx_age_ms=10, uptime_10ms=230,
        auto_state=bt_remote.AUTO_RELEASE, auto_fault=0, completed_cycles=0,
    )
    acs.on_board_status(rel_st, 2.5)
    acs.on_board_status(idle_st, 2.9)  # 发射完毕回到 IDLE -> 自动撤回下档并计数
    assert acs.session_shots == 1 and acs.switch_right == bt_remote.SW_DOWN
    acs.handle_key(ord(" "), 3.0)
    assert acs.estop and acs.switch_right == bt_remote.SW_DOWN
    acs.handle_key(ord("1"), 3.1)  # 急停中不能直接按 1
    assert acs.switch_right == bt_remote.SW_DOWN
    acs.handle_key(ord("0"), 3.2)  # 按 0 解除急停回到待机
    assert not acs.estop and acs.switch_right == bt_remote.SW_DOWN
    acs.handle_key(ord("1"), 5.0)  # 过期的待机回报不能启动，也不排队等重连
    acs.on_board_status(idle_st, 5.1)
    acs.tick(5.4)
    assert acs.switch_right == bt_remote.SW_DOWN and acs.can_load(5.4)

    # End-to-end POSIX pipe test of `bt_remote.py ping` against simulated C-board responder
    h2b_r, h2b_w = os.pipe()
    b2h_r, b2h_w = os.pipe()
    os.set_blocking(b2h_r, False)
    stop_flag = threading.Event()

    class PipeSerial:
        def __init__(self, _port: str, _baud: int = 9600) -> None:
            pass

        def __enter__(self) -> "PipeSerial":
            return self

        def __exit__(self, *_: object) -> None:
            pass

        def write(self, data: bytes) -> int:
            return os.write(h2b_w, data)

        def read_available(self, timeout: float = 0.0) -> bytes:
            ser = orig_serial("/dev/null", 9600)
            ser.fd = b2h_r
            return ser.read_available(timeout)

    def fake_board() -> None:
        buf = bytearray()
        while not stop_flag.is_set():
            try:
                data = os.read(h2b_r, 256)
            except OSError:
                break
            if not data:
                break
            buf.extend(data)
            while len(buf) >= bt_remote.HOST_FRAME_SIZE:
                if buf[:2] == bt_remote.HOST_HDR:
                    pkt = bytes(buf[: bt_remote.HOST_FRAME_SIZE])
                    del buf[: bt_remote.HOST_FRAME_SIZE]
                    if pkt[2] == bt_remote.TYPE_PING:
                        seq = pkt[3]
                        tag = pkt[4:14]
                        body = b"\x55\xAA" + bytes([bt_remote.TYPE_PONG, seq]) + tag
                        crc = bt_remote.crc16_ccitt_false(body)
                        os.write(b2h_w, body + crc.to_bytes(2, "little"))
                else:
                    buf.pop(0)

    t = threading.Thread(target=fake_board, daemon=True)
    t.start()
    orig_serial = bt_remote.PosixSerial
    bt_remote.PosixSerial = PipeSerial  # type: ignore[assignment]
    try:
        rc = bt_remote.main(
            ["ping", "--port", "/dev/mock-bt", "--baud", "9600", "--count", "2", "--interval", "0.02"]
        )
        assert rc == 0, f"ping failed with rc={rc}"
    finally:
        bt_remote.PosixSerial = orig_serial
        stop_flag.set()
        for fd in (h2b_w, h2b_r, b2h_w, b2h_r):
            try:
                os.close(fd)
            except OSError:
                pass
        t.join(timeout=1.0)

    print("PASS: Python<->C bidirectional vectors, loopback detection, ControlState E-STOP, ping loop")


if __name__ == "__main__":
    vecs = run_c_firmware_tests()
    run_python_interop_tests(vecs)
