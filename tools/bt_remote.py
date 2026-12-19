#!/usr/bin/env python3
"""Mac 端 JDY-31 蓝牙遥控替代工具（零第三方依赖，仅用 Python 标准库）。

对应 C 板固件协议：modules/bluetooth_rc/bt_rc_protocol.h
支持 4 个子命令：
  scan    列出本机 /dev/cu.* 蓝牙串口与 USB 转 TTL 设备
  ping    安全链路测通（仅发 PING，绝不使能电机/舵机；区分 C 板回复、硬件环回与乱码）
  at      USB 转 TTL 直连 JDY-31 时自动探测当前波特率并读写 AT 参数
  control 交互式键盘遥控器（替代大疆 DBUS 遥控器，含 20 Hz 心跳、松手回中、一键急停）
"""

from __future__ import annotations

import argparse
import curses
import datetime
import errno
import glob
import os
import select
import shutil
import struct
import subprocess
import sys
import termios
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

HOST_HDR = b"\xAA\x55"
BOARD_HDR = b"\x55\xAA"

TYPE_CTRL = 0x01
TYPE_PING = 0x02
TYPE_STATUS = 0x81
TYPE_PONG = 0x82

HOST_FRAME_SIZE = 17
BOARD_FRAME_SIZE = 16
AXIS_LIMIT = 660

SW_UP = 1
SW_DOWN = 2
SW_MID = 3

CTRL_FLAG_ESTOP = 1 << 4
STATUS_ONLINE = 1 << 0
STATUS_ARMED = 1 << 1
STATUS_ESTOP = 1 << 2
STATUS_MANUAL = 1 << 3
STATUS_SW_EN = 1 << 4

SW_NAMES = {SW_UP: "UP(上)", SW_MID: "MID(中)", SW_DOWN: "DOWN(下)"}

AUTO_IDLE = 0
AUTO_PREPARE = 1
AUTO_FEED_UP = 2
AUTO_LOAD = 3
AUTO_COCK = 4
AUTO_RETURN_HOME = 5
AUTO_WAIT_RELEASE = 6
AUTO_RELEASE = 7
AUTO_FAULT = 8

AUTO_STATE_NAMES = {
    AUTO_IDLE: "待机 (IDLE)",
    AUTO_PREPARE: "上弹中 1/5：供镖平台下降 (PREPARE)",
    AUTO_FEED_UP: "上弹中 2/5：平台上升避让 (FEED_UP)",
    AUTO_LOAD: "上弹中 3/5：1/2号电机下行拉弦 (LOAD)",
    AUTO_COCK: "上弹中 4/5：扳机扣回锁紧 (COCK)",
    AUTO_RETURN_HOME: "上弹中 5/5：1/2号电机回程 (RETURN_HOME)",
    AUTO_WAIT_RELEASE: "★ 上弹完毕，等待按 [2] 发射！(WAIT_RELEASE)",
    AUTO_RELEASE: "正在发射释放扳机 (RELEASE)",
    AUTO_FAULT: "故障停机 (FAULT)",
}

AUTO_FAULT_NAMES = {
    0: "无故障",
    1: "电机/yaw反馈或零位未就绪 (检查CAN供电与连接)",
    2: "传感器/编码器反馈非法",
    3: "自动参数配置非法",
    4: "阶段超时",
    5: "保持/扣紧/释放阶段位置或低速条件丢失",
    6: "启动编号异常变化",
    7: "1/2号越界超过行程保护阈值",
    8: "跟踪误差(已停用)",
    9: "双机同步差(已停用)",
    10: "单程运动超时未收敛",
    11: "任务调度间隔异常(>20ms)",
    12: "自动中断，需人工复位并确认零位",
    13: "执行器输出失败，检查舵机 PWM 并人工复位",
}

BAUD_MAP = {
    4800: getattr(termios, "B4800", None),
    9600: getattr(termios, "B9600", None),
    19200: getattr(termios, "B19200", None),
    38400: getattr(termios, "B38400", None),
    57600: getattr(termios, "B57600", None),
    115200: getattr(termios, "B115200", None),
    230400: getattr(termios, "B230400", None),
}

# JDY-31 常见 AT+BAUD 编码（以实际模块回复为准）
JDY31_BAUD_CODES = {
    9600: "4",
    19200: "5",
    38400: "6",
    57600: "7",
    115200: "8",
}


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def clamp_axis(value: int) -> int:
    return max(-AXIS_LIMIT, min(AXIS_LIMIT, int(value)))


def encode_ctrl_frame(
    seq: int,
    rocker_r_: int = 0,
    rocker_r1: int = 0,
    rocker_l_: int = 0,
    rocker_l1: int = 0,
    dial: int = 0,
    switch_right: int = SW_DOWN,
    switch_left: int = SW_DOWN,
    estop: bool = False,
) -> bytes:
    sw_flags = (switch_right & 0x03) | ((switch_left & 0x03) << 2)
    if estop:
        sw_flags |= CTRL_FLAG_ESTOP
    body = struct.pack(
        "<2sBBhhhhhB",
        HOST_HDR,
        TYPE_CTRL,
        seq & 0xFF,
        clamp_axis(rocker_r_),
        clamp_axis(rocker_r1),
        clamp_axis(rocker_l_),
        clamp_axis(rocker_l1),
        clamp_axis(dial),
        sw_flags,
    )
    crc = crc16_ccitt_false(body)
    return body + struct.pack("<H", crc)


def encode_ping_frame(seq: int, tag: str) -> bytes:
    raw_tag = tag.encode("ascii", errors="replace")[:11].ljust(11, b"\x00")
    body = struct.pack("<2sBB11s", HOST_HDR, TYPE_PING, seq & 0xFF, raw_tag)
    crc = crc16_ccitt_false(body)
    return body + struct.pack("<H", crc)


@dataclass
class BoardStatus:
    seq: int
    flags: int
    switch_right: int
    switch_left: int
    rx_valid: int
    rx_bad: int
    rx_age_ms: int
    uptime_10ms: int
    auto_state: int = AUTO_IDLE
    auto_fault: int = 0
    completed_cycles: int = 0

    @property
    def online(self) -> bool:
        return bool(self.flags & STATUS_ONLINE)

    @property
    def armed(self) -> bool:
        return bool(self.flags & STATUS_ARMED)

    @property
    def estop(self) -> bool:
        return bool(self.flags & STATUS_ESTOP)

    @property
    def manual_mode(self) -> bool:
        return bool(self.flags & STATUS_MANUAL)

    @property
    def sw_enabled(self) -> bool:
        return bool(self.flags & STATUS_SW_EN)


@dataclass
class BoardPong:
    seq: int
    tag: bytes


@dataclass
class LoopbackEcho:
    frame_type: int
    seq: int
    raw: bytes


class StreamDecoder:
    """解析来自串口的 C 板回复帧（0x55 0xAA），同时识别硬件短接环回帧（0xAA 0x55）。"""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.garbage_bytes = bytearray()

    def feed(self, data: bytes) -> List[object]:
        self.buf.extend(data)
        events: List[object] = []

        while len(self.buf) >= 2:
            if self.buf[0:2] == BOARD_HDR:
                if len(self.buf) < BOARD_FRAME_SIZE:
                    break
                frame = bytes(self.buf[:BOARD_FRAME_SIZE])
                expected = struct.unpack_from("<H", frame, 14)[0]
                if crc16_ccitt_false(frame[:14]) == expected:
                    ftype = frame[2]
                    seq = frame[3]
                    if ftype == TYPE_STATUS:
                        flags, sw, rx_ok, rx_bad_u8, fault_cyc, age_ms, up10 = struct.unpack_from(
                            "<BBHBBHH", frame, 4
                        )
                        events.append(
                            BoardStatus(
                                seq=seq,
                                flags=flags,
                                switch_right=sw & 0x03,
                                switch_left=(sw >> 2) & 0x03,
                                auto_state=(sw >> 4) & 0x0F,
                                rx_valid=rx_ok,
                                rx_bad=rx_bad_u8,
                                auto_fault=fault_cyc & 0x0F,
                                completed_cycles=(fault_cyc >> 4) & 0x0F,
                                rx_age_ms=age_ms,
                                uptime_10ms=up10,
                            )
                        )
                        del self.buf[:BOARD_FRAME_SIZE]
                        continue
                    if ftype == TYPE_PONG:
                        events.append(BoardPong(seq=seq, tag=frame[4:14]))
                        del self.buf[:BOARD_FRAME_SIZE]
                        continue
                self.garbage_bytes.append(self.buf.pop(0))
            elif self.buf[0:2] == HOST_HDR:
                if len(self.buf) < HOST_FRAME_SIZE:
                    break
                frame = bytes(self.buf[:HOST_FRAME_SIZE])
                expected = struct.unpack_from("<H", frame, 15)[0]
                if crc16_ccitt_false(frame[:15]) == expected:
                    events.append(LoopbackEcho(frame_type=frame[2], seq=frame[3], raw=frame))
                    del self.buf[:HOST_FRAME_SIZE]
                    continue
                self.garbage_bytes.append(self.buf.pop(0))
            else:
                self.garbage_bytes.append(self.buf.pop(0))

        return events

    def take_garbage(self) -> bytes:
        out = bytes(self.garbage_bytes)
        self.garbage_bytes.clear()
        return out


class PosixSerial:
    """使用 POSIX termios 直接操作 macOS /dev/cu.* 串口，无需 pyserial。"""

    def __init__(self, port: str, baudrate: int = 9600) -> None:
        self.port = port
        self.baudrate = baudrate
        self.fd: Optional[int] = None

    def open(self) -> None:
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] &= ~(
                termios.IGNBRK
                | termios.BRKINT
                | termios.PARMRK
                | termios.ISTRIP
                | termios.INLCR
                | termios.IGNCR
                | termios.ICRNL
                | termios.IXON
                | termios.IXOFF
                | termios.IXANY
            )
            attrs[1] &= ~termios.OPOST
            attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
            if hasattr(termios, "CRTSCTS"):
                attrs[2] &= ~termios.CRTSCTS
            attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] &= ~(
                termios.ECHO
                | termios.ECHONL
                | termios.ICANON
                | termios.ISIG
                | termios.IEXTEN
            )
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0

            speed = BAUD_MAP.get(self.baudrate)
            if speed is None:
                raise ValueError(
                    f"不支持的波特率 {self.baudrate}，可选: {sorted(BAUD_MAP.keys())}"
                )
            attrs[4] = speed
            attrs[5] = speed
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        self.fd = fd

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None

    def __enter__(self) -> "PosixSerial":
        self.open()
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def write(self, data: bytes) -> int:
        if self.fd is None:
            raise OSError("串口未打开")
        view = memoryview(data)
        total = 0
        deadline = time.monotonic() + 0.15
        while total < len(view):
            try:
                n = os.write(self.fd, view[total:])
                if n <= 0:
                    break
                total += n
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    break
                select.select([], [self.fd], [], 0.02)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    if time.monotonic() >= deadline:
                        break
                    select.select([], [self.fd], [], 0.02)
                else:
                    raise
        return total

    def read_available(self, timeout: float = 0.0) -> bytes:
        if self.fd is None:
            raise OSError("串口未打开")
        chunks = bytearray()
        rlist, _, _ = select.select([self.fd], [], [], max(0.0, timeout))
        if not rlist:
            return b""
        while True:
            try:
                chunk = os.read(self.fd, 512)
                if not chunk:
                    break
                chunks.extend(chunk)
                if len(chunk) < 512:
                    break
            except BlockingIOError:
                break
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise
        return bytes(chunks)


class MacIOBluetoothTransport:
    """macOS 原生 IOBluetooth RFCOMM SPP 通道传输（解决 /dev/cu.* 不自动建链问题）。"""

    def __init__(self, target: str, channel: int = 0) -> None:
        self.target = target
        self.channel = channel
        self.proc: Optional[subprocess.Popen[bytes]] = None
        self.ready_info = ""

    @staticmethod
    def ensure_bridge_binary() -> Path:
        src = Path(__file__).resolve().with_name("bt_rfcomm_bridge.m")
        if not src.exists():
            raise FileNotFoundError(f"缺少原生蓝牙桥接源码: {src}")
        out = Path("/tmp/rm2027_bt_rfcomm_bridge")
        need_build = (not out.exists()) or (out.stat().st_mtime < src.stat().st_mtime)
        if need_build:
            clang = shutil.which("clang")
            if not clang:
                raise RuntimeError("未找到 clang，无法编译 macOS IOBluetooth 桥接工具")
            subprocess.run(
                [
                    clang,
                    "-fobjc-arc",
                    "-O2",
                    "-framework",
                    "Foundation",
                    "-framework",
                    "IOBluetooth",
                    str(src),
                    "-o",
                    str(out),
                ],
                check=True,
            )
        return out

    def open(self) -> None:
        bridge = self.ensure_bridge_binary()
        argv = [str(bridge), self.target]
        if self.channel > 0:
            argv.append(str(self.channel))
        self.proc = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
        )
        assert self.proc.stdout is not None and self.proc.stderr is not None
        os.set_blocking(self.proc.stdout.fileno(), False)
        os.set_blocking(self.proc.stderr.fileno(), False)

        deadline = time.monotonic() + 8.0
        err_buf = bytearray()
        while time.monotonic() < deadline:
            rlist, _, _ = select.select([self.proc.stderr.fileno()], [], [], 0.1)
            if rlist:
                try:
                    chunk = os.read(self.proc.stderr.fileno(), 512)
                except BlockingIOError:
                    chunk = b""
                if chunk:
                    err_buf.extend(chunk)
                    text = err_buf.decode("utf-8", errors="replace")
                    for line in text.splitlines():
                        if line.startswith("READY "):
                            self.ready_info = line
                            return
                        if line.startswith("ERR "):
                            self.close()
                            raise OSError(f"IOBluetooth 建链失败: {line}")
            if self.proc.poll() is not None:
                text = err_buf.decode("utf-8", errors="replace").strip()
                self.close()
                raise OSError(f"IOBluetooth 桥接提前退出 (rc={self.proc.returncode}): {text}")

        self.close()
        raise TimeoutError(f"等待 {self.target} RFCOMM 建链超时")

    def close(self) -> None:
        if self.proc is not None:
            try:
                if self.proc.stdin:
                    self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.terminate()
                self.proc.wait(timeout=1.5)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
            finally:
                self.proc = None

    def __enter__(self) -> "MacIOBluetoothTransport":
        self.open()
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def write(self, data: bytes) -> int:
        if self.proc is None or self.proc.stdin is None or self.proc.poll() is not None:
            raise OSError("IOBluetooth RFCOMM 通道已关闭")
        n = os.write(self.proc.stdin.fileno(), data)
        return n

    def read_available(self, timeout: float = 0.0) -> bytes:
        if self.proc is None or self.proc.stdout is None:
            raise OSError("IOBluetooth RFCOMM 通道未打开")
        fd = self.proc.stdout.fileno()
        rlist, _, _ = select.select([fd], [], [], max(0.0, timeout))
        if not rlist:
            return b""
        chunks = bytearray()
        while True:
            try:
                chunk = os.read(fd, 512)
                if not chunk:
                    break
                chunks.extend(chunk)
                if len(chunk) < 512:
                    break
            except BlockingIOError:
                break
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise
        return bytes(chunks)


def open_transport(port: str, baudrate: int, raw_posix: bool = False):
    """在 macOS 上对蓝牙 SPP 设备自动使用原生 IOBluetooth RFCOMM，其余走 POSIX 串口。"""
    if not raw_posix and sys.platform == "darwin":
        if port.startswith("bt:"):
            spec = port[3:]
            if "/" in spec:
                target, ch_str = spec.rsplit("/", 1)
                return MacIOBluetoothTransport(target, int(ch_str))
            return MacIOBluetoothTransport(spec)
        base = os.path.basename(port)
        if port.startswith("/dev/cu.") and classify_port(port) == "蓝牙 SPP 候选":
            return MacIOBluetoothTransport(base[len("cu.") :])
    return PosixSerial(port, baudrate)


def now_str() -> str:
    return datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]


def classify_port(path: str) -> str:
    low = os.path.basename(path).lower()
    if any(k in low for k in ("jdy", "hc-05", "hc05", "hc-06", "hc06", "spp", "bt")):
        return "蓝牙 SPP 候选"
    if any(k in low for k in ("usbserial", "wchusb", "slab", "usbmodem", "ch34", "cp210")):
        return "USB 串口/转TTL"
    if "bluetooth-incoming" in low:
        return "macOS 系统默认入站口（通常不是 JDY-31）"
    return "其他串口"


def cmd_scan(_: argparse.Namespace) -> int:
    ports = sorted(glob.glob("/dev/cu.*"))
    if not ports:
        print("未找到任何 /dev/cu.* 串口设备。")
        return 1

    print("本机检测到的 /dev/cu.* 设备：")
    bt_candidates: List[str] = []
    for p in ports:
        tag = classify_port(p)
        print(f"  {p:<42}  [{tag}]")
        if tag == "蓝牙 SPP 候选":
            bt_candidates.append(p)

    print()
    if bt_candidates:
        sample = bt_candidates[0]
        print("建议下一步（先测通，不使能电机）：")
        print(f"  python3 tools/bt_remote.py ping --port {sample} --baud 9600")
        print("测通后再进入遥控界面：")
        print(f"  python3 tools/bt_remote.py control --port {sample} --baud 9600")
    else:
        print("未发现名称含 JDY/SPP/HC-05 的设备。")
        print("请在 macOS「系统设置 -> 蓝牙」中先配对 JDY-31（常见配对码 1234），配对完成后重跑 scan。")
    return 0


def cmd_ping(args: argparse.Namespace) -> int:
    log_fp = open(args.log, "a", encoding="utf-8") if args.log else None

    def emit(line: str) -> None:
        stamped = f"[{now_str()}] {line}"
        print(stamped, flush=True)
        if log_fp is not None:
            log_fp.write(stamped + "\n")
            log_fp.flush()

    decoder = StreamDecoder()
    pong_count = 0
    status_count = 0
    loopback_count = 0
    garbage_total = 0

    try:
        emit(
            f"打开通道 {args.port} (baud={args.baud}, count={args.count}, tag={args.tag!r}) "
            "[仅发 PING，不会使能机构]"
        )
        with open_transport(args.port, args.baud, raw_posix=args.raw_posix) as ser:
            if isinstance(ser, MacIOBluetoothTransport) and ser.ready_info:
                emit(f"IOBluetooth 原生建链成功: {ser.ready_info}")
            for i in range(args.count):
                seq = (i + 1) & 0xFF
                tag = args.tag if args.count == 1 else f"{args.tag}-{i + 1:02d}"
                pkt = encode_ping_frame(seq, tag)
                sent_at = time.monotonic()
                written = ser.write(pkt)
                emit(f"TX PING seq={seq} tag={tag!r} ({written}/{len(pkt)} B)")

                got_pong = False
                deadline = sent_at + args.timeout
                while time.monotonic() < deadline:
                    raw = ser.read_available(timeout=0.05)
                    if not raw:
                        continue
                    for ev in decoder.feed(raw):
                        if isinstance(ev, BoardPong):
                            rtt_ms = (time.monotonic() - sent_at) * 1000.0
                            text = ev.tag.split(b"\x00", 1)[0].decode("ascii", errors="replace")
                            pong_count += 1
                            emit(
                                f"RX PONG (C板回复) seq={ev.seq} echo={text!r} rtt={rtt_ms:.1f} ms"
                            )
                            if ev.seq == seq:
                                got_pong = True
                        elif isinstance(ev, BoardStatus):
                            status_count += 1
                            st_name = AUTO_STATE_NAMES.get(ev.auto_state, f"state={ev.auto_state}")
                            emit(
                                f"RX STATUS (C板状态) seq={ev.seq} online={int(ev.online)} "
                                f"armed={int(ev.armed)} estop={int(ev.estop)} "
                                f"mode={'手动' if ev.manual_mode else '自动'} "
                                f"auto={st_name} fault={ev.auto_fault} "
                                f"rx_ok={ev.rx_valid} rx_bad={ev.rx_bad} "
                                f"uptime={ev.uptime_10ms * 0.01:.2f}s"
                            )
                        elif isinstance(ev, LoopbackEcho):
                            loopback_count += 1
                            emit(
                                f"RX LOOPBACK (硬件环回 0xAA 0x55，非 C 板回复) "
                                f"type=0x{ev.frame_type:02X} seq={ev.seq}"
                            )
                            got_pong = True
                    garbage = decoder.take_garbage()
                    if garbage:
                        garbage_total += len(garbage)
                        preview = garbage[:24].hex(" ")
                        emit(f"RX 非协议字节 ({len(garbage)} B): {preview}")
                    if got_pong and not args.wait_full:
                        break
                if not got_pong:
                    emit(f"TIMEOUT seq={seq} 未在 {args.timeout:.1f}s 内收到 PONG")
                if i + 1 < args.count:
                    time.sleep(args.interval)

        emit(
            f"测试汇总: PONG={pong_count}/{args.count}, STATUS={status_count}, "
            f"硬件环回={loopback_count}, 非协议字节={garbage_total}"
        )
        if pong_count > 0:
            emit("结论: Mac <-> JDY-31 <-> C板 双向协议收发正常，波特率匹配！")
            return 0
        if loopback_count > 0:
            emit("结论: 仅检测到 TXD/RXD 硬件环回，未收到 C 板固件回复。")
            return 2
        if garbage_total > 0:
            emit(
                "结论: 收到非协议字节（大概率 C 板 DART_BT_BAUDRATE 与 JDY-31 实际波特率不一致，"
                "或 TX/RX 接线松动）。"
            )
            return 3
        emit(
            "结论: 未收到任何回传字节。请检查: (1) JDY-31 供电及指示灯 (2) TXD/RXD 是否交叉 "
            "(3) 固件是否以 DART_CONTROL_MODE=2 重新烧录 (4) Ozone 中 bt_rc.rx_bytes 是否增长。"
        )
        return 4
    finally:
        if log_fp is not None:
            log_fp.close()


def send_at_cmd(ser: PosixSerial, cmd: str, wait_s: float = 0.25) -> bytes:
    ser.read_available(0.0)
    ser.write((cmd + "\r\n").encode("ascii"))
    deadline = time.monotonic() + wait_s
    out = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read_available(0.03)
        if chunk:
            out.extend(chunk)
    return bytes(out)


def cmd_at(args: argparse.Namespace) -> int:
    probe_bauds = [args.baud] if args.baud else [9600, 115200, 38400, 57600, 19200, 4800]
    found_baud: Optional[int] = None

    print("提示：JDY-31 仅在「未建立蓝牙连接（指示灯闪烁）」且通过 USB 转 TTL 接串口时响应 AT 指令。")
    for baud in probe_bauds:
        print(f"探测波特率 {baud} ...", end=" ", flush=True)
        try:
            with PosixSerial(args.port, baud) as ser:
                resp = send_at_cmd(ser, "AT", 0.3)
                if b"OK" in resp or b"+" in resp:
                    print(f"命中! 回复={resp!r}")
                    found_baud = baud
                    for q in ("AT+VERSION", "AT+BAUD", "AT+NAME", "AT+PIN"):
                        r = send_at_cmd(ser, q, 0.25)
                        print(f"  {q:<12} -> {r.decode('ascii', errors='replace').strip()!r}")
                    if args.set_baud:
                        code = JDY31_BAUD_CODES.get(args.set_baud)
                        if code is None:
                            print(f"不支持的目标波特率 {args.set_baud}，可选: {sorted(JDY31_BAUD_CODES)}")
                            return 2
                        r = send_at_cmd(ser, f"AT+BAUD{code}", 0.3)
                        print(f"  设置波特率 AT+BAUD{code} ({args.set_baud}) -> {r!r}")
                        r2 = send_at_cmd(ser, "AT+RESET", 0.3)
                        print(f"  复位模块 AT+RESET -> {r2!r}")
                    break
                if resp:
                    print(f"收到非 OK 数据: {resp!r}")
                else:
                    print("无回复")
        except Exception as exc:
            print(f"打开失败: {exc}")

    if found_baud is None:
        print("\n未在常见波特率上收到 AT 回复，请检查：")
        print("  1. JDY-31 是否处于未连接状态（连着蓝牙时处于透传模式，不会回 AT）")
        print("  2. USB 转 TTL 的 TXD/RXD 是否与 JDY-31 交叉且共地，电平是否为 3.3V")
        return 1
    return 0


TELEMETRY_TIMEOUT_S = 1.5


class AutoControlState:
    """1 自动上弹，2 人工释放，0 回下档或解除软件急停，SPACE 请求急停。"""

    def __init__(self) -> None:
        self.switch_right = SW_DOWN
        self.switch_left = SW_DOWN
        self.rocker_l1 = 0
        self.estop = False

        self.fire_pulse_until = 0.0
        self.status_at = 0.0
        self.saw_release_stage = False
        self.session_shots = 0
        self.board_status: Optional[BoardStatus] = None
        self.last_action = "已就绪（待机）：按 [1] 开始自动上弹，上弹完毕后按 [2] 发射，空格急停"

    def trigger_estop(self, reason: str = "手动急停") -> None:
        self.estop = True
        self.switch_right = SW_DOWN
        self.switch_left = SW_DOWN
        self.rocker_l1 = 0
        self.fire_pulse_until = 0.0
        self.saw_release_stage = False
        self.last_action = f"E-STOP ({reason}) 已请求急停。请核对板端回报，按 [0] 解除软件急停。"

    def cancel_to_idle(self, reason: str = "已取消并回到待机") -> None:
        self.estop = False
        self.switch_right = SW_DOWN
        self.switch_left = SW_DOWN
        self.rocker_l1 = 0
        self.fire_pulse_until = 0.0
        self.saw_release_stage = False
        self.last_action = reason

    def on_board_status(self, st: BoardStatus, now: float) -> None:
        prev = self.board_status
        self.board_status = st
        self.status_at = now

        if st.auto_state == AUTO_FAULT or st.auto_fault:
            fault_txt = AUTO_FAULT_NAMES.get(st.auto_fault, f"故障码 {st.auto_fault}")
            self.switch_right = self.switch_left = SW_DOWN
            self.rocker_l1 = 0
            self.fire_pulse_until = 0.0
            self.saw_release_stage = False
            self.last_action = f"C 板故障 {fault_txt}。请停机卸除储能，人工复位并确认零位。"
            return

        if not st.online or not st.armed or st.estop or st.manual_mode:
            if self.switch_right != SW_DOWN and not self.estop:
                self.cancel_to_idle("C 板未就绪，已回下档，等待新的待机回报。")
            return

        if st.auto_state == AUTO_RELEASE and self.switch_right == SW_UP:
            self.saw_release_stage = True

        # 发射完成：C板从 RELEASE 回到 IDLE 后，自动撤回上档并计数，等待下次按 1。
        if self.saw_release_stage and st.auto_state == AUTO_IDLE:
            self.saw_release_stage = False
            self.session_shots += 1
            self.switch_right = SW_DOWN
            self.switch_left = SW_DOWN
            self.rocker_l1 = 0
            self.fire_pulse_until = 0.0
            self.last_action = f"发射完成（本次累计 {self.session_shots} 发）！已回待机，按 [1] 进行下一发上弹"
            return

        # 刚进入 WAIT_RELEASE 提示按 2 发射
        if prev is not None and prev.auto_state != AUTO_WAIT_RELEASE and st.auto_state == AUTO_WAIT_RELEASE:
            self.last_action = "★ 上弹流程完毕！现在可以按 [2] 发射（或按 [0]/空格 取消）"

    def tick(self, now: float) -> None:
        if self.rocker_l1 and now >= self.fire_pulse_until:
            self.rocker_l1 = 0

    def ready(self, now: float) -> bool:
        st = self.board_status
        return bool(st and st.online and st.armed and not st.manual_mode and not st.estop
                    and not self.estop and not st.auto_fault and st.auto_state != AUTO_FAULT
                    and now - self.status_at <= TELEMETRY_TIMEOUT_S)

    def can_load(self, now: float) -> bool:
        st = self.board_status
        return (self.ready(now) and st.auto_state == AUTO_IDLE
                and self.switch_right == st.switch_right == SW_DOWN)

    def can_fire(self, now: float) -> bool:
        st = self.board_status
        return (self.ready(now) and st.auto_state == AUTO_WAIT_RELEASE and not self.rocker_l1
                and self.switch_right == st.switch_right == SW_UP)

    def handle_key(self, ch: int, now: float) -> bool:
        """返回 False 表示退出程序。"""
        if ch in (27, 3):  # ESC or Ctrl-C
            return False
        if ch in (ord(" "), ord("x"), ord("X")):
            self.trigger_estop("空格/X 急停")
            return True
        if ch == ord("0"):
            self.cancel_to_idle("已请求下档并解除软件急停。故障锁定时需人工确认零位。")
            return True

        st = self.board_status
        if st is None:
            self.last_action = "尚未收到 C 板状态帧，请先确认蓝牙连接和 C 板已运行"
            return True
        if st.manual_mode:
            self.last_action = "C 板报告手动模式，请烧录蓝牙自动固件（DART_CONTROL_MODE=2）。"
            return True
        if st.auto_state == AUTO_FAULT or st.auto_fault:
            self.last_action = "板端故障锁定。请先人工复位并确认零位，等待板端恢复待机。"
            return True
        if self.estop or st.estop:
            self.last_action = "当前处于急停状态，请按 [0] 并等待板端解除急停。"
            return True
        if not self.ready(now):
            self.last_action = "板端未就绪或状态帧超时，请等待新的有效回报。"
            return True

        if ch == ord("1"):
            if st.auto_state in (
                AUTO_PREPARE,
                AUTO_FEED_UP,
                AUTO_LOAD,
                AUTO_COCK,
                AUTO_RETURN_HOME,
                AUTO_RELEASE,
            ):
                self.last_action = f"当前正在执行：{AUTO_STATE_NAMES.get(st.auto_state, '?')}，请等待完成"
                return True
            if st.auto_state == AUTO_WAIT_RELEASE:
                self.last_action = "已经上弹完毕，直接按 [2] 发射即可（如需取消请按 [0]）"
                return True
            if not self.can_load(now):
                self.last_action = "等待板端和主机回到待机下档。"
            else:
                self.switch_right = SW_UP
                self.switch_left = SW_UP
                self.rocker_l1 = 0
                self.last_action = "已下发 [1] 自动上弹指令，正在执行上弹流程..."
            return True

        if ch == ord("2"):
            if not self.can_fire(now):
                self.last_action = (
                    f"拦截发射：尚未上弹完毕（当前：{AUTO_STATE_NAMES.get(st.auto_state, '?')}），"
                    "请先按 [1] 等上弹完毕后再按 [2]"
                )
                return True
            self.switch_right = SW_UP
            self.switch_left = SW_UP
            self.rocker_l1 = 400
            self.fire_pulse_until = now + 0.22
            self.last_action = "已下发 [2] 发射指令！正在释放扳机..."
            return True

        return True


def run_auto_control_ui(
    stdscr: "curses._CursesWindow", ser, args: argparse.Namespace
) -> None:
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)

    state = AutoControlState()
    decoder = StreamDecoder()
    period = 1.0 / max(5.0, min(50.0, float(args.rate)))
    seq = 0
    tx_count = 0
    tx_short = 0
    rx_status_count = 0
    garbage_total = 0
    last_status_at = 0.0
    next_tx = time.monotonic()

    log_fp = open(args.log, "a", encoding="utf-8") if args.log else None

    def log_line(msg: str) -> None:
        if log_fp is not None:
            log_fp.write(f"[{now_str()}] {msg}\n")
            log_fp.flush()

    log_line(f"auto control start port={args.port} baud={args.baud} rate={args.rate}Hz")

    try:
        while True:
            now = time.monotonic()
            ch = stdscr.getch()
            while ch != -1:
                if not state.handle_key(ch, now):
                    return
                ch = stdscr.getch()

            state.tick(now)

            raw = ser.read_available(timeout=0.0)
            if raw:
                for ev in decoder.feed(raw):
                    if isinstance(ev, BoardStatus):
                        last_status_at = now
                        rx_status_count += 1
                        state.on_board_status(ev, now)
                garbage = decoder.take_garbage()
                if garbage:
                    garbage_total += len(garbage)

            if state.board_status is not None and (now - last_status_at) > TELEMETRY_TIMEOUT_S:
                if state.switch_right != SW_DOWN:
                    state.cancel_to_idle("C板状态帧超时(>1.5s)，已自动回待机防重连突动")
                    log_line("auto drop to DOWN: telemetry timeout")

            if now >= next_tx:
                seq = (seq + 1) & 0xFF
                pkt = encode_ctrl_frame(
                    seq=seq,
                    rocker_l1=state.rocker_l1,
                    switch_right=state.switch_right,
                    switch_left=state.switch_left,
                    estop=state.estop,
                )
                n = ser.write(pkt)
                tx_count += 1
                if n != len(pkt):
                    tx_short += 1
                next_tx = max(now + period * 0.5, next_tx + period)

            stdscr.erase()
            max_y, max_x = stdscr.getmaxyx()

            def put(y: int, text: str, attr: int = 0) -> None:
                if 0 <= y < max_y - 1:
                    stdscr.addnstr(y, 0, text, max(1, max_x - 1), attr)

            put(0, "=== RM2027 飞镖蓝牙自动发射终端（极简模式：1 上弹 / 2 发射） ===", curses.A_BOLD)
            put(
                1,
                f"链路: {args.port}  心跳: {args.rate}Hz  "
                f"TX: {tx_count}(异常:{tx_short})  RX状态: {rx_status_count}  "
                f"本次已发射: {state.session_shots} 发",
            )

            st = state.board_status
            if st is not None:
                age = now - last_status_at
                stage_text = AUTO_STATE_NAMES.get(st.auto_state, f"未知阶段({st.auto_state})")
                if st.manual_mode:
                    stage_text = "C 板报告手动模式，请烧录蓝牙自动固件（DART_CONTROL_MODE=2）。"
                elif st.auto_state == AUTO_FAULT:
                    fault_desc = AUTO_FAULT_NAMES.get(st.auto_fault, f"故障码 {st.auto_fault}")
                    stage_text = f"故障停机 (FAULT #{st.auto_fault})：{fault_desc}"

                banner_attr = curses.A_BOLD
                if state.estop or st.auto_state == AUTO_FAULT or st.manual_mode:
                    banner_attr |= curses.A_REVERSE
                elif st.auto_state == AUTO_WAIT_RELEASE:
                    banner_attr |= curses.A_REVERSE

                put(3, f"当前状态: {stage_text}", banner_attr)
                put(
                    4,
                    f"C板遥测({age:.2f}s前): online={int(st.online)} armed={int(st.armed)} "
                    f"estop={int(st.estop)} 固件模式={'手动' if st.manual_mode else '自动'} "
                    f"rx_ok={st.rx_valid} rx_bad={st.rx_bad} up={st.uptime_10ms * 0.01:.1f}s",
                )
            else:
                put(3, "当前状态: 等待 C 板回传状态帧...", curses.A_BOLD)
                put(4, "提示: 若超过 3 秒仍无回传，请先用 ping 检查连接或确认 Ozone 已点击运行")

            put(6, "按键操作：", curses.A_BOLD)
            put(7, "  [ 1 ]     自动上弹（供镖下降 -> 平台上升 -> 拉弦 -> 扣扳机 -> 回程，停在待发位）")
            put(8, "  [ 2 ]     发射    （仅在上弹完毕后生效，发射完自动回待机，不会自动连发上弹）")
            put(9, "  [ 0 ]     回下档 / 解除软件急停，故障锁定需人工确认零位")
            put(10, "  [ SPACE ] 紧急停机 E-STOP（立即切断所有电机与舵机输出）")
            put(11, "  [ ESC ]   发送急停并安全退出")
            put(13, f"提示: {state.last_action}")

            stdscr.refresh()
            time.sleep(0.015)
    finally:
        for _ in range(5):
            seq = (seq + 1) & 0xFF
            try:
                ser.write(
                    encode_ctrl_frame(
                        seq=seq,
                        switch_right=SW_DOWN,
                        switch_left=SW_DOWN,
                        estop=True,
                    )
                )
            except OSError:
                break
            time.sleep(0.02)
        log_line("auto control exit: sent safe ESTOP+DOWN frames")
        if log_fp is not None:
            log_fp.close()


class ControlState:
    def __init__(self, speed_level: int, hold_s: float) -> None:
        self.switch_right = SW_DOWN
        self.switch_left = SW_DOWN
        self.estop = False
        self.speed_level = clamp_axis(speed_level)
        self.hold_s = hold_s

        self.rocker_r1 = 0
        self.rocker_r1_until = 0.0
        self.rocker_r_ = 0
        self.rocker_r__until = 0.0
        self.rocker_l_ = 0
        self.rocker_l__until = 0.0
        self.rocker_l1 = 0
        self.rocker_l1_until = 0.0
        self.dial = 0
        self.dial_until = 0.0

        self.last_action = "已安全初始化：右拨杆下档停机，按 1 确认下档、2/3 使能，空格急停"

    def trigger_estop(self, reason: str = "手动急停") -> None:
        self.estop = True
        self.switch_right = SW_DOWN
        self.zero_axes()
        self.last_action = f"!! E-STOP ({reason})：已发停机指令，按 1 复位到安全下档 !!"

    def force_safe_down(self, reason: str) -> None:
        self.switch_right = SW_DOWN
        self.zero_axes()
        self.last_action = f"安全回落到下档：{reason}"

    def zero_axes(self) -> None:
        self.rocker_r1 = 0
        self.rocker_r_ = 0
        self.rocker_l_ = 0
        self.rocker_l1 = 0
        self.dial = 0
        self.rocker_r1_until = 0.0
        self.rocker_r__until = 0.0
        self.rocker_l__until = 0.0
        self.rocker_l1_until = 0.0
        self.dial_until = 0.0

    def expire_pulses(self, now: float) -> None:
        if self.rocker_r1 and now >= self.rocker_r1_until:
            self.rocker_r1 = 0
        if self.rocker_r_ and now >= self.rocker_r__until:
            self.rocker_r_ = 0
        if self.rocker_l_ and now >= self.rocker_l__until:
            self.rocker_l_ = 0
        if self.rocker_l1 and now >= self.rocker_l1_until:
            self.rocker_l1 = 0
        if self.dial and now >= self.dial_until:
            self.dial = 0

    def handle_key(self, ch: int, now: float) -> bool:
        """返回 False 表示退出程序。"""
        if ch in (27, 3):  # ESC or Ctrl-C
            return False
        if ch in (ord(" "), ord("x"), ord("X")):
            self.trigger_estop("空格/X 急停")
            return True
        if ch == ord("1"):
            self.estop = False
            self.switch_right = SW_DOWN
            self.zero_axes()
            self.last_action = "右拨杆 -> DOWN(下档停机)，急停已解除"
            return True
        if ch == ord("2"):
            if self.estop:
                self.last_action = "当前处于急停态，请先按 1 回到安全下档解除急停"
            else:
                self.switch_right = SW_MID
                self.last_action = "右拨杆 -> MID(中档：手动模式使能+手动yaw / 自动模式预备)"
            return True
        if ch == ord("3"):
            if self.estop:
                self.last_action = "当前处于急停态，请先按 1 回到安全下档解除急停"
            else:
                self.switch_right = SW_UP
                self.last_action = "右拨杆 -> UP(上档：手动模式视觉yaw / 自动模式启动)"
            return True
        if ch in (ord("q"), ord("Q")):
            self.switch_left = SW_UP
            self.last_action = "左拨杆 -> UP(允许发射舵机切换 / 自动流程手动释放)"
        elif ch in (ord("a"), ord("A")):
            self.switch_left = SW_MID
            self.last_action = "左拨杆 -> MID(发射舵机保持)"
        elif ch in (ord("z"), ord("Z")):
            self.switch_left = SW_DOWN
            self.last_action = "左拨杆 -> DOWN(关闭发射舵机 PWM)"
        elif ch == ord("0"):
            self.zero_axes()
            self.last_action = "所有摇杆/拨轮已回中 (0)"
        elif ch == ord("["):
            self.speed_level = max(50, self.speed_level - 50)
            self.last_action = f"摇杆幅度调低 -> {self.speed_level}/660"
        elif ch == ord("]"):
            self.speed_level = min(AXIS_LIMIT, self.speed_level + 50)
            self.last_action = f"摇杆幅度调高 -> {self.speed_level}/660"
        elif ch in (ord("w"), ord("W"), curses.KEY_UP):
            self.rocker_r1 = self.speed_level
            self.rocker_r1_until = now + self.hold_s
            self.last_action = f"1/2号速度正向 rocker_r1=+{self.rocker_r1} (松开自动回中)"
        elif ch in (ord("s"), ord("S"), curses.KEY_DOWN):
            self.rocker_r1 = -self.speed_level
            self.rocker_r1_until = now + self.hold_s
            self.last_action = f"1/2号速度反向 rocker_r1={self.rocker_r1} (松开自动回中)"
        elif ch in (ord("j"), ord("J"), curses.KEY_LEFT):
            self.rocker_r_ = -self.speed_level
            self.rocker_r__until = now + self.hold_s
            self.last_action = f"yaw 左转 rocker_r_={self.rocker_r_} (松开自动回中)"
        elif ch in (ord("l"), ord("L"), curses.KEY_RIGHT):
            self.rocker_r_ = self.speed_level
            self.rocker_r__until = now + self.hold_s
            self.last_action = f"yaw 右转 rocker_r_=+{self.rocker_r_} (松开自动回中)"
        elif ch == ord(","):
            self.rocker_l_ = -350
            self.rocker_l__until = now + 0.14
            self.last_action = "3号丝杆单步脉冲 (-350，自动回中)"
        elif ch == ord("."):
            self.rocker_l_ = 350
            self.rocker_l__until = now + 0.14
            self.last_action = "3号丝杆单步脉冲 (+350，自动回中)"
        elif ch in (ord("u"), ord("U")):
            self.rocker_l1 = 400
            self.rocker_l1_until = now + 0.14
            self.last_action = "发射舵机高端点/释放脉冲 (+400，自动回中)"
        elif ch in (ord("d"), ord("D")):
            self.rocker_l1 = -400
            self.rocker_l1_until = now + 0.14
            self.last_action = "发射舵机低端点/扣住脉冲 (-400，自动回中)"
        elif ch in (ord("p"), ord("P")):
            self.dial = 400
            self.dial_until = now + 0.16
            self.last_action = "供镖平台上升拨轮脉冲 (+400，自动回中)"
        elif ch in (ord("o"), ord("O")):
            self.dial = -400
            self.dial_until = now + 0.16
            self.last_action = "供镖平台下降拨轮脉冲 (-400，自动回中)"
        return True


def run_control_ui(stdscr: "curses._CursesWindow", ser: PosixSerial, args: argparse.Namespace) -> None:
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)

    state = ControlState(speed_level=args.speed_level, hold_s=args.hold_ms / 1000.0)
    decoder = StreamDecoder()
    period = 1.0 / max(5.0, min(50.0, float(args.rate)))
    seq = 0
    tx_count = 0
    tx_short = 0
    rx_status_count = 0
    garbage_total = 0
    last_status: Optional[BoardStatus] = None
    last_status_at = 0.0
    next_tx = time.monotonic()

    log_fp = open(args.log, "a", encoding="utf-8") if args.log else None

    def log_line(msg: str) -> None:
        if log_fp is not None:
            log_fp.write(f"[{now_str()}] {msg}\n")
            log_fp.flush()

    log_line(f"control start port={args.port} baud={args.baud} rate={args.rate}Hz")

    try:
        while True:
            now = time.monotonic()
            ch = stdscr.getch()
            while ch != -1:
                if not state.handle_key(ch, now):
                    return
                ch = stdscr.getch()

            state.expire_pulses(now)

            # 读取 C 板回传的状态帧
            raw = ser.read_available(timeout=0.0)
            if raw:
                for ev in decoder.feed(raw):
                    if isinstance(ev, BoardStatus):
                        last_status = ev
                        last_status_at = now
                        rx_status_count += 1
                        if not ev.armed and state.switch_right != SW_DOWN and not state.estop:
                            state.force_safe_down("C板处于未解锁状态，已自动回下档以重新解锁")
                            log_line("auto drop to DOWN: board disarmed")
                garbage = decoder.take_garbage()
                if garbage:
                    garbage_total += len(garbage)

            # 若曾收到 C 板回传但超过 1.5s 失联，自动回下档防重连突动
            if last_status is not None and (now - last_status_at) > 1.5:
                if state.switch_right != SW_DOWN:
                    state.force_safe_down("C板状态帧超时(>1.5s)，已自动回下档")
                    log_line("auto drop to DOWN: telemetry timeout")

            # 按固定心跳周期发送控制帧
            if now >= next_tx:
                seq = (seq + 1) & 0xFF
                pkt = encode_ctrl_frame(
                    seq=seq,
                    rocker_r_=state.rocker_r_,
                    rocker_r1=state.rocker_r1,
                    rocker_l_=state.rocker_l_,
                    rocker_l1=state.rocker_l1,
                    dial=state.dial,
                    switch_right=state.switch_right,
                    switch_left=state.switch_left,
                    estop=state.estop,
                )
                n = ser.write(pkt)
                tx_count += 1
                if n != len(pkt):
                    tx_short += 1
                next_tx = max(now + period * 0.5, next_tx + period)

            # 刷新终端界面
            stdscr.erase()
            max_y, max_x = stdscr.getmaxyx()

            def put(y: int, text: str, attr: int = 0) -> None:
                if 0 <= y < max_y - 1:
                    stdscr.addnstr(y, 0, text, max(1, max_x - 1), attr)

            put(0, "=== RM2027 飞镖蓝牙遥控终端 (Mac -> JDY-31 -> C板 USART1/4-pin) ===", curses.A_BOLD)
            put(
                1,
                f"串口: {args.port}  波特率: {args.baud}  心跳: {args.rate}Hz  "
                f"TX: {tx_count} (异常:{tx_short})  RX状态帧: {rx_status_count}  乱码字节: {garbage_total}",
            )

            if last_status is not None:
                age = now - last_status_at
                st_line = (
                    f"C板反馈({age:.2f}s前): online={int(last_status.online)} "
                    f"armed={int(last_status.armed)} estop={int(last_status.estop)} "
                    f"固件模式={'手动' if last_status.manual_mode else '自动'} "
                    f"板端swR={SW_NAMES.get(last_status.switch_right, '?')} "
                    f"rx_ok={last_status.rx_valid} rx_bad={last_status.rx_bad} "
                    f"age={last_status.rx_age_ms}ms up={last_status.uptime_10ms * 0.01:.1f}s"
                )
            else:
                st_line = "C板反馈: 尚未收到有效 STATUS 帧（若一直无反馈请先用 ping / Ozone 检查接线与波特率）"
            put(3, st_line, curses.A_REVERSE if state.estop else 0)

            put(
                5,
                f"当前下发开关: 右拨杆={SW_NAMES[state.switch_right]:<8}  "
                f"左拨杆={SW_NAMES[state.switch_left]:<8}  "
                f"E-STOP={'触发!' if state.estop else '正常'}  速度档位={state.speed_level}/660",
                curses.A_BOLD,
            )
            put(
                6,
                f"当前下发通道: R竖(1/2号)={state.rocker_r1:+4d}  "
                f"R横(yaw)={state.rocker_r_:+4d}  "
                f"L横(3号步进)={state.rocker_l_:+4d}  "
                f"L竖(发射舵机)={state.rocker_l1:+4d}  "
                f"拨轮(供镖)={state.dial:+4d}",
            )

            put(8, "键位说明（与原遥控器一一对应）：", curses.A_BOLD)
            put(9, "  [SPACE / x] 紧急停机 E-STOP      [1 / 2 / 3] 右拨杆 下档停机 / 中档手动 / 上档视觉或自动")
            put(10, "  [q / a / z] 左拨杆 上 / 中 / 下  [[ / ]]     摇杆速度幅度 -50 / +50   [0] 摇杆立即回中")
            put(11, "  [w / s / ↑↓] 1、2号速度(按住)    [j / l / ←→] 4号 yaw 调速(按住)")
            put(12, "  [, / .]     3号丝杆单步 - / +    [u / d]     发射舵机释放/扣住(脉冲)  [p / o] 供镖升/降(脉冲)")
            put(13, "  [ESC / Ctrl-C] 发送安全停机帧并退出")
            put(15, f"最近操作: {state.last_action}")

            stdscr.refresh()
            time.sleep(0.015)
    finally:
        # 退出前连发 5 帧急停+下档，确保 C 板立即安全停机
        for _ in range(5):
            seq = (seq + 1) & 0xFF
            try:
                ser.write(
                    encode_ctrl_frame(
                        seq=seq,
                        switch_right=SW_DOWN,
                        switch_left=SW_DOWN,
                        estop=True,
                    )
                )
            except OSError:
                break
            time.sleep(0.02)
        log_line("control exit: sent safe ESTOP+DOWN frames")
        if log_fp is not None:
            log_fp.close()


def cmd_control(args: argparse.Namespace) -> int:
    if args.baud <= 9600 and args.rate > 30:
        print(
            f"警告：9600 bps 下最大约 960 B/s，{args.rate} Hz（{args.rate * HOST_FRAME_SIZE} B/s）"
            "容易造成蓝牙缓冲堆积，建议 9600 bps 时使用 --rate 20。",
            file=sys.stderr,
        )
    with open_transport(args.port, args.baud, raw_posix=args.raw_posix) as ser:
        if args.expert:
            curses.wrapper(run_control_ui, ser, args)
        else:
            curses.wrapper(run_auto_control_ui, ser, args)
    print("已发送安全停机帧并断开串口。")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Mac 端 JDY-31 蓝牙遥控替代与链路排查工具（零第三方依赖）"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_scan = sub.add_parser("scan", help="列出本机 /dev/cu.* 串口设备")
    p_scan.set_defaults(func=cmd_scan)

    p_ping = sub.add_parser("ping", help="安全链路测通（仅发 PING，不使能机构）")
    p_ping.add_argument("--port", required=True, help="串口路径，如 /dev/cu.JDY-31-SPP")
    p_ping.add_argument("--baud", type=int, default=9600, help="波特率（默认 9600）")
    p_ping.add_argument("--count", type=int, default=5, help="发送次数（默认 5）")
    p_ping.add_argument("--tag", default="hello", help="回显标签前缀（默认 hello）")
    p_ping.add_argument("--timeout", type=float, default=1.0, help="单次等待超时秒数")
    p_ping.add_argument("--interval", type=float, default=0.3, help="两次发送间隔秒数")
    p_ping.add_argument("--wait-full", action="store_true", help="收到 PONG 后继续等待 STATUS")
    p_ping.add_argument("--raw-posix", action="store_true", help="强制使用 /dev/cu.* POSIX 串口")
    p_ping.add_argument("--log", help="可选：保存带时间戳的收发日志到文件")
    p_ping.set_defaults(func=cmd_ping)

    p_at = sub.add_parser("at", help="USB 转 TTL 直连 JDY-31 探测波特率与读写 AT 参数")
    p_at.add_argument("--port", required=True, help="USB 转 TTL 串口路径")
    p_at.add_argument("--baud", type=int, help="仅测指定波特率；不填则自动扫描常见波特率")
    p_at.add_argument(
        "--set-baud",
        type=int,
        choices=sorted(JDY31_BAUD_CODES.keys()),
        help="可选：修改 JDY-31 串口波特率并复位",
    )
    p_at.set_defaults(func=cmd_at)

    p_ctrl = sub.add_parser("control", help="启动蓝牙自动发射遥控终端（默认 1=上弹 / 2=发射 / 空格=急停）")
    p_ctrl.add_argument("--port", required=True, help="蓝牙串口路径，如 /dev/cu.JDY-31-SPP")
    p_ctrl.add_argument("--baud", type=int, default=9600, help="波特率（默认 9600）")
    p_ctrl.add_argument("--rate", type=float, default=20.0, help="心跳发送频率 Hz（9600推荐20）")
    p_ctrl.add_argument("--speed-level", type=int, default=200, help="仅 --expert 手动调试模式有效")
    p_ctrl.add_argument("--hold-ms", type=int, default=400, help="仅 --expert 手动调试模式有效")
    p_ctrl.add_argument("--expert", action="store_true", help="切换到完整全通道手动调试界面")
    p_ctrl.add_argument("--raw-posix", action="store_true", help="强制使用 /dev/cu.* POSIX 串口")
    p_ctrl.add_argument("--log", help="可选：保存关键状态事件日志")
    p_ctrl.set_defaults(func=cmd_control)

    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
