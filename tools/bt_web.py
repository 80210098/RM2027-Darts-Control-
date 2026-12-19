#!/usr/bin/env python3
"""RM2027 飞镖蓝牙调试器网页前端（零第三方依赖）。

用法：
    python3 tools/bt_web.py            # 打开 http://127.0.0.1:8765
    python3 tools/bt_web.py --port 9000

服务器只监听 127.0.0.1。蓝牙链路、协议与 1 上弹 / 2 发射 / 0 下档 / 急停
状态机全部复用 tools/bt_remote.py，与终端版行为一致。
"""

from __future__ import annotations

import argparse
import collections
import glob
import json
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bt_remote as br  # noqa: E402

HTML_PATH = Path(__file__).resolve().with_name("bt_web.html")
KEY_CODES = {"1": ord("1"), "2": ord("2"), "0": ord("0"), "estop": ord(" ")}
LOADING_STATES = (
    br.AUTO_PREPARE,
    br.AUTO_FEED_UP,
    br.AUTO_LOAD,
    br.AUTO_COCK,
    br.AUTO_RETURN_HOME,
)
BROWSER_TIMEOUT_S = 1.5   # 页面停止轮询超过该时间且处于使能态时，自动回待机
TELEMETRY_TIMEOUT_S = br.TELEMETRY_TIMEOUT_S


class Session:
    """持有蓝牙链路与控制状态；后台线程按固定心跳发送控制帧。"""

    def __init__(self, rate_hz: float = 20.0, baud: int = 9600) -> None:
        self.lock = threading.RLock()
        self.rate_hz = max(5.0, min(50.0, rate_hz))
        self.baud = baud
        self.transport: Any = None
        self.thread: Optional[threading.Thread] = None
        self.running = False
        self.connection_lock = threading.Lock()
        self.port = ""
        self.error = ""
        self.log: Deque[Dict[str, str]] = collections.deque(maxlen=80)
        self.last_poll = time.monotonic()
        self._reset_counters()

    def _reset_counters(self) -> None:
        self.state = br.AutoControlState()
        self.decoder = br.StreamDecoder()
        self.seq = 0
        self.tx_count = 0
        self.tx_short = 0
        self.rx_status = 0
        self.garbage = 0
        self.last_status_at = 0.0
        self._last_logged_action = ""

    def _log(self, text: str, level: str = "info") -> None:
        self.log.append({"t": br.now_str(), "msg": text, "level": level})

    # ---------- 链路管理 ----------
    def connect(self, port: str, transport: Any = None) -> None:
        # 串口打开与断开串行完成，避免旧会话的收尾关闭新连接。急停使用独立状态锁。
        with self.connection_lock:
            self._connect(port, transport)

    def _connect(self, port: str, transport: Any) -> None:
        with self.lock:
            if self.running:
                raise RuntimeError("已连接，请先断开")
            self._reset_counters()
            self.error = ""
            self.port = port
            self._log(f"正在连接 {port} ...")
        try:
            tr = transport if transport is not None else br.open_transport(port, self.baud)
            tr.open()
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
                self._log(f"连接失败：{exc}", "error")
            raise
        with self.lock:
            self.transport = tr
            self.running = True
            info = getattr(tr, "ready_info", "")
            self._log(f"已连接 {port} {info}".strip(), "ok")
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

    def disconnect(self, reason: str = "用户断开", failed_transport: Any = None) -> None:
        with self.connection_lock:
            if failed_transport is None or failed_transport is self.transport:
                self._disconnect(reason)

    def _disconnect(self, reason: str) -> None:
        with self.lock:
            if not self.running:
                return
            self.running = False
            tr = self.transport
        if self.thread is not None and self.thread is not threading.current_thread():
            self.thread.join(timeout=1.0)
        sent = self._send_safe_stop(tr)
        try:
            tr.close()
        except Exception:
            pass
        with self.lock:
            self.transport = None
            self._log(f"已断开（{reason}），急停下档帧写入 {sent}/5，需现场核对输出", "warn")

    def _send_safe_stop(self, tr: Any) -> int:
        sent = 0
        for _ in range(5):
            self.seq = (self.seq + 1) & 0xFF
            try:
                packet = br.encode_ctrl_frame(seq=self.seq, switch_right=br.SW_DOWN,
                                              switch_left=br.SW_DOWN, estop=True)
                if tr.write(packet) == len(packet):
                    sent += 1
            except Exception:
                break
            time.sleep(0.02)
        return sent

    # ---------- 控制 ----------
    def press(self, key: str) -> str:
        code = KEY_CODES.get(key)
        if code is None:
            raise ValueError(f"未知按键 {key}")
        with self.lock:
            if not self.running and key != "estop":
                raise RuntimeError("蓝牙未连接")
            self.state.handle_key(code, time.monotonic())
            self._log_action()
            return self.state.last_action

    def _log_action(self) -> None:
        act = self.state.last_action
        if act != self._last_logged_action:
            self._last_logged_action = act
            level = "error" if ("E-STOP" in act or "报错" in act or "警告" in act) else "info"
            if "上弹完毕" in act or "发射完成" in act:
                level = "ok"
            self._log(act, level)

    def _loop(self) -> None:
        period = 1.0 / self.rate_hz
        next_tx = time.monotonic()
        while True:
            with self.lock:
                if not self.running:
                    return
                now = time.monotonic()
                st = self.state
                st.tick(now)
                try:
                    raw = self.transport.read_available(timeout=0.0)
                except Exception as exc:
                    self.error = f"读取失败：{exc}"
                    self._log(self.error, "error")
                    threading.Thread(target=self.disconnect, args=("链路异常", self.transport), daemon=True).start()
                    return
                if raw:
                    for ev in self.decoder.feed(raw):
                        if isinstance(ev, br.BoardStatus):
                            self.last_status_at = now
                            self.rx_status += 1
                            st.on_board_status(ev, now)
                    self.garbage += len(self.decoder.take_garbage())

                if st.switch_right != br.SW_DOWN:
                    if st.board_status is not None and now - self.last_status_at > TELEMETRY_TIMEOUT_S:
                        st.cancel_to_idle("C板状态帧超时(>1.5s)，已自动回待机")
                    elif now - self.last_poll > BROWSER_TIMEOUT_S:
                        st.cancel_to_idle("网页已关闭或失去响应，已自动回待机")
                self._log_action()

                if now >= next_tx:
                    self.seq = (self.seq + 1) & 0xFF
                    pkt = br.encode_ctrl_frame(seq=self.seq, rocker_l1=st.rocker_l1,
                                               switch_right=st.switch_right,
                                               switch_left=st.switch_left, estop=st.estop)
                    try:
                        n = self.transport.write(pkt)
                    except Exception as exc:
                        self.error = f"发送失败：{exc}"
                        self._log(self.error, "error")
                        threading.Thread(target=self.disconnect, args=("链路异常", self.transport), daemon=True).start()
                        return
                    self.tx_count += 1
                    if n != len(pkt):
                        self.tx_short += 1
                    next_tx = max(now + period * 0.5, next_tx + period)
            time.sleep(0.01)

    # ---------- 状态快照 ----------
    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            self.last_poll = time.monotonic()
            now = self.last_poll
            st = self.state
            bs = st.board_status
            board = None
            if bs is not None:
                board = {
                    "age_s": round(now - self.last_status_at, 2),
                    "online": bs.online,
                    "armed": bs.armed,
                    "estop": bs.estop,
                    "manual_mode": bs.manual_mode,
                    "auto_state": bs.auto_state,
                    "auto_state_name": br.AUTO_STATE_NAMES.get(bs.auto_state, f"未知({bs.auto_state})"),
                    "auto_fault": bs.auto_fault,
                    "auto_fault_name": br.AUTO_FAULT_NAMES.get(bs.auto_fault, f"故障码 {bs.auto_fault}"),
                    "completed_cycles": bs.completed_cycles,
                    "rx_ok": bs.rx_valid,
                    "rx_bad": bs.rx_bad,
                    "uptime_s": round(bs.uptime_10ms * 0.01, 1),
                }
            return {
                "connected": self.running,
                "port": self.port,
                "error": self.error,
                "board": board,
                "host": {
                    "switch_right": st.switch_right,
                    "estop": st.estop,
                    "firing": st.rocker_l1 != 0,
                    "shots": st.session_shots,
                    "last_action": st.last_action,
                },
                "can_load": self.running and st.can_load(now),
                "can_fire": self.running and st.can_fire(now),
                "loading": bool(bs is not None and bs.auto_state in LOADING_STATES),
                "link": {"tx": self.tx_count, "tx_short": self.tx_short,
                         "rx_status": self.rx_status, "garbage": self.garbage,
                         "rate_hz": self.rate_hz},
                "log": list(self.log),
            }


def list_ports() -> list:
    return [{"path": p, "kind": br.classify_port(p)} for p in sorted(glob.glob("/dev/cu.*"))]


def make_handler(session: Session):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_: Any) -> None:  # 静默访问日志
            pass

        def _json(self, code: int, body: Dict[str, Any]) -> None:
            data = json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _body(self) -> Dict[str, Any]:
            n = int(self.headers.get("Content-Length") or 0)
            if n <= 0:
                return {}
            try:
                return json.loads(self.rfile.read(n).decode("utf-8") or "{}")
            except ValueError:
                return {}

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                data = HTML_PATH.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif self.path == "/api/state":
                self._json(200, session.snapshot())
            elif self.path == "/api/ports":
                self._json(200, {"ports": list_ports()})
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self) -> None:
            # 只接受同源 JSON 请求，避免其他网页跨站触发发射。
            origin = self.headers.get("Origin")
            host = self.headers.get("Host", "")
            if origin and origin not in (f"http://{host}",):
                self._json(403, {"error": "forbidden origin"})
                return
            body = self._body()
            try:
                if self.path == "/api/connect":
                    port = str(body.get("port") or "").strip()
                    if not port:
                        raise ValueError("请先选择串口")
                    session.connect(port)
                    self._json(200, {"ok": True})
                elif self.path == "/api/disconnect":
                    session.disconnect()
                    self._json(200, {"ok": True})
                elif self.path == "/api/key":
                    msg = session.press(str(body.get("key", "")))
                    self._json(200, {"ok": True, "msg": msg})
                else:
                    self._json(404, {"error": "not found"})
            except Exception as exc:
                self._json(400, {"ok": False, "error": str(exc)})

    return Handler


def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(description="RM2027 飞镖蓝牙调试器网页前端")
    ap.add_argument("--port", type=int, default=8765, help="网页端口（默认 8765）")
    ap.add_argument("--rate", type=float, default=20.0, help="控制心跳频率 Hz（9600 bps 推荐 20）")
    ap.add_argument("--baud", type=int, default=9600, help="串口波特率（默认 9600）")
    ap.add_argument("--no-browser", action="store_true", help="不自动打开浏览器")
    args = ap.parse_args(argv)

    session = Session(rate_hz=args.rate, baud=args.baud)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(session))
    url = f"http://127.0.0.1:{args.port}"
    print(f"蓝牙调试器网页已启动：{url}  （Ctrl-C 退出，退出时自动发送急停帧）")
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        session.disconnect("服务器退出")
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
