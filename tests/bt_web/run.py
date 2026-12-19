#!/usr/bin/env python3
"""真实 HTTP + Session + 字节流解码；串口和设备枚举完全隔离。"""
from __future__ import annotations

import argparse
import binascii
import contextlib
import http.client
import json
from pathlib import Path
import struct
import sys
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import bt_web as web

br = web.br
PORT = '/dev/cu.JDY-31-MOCK-SPP'
PORTS = [{'path': '/dev/cu.Mock-Other', 'kind': '模拟端口'},
         {'path': PORT, 'kind': '模拟 C 板'}]
DOWN = br.SW_DOWN | br.SW_DOWN << 2
UP = br.SW_UP | br.SW_UP << 2
STOP = DOWN | br.CTRL_FLAG_ESTOP


class MockBoard:
    """只通过带 CRC 的字节帧交互；这是测试状态序列，不是机械或固件仿真。"""
    ready_info = '【本地模拟，无硬件】'

    def __init__(self, demo=False):
        self.lock = threading.Lock()
        self.demo = demo
        self.opened = False
        self.frames = []
        self.stage = br.AUTO_IDLE
        self.fault = self.cycles = 0
        self.manual = self.silent = False
        self.next_frame = self.since = self.boot = time.monotonic()
        self.last_up = False
        self.noise = b''

    def open(self):
        self.opened = True

    def close(self):
        self.opened = False

    def set(self, **changes):
        with self.lock:
            for key, value in changes.items():
                setattr(self, key, value)

    def write(self, packet):
        if not self.opened or len(packet) != 17 or packet[:3] != b'\xaa\x55\x01':
            raise ValueError('无效控制帧')
        if binascii.crc_hqx(packet[:15], 0xffff) != int.from_bytes(packet[15:], 'little'):
            raise ValueError('控制帧 CRC 不匹配')
        axis = struct.unpack_from('<h', packet, 10)[0]
        with self.lock:
            self.frames.append((packet[14], axis, packet[3]))
        return len(packet)

    def simulate(self, flags, axis, now):
        # 仅交互预览自动推进；单元测试显式设置各阶段以便断言中间状态。
        up = flags == UP
        old = self.stage
        if not up:
            self.stage = br.AUTO_IDLE
        elif not self.last_up:
            self.stage = br.AUTO_PREPARE
        elif 1 <= old <= 5 and now - self.since >= 0.85:
            self.stage += 1
        elif old == br.AUTO_WAIT_RELEASE and axis:
            self.stage = br.AUTO_RELEASE
        elif old == br.AUTO_RELEASE and now - self.since >= 0.55:
            self.stage = br.AUTO_IDLE
            self.cycles += 1
        if old != self.stage:
            self.since = now
        self.last_up = up

    def read_available(self, timeout=0.0):
        with self.lock:
            now = time.monotonic()
            if self.silent or not self.frames or now < self.next_frame:
                return b''
            self.next_frame = now + 0.05
            flags, axis, seq = self.frames[-1]
            if self.demo:
                self.simulate(flags, axis, now)
            status = br.STATUS_ESTOP if flags & br.CTRL_FLAG_ESTOP else br.STATUS_ONLINE | br.STATUS_ARMED
            if self.manual:
                status |= br.STATUS_MANUAL
            body = struct.pack('<2sBBBBHBBHH', b'\x55\xaa', 0x81, seq, status,
                               (self.stage << 4) | (flags & 15), len(self.frames) & 65535,
                               0, ((self.cycles & 15) << 4) | self.fault, 0,
                               int((now - self.boot) * 100) & 65535)
            noise, self.noise = self.noise, b''
            return noise + body + struct.pack('<H', binascii.crc_hqx(body, 0xffff))


@contextlib.contextmanager
def server(demo=False, port=0):
    session = web.Session()
    board = MockBoard(demo)

    def fake_open(path, baud):
        if path != PORT:
            raise ValueError('仅允许模拟 C 板端口')
        return board

    with patch.object(web, 'list_ports', return_value=PORTS), patch.object(br, 'open_transport', fake_open):
        with web.ThreadingHTTPServer(('127.0.0.1', port), web.make_handler(session)) as httpd:
            thread = threading.Thread(target=httpd.serve_forever, args=(0.03,), daemon=True)
            thread.start()
            try:
                yield httpd.server_port, session, board
            finally:
                httpd.shutdown()
                thread.join()
                session.disconnect('结束模拟')


class WebTest(unittest.TestCase):
    def setUp(self):
        ctx = server()
        self.port, self.session, self.board = ctx.__enter__()
        self.addCleanup(ctx.__exit__, None, None, None)
        self.origin = 'http://127.0.0.1:%s' % self.port

    def request(self, path, payload=None, status=200, origin=None):
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=3)
        try:
            headers = {'Origin': origin or self.origin, 'Content-Type': 'application/json'}
            data = json.dumps(payload).encode() if payload is not None else None
            conn.request('POST' if data is not None else 'GET', path, data, headers)
            res = conn.getresponse()
            body = res.read()
            self.assertEqual(res.status, status, body[:160])
            self.assertEqual(res.getheader('Cache-Control'), 'no-store')
            if res.getheader('Content-Type').startswith('text/html'):
                return body.decode('utf-8')
            return json.loads(body)
        finally:
            conn.close()

    def state(self):
        return self.request('/api/state')

    def key(self, key, status=200):
        return self.request('/api/key', {'key': key}, status)

    def until(self, predicate, timeout=2.5):
        deadline = time.monotonic() + timeout
        while True:
            s = self.state()
            if predicate(s):
                return s
            if time.monotonic() >= deadline:
                self.fail('等待超时：%r' % s)
            time.sleep(0.025)

    def connect(self):
        self.assertTrue(self.request('/api/connect', {'port': PORT})['ok'])
        return self.until(lambda s: s['connected'] and s['board'] is not None)

    def stage(self, n, **extra):
        self.board.set(stage=n, **extra)
        return self.until(lambda s: s['board']['auto_state'] == n)

    def enable(self):
        self.connect()
        self.key('1')
        self.until(lambda s: s['host']['switch_right'] == br.SW_UP and self.board.frames[-1][0] == UP)

    def test_page_ports_initial_state(self):
        html = self.request('/')
        self.assertEqual(html, self.request('/index.html'))
        self.assertEqual(html, web.HTML_PATH.read_text(encoding='utf-8'))
        self.assertIn('E-STOP', html)
        self.assertEqual(self.request('/api/ports')['ports'], PORTS)
        s = self.state()
        self.assertIsNone(s['board'])
        self.assertFalse(s['connected'] or s['can_load'] or s['can_fire'])
        self.request('/missing', status=404)
        self.request('/api/missing', {}, 404)

    def test_errors_and_no_telemetry(self):
        self.key('1', 400)
        self.key('?', 400)
        self.request('/api/connect', {}, 400)
        self.request('/api/connect', {'port': PORTS[0]['path']}, 400)
        self.board.set(silent=True)
        self.request('/api/connect', {'port': PORT})
        self.request('/api/connect', {'port': PORT}, 400)
        self.key('1')
        s = self.state()
        self.assertIsNone(s['board'])
        self.assertFalse(s['can_load'] or s['can_fire'])
        self.assertEqual(s['host']['switch_right'], br.SW_DOWN)
        self.assertIn('尚未收到', s['host']['last_action'])

    def test_cross_origin_403(self):
        other = 'http://127.0.0.1:1'
        self.request('/api/connect', {'port': PORT}, 403, other)
        self.assertFalse(self.state()['connected'])
        self.connect()
        self.request('/api/key', {'key': '1'}, 403, other)
        self.request('/api/disconnect', {}, 403, 'null')
        s = self.state()
        self.assertTrue(s['connected'])
        self.assertEqual(s['host']['switch_right'], br.SW_DOWN)

    def test_full_cycle_and_interlocks(self):
        first = self.connect()
        self.assertTrue(first['can_load'])
        self.assertFalse(first['can_fire'])
        self.assertIn('拦截', self.key('2')['msg'])
        self.key('1')
        self.until(lambda s: self.board.frames[-1][0] == UP)
        for n in range(1, 6):
            s = self.stage(n)
            self.assertTrue(s['loading'])
            self.assertFalse(s['can_load'] or s['can_fire'])
            self.assertIn('拦截', self.key('2')['msg'])
            self.assertIn('正在执行', self.key('1')['msg'])
        self.assertFalse(any(axis for _, axis, _ in self.board.frames))
        self.assertTrue(self.stage(6)['can_fire'])
        self.key('2')
        self.until(lambda s: s['host']['firing'] and not s['can_fire'] and self.board.frames[-1][1] != 0)
        self.assertFalse(self.stage(7)['can_fire'])
        self.stage(0, cycles=1)
        s = self.until(lambda s: s['can_load'])
        self.assertEqual(s['host']['shots'], 1)
        self.assertEqual(s['board']['completed_cycles'], 1)
        self.assertFalse(s['host']['firing'])
        self.assertEqual(s['host']['switch_right'], br.SW_DOWN)
        self.until(lambda s: self.board.frames[-1][:2] == (DOWN, 0))

    def test_estop_priority_and_reset(self):
        self.key('estop')
        self.assertTrue(self.state()['host']['estop'])
        self.enable()
        self.stage(6)
        self.key('2')
        self.assertTrue(self.state()['host']['firing'])
        self.key('estop')
        s = self.until(lambda s: s['board']['estop'])
        self.assertTrue(s['host']['estop'])
        self.assertFalse(s['host']['firing'] or s['can_fire'] or s['can_load'])
        self.assertEqual(self.board.frames[-1][:2], (STOP, 0))
        for key in ('1', '2'):
            self.assertIn('急停', self.key(key)['msg'])
        self.key('0')
        self.board.set(stage=0)
        s = self.until(lambda s: s['can_load'] and not s['board']['estop'])
        self.assertFalse(s['host']['estop'])
        self.assertEqual(self.board.frames[-1][:2], (DOWN, 0))

    def test_cancel_rejects_delayed_wait_status(self):
        self.enable()
        self.stage(6)
        self.key('0')
        self.assertIn('拦截', self.key('2')['msg'])
        self.assertFalse(self.state()['can_fire'])
        self.assertEqual(self.state()['host']['switch_right'], br.SW_DOWN)
        self.stage(8, fault=12)
        self.key('0')
        self.assertIn('锁定', self.key('1')['msg'])
        self.assertFalse(self.state()['can_load'])

    def test_manual_fault_cancel_and_noise(self):
        self.board.set(manual=True, noise=b'xyz')
        s = self.connect()
        self.assertTrue(s['board']['manual_mode'])
        self.assertEqual(s['link']['garbage'], 3)
        self.assertFalse(s['can_load'] or s['can_fire'])
        self.assertIn('手动', self.key('1')['msg'])
        self.board.set(manual=False)
        self.until(lambda s: s['can_load'])
        self.key('1')
        self.stage(3)
        self.key('0')
        self.assertEqual(self.state()['host']['switch_right'], br.SW_DOWN)
        self.stage(0)
        self.until(lambda s: s['can_load'])
        self.key('1')
        s = self.stage(8, fault=4)
        self.assertEqual(s['host']['switch_right'], br.SW_DOWN)
        self.assertIn('超时', s['board']['auto_fault_name'])
        self.assertFalse(s['can_fire'] or s['can_load'])
        self.key('1')
        self.assertEqual(self.state()['host']['switch_right'], br.SW_DOWN)

    def test_disconnect_five_stop_frames(self):
        self.enable()
        before = len(self.board.frames)
        self.request('/api/disconnect', {})
        self.assertFalse(self.state()['connected'] or self.board.opened)
        tail = self.board.frames[before:]
        self.assertEqual(sum(f == STOP for f, _, _ in tail), 5)
        self.assertEqual([item[:2] for item in tail[-5:]], [(STOP, 0)] * 5)
        self.request('/api/disconnect', {})

    def test_previous_connection_cleanup_does_not_close_new_transport(self):
        self.connect()
        self.session.disconnect()
        replacement = MockBoard()
        self.session.connect(PORT, replacement)
        self.session.disconnect('链路异常', self.board)
        self.assertTrue(self.state()['connected'] and replacement.opened)
        self.assertFalse(self.board.opened)

    def test_browser_timeout_real_clock(self):
        self.assertEqual(web.BROWSER_TIMEOUT_S, 1.5)
        self.enable()
        s = self.stage(3)
        # 在没有任何 snapshot/GET 的窗口里观测模拟线上的帧，不续期心跳。
        start = self.session.last_poll
        while self.board.frames[-1][0] == UP and time.monotonic() - start < 2.5:
            time.sleep(0.01)
        elapsed = time.monotonic() - start
        self.assertGreaterEqual(elapsed, 1.5)
        self.assertLess(elapsed, 2.5)
        self.assertEqual(self.board.frames[-1][:2], (DOWN, 0))
        after = self.state()
        self.assertGreater(after['link']['rx_status'], s['link']['rx_status'])
        self.assertIn('网页', after['host']['last_action'])
        self.assertEqual(after['host']['switch_right'], br.SW_DOWN)
        print('窗口无轮询 → 模拟串口下档：%.3f s' % elapsed, flush=True)

    def test_telemetry_timeout_with_browser_alive(self):
        self.assertEqual(web.TELEMETRY_TIMEOUT_S, 1.5)
        self.enable()
        self.stage(4)
        self.board.set(silent=True)
        s = self.until(lambda s: s['host']['switch_right'] == br.SW_DOWN)
        self.assertGreaterEqual(s['board']['age_s'], 1.5)
        self.assertIn('状态帧超时', s['host']['last_action'])
        self.assertFalse(s['can_load'] or s['can_fire'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demo', action='store_true', help='运行隔离的交互演示，而非单元测试')
    parser.add_argument('--port', type=int, default=8766, help='演示端口')
    args = parser.parse_args()
    if args.demo:
        with server(True, args.port) as (port, _, __):
            print('仅模拟，无硬件：http://127.0.0.1:%d/  （Ctrl-C 退出）' % port, flush=True)
            try:
                threading.Event().wait()
            except KeyboardInterrupt:
                pass
    else:
        unittest.main(argv=[sys.argv[0]], verbosity=2)
