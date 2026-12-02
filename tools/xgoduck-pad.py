#!/usr/bin/env python3
"""宿主机手柄服务：直接读 /dev/input/event*，通过 HTTP 驱动 App。

为什么不在容器里跑：App Lab 每次点 Run 都会用 .cache/app-compose.tmpl.yaml
重新生成 .cache/app-compose.yaml，容器对 input 类设备（主设备号 13）的
device_cgroup_rules 会被冲掉，容器内 open("/dev/input/eventX") 随即返回 EPERM，
手柄静默失效。驱动放在宿主机即可与容器权限、配置重写彻底解耦。

手柄必须处于 XInput 模式（FN(O)+START，白色指示灯）。按键映射与
python/pad.py 一致，摇杆死区/平滑与 assets/app.js 一致。
"""
import fcntl
import glob
import json
import os
import select
import struct
import sys
import time
import urllib.error
import urllib.request

API = os.environ.get('XGODUCK_API', 'http://127.0.0.1:9527')
PERIOD = .02         # 摇杆刷新周期，必须小于 Controller 的 1 秒无指令看门狗
STATUS_PERIOD = 1.0  # 轮询 mode/roller 的周期，供按键与摇杆限幅使用

EVENT = struct.Struct('llHHi')      # struct input_event
ABSINFO = struct.Struct('iiiiii')   # struct input_absinfo
EV_KEY, EV_ABS = 0x01, 0x03

LX, LY, RX, RY = 0x00, 0x01, 0x03, 0x04
KEY_NAMES = {0x130: 'a', 0x131: 'b', 0x133: 'x', 0x134: 'y',
             0x136: 'lb', 0x137: 'rb', 0x13a: 'select', 0x13b: 'start'}
HAT = {0x10: ('left', 'right'), 0x11: ('up', 'down')}
DPAD_KEYS = {0x220: 'up', 0x221: 'down', 0x222: 'left', 0x223: 'right'}

# 与 assets/app.js 的 motionRanges / deadzone 保持一致。
# 注意：controller.command() 会把 walk 模式的 vx 限制在 [-0.18, 0.2]，
# 超出会整条 twist 指令被拒（400），所以这里的 forward/backward 必须不超过它。
LIMITS = {'walk': {'forward': .2, 'backward': .18, 'strafe': .3, 'yaw': 1.0},
          'roller': {'forward': .4, 'backward': .4, 'strafe': 0.0, 'yaw': .25}}
DEADZONE = .15
SMOOTH = .7
MOUTH_STEP_DEG = 5.0
MOUTH_MAX_DEG = 30.0
CENTRED = 1e-3


def post(path, payload=None, timeout=.5):
    body = b'{}' if payload is None else json.dumps(payload).encode()
    request = urllib.request.Request(API + path, data=body, method='POST',
                                     headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return json.loads(response.read() or b'null')


def get(path, timeout=.5):
    with urllib.request.urlopen(API + path, timeout=timeout) as response:
        return json.loads(response.read() or b'null')


class PadService:
    """在宿主机上把手柄事件翻译成 App 的 HTTP 请求。"""

    def __init__(self):
        self.fd = None
        self.node = self.name = ''
        self.absinfo = {}
        self.axes = {LX: 0.0, LY: 0.0, RX: 0.0, RY: 0.0}
        self.held = set()
        self.motion = [0.0] * 3
        self.twist = [0.0] * 3
        self.mouth = 0.0
        self.roller = False
        self.mode = 'shadow'
        self.warning = ''
        self.warning_time = 0.0

    # ---- 设备发现 ----

    @staticmethod
    def _device_name(node):
        try:
            with open(f'/sys/class/input/{os.path.basename(node)}/device/name') as handle:
                return handle.read().strip()
        except OSError:
            return node

    @staticmethod
    def _is_pad(node):
        """只认带 BTN_SOUTH(0x130) 的节点，即 XInput/标准 HID 手柄。

        capabilities/key 是内核按 unsigned long 分组输出的十六进制位图
        （最高位词组在最前），不是十进制键码列表，必须按位判断。
        """
        base = os.path.basename(node)
        try:
            with open(f'/sys/class/input/{base}/device/capabilities/key') as handle:
                words = handle.read().split()
        except OSError:
            return False
        index, offset = divmod(0x130, 64)
        if index >= len(words):
            return False
        try:
            return bool(int(words[len(words) - 1 - index], 16) >> offset & 1)
        except ValueError:
            return False

    @staticmethod
    def _abs_limit(fd, code):
        """读取轴的物理范围：XInput 摇杆是 ±32767，而扳机常是 0..255。"""
        request = (2 << 30) | (ABSINFO.size << 16) | (ord('E') << 8) | (0x40 + code)
        try:
            info = ABSINFO.unpack(fcntl.ioctl(fd, request, bytes(ABSINFO.size)))
            return info[1], info[2]
        except OSError:
            return -32768, 32767

    def open(self):
        for node in sorted(glob.glob('/dev/input/event*')):
            if not self._is_pad(node):
                continue
            try:
                fd = os.open(node, os.O_RDONLY | os.O_NONBLOCK)
            except OSError as exc:
                self._warn(f'{node}: {exc}')
                continue
            self.fd, self.node = fd, node
            self.name = self._device_name(node)
            self.absinfo = {code: self._abs_limit(fd, code) for code in (LX, LY, RX, RY)}
            self.axes = {LX: 0.0, LY: 0.0, RX: 0.0, RY: 0.0}
            self.held = set()
            self.motion = [0.0] * 3
            print(f'[pad] {self.name} on {node}', flush=True)
            return True
        return False

    def close(self):
        if self.fd is None:
            return
        try:
            os.close(self.fd)
        except OSError:
            pass
        print(f'[pad] {self.name} disconnected', flush=True)
        self.fd = None
        self.axes = {LX: 0.0, LY: 0.0, RX: 0.0, RY: 0.0}
        self.held = set()
        self.motion = [0.0] * 3
        self.twist = [0.0] * 3
        self.mouth = 0.0

    # ---- 主循环 ----

    def run(self):
        last_send = last_status = 0.0
        while True:
            if self.fd is None:
                if not self.open():
                    time.sleep(1.0)
                    continue
                last_send = last_status = 0.0
            try:
                ready, _, _ = select.select([self.fd], [], [], PERIOD)
                if ready:
                    for event in self._read():
                        self._apply_event(*event)
            except OSError:
                # 手柄掉线（蓝牙断开 / 闲置休眠）：重新扫描。
                self.close()
                continue
            now = time.monotonic()
            if now - last_send >= PERIOD:
                last_send = now
                self._send_motion()
            if now - last_status >= STATUS_PERIOD:
                last_status = now
                self._refresh_status()

    # ---- 事件处理 ----

    def _read(self):
        data = os.read(self.fd, EVENT.size * 64)
        return [EVENT.unpack_from(data, i)
                for i in range(0, len(data) - EVENT.size + 1, EVENT.size)]

    def _apply_event(self, _sec, _usec, kind, code, value):
        if kind == EV_ABS and code in self.axes:
            self.axes[code] = self._scale(code, value)
        elif kind == EV_ABS and code in HAT:
            negative, positive = HAT[code]
            self.held.discard(negative)
            self.held.discard(positive)
            if value:
                self._action(positive if value > 0 else negative)
        elif kind == EV_KEY and value != 2:
            name = KEY_NAMES.get(code) or DPAD_KEYS.get(code)
            if not name:
                return
            if value:
                if name not in self.held:
                    self.held.add(name)
                    self._action(name)
            else:
                self.held.discard(name)

    def _scale(self, code, value):
        low, high = self.absinfo.get(code, (-32768, 32767))
        return max(-1.0, min(1.0, 2.0 * (value - low) / (high - low or 1) - 1.0))

    def _action(self, name):
        if name in ('up', 'down'):
            step = MOUTH_STEP_DEG if name == 'up' else -MOUTH_STEP_DEG
            self.mouth = min(MOUTH_MAX_DEG, max(0.0, self.mouth + step))
            self._post('/api/command', {'mouth': self.mouth})
        elif name == 'a':
            self._post('/api/mode', {'mode': 'hold' if self.mode == 'policy' else 'policy'})
            self._refresh_status()
        elif name == 'b':
            self._post('/api/pick')
        elif name == 'x':
            self._post('/api/roulade')
        elif name == 'y':
            self.motion = [0.0] * 3
            self.twist = [0.0] * 3
            self._post('/api/command', {'twist': [0.0] * 3})
        elif name == 'start':
            self._post('/api/mode', {'mode': 'off'})
            self._refresh_status()
        elif name == 'select':
            self._post('/api/roller', {'enabled': not self.roller})
            self._refresh_status()
        elif name == 'rb':
            # walk → roller → getup → pick → roulade 轮换模型。
            result = self._post('/api/model/cycle')
            if isinstance(result, dict):
                print(f'[pad] rb -> {result.get("model")}', flush=True)
            self._refresh_status()
        else:
            return  # lb / 十字键左右：暂无映射
        if name != 'rb':
            print(f'[pad] {name}', flush=True)

    def _send_motion(self):
        limits = LIMITS['roller' if self.roller else 'walk']
        up = -self.axes[LY]
        target = [self._deadzone(up) * (limits['forward'] if up > 0 else limits['backward']),
                  -self._deadzone(self.axes[LX]) * limits['strafe'],
                  -self._deadzone(self.axes[RX]) * limits['yaw']]
        target[0] = max(-limits['backward'], min(limits['forward'], target[0]))
        for index, value in enumerate(target):
            self.motion[index] = SMOOTH * value + (1 - SMOOTH) * self.motion[index]
        if max(abs(value) for value in self.motion) < CENTRED:
            self.motion = [0.0] * 3
        if not any(self.motion) and self.motion == self.twist:
            return
        # 摇杆压住期间每个周期都刷新一次：Controller 有 1 秒无指令清零的看门狗。
        self.twist = list(self.motion)
        self._post('/api/command', {'twist': self.twist})

    @staticmethod
    def _deadzone(value):
        return 0.0 if abs(value) <= DEADZONE else value

    # ---- HTTP ----

    def _refresh_status(self):
        status = self._get('/api/status')
        if not isinstance(status, dict):
            return
        self.mode = status.get('mode', self.mode)
        self.roller = bool((status.get('roller') or {}).get('enabled', self.roller))

    def _post(self, path, payload=None):
        try:
            return post(path, payload)
        except urllib.error.HTTPError as exc:
            try:
                detail = json.loads(exc.read()).get('detail', exc.reason)
            except (ValueError, OSError):
                detail = exc.reason
            self._warn(f'{path} rejected: {detail}')
        except (urllib.error.URLError, OSError, ValueError) as exc:
            self._warn(f'{path} failed: {exc}')
        return None

    def _get(self, path):
        try:
            return get(path, timeout=2.0)
        except (urllib.error.URLError, OSError, ValueError) as exc:
            self._warn(f'{path} failed: {exc}')
            return None

    def _warn(self, message):
        """限流：同一条消息 5 秒内只打一次，避免摇杆报错刷屏。"""
        now = time.monotonic()
        if message == self.warning and now - self.warning_time < 5.0:
            return
        self.warning, self.warning_time = message, now
        print(f'[pad] {message}', flush=True)


def main():
    print(f'[pad] host bridge -> {API}', flush=True)
    service = PadService()
    try:
        service.run()
    except KeyboardInterrupt:
        service.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
