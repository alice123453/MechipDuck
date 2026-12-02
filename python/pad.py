"""三模无线手柄（XInput）驱动。

直接从 /dev/input/event* 读原始 evdev 事件（不引入 pygame/evdev 依赖），
并调用网页端同一套 Controller API，因此手柄与网页可以同时使用。

手柄必须处于 XInput 模式：此时内核按标准 Xbox 布局上报
BTN_SOUTH/EAST/NORTH/WEST、ABS_X/Y/RX/RY、ABS_HAT0X/Y，无需逐型号映射。
蓝牙 XInput：手柄名称为 "Xbox Wireless Controller"；2.4G/有线 XInput 免配对。
"""
import fcntl
import glob
import os
import select
import struct
import threading
import time

from rl_core import MOUTH_MAX_DEG

EVENT = struct.Struct('llHHi')   # struct input_event
ABSINFO = struct.Struct('iiiiii')  # struct input_absinfo
EV_KEY, EV_ABS = 0x01, 0x03

LX, LY, RX, RY = 0x00, 0x01, 0x03, 0x04
KEY_NAMES = {0x130: 'a', 0x131: 'b', 0x133: 'x', 0x134: 'y',
             0x136: 'lb', 0x137: 'rb', 0x13a: 'select', 0x13b: 'start'}
HAT = {0x10: ('left', 'right'), 0x11: ('up', 'down')}
DPAD_KEYS = {0x220: 'up', 0x221: 'down', 0x222: 'left', 0x223: 'right'}

# 与 assets/app.js 的 motionRanges / deadzone 保持一致。
LIMITS = {'walk': {'backward': .2, 'strafe': .3, 'yaw': 1.0},
          'roller': {'backward': .4, 'strafe': 0.0, 'yaw': .25}}
DEADZONE = .15
FORWARD_MAX = .4
SMOOTH = .7
MOUTH_STEP_DEG = 5.0
CENTRED = 1e-3


class PadDriver:
    """在后台线程里把手柄事件翻译成 Controller 指令。"""

    def __init__(self, controller, period=.02):
        self.controller = controller
        self.period = period
        self.stop_event = threading.Event()
        self.fd = None
        self.node = ''
        self.name = ''
        self.absinfo = {}
        self.axes = {LX: 0.0, LY: 0.0, RX: 0.0, RY: 0.0}
        self.held = set()
        self.motion = [0.0] * 3
        self.twist = [0.0] * 3
        self.mouth = 0.0

    def run(self):
        last_send = 0.0
        while not self.stop_event.is_set():
            if self.fd is None:
                if not self._open():
                    self.stop_event.wait(1.0)
                    continue
                last_send = 0.0
            try:
                ready, _, _ = select.select([self.fd], [], [], self.period)
                if ready:
                    for event in self._read():
                        self._apply_event(*event)
                now = time.monotonic()
                if now - last_send >= self.period:
                    last_send = now
                    self._send_motion()
            except OSError:
                # 手柄掉线（拔掉接收器 / 蓝牙断开）：重新扫描。
                self._close()

    def stop(self):
        self.stop_event.set()
        self._close()

    # ---- 设备发现 ----

    def _open(self):
        for node in sorted(glob.glob('/dev/input/event*')):
            if not self._is_pad(node):
                continue
            try:
                fd = os.open(node, os.O_RDONLY | os.O_NONBLOCK)
            except OSError:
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

    def _close(self):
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

    @staticmethod
    def _device_name(node):
        try:
            with open(f'/sys/class/input/{os.path.basename(node)}/device/name') as handle:
                return handle.read().strip()
        except OSError:
            return node

    @staticmethod
    def _is_pad(node):
        """只认带 BTN_SOUTH（0x130）的节点，即 XInput/标准 HID 手柄。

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

    def _abs_limit(self, fd, code):
        """读取轴的物理范围：XInput 摇杆是 ±32767，而扳机常是 0..255。"""
        request = (2 << 30) | (ABSINFO.size << 16) | (ord('E') << 8) | (0x40 + code)
        try:
            info = ABSINFO.unpack(fcntl.ioctl(fd, request, bytes(ABSINFO.size)))
            return info[1], info[2]
        except OSError:
            return -32768, 32767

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
        try:
            if name in ('up', 'down'):
                step = MOUTH_STEP_DEG if name == 'up' else -MOUTH_STEP_DEG
                self.mouth = min(MOUTH_MAX_DEG, max(0.0, self.mouth + step))
                self.controller.command(mouth=self.mouth)
            elif name == 'a':
                walking = self.controller.mode == 'policy'
                self.controller.set_mode('hold' if walking else 'policy')
            elif name == 'b':
                self.controller.start_pick()
            elif name == 'x':
                self.controller.start_roulade()
            elif name == 'y':
                self.motion = [0.0] * 3
                self.twist = [0.0] * 3
                self.controller.command(twist=[0.0] * 3)
            elif name == 'start':
                self.controller.set_mode('off')
            elif name == 'select':
                self.controller.set_roller_mode(not self.controller.roller_mode)
            elif name == 'rb':
                # 按 walk → roller → getup → pick → roulade 轮换模型。
                self.controller.cycle_model()
        except ValueError as exc:
            print(f'[pad] {name} ignored: {exc}', flush=True)
        else:
            if name not in ('left', 'right'):
                print(f'[pad] {name}', flush=True)

    def _send_motion(self):
        limits = LIMITS['roller' if self.controller.roller_mode else 'walk']
        up, right_x, right_y = -self.axes[LY], self.axes[LX], self.axes[RX]
        target = [self._deadzone(up) * (limits['backward'] if up < 0 else FORWARD_MAX),
                  -self._deadzone(right_x) * limits['strafe'],
                  -self._deadzone(right_y) * limits['yaw']]
        for index, value in enumerate(target):
            self.motion[index] = SMOOTH * value + (1 - SMOOTH) * self.motion[index]
        if max(abs(value) for value in self.motion) < CENTRED:
            self.motion = [0.0] * 3
        moving = any(self.motion)
        if not moving and self.motion == self.twist:
            return
        # 摇杆压住期间每个周期都刷新一次：Controller 有 1 秒无指令清零的看门狗。
        self.twist = list(self.motion)
        try:
            self.controller.command(twist=self.twist)
        except ValueError:
            pass

    @staticmethod
    def _deadzone(value):
        return 0.0 if abs(value) <= DEADZONE else value
