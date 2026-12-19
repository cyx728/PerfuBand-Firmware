"""PerfuBand v0.2 · ESP32-S3 / MicroPython 1.25 · 台架程序

用 mpy-cross 编译为 perfuband.mpy，配合 main.py 开机运行，避免板上编译占用无线堆。
3.3 V -- FSR402 Short -- ADC -- 6.8 kΩ -- GND。按口序从近端到远端编号。
SW1 单击切换有效通道，双击换单位，长按换图。SW2 单击换灯效，双击换来源，
长按查看本机热点，单击 SW2 切换蓝牙，SW1 退出。双键短按旋转 90°，同按 3 秒重新识别。
分钟均值独立保存在板载闪存。
"""
import asyncio
import binascii
import framebuf
import json
import os
import struct
import time
from array import array
from machine import ADC, Pin, I2C, unique_id
from neopixel import NeoPixel

ADC_PINS = (1, 2, 4, 5, 6, 7, 9, 8)
SCL_PIN, SDA_PIN = 10, 11
OLED_HZ = 100000                 # 与实机验证的 TEST B 一致
OLED_RETRY_MS = 3000
LOG_MS = 500                     # 串口原始值及运行状态，每秒两次
SW2_PIN, SW1_PIN = 12, 13
RGB_PIN = 48
BRIGHTNESS = 32                  # 0..255
SUPPLY_MV, PULLDOWN_OHMS = 3300, 6800
DETECT_MV, DETECT_SAMPLES = 120, 3
BLE_UUID = "fca20001-1b68-4c28-a6ae-4dd2eb9335a1"
DATA_UUID = "fca20002-1b68-4c28-a6ae-4dd2eb9335a1"
LOG_UUID = "fca20003-1b68-4c28-a6ae-4dd2eb9335a1"
QUERY_UUID = "fca20004-1b68-4c28-a6ae-4dd2eb9335a1"
LIMIT_KPA = 20                   # 台架演示值，网页可调，无医学含义
SAMPLE_MS, FRAME_MS = 25, 100
DEBOUNCE_MS, DOUBLE_MS, HOLD_MS = 20, 300, 750
RESCAN_MS = 3000
AP_PASSWORD = ""                 # 留空每次随机生成。自设时用 8..13 位 ASCII，便于屏幕完整显示
CHANNELS = len(ADC_PINS)
CHANNEL_ID = tuple("%02d" % (i+1) for i in range(CHANNELS))
HISTORY = 120
MISSING = 65535

# 由 Interlink FSR Integration Guide (EIG-10000 Rev C) 图 2 近似读图，(Ω, gf)。
# https://www.interlinkelectronics.com/downloads/integration-guides/fsr-400-series-integration-guide.pdf
# 用 12.7 mm 直径整片有效区估算平均压强。实际接触面积及各通道响应须另行标定。
CURVE = ((102000, 27), (69600, 30), (50100, 40), (36900, 50),
         (21600, 70), (15400, 100), (11500, 150), (8630, 200),
         (7410, 250), (6470, 300), (5100, 400), (4160, 500),
         (3320, 700), (2590, 1000), (1880, 1500), (1530, 2000))
FULL_P = 1548                    # 单位 0.1 kPa，曲线末端，超范围封顶
BLUE = (0, 0, BRIGHTNESS)


def log(tag, *parts):
    print("[%09d][%s]" % (time.ticks_ms(), tag), *parts)


def sensor_ohms(mv):
    return PULLDOWN_OHMS * (SUPPLY_MV - mv) // mv if mv else None


def pressure10(mv):
    """毫伏换算为 0.1 kPa，低于触发区按 0 处理，不外推高端。"""
    if mv is None:
        return None
    if mv < DETECT_MV:
        return 0
    r = sensor_ohms(mv)
    r0, f0 = CURVE[0]
    if r > r0:
        return 0
    for i in range(1, len(CURVE)):
        r1, f1 = CURVE[i]
        if r >= r1:
            gf = f0 + (f1 - f0) * (r0 - r) / (r0 - r1)
            return int(gf * 0.77414 + 0.5)  # 10 * 9.80665 / (pi * 6.35**2)
        r0, f0 = r1, f1
    return FULL_P


def read_mv(adc):
    try:
        adc.read_uv()  # 切换 ADC 通道后舍弃首样本
        total = 0
        for _ in range(6):
            total += adc.read_uv()
        return min(SUPPLY_MV, max(0, (total + 3000) // 6000))
    except OSError:
        return None


class Button:
    """以稳定边沿判定，等待双击窗口结束才发单击，长按只触发一次。"""
    def __init__(self, gpio):
        self.pin = Pin(gpio, Pin.IN, Pin.PULL_DOWN)
        self.raw = self.down = 0
        self.edge = self.start = time.ticks_ms()
        self.pending = None
        self.held = self.second = False

    def poll(self, now, info=False):
        raw = self.pin.value()
        if info:
            self.pending = None
        if raw != self.raw:
            self.raw = raw
            self.edge = now
        if self.pending is not None and not self.down:
            # 第二次按下恰好落在窗口末端时，给它留出完整的消抖时间。
            if time.ticks_diff(now, self.pending) > DOUBLE_MS and (
                    not raw or time.ticks_diff(self.edge, self.pending) > DOUBLE_MS):
                self.pending = None
                return "tap"
        if raw != self.down and time.ticks_diff(now, self.edge) >= DEBOUNCE_MS:
            self.down = raw
            if raw:
                self.start = self.edge
                self.held = False
                self.second = self.pending is not None
                self.pending = None
            elif not self.held:
                # 等到释放才执行信息页的单键操作，给组合键留出时间。
                if info:
                    return "info-key"
                if time.ticks_diff(self.edge, self.start) >= HOLD_MS:
                    self.held = True
                    return "hold"
                if self.second:
                    return "double"
                self.pending = self.edge
        if not info and self.down and raw and not self.held and time.ticks_diff(now, self.start) >= HOLD_MS:
            self.held = True
            return "hold"


class Keys:
    """Wait for release or three seconds of overlap. Consume both keys until fully up."""
    def __init__(self):
        self.one, self.two = Button(SW1_PIN), Button(SW2_PIN)
        self.chord = None
        self.done = False

    def poll(self, now, monitor):
        a, b = self.one, self.two
        first, second = a.poll(now, monitor.info), b.poll(now, monitor.info)
        if self.chord is None and a.down and b.down and not a.held and not b.held:
            self.chord = a.start if time.ticks_diff(a.start, b.start) >= 0 else b.start
            self.done = False
        if self.chord is not None:
            a.pending = b.pending = None
            a.held = b.held = True
            # A raw release just before 3 s must not count the debounce interval.
            if not self.done and ((a.raw and b.raw) or not (a.down and b.down)):
                elapsed = time.ticks_diff(now, self.chord)
                for key in (a, b):
                    if not key.down:
                        elapsed = min(elapsed, time.ticks_diff(key.edge, self.chord))
                if elapsed >= RESCAN_MS:
                    monitor.rescan(now)
                    self.done = True
                elif not (a.down and b.down):
                    monitor.rotation = (monitor.rotation + 1) % 4
                    log("KEY", "SW1+SW2 OLED", monitor.rotation * 90, "deg")
                    self.done = True
            if not (a.down or b.down or a.raw or b.raw):
                self.chord = None
            return
        monitor.event(1, first)
        monitor.event(2, second)


class Monitor:
    def __init__(self):
        self.pressure = True
        self.plot = self.compare = self.overall = False
        self.limit = LIMIT_KPA
        self.info = False
        self.rotation = 0
        self.wifi = None
        self.radio = self.archive = None
        self.scan_id = 0
        self.flash_at = None
        self.reset_channels()

    def reset_channels(self):
        self.focus = None
        self.count = 0
        self.hits = bytearray(CHANNELS)
        self.mv = [None] * CHANNELS
        self.p = [None] * CHANNELS
        self.history = [array('H', [MISSING] * HISTORY) for _ in ADC_PINS]
        self.head = 0
        self.update_light()

    def rescan(self, now):
        self.info = 0
        self.reset_channels()
        self.scan_id += 1
        self.flash_at = now
        log("FSR", "rescan", self.scan_id, "press last pad")

    def pixel_rgb(self, now):
        # Dark gaps separate the two pulses even when the idle colour is blue.
        if self.flash_at is not None:
            phase = time.ticks_diff(now, self.flash_at) // 140
            if phase < 5:
                return BLUE if phase in (1, 3) else (0, 0, 0)
            self.flash_at = None
        return self.rgb

    def sample(self, values):
        if self.flash_at is not None:
            return
        # 从近端起连续接入，最远一次确认的测点决定有效长度，直至重新识别。
        previous = self.count
        for i in range(previous, CHANNELS):
            v = values[i]
            self.hits[i] = self.hits[i] + 1 if v is not None and v >= DETECT_MV else 0
            if self.hits[i] >= DETECT_SAMPLES:
                self.count = i + 1
                log("FSR", "01..%s active" % CHANNEL_ID[i], v, "mV")
        for i, v in enumerate(values):
            self.mv[i] = v if i < self.count else None
            self.p[i] = pressure10(self.mv[i])
        if not previous and self.count:
            self.focus = self.count - 1
        elif self.focus is None or self.mv[self.focus] is None:
            self.next_focus()
        self.update_light()

    def next_focus(self):
        # 已识别且有读数的通道可选。零电压仍有效，全部缺失时不保留焦点。
        start = 0 if self.focus is None else self.focus + 1
        for offset in range(self.count):
            i = (start + offset) % self.count
            if self.mv[i] is not None:
                self.focus = i
                return
        self.focus = None

    def push_history(self):
        for i, v in enumerate(self.mv):
            self.history[i][self.head] = MISSING if v is None else v
        self.head = (self.head + 1) % HISTORY

    def event(self, key, action):
        if action:
            log("KEY", "SW%d" % key, action)
        if action == "info-key":
            self.info = 3 - self.info if key == 2 and self.info else 0
            return
        if not action or self.info:
            return
        if key == 1:
            if action == "tap":
                self.next_focus()
            elif action == "double":
                self.pressure = not self.pressure
            else:
                self.plot = not self.plot
        elif action == "tap":
            self.compare = not self.compare
        elif action == "double":
            self.overall = not self.overall
        else:
            self.info = 1
        self.update_light()

    def update_light(self):
        # 灯光始终使用压强，切换显示单位不会改变阈值或颜色。
        value = self.p[self.focus] if self.focus is not None else None
        if self.overall:
            good = [v for v in self.p if v is not None]
            value = None
            if good:
                value = max(good) if self.compare else (sum(good) + len(good)//2) // len(good)
        self.light_value = value
        b = BRIGHTNESS
        if value is None:
            self.status, self.rgb = "NA", BLUE
        elif not self.compare:
            t = (value * 2 * b + FULL_P // 2) // FULL_P
            self.status, self.rgb = "MAP", (min(b, t), min(b, 2*b - t), 0)
        elif value >= self.limit * 10:
            self.status, self.rgb = "HI", (b, 0, 0)
        elif value >= self.limit * 9:
            self.status, self.rgb = "NEAR", (b, b, 0)
        else:
            self.status, self.rgb = "OK", (0, b, 0)

    def configure(self, patch):
        # 先完整校验再提交，避免无效请求只修改了一部分状态。
        if not isinstance(patch, dict) or not patch:
            raise ValueError
        for k, v in patch.items():
            if type(v) is not int:
                raise ValueError
            if k == "focus" and "rescan" not in patch and 0 <= v < self.count and self.mv[v] is not None:
                continue
            if k == "limit" and 1 <= v <= 150:
                continue
            if k in ("pressure", "plot", "compare", "overall") and v in (0, 1):
                continue
            if k == "rescan" and v == 1:
                continue
            raise ValueError
        for k, v in patch.items():
            if k == "rescan":
                self.rescan(time.ticks_ms())
            else:
                setattr(self, k, v if k in ("focus", "limit") else bool(v))
        self.update_light()

    def state(self):
        return dict(focus=self.focus, pressure=self.pressure, plot=self.plot,
                    compare=self.compare, overall=self.overall, limit=self.limit,
                    count=self.count, scan_id=self.scan_id, mv=self.mv, p=self.p, pins=ADC_PINS,
                    rgb=self.rgb, level=self.light_value, status=self.status)


# 由 website/assets/mark.svg 双弧线标识及 PerfuBand 字标生成，128×24 单色。
BRAND = binascii.unhexlify(
    b"00000000000000000000000080c0e0f0703838387070e0e080000000000000000000000000c0c0c0c0c0c0c080000000"
    b"00000000000000000000000000000000c0e0e060600000000000000000000000c0c0c0c0c0c0c0808000000000000000"
    b"0000000000000000000000000000000000000000e0e0e0000000000000000000000000000000c0e0e0f0783e1fcfe3f8"
    b"7c1c0e0e1c3cf9f3ef9f3c78f0e0e0c0c000000000ffffff3030303f1f0f00f8fcbe36363ebc3800fefefe0606060606"
    b"ffffff060600fefefe0000fefefe0000ffffff181818fff7e30080e4e67636befefc0000fefefe04060efefce000fcfc"
    b"8e06068cffffff0000000000000000000000000000000018381c1c1e0f070300000000000000000103070f1e1c1c1838"
    b"180000000003030300000000000000010103030303030000030303000000000003030300000001030303030303030000"
    b"030303030303030301000003030303010303000003030300000003030300010303030301030303000000000000000000"
)

# 五行窄字，每个数字占 4×5 像素，使八个测点能在同一页显示。
SMALL = {
    "0": "69996", "1": "26227", "2": "6914F", "3": "E161E", "4": "99F11",
    "5": "F8E1E", "6": "68E96", "7": "F1244", "8": "69696", "9": "69F16",
    ".": "00004", "/": "12248", "N": "9DB99", "A": "69F99", "H": "99F99",
    "I": "72227", "O": "69996", "K": "9ACA9", "R": "E9EA9", "+": "04E40",
}
SMALL = {ch: tuple(int(c, 16) for c in rows) for ch, rows in SMALL.items()}


def small(fb, s, x, y, color=1):
    for ch in s:
        for dy, row in enumerate(SMALL[ch]):
            for dx in range(4):
                if row & (8 >> dx):
                    fb.pixel(x + dx, y + dy, color)
        x += 5


def reading(v, pressure):
    if v is None:
        return "N/A"
    if pressure:
        return "%d.%d%s" % (v // 10, v % 10, "+" if v >= FULL_P else "")
    return str(v)


def reverse_byte(n):
    n = ((n & 0x55) << 1) | ((n >> 1) & 0x55)
    n = ((n & 0x33) << 2) | ((n >> 2) & 0x33)
    return ((n & 15) << 4) | (n >> 4)


REVERSED = bytes(reverse_byte(i) for i in range(256))


class OLED:
    """保留 TEST B 的面板方向，按逻辑画布方向打包为八个物理页。"""
    def __init__(self, splash=True):
        for scl, sda in ((SCL_PIN, SDA_PIN), (SDA_PIN, SCL_PIN)):
            try:
                self.bus = I2C(0, scl=Pin(scl), sda=Pin(sda), freq=OLED_HZ)
                devices = self.bus.scan()
                log("I2C", "SCL=%d SDA=%d Hz=%d" % (scl, sda, OLED_HZ),
                    "scan", ["0x%02X" % addr for addr in devices])
            except OSError as exc:
                log("I2C", "SCL=%d SDA=%d" % (scl, sda), "scan failed", exc)
                continue
            self.addr = 0x3C if 0x3C in devices else 0x3D
            if self.addr in devices:
                break
        else:
            raise OSError("no OLED at 0x3C/0x3D")
        self.link = "0x%02X SCL=%d SDA=%d" % (self.addr, scl, sda)
        self.init_canvas()
        self.write(b"\x00\xae")
        time.sleep_ms(40)
        off = self.status()
        # 逐条发送。8D 14 开启内部电荷泵，20 02 选择页寻址。
        for cmd in (b"\xd5\x80", b"\xa8\x3f", b"\xd3\x00", b"\x40",
                    b"\x8d\x14", b"\x20\x02", b"\x2e", b"\xa0", b"\xc0",
                    b"\xda\x12", b"\x81\x9f", b"\xd9\xf1", b"\xdb\x20",
                    b"\xa4", b"\xa6"):
            self.write(b"\x00" + cmd)
        if splash:
            self.data[256:640] = BRAND
            self.fb.text("v 0.2", 80, 42, 1)
        self.show()
        time.sleep_ms(30)
        self.write(b"\x00\xaf")
        log("OLED", self.link, "SSD1306-compatible pump=ON offset=0",
            "status=%s->%s" % (off, self.status()))

    def init_canvas(self):
        self.data = bytearray(1024)
        # 同一个缓冲区的三种视图。竖屏每行的一个字节正好对应 OLED 的一列。
        wide = framebuf.FrameBuffer(self.data, 128, 64, framebuf.MONO_VLSB)
        self.views = (wide, framebuf.FrameBuffer(self.data, 64, 128, framebuf.MONO_HMSB),
                      wide, framebuf.FrameBuffer(self.data, 64, 128, framebuf.MONO_HLSB))
        self.rotation = 0
        self.fb = wide
        self.pages = [memoryview(self.data)[i:i + 128] for i in range(0, 1024, 128)]
        self.packet = bytearray(129)
        self.packet[0] = 0x40
        self.commands = [bytes((0, 0xB0 | p, 0, 0x10)) for p in range(8)]
        self.frames = 0
        self.page = 8

    def status(self):
        # 原样记录控制器返回值，不把应答或寄存器读数当成像素发光的证明。
        try:
            return "0x%02X" % self.bus.readfrom(self.addr, 1)[0]
        except (OSError, AttributeError):
            return "n/a"

    def write(self, data):
        n = self.bus.writeto(self.addr, data)
        if n != len(data):
            raise OSError("page=%d ACK=%s/%d" % (self.page, n, len(data)))

    def send_page(self):
        self.write(self.commands[self.page])
        packet, data, p = self.packet, self.data, self.page
        if self.rotation == 0:
            packet[1:] = self.pages[p]
        elif self.rotation == 2:
            src = self.pages[7 - p]
            for i in range(128):
                packet[128 - i] = REVERSED[src[i]]
        elif self.rotation == 1:
            for y in range(128):
                packet[128 - y] = data[y * 8 + p]
        else:
            for y in range(128):
                packet[y + 1] = data[y * 8 + 7 - p]
        self.write(self.packet)
        self.page += 1
        if self.page == 8:
            self.frames += 1

    def show(self):
        self.page = 0
        while self.page < 8:
            self.send_page()

    def render(self, m):
        # 在帧边界锁定方向，避免组合键按在刷新中途时混用两种布局。
        self.rotation = m.rotation
        self.fb = fb = self.views[self.rotation]
        fb.fill(0)
        self.page = 0
        if self.rotation & 1:
            self.portrait(m)
            return
        fb.fill_rect(0, 0, 128, 9, 1)
        if m.info == 2:
            fb.text("BLUETOOTH LE", 16, 0, 0)
            if m.radio:
                fb.text(m.radio.name, 1, 13, 1)
                fb.text("Connected" if m.radio.peer is not None else "Advertising", 1, 24, 1)
            else:
                fb.text("BLE offline", 1, 13, 1)
            a = m.archive
            fb.text("Log %d x 1m" % (a.end - a.first) if a else "Log offline", 1, 35, 1)
            fb.text("1 Exit  2 WiFi", 1, 53, 1)
        elif m.info:
            fb.text("LOCAL WI-FI", 16, 0, 0)
            if m.wifi:
                name, password, ip = m.wifi
                fb.text(name, 1, 13, 1)
                fb.text("PW " + password, 1, 24, 1)
                fb.text(ip, 1, 35, 1)
            else:
                fb.text("Wi-Fi offline", 4, 27, 1)
            fb.text("1 Exit  2 BLE", 1, 53, 1)
        elif m.focus is None:
            self.guide()
        else:
            self.header(m)
            if m.plot:
                self.trace(m)
            else:
                self.bars(m)

    def connector(self):
        # 读出器双键、10 针插座、插入方向及两根引线连接的圆形 FSR。
        f = self.fb
        f.rect(5, 13, 40, 21, 1)
        f.rect(10, 17, 6, 6, 1)
        f.fill_rect(19, 17, 6, 6, 1)
        f.rect(29, 17, 11, 12, 1)
        for x in range(11, 41, 3):
            f.vline(x, 33, 4, 1)
        f.rect(10, 42, 31, 5, 1)
        f.line(29, 47, 34, 52, 1)
        f.line(35, 47, 39, 52, 1)
        f.ellipse(37, 56, 6, 6, 1)
        f.vline(16, 49, 11, 1)
        f.line(12, 53, 16, 49, 1)
        f.line(20, 53, 16, 49, 1)

    def guide(self):
        f = self.fb
        f.text("CONNECT SENSOR", 8, 0, 0)
        self.connector()
        f.text("1 Plug in", 51, 16, 1)
        f.text("2 Press", 51, 32, 1)
        f.text("  last pad", 47, 43, 1)
        f.text("Scanning", 51, 55, 1)
        f.pixel(116 + (time.ticks_ms() // 400 % 3) * 4, 61, 1)

    def portrait(self, m):
        f = self.fb
        f.fill_rect(0, 0, 64, 10, 1)
        if m.info:
            self.portrait_info(m)
            return
        if m.focus is None:
            f.text("CONNECT", 4, 1, 0)
            self.connector()
            f.text("1 Plug", 0, 69, 1)
            f.text("  in", 0, 79, 1)
            f.text("2 Press", 0, 92, 1)
            f.text("last pad", 0, 102, 1)
            f.text("Scan" + "." * (1 + time.ticks_ms() // 400 % 3), 0, 119, 1)
            return
        f.text("%s %s" % (CHANNEL_ID[m.focus], "kPa" if m.pressure else "mV"), 1, 1, 0)
        src = ("MAX" if m.compare else "AVG") if m.overall else "FOC"
        f.text(("CMP " if m.compare else "MAP ") + src, 4, 12, 1)
        small(f, "%d/8" % m.count, 1, 122)
        flag = "NR" if m.status == "NEAR" else m.status
        if flag != "MAP":
            small(f, flag, 63 - len(flag) * 5, 122)
        if m.plot:
            f.line(52, 7, 56, 2, 0)
            f.line(56, 2, 61, 6, 0)
            self.trace(m, True)
            return
        for j in range(3):
            f.hline(52, 2 + 2*j, 9 - j*2, 0)
        vals, maximum = (m.p, FULL_P) if m.pressure else (m.mv, SUPPLY_MV)
        for i, v in enumerate(vals):
            y = 23 + 12*i
            mark = i == m.focus
            if mark:
                f.fill_rect(0, y, 14, 9, 1)
            small(f, CHANNEL_ID[i], 2, y+2, 0 if mark else 1)
            label = reading(v, m.pressure)
            f.text(label, 64 - 8 * len(label), y, 1)
            if v is not None:
                w = min(51, (51*v + maximum//2) // maximum)
                f.hline(12, y + 9, max(1, w), 1)
                f.pixel(63, y + 9, 1)

    def portrait_info(self, m):
        f = self.fb
        ble = m.info == 2
        f.text("BLE" if ble else "WI-FI", 20 if ble else 12, 1, 0)
        name = (m.radio.name if m.radio else None) if ble else (m.wifi[0] if m.wifi else None)
        if not name:
            f.text("Offline", 4, 18, 1)
        else:
            f.text(name[:8], 0, 16, 1)
            f.text(name[8:], 0, 26, 1)
        if ble:
            if m.radio:
                f.text("Linked" if m.radio.peer is not None else "Ready", 0, 43, 1)
            f.text("Log / 1m", 0, 64, 1)
            a = m.archive
            f.text(str(a.end - a.first) if a else "Offline", 0, 76, 1)
        elif m.wifi:
            _, password, ip = m.wifi
            f.text("Password", 0, 42, 1)
            f.text(password[:8], 0, 54, 1)
            f.text(password[8:], 0, 64, 1)
            f.text("IP", 0, 79, 1)
            small(f, ip[:12], 0, 90)
            small(f, ip[12:], 0, 97)
        f.hline(0, 105, 64, 1)
        f.text("SW1 Exit", 0, 109, 1)
        f.text("SW2 WiFi" if ble else "SW2 BLE", 0, 119, 1)

    def header(self, m):
        fb = self.fb
        # 图形、焦点、单位、灯效、来源和状态。NR 表示临界。
        if m.plot:
            fb.line(1, 6, 4, 2, 0)
            fb.line(4, 2, 7, 5, 0)
        else:
            for i, w in enumerate((6, 4, 7)):
                fb.hline(1, i*2 + 2, w, 0)
        src = ("MAX" if m.compare else "AVG") if m.overall else "FOC"
        small(fb, CHANNEL_ID[m.focus], 10, 2, 0)
        title = "%s %s %s" % ( "kPa" if m.pressure else "mV",
                                 "CMP" if m.compare else "MAP", src)
        fb.text(title, 22, 0, 0)
        flag = m.status
        if flag == "MAP":
            flag = "%d/8" % m.count
        elif flag == "NEAR":
            flag = "NR"
        small(fb, flag, 128 - 5 * len(flag), 2, 0)

    def bars(self, m):
        fb = self.fb
        vals, maximum = (m.p, FULL_P) if m.pressure else (m.mv, SUPPLY_MV)
        for i, v in enumerate(vals):
            y = 10 + i * 54 // 8
            mark = i == m.focus
            if mark:
                fb.fill_rect(0, y, 11, 6, 1)
            small(fb, CHANNEL_ID[i], 1, y, 0 if mark else 1)
            label = reading(v, m.pressure)
            small(fb, label, 128 - 5 * len(label), y)
            if v is None:
                continue
            w = min(82, (82 * v + maximum//2) // maximum)
            if w:
                fb.fill_rect(13, y + (0 if mark else 1), w, 5 if mark else 3, 1)
            fb.vline(13, y + 1, 3, 1)
            fb.vline(95, y + 1, 3, 1)

    def trace(self, m, tall=False):
        fb = self.fb
        val = (m.p if m.pressure else m.mv)[m.focus]
        if tall:
            label = reading(val, m.pressure)
            fb.text(label, 32 - len(label) * 4, 26, 1)
            fb.text("12s", 39, 36, 1)
            left, bottom, height, step = 3, 117, 71, 2
        else:
            fb.text("%s %s" % (CHANNEL_ID[m.focus], reading(val, m.pressure)), 2, 12, 1)
            fb.text("12s", 101, 12, 1)
            left, bottom, height, step = 6, 61, 38, 1
        fb.vline(left-2, bottom-height, height+2, 1)
        for x in range(left-1, left + HISTORY//step, 10//step):
            fb.pixel(x, bottom+2, 1)
            fb.pixel(x, bottom-height//2, 1)
        hist = m.history[m.focus]
        previous = None
        for j in range(HISTORY):
            mv = hist[(m.head + j) % HISTORY]
            if mv == MISSING:
                previous = None
                continue
            rise = (pressure10(mv) * height // FULL_P if m.pressure
                    else mv * height // SUPPLY_MV)
            x, y = left + j//step, bottom - rise
            if previous is None:
                fb.pixel(x, y, 1)
            else:
                fb.line(left + (j-1)//step, previous, x, y, 1)
            previous = y
        if previous is not None:
            fb.fill_rect(x-1, previous-1, 3, 3, 1)


class MinuteLog:
    """192 x 20 B per file. 210 files = 28 days, dropping the oldest file on rollover."""
    ROOT = "/pb-min"
    BLOCK = 192
    FILES = 210

    def __init__(self):
        if "pb-min" not in os.listdir("/"):
            os.mkdir(self.ROOT)
        low = high = None
        for item in os.ilistdir(self.ROOT):
            name = item[0]
            if len(name) == 8 and name.isdigit():
                n = int(name)
                low = n if low is None else min(low, n)
                high = n if high is None else max(high, n)
        self.first = (low or 0) * self.BLOCK
        self.end = 0
        if high is not None:
            path = self.path(high)
            length = os.stat(path)[6]
            tail = length % 20
            if tail:
                # Preserve the last complete record if a write was interrupted.
                with open(path, "rb") as f:
                    good = f.read(length - tail)
                with open(self.ROOT + "/repair", "wb") as f:
                    f.write(good)
                os.rename(self.ROOT + "/repair", path)
            self.end = high * self.BLOCK + length // 20
        if high is None and "identity" not in os.listdir(self.ROOT):
            with open(self.ROOT + "/identity", "wb") as f:
                f.write(os.urandom(4))
        with open(self.ROOT + "/identity", "rb") as f:
            self.identity = struct.unpack("<I", f.read(4))[0]
        self.boot_first = self.end
        self.clock = 0
        self.boot_tag = (self.boot_first & 4095) << 18
        self.last = time.ticks_ms()
        self.elapsed = 0
        self.minute = 0
        self.clear()
        log("HISTORY", "minute range", self.first, self.end)

    def path(self, number):
        return self.ROOT + "/%08d" % number

    def clear(self):
        self.sums = [0] * CHANNELS
        self.counts = [0] * CHANNELS

    def header(self):
        return struct.pack("<IIIII", self.identity, self.first, self.end,
                           self.boot_first, self.elapsed // 1000)

    def sample(self, now, values):
        self.elapsed += time.ticks_diff(now, self.last)
        self.last = now
        for i, v in enumerate(values):
            if v is not None:
                self.sums[i] += v
                self.counts[i] += 1
        if self.elapsed // 60000 == self.minute:
            return
        self.minute = self.elapsed // 60000
        try:
            self.append()
        finally:
            self.clear()

    def append(self):
        # Before time sync store the boot tag and elapsed minutes. Never guess a past date.
        stamp = self.clock + self.minute * 60 if self.clock else self.boot_tag | (self.minute & 262143)
        payload = bytearray(struct.pack("<I", stamp))
        for i in range(0, CHANNELS, 2):
            a, b = self.mean(i), self.mean(i+1)
            payload.extend(bytes((a & 255, (a >> 8) | ((b & 15) << 4), b >> 4)))
        number = self.end // self.BLOCK
        while number - self.first // self.BLOCK >= self.FILES:
            os.remove(self.path(self.first // self.BLOCK))
            self.first += self.BLOCK
        packet = struct.pack("<I", binascii.crc32(payload)) + payload
        with open(self.path(number), "ab") as f:
            if f.write(packet) != 20:
                raise OSError("minute write")
        self.end += 1
        log("HISTORY", "saved", self.end - 1)

    def mean(self, i):
        n = self.counts[i]
        return (self.sums[i] + n // 2) // n if n else 4095

    def frame(self, index):
        with open(self.path(index // self.BLOCK), "rb") as f:
            f.seek(index % self.BLOCK * 20)
            row = f.read(20)
        if len(row) != 20 or struct.unpack("<I", row[:4])[0] != binascii.crc32(row[4:]):
            raise OSError("bad minute record")
        return struct.pack("<I", index) + row[4:]


class Radio:
    """单个只读 BLE 特征，默认 ATT MTU 下每次通知恰好 20 字节。"""
    def __init__(self):
        self.ble = None
        self.peer = None
        self.restart = False
        self.seq = 0
        self.query = False
        self.cursor = self.stop = 0
        self.last_header = None

    def start(self):
        import bluetooth
        self.ble = b = bluetooth.BLE()
        b.active(True)
        service = bluetooth.UUID(BLE_UUID)
        data = (bluetooth.UUID(DATA_UUID), bluetooth.FLAG_READ | bluetooth.FLAG_NOTIFY)
        history = (bluetooth.UUID(LOG_UUID), bluetooth.FLAG_READ | bluetooth.FLAG_NOTIFY)
        control = (bluetooth.UUID(QUERY_UUID), bluetooth.FLAG_WRITE)
        ((self.handle, self.history, self.control),) = b.gatts_register_services(
            ((service, (data, history, control)),))
        name = "PerfuBand-" + binascii.hexlify(unique_id()[-2:]).decode().upper()
        self.name = name
        b.config(gap_name=name)
        # 主要广播含服务 UUID，完整名称放在扫描响应中。
        self.adv = b"\x02\x01\x06\x11\x07" + bytes(service)
        self.response = bytes((len(name) + 1, 9)) + name.encode()
        b.irq(self.irq)
        self.restart = True
        log("BLE", name, "read + notify")

    def irq(self, event, data):
        if event == 1:
            self.peer = data[0]
        elif event == 2:
            self.peer = None
            self.query = False
            self.cursor = self.stop = 0
            self.restart = True
        elif event == 3 and data[1] == self.control:
            self.query = True

    def sync(self, archive):
        # Read gives a snapshot of the log. Notifications carry only requested ranges.
        header = archive.header()
        if header != self.last_header:
            self.ble.gatts_write(self.history, header)
            self.last_header = header
        if self.peer is None:
            return
        if self.query:
            self.query = False
            packet = self.ble.gatts_read(self.control)
            if len(packet) != 12:
                return
            first, end, epoch = struct.unpack("<III", packet)
            if not archive.clock and 1600000000 <= epoch <= 4000000000:
                archive.clock = epoch
            if archive.first <= first <= end <= archive.end and end - first <= 64:
                self.cursor, self.stop = first, end
        if self.cursor < self.stop:
            if self.cursor < archive.first:
                self.stop = self.cursor
                return
            self.ble.gatts_notify(self.peer, self.history, archive.frame(self.cursor))
            self.cursor += 1

    def publish(self, mv):
        mask = 0
        values = []
        for i, v in enumerate(mv):
            if v is not None:
                mask |= 1 << i
            values.append(MISSING if v is None else v)
        # 版本、有效掩码、帧序号、8 路 mV，均为小端。掩码为零也持续发送。
        packet = struct.pack("<BBH8H", 1, mask, self.seq, *values)
        self.seq = (self.seq + 1) & 65535
        self.ble.gatts_write(self.handle, packet, True)
        if self.restart:
            self.ble.gap_advertise(150000, adv_data=self.adv, resp_data=self.response)
            self.restart = False
            log("BLE", "advertising")

    def close(self):
        if self.ble and self.ble.active():
            self.ble.active(False)


class LocalWeb:
    """仅绑定热点地址。限制请求长度及超时，慢客户端不阻塞按键和采样。"""
    def __init__(self, monitor):
        self.m = monitor
        self.ap = self.server = None
        self.busy = 0

    async def start(self):
        import network
        name = "PerfuBand-" + binascii.hexlify(unique_id()[-2:]).decode().upper()
        key = AP_PASSWORD or binascii.hexlify(os.urandom(5)).decode().upper()
        if not 8 <= len(key) <= 13 or not all(32 <= ord(c) < 127 for c in key):
            raise ValueError("AP_PASSWORD must be 8..13 printable ASCII characters")
        ap = network.WLAN(network.WLAN.IF_AP)
        if ap.active():
            raise OSError("existing access point active")
        self.ap = ap
        # 一些 ESP-IDF 版本仅允许在 AP 接口启用后写入配置。
        try:
            ap.config(ssid=name, security=3, key=key, max_clients=3)
        except (OSError, RuntimeError):
            ap.active(True)
            ap.config(ssid=name, security=3, key=key, max_clients=3)
        else:
            ap.active(True)
        if ap.config("security") != 3:
            raise OSError("WPA2 configuration failed")
        ip = ap.ifconfig()[0]
        self.server = await asyncio.start_server(self.client, ip, 80, backlog=3)
        self.m.wifi = (name, key, ip)
        log("WIFI", name, "http://" + ip, "hold SW2 to view password")

    def close(self):
        self.m.wifi = None
        if self.server:
            self.server.close()
            self.server = None
        if self.ap:
            self.ap.active(False)
            self.ap = None

    async def client(self, reader, writer):
        self.busy += 1
        try:
            if self.busy <= 3:
                await asyncio.wait_for(self.respond(reader, writer), 5)
        except (OSError, asyncio.TimeoutError, EOFError, ValueError):
            pass
        finally:
            self.busy -= 1
            writer.close()
            try:
                await writer.wait_closed()
            except OSError:
                pass

    async def request(self, reader):
        data = b""
        while b"\r\n\r\n" not in data:
            chunk = await reader.read(512)
            if not chunk or len(data) + len(chunk) > 3072:
                raise ValueError
            data += chunk
        header, body = data.split(b"\r\n\r\n", 1)
        lines = header.split(b"\r\n")
        method, path, _ = lines[0].split()
        if method == b"GET":
            if path == b"/":
                return b"200 OK", b"text/html; charset=utf-8", WEB_PAGE
            if path != b"/api/state":
                return b"404 Not Found", b"text/plain", b"Not found"
        elif method == b"POST" and path == b"/api/settings":
            headers = {}
            for line in lines[1:]:
                field, value = line.split(b":", 1)
                headers[field.lower()] = value.strip()
            # 不接受跨站表单或未带 JSON 标头的写入。
            if (headers.get(b"content-type") != b"application/json" or
                    headers.get(b"x-perfuband") != b"1"):
                raise ValueError
            n = int(headers.get(b"content-length", b"0"))
            if not 1 <= n <= 256:
                raise ValueError
            if len(body) < n:
                body += await reader.readexactly(n - len(body))
            settings = json.loads(body[:n].decode())
            self.m.configure(settings)
            log("WEB", "settings", settings)
        else:
            return b"405 Method Not Allowed", b"text/plain", b"Method"
        return b"200 OK", b"application/json", json.dumps(self.m.state()).encode()

    async def respond(self, reader, writer):
        try:
            code, mime, body = await self.request(reader)
        except (ValueError, TypeError, OverflowError):
            code, mime, body = b"400 Bad Request", b"text/plain", b"Invalid request"
        writer.write(b"HTTP/1.0 " + code + b"\r\nContent-Type: " + mime +
                     b"\r\nCache-Control: no-store\r\nX-Frame-Options: DENY\r\n"
                     b"Connection: close\r\nContent-Length: " + str(len(body)).encode() +
                     b"\r\n\r\n")
        await writer.drain()
        for i in range(0, len(body), 1024):
            writer.write(body[i:i+1024])
            await writer.drain()
            await asyncio.sleep_ms(0)


def report(m, raw, oled, errors):
    # 尚未确认接入的通道也输出原始分压，便于区分低信号、断线和读取失败。
    log("ADC", "raw_mV", raw, "active=%d/8" % m.count,
        "est_kPa", " ".join(reading(v, True) for v in m.p))
    log("STATE", CHANNEL_ID[m.focus] if m.focus is not None else "--", "kPa" if m.pressure else "mV",
        "ble-info" if m.info == 2 else "wifi-info" if m.info else "guide" if m.focus is None else ("trace" if m.plot else "bars"),
        "CMP" if m.compare else "MAP",
        ("MAX" if m.compare else "AVG") if m.overall else "FOC",
        "limit=%dkPa" % m.limit, "RGB", m.rgb, m.status, "AP=on" if m.wifi else "AP=off")
    if oled:
        filled = sum(1 for b in oled.data if b)
        log("OLED", oled.link, "reg=" + oled.status(),
            "frames=%d nonzero=%d/1024 errors=%d" % (oled.frames, filled, errors))
    else:
        log("OLED", "offline errors=%d retry=%dms" % (errors, OLED_RETRY_MS))


async def run():
    log("BOOT", "PerfuBand v0.2", "CH01..08 GPIO", ADC_PINS,
        "SW1=%d SW2=%d RGB=%d" % (SW1_PIN, SW2_PIN, RGB_PIN))
    monitor = Monitor()
    pixel = NeoPixel(Pin(RGB_PIN, Pin.OUT), 1)
    pixel[0] = BLUE
    pixel.write()
    keys = Keys()
    adcs = [ADC(Pin(pin), atten=ADC.ATTN_11DB) for pin in ADC_PINS]
    web = LocalWeb(monitor)
    radio = Radio()
    errors = 0
    try:
        try:
            oled = OLED()
            await asyncio.sleep_ms(500)
            oled.render(monitor)
            oled.show()
        except OSError as exc:
            log("OLED", "init failed", exc)
            errors += 1
            oled = None
        try:
            await web.start()
        except (ImportError, OSError, ValueError, AttributeError, TypeError, RuntimeError) as exc:
            log("WIFI", "offline", exc)
            web.close()
        try:
            radio.start()
            monitor.radio = radio
        except (ImportError, AttributeError, OSError, RuntimeError, ValueError, MemoryError) as exc:
            log("BLE", "offline", exc)
            radio.close()
            radio = None
        try:
            monitor.archive = MinuteLog()
        except (OSError, ValueError, MemoryError) as exc:
            log("HISTORY", "offline", exc)
        previous = BLUE
        last_peer = None
        raw = [None] * CHANNELS
        sample_at = frame_at = log_at = display_at = time.ticks_ms()
        retry_at = time.ticks_add(sample_at, OLED_RETRY_MS)
        while True:
            now = time.ticks_ms()
            keys.poll(now, monitor)
            if monitor.archive and radio:
                try:
                    radio.sync(monitor.archive)
                except (OSError, ValueError, MemoryError) as exc:
                    radio.stop = radio.cursor
                    log("HISTORY", "transfer paused", exc)
            if time.ticks_diff(now, sample_at) >= 0:
                raw = [read_mv(adc) for adc in adcs]
                monitor.sample(raw)
                sample_at = time.ticks_add(now, SAMPLE_MS)
            rgb = monitor.pixel_rgb(now)
            if rgb != previous:
                previous = rgb
                pixel[0] = previous
                pixel.write()
            if time.ticks_diff(now, frame_at) >= 0:
                frame_at = time.ticks_add(frame_at, FRAME_MS)
                if time.ticks_diff(now, frame_at) >= 0:
                    frame_at = time.ticks_add(now, FRAME_MS)
                monitor.push_history()
                if monitor.archive:
                    try:
                        monitor.archive.sample(now, monitor.mv)
                    except (OSError, ValueError, MemoryError) as exc:
                        log("HISTORY", "write failed", exc)
                        monitor.archive = None
                if radio:
                    if last_peer != radio.peer:
                        last_peer = radio.peer
                        log("BLE", "connected" if last_peer is not None else "disconnected")
                    try:
                        radio.publish(monitor.mv)
                    except OSError as exc:
                        log("BLE", "send error", exc)
            try:
                if oled is None and time.ticks_diff(now, retry_at) >= 0:
                    oled = OLED(splash=False)
                    display_at = now
                    log("OLED", "reconnected")
                if oled is not None:
                    if oled.page == 8 and time.ticks_diff(now, display_at) >= 0:
                        oled.render(monitor)
                        display_at = time.ticks_add(now, FRAME_MS)
                    # 100 kHz 下整帧约 100 ms。每轮只发送一页，穿插按键、网络和传感器采样。
                    if oled.page < 8:
                        oled.send_page()
            except OSError as exc:
                errors += 1
                log("OLED", "I2C error", exc, "page", oled.page if oled else "init")
                oled = None
                retry_at = time.ticks_add(time.ticks_ms(), OLED_RETRY_MS)
            if time.ticks_diff(now, log_at) >= 0:
                log_at = time.ticks_add(now, LOG_MS)
                report(monitor, raw, oled, errors)
            await asyncio.sleep_ms(1 if oled and oled.page < 8 else 5)
    finally:
        pixel[0] = (0, 0, 0)
        pixel.write()
        if radio:
            radio.close()
        web.close()

# 离线网页与固件一起运行。无 CDN，无外网请求。
WEB_PAGE = r"""<!doctype html>
<html lang="zh-CN"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="icon" href="data:,">
<title>PerfuBand · 本地监测</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f1f5f5;color:#132d33;font:14px/1.5 "Segoe UI","Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
button,input{font:inherit;color:inherit}button{cursor:pointer;background:none;border:0;padding:0}button:disabled{cursor:default;opacity:.55}
button:focus-visible,input:focus-visible{outline:3px solid #42c8b8}h1,h2,p{margin:0}h1{font-size:24px;letter-spacing:.02em}h2{font-size:16px}
header{background:#fff;border-bottom:1px solid #dfe6e7}.wrap{max-width:1170px;padding:0 26px;margin:auto}.row{display:flex;align-items:center;justify-content:space-between;gap:12px}
header .wrap{height:68px}.brand{display:flex;align-items:center;gap:8px;font:bold 22px Arial;letter-spacing:-.7px}
.brand small{font:12px monospace;letter-spacing:0;background:#edf4f3;padding:3px 6px;border-radius:5px}
#link{font-size:13px;color:#8c541b}#link:before,.light{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:8px;content:"";background:#de9634}
#link.online{color:#087567}#link.online:before{background:#16b49c;box-shadow:0 0 0 4px #ddf7f0}
.intro{margin:24px 0 17px}.intro span,.muted,footer,label{color:#5b7278;font-size:13px}
.grid{display:grid;grid-template-columns:1.52fr 1fr;gap:18px}
.panel{border-radius:19px;border:1px solid #e0e8e8;padding:21px 23px;background:white;min-width:0}
.hero{background:#092f35;color:#f2fffd;display:flex;flex-direction:column;border:none;position:relative}
.hero h2{font-weight:500;color:#c5dfde}.badge{font:600 13px monospace;letter-spacing:.05em;color:#80f7e6;margin-right:10px}
.segments{display:flex;padding:3px;border-radius:10px;background:#eff4f4;gap:2px}
.segments button{flex:1;white-space:nowrap;padding:7px 10px;border-radius:8px;color:#537075;font-weight:500;font-size:13px}
.segments [aria-pressed=true]{background:#fff;box-shadow:0 1px 4px #143b4222;color:#006c63;font-weight:bold}
.hero .segments{background:#ffffff15}.hero .segments button{color:#d6f0ef;padding:6px 14px}
.hero .segments [aria-pressed=true]{background:#80f7e6;color:#0a393d}
.measure{display:flex;align-items:baseline;gap:10px;margin:12px 0 4px}
#number{font:600 clamp(42px,5vw,62px)/1.15 "Segoe UI",Arial;letter-spacing:-2px}#unit{font-size:19px;color:#b9dcdb}
#other{color:#a6c7c8;font-size:13px;margin-left:auto}.scope{position:relative;flex:1;min-height:183px;margin:13px 0 16px}
canvas{width:100%;height:100%;position:absolute;inset:0}#empty{position:absolute;top:40%;width:100%;text-align:center;font-size:13px;color:#d8eeed}
.legend{color:#b5d8d6;font-size:12px;gap:8px}.legend b{font-weight:500;color:#80f7e6}.legend i{display:inline-block;border-top:2px dashed #efbe78;width:16px;margin-right:6px;vertical-align:middle}
#count{color:#006e62;background:#e2f7f3;border-radius:8px;padding:3px 9px;font-weight:600}
#channels{margin:13px -8px 11px;display:grid;gap:2px}
.channel{width:100%;display:grid;grid-template-columns:33px 45px 1fr 59px;gap:9px;align-items:center;text-align:left;border-radius:8px;padding:8px;height:36px}
.channel:hover{background:#f3f8f7}.channel[aria-pressed=true]{background:#ddf6f1;color:#006f60}
.channel b{font:bold 14px monospace}.channel small{font:11px monospace;color:#657b7f}.channel strong{text-align:right;font-size:13px;font-weight:600}
.track{height:8px;background:#e6eeee;border-radius:10px;overflow:hidden}.track i{display:block;height:100%;background:#169e90;border-radius:inherit}
.channel[aria-pressed=true] .track{background:#c3e6df}.channel.na strong{color:#70868b;font-weight:400}
.text{color:#006e65;font-weight:600;font-size:13px}.text:hover{text-decoration:underline}
.controls{margin:18px 0}.light{width:12px;height:12px;vertical-align:-1px;background:#95a3a4;box-shadow:0 0 0 4px #f2f6f6}
#led{font-size:13px}.options{display:grid;grid-template-columns:1fr 1fr 1fr 1.2fr;gap:24px;margin:19px 0 16px}
label,.caption{display:block;margin-bottom:7px;font-size:13px;color:#526a70}
form .row{gap:8px}input{width:100%;min-width:0;height:40px;padding:0 10px;border:1px solid #d6e1e0;border-radius:9px}
form button{background:#086e64;color:white;border-radius:9px;padding:0 18px;height:40px;white-space:nowrap}
#notice{color:#ab5321;font-size:13px}.info{padding-top:14px;border-top:1px solid #e5ecec}
footer{margin-bottom:24px}footer summary{cursor:pointer;width:fit-content;color:#28535a}footer p{margin-top:8px}
@media(max-width:890px){.wrap{padding:0 18px}.panel{padding:17px}.grid{gap:12px;grid-template-columns:1.2fr 1fr}.options{grid-template-columns:1fr 1fr;gap:16px}}
@media(max-width:700px){.grid{grid-template-columns:1fr}.intro{margin:16px 0 12px}.wrap{padding:0 12px}h1{font-size:21px}
header .wrap{height:56px}.brand{font-size:19px;gap:5px}.brand svg{width:27px}.panel{border-radius:15px;padding:16px}
.scope{min-height:152px;margin:8px 0 12px}.hero .segments button{padding:6px 9px}.intro span,#link{font-size:12px}.controls{margin:12px 0}
.options{grid-template-columns:1fr;gap:12px}.legend{font-size:11px}.measure{gap:6px}#other{font-size:12px}.row{gap:7px}#led{font-size:12px}.channel{height:38px}}
</style></head>
<body><header><div class="wrap row">
<div class="brand"><svg viewBox="0 0 38 32" width="32" height="28" fill="none" stroke="#0da994" stroke-width="3.7" stroke-linecap="round"><path d="M2 18c8 0 7-14 16-14 8 0 8 14 17 14M3 25c9 0 10-13 15-13 6 0 7 13 17 13"/></svg>PerfuBand <small>v0.2</small></div>
<span id="link" role="status">正在连接</span></div></header>
<main class="wrap">
<div class="row intro"><h1>实时监测</h1><span>FSR402　/　8 通道</span></div>
<div class="grid">
<section class="hero panel">
<div class="row"><h2><span id="focus" class="badge">—</span>焦点通道</h2><div id="pressure" class="segments" aria-label="屏幕单位"></div></div>
<div class="measure"><span id="number">—</span><span id="unit">kPa</span><span id="other"></span></div>
<div class="scope"><canvas id="wave" aria-label="焦点通道最近三十秒读数"></canvas><span id="empty">等待设备数据</span></div>
<div class="row legend"><b id="desc">估算压强</b><span id="threshold"></span><span>最近 30 秒</span></div>
</section>
<section class="panel">
<div class="row"><h2>传感器阵列</h2><span id="count">— / 8</span></div>
<div id="channels"></div>
<div class="row"><span class="muted">点选有效通道切换焦点</span><button id="scan" class="text">重新识别</button></div>
</section></div>
<section class="panel controls">
<div class="row"><h2>设备控制</h2><div id="led"><span id="light" class="light"></span><span id="ledText">等待灯光状态</span></div></div>
<div class="options">
<div><div class="caption">OLED 视图</div><div id="plot" class="segments"></div></div>
<div><div class="caption">RGB 模式</div><div id="compare" class="segments"></div></div>
<div><div class="caption">灯光数据源</div><div id="overall" class="segments"></div></div>
<form id="setLimit"><label for="limit">比较阈值 · kPa</label><div class="row"><input id="limit" type="number" inputmode="numeric" min="1" max="150" step="1" required><button>应用</button></div></form>
</div>
<div class="info muted"><span id="policy"></span> <span id="notice" role="status"></span></div>
</section>
<footer><details><summary>按键与读数说明</summary>
<p>双键短按松开，屏幕顺时针旋转 90°。松开所有测点，双键同按 3 秒重新识别。蓝灯闪两次后按压最远测点。两键都松开后才能再次操作。SW1 单击在有效通道间循环切换焦点，双击切换单位，长按切换图形。SW2 单击切换灯效，双击切换来源，长按查看热点。在信息页单击 SW2 切换 Wi-Fi 和蓝牙，SW1 退出。重启恢复默认设置，保留分钟记录。</p>
<p>按压最远测点，01 至该测点持续有效。缩短传感带后请重新识别，再按压新的最远测点。N/A 不参与统计。</p>
<p>压强根据典型曲线和整片有效面积估算，达到曲线上限后以 + 标记。比较阈值用于台架演示。网页仅在当前标签页保留最近 30 秒的数据。</p>
</details></footer>
</main>
<script>
'use strict';
const el=id=>document.getElementById(id), canvas=el('wave'),ctx=canvas.getContext('2d');
let state=null,online=false,dirty=false,pending=false,timer,historyData=[];
const toggle={pressure:['电压','压力'],plot:['条形图','折线图'],compare:['连续映射','阈值比较'],overall:['焦点通道','综合']};
for(const [key,names] of Object.entries(toggle)){
  names.forEach((name,i)=>{
    const b=document.createElement('button');b.textContent=name;b.onclick=()=>send({[key]:i});el(key).append(b);
  });
}
const channel=i=>i==null?'—':String(i+1).padStart(2,'0');
const rows=Array.from({length:8},(_,i)=>{
  const b=document.createElement('button');b.className='channel';
  b.innerHTML='<b>'+channel(i)+'</b><small></small><span class="track"><i></i></span><strong>—</strong>';
  b.onclick=()=>send({focus:i});el('channels').append(b);return b;
});
function fmt(value,p){
  if(value==null)return 'N/A';
  return p?(value/10).toFixed(1)+(value>=1548?'+':''):String(value);
}
function render(){
  const s=state;
  document.querySelectorAll('button,input').forEach(b=>b.disabled=!online);
  if(!s)return;
  const p=s.pressure,f=s.focus,list=p?s.p:s.mv,v=list[f];
  for(const k in toggle)Array.from(el(k).children).forEach((b,i)=>b.setAttribute('aria-pressed',String(+s[k]===i)));
  el('focus').textContent=channel(f);
  el('number').textContent=online?fmt(v,p):'—';
  el('unit').textContent=p?'kPa':'mV';
  el('other').textContent=!online||v==null?'':(p?s.mv[f]+' mV':'≈ '+fmt(s.p[f],true)+' kPa');
  el('desc').textContent=p?'估算压强':'分压电压';
  el('threshold').innerHTML=p?'<i></i>阈值 '+s.limit+' kPa':'';
  el('count').textContent=(online?s.count:'—')+' / 8';
  rows.forEach((b,i)=>{
    b.disabled=!online||list[i]==null;
    b.setAttribute('aria-pressed',String(i===f));b.classList.toggle('na',list[i]==null);
    b.querySelector('small').textContent='GPIO'+s.pins[i];
    b.querySelector('strong').textContent=online?fmt(list[i],p):'—';
    b.querySelector('i').style.width=(online?100*(list[i]||0)/(p?1548:3300):0)+'%';
  });
  if(!dirty&&document.activeElement!==el('limit'))el('limit').value=s.limit;
  const rgb=s.rgb.map(v=>Math.round(v*230/Math.max(1,...s.rgb)));
  el('light').style.background=online?'rgb('+rgb.join(',')+')':'#95a3a4';
  let src=s.overall?(s.compare?'最大值':'平均值'):channel(f);
  const status={NA:'无效',MAP:'映射',HI:'超限',NEAR:'临界',OK:'正常'};
  el('ledText').textContent=online?src+' · '+(s.level==null?'':fmt(s.level,true)+' kPa · ')+status[s.status]:'连接已断开';
  el('policy').textContent=s.compare?'达到 '+(s.limit*.9).toFixed(1)+' kPa 亮黄灯，达到 '+s.limit+' kPa 亮红灯。综合模式取有效通道最大值。':'灯光随估算压强由绿逐渐变红。综合模式取有效通道均值。';
  draw();
}
function draw(){
  if(!state)return;
  const p=state.pressure,f=state.focus,now=performance.now(),w=canvas.clientWidth,h=canvas.clientHeight;
  if(!w||!h)return;
  const d=Math.min(3,window.devicePixelRatio||1);
  canvas.width=w*d;canvas.height=h*d;ctx.scale(d,d);
  const data=f==null?[]:historyData.filter(r=>now-r.t<=30000).map(r=>[r.t,p?(r.p[f]==null?null:r.p[f]/10):r.mv[f]]);
  const peak=Math.max(p?state.limit:0,...data.map(r=>r[1]||0));
  const max=p?Math.max(10,Math.ceil(peak*1.1/10)*10):3300;
  const left=36,right=w-6,base=h-22,high=base-10;
  const x=t=>right-(now-t)/30000*(right-left), y=v=>base-high*v/max;
  ctx.font='11px Segoe UI, sans-serif';ctx.lineWidth=1;
  for(let i=0;i<=4;i++){
    const v=max*i/4,Y=y(v);ctx.fillStyle='#aac6c7';ctx.textAlign='right';ctx.fillText(String(+v.toFixed(1)),left-7,Y+4);
    ctx.strokeStyle='#ffffff24';ctx.beginPath();ctx.moveTo(left,Y);ctx.lineTo(right,Y);ctx.stroke();
  }
  for(let i=0;i<4;i++){
    ctx.textAlign=i===0?'left':i===3?'right':'center';ctx.fillText(i===3?'现在':'−'+(30-i*10)+'s',left+(right-left)*i/3,h-2);
  }
  if(p){
    ctx.beginPath();ctx.strokeStyle='#efbe78';ctx.setLineDash([5,5]);
    ctx.moveTo(left,y(state.limit));ctx.lineTo(right,y(state.limit));ctx.stroke();ctx.setLineDash([]);
  }
  const grad=ctx.createLinearGradient(0,10,0,base);grad.addColorStop(0,'#68f6da60');grad.addColorStop(1,'#68f6da05');
  let part=[];
  function stroke(){
    if(!part.length)return;
    const end=part[part.length-1];ctx.beginPath();ctx.moveTo(...part[0]);
    part.forEach(a=>ctx.lineTo(...a));ctx.strokeStyle='#77f7df';ctx.lineWidth=2;ctx.stroke();
    ctx.lineTo(end[0],base);ctx.lineTo(part[0][0],base);ctx.closePath();ctx.fillStyle=grad;ctx.fill();
    ctx.beginPath();ctx.arc(end[0],end[1],3.6,0,Math.PI*2);ctx.fillStyle='#80f7e6';ctx.fill();part=[];
  }
  let last=0;
  for(const [t,v] of data){if(v==null||t-last>1400)stroke();if(v!=null)part.push([x(t),y(v)]);last=t}stroke();
  el('empty').textContent=!online?'已断开，正在重连…':state.mv[f]==null?'请按压已连接的最远测点':'';
}
let task=0, controller;
async function request(patch){
  const token=++task;
  clearTimeout(timer);
  if(controller)controller.abort();
  controller=new AbortController();
  const limit=setTimeout(()=>controller.abort(),3000);
  const opts={signal:controller.signal,cache:'no-store'};
  if(patch)Object.assign(opts,{method:'POST',headers:{'Content-Type':'application/json','X-PerfuBand':'1'},body:JSON.stringify(patch)});
  try{
    const res=await fetch(patch?'/api/settings':'/api/state',opts);
    if(res.status===400 && patch && patch.focus!=null){
      if(token===task){pending=false;return request()}
      return;
    }
    if(!res.ok)throw Error();
    const s=await res.json();if(token!==task)return;
    if(state && state.scan_id!==s.scan_id)historyData=[];
    state=s;online=true;
    if(patch&&patch.limit)dirty=false;
    const t=performance.now();
    historyData.push({t,mv:s.mv,p:s.p});
    historyData=historyData.filter(r=>t-r.t<30000);
    el('link').textContent='本地已连接';el('link').className='online';
    el('notice').textContent=dirty?'阈值尚未应用。':'';
  }catch(e){
    if(token!==task)return;
    online=false;el('link').className='';el('link').textContent='正在重连';
    el('notice').textContent=patch?'设置未确认，请重连后核对。':'请检查设备热点。';
  }finally{
    clearTimeout(limit);
    if(token===task){pending=false;render();timer=setTimeout(()=>request(),online?400:1600)}
  }
}
function send(patch){if(!online||pending)return;pending=true;request(patch)}
el('scan').onclick=()=>{if(confirm('重置已识别通道及实时曲线？之后请按压最远测点。分钟记录保留。'))send({rescan:1})};
el('limit').oninput=()=>{dirty=true;el('notice').textContent='阈值尚未应用。'};
el('setLimit').onsubmit=e=>{e.preventDefault();send({limit:Number(el('limit').value)})};
window.addEventListener('resize',draw);render();request();
</script></body></html>""".encode()


if __name__ == "__main__":
    asyncio.run(run())
