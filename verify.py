"""Host-only checks on original functions, with synthetic inputs. Python 3.10+."""
from pathlib import Path
from array import array
import ast
import binascii
import hashlib
import struct
import tempfile

ROOT = Path(__file__).resolve().parent
for line in (ROOT/'SHA256SUMS').read_text().splitlines():
    digest, name = line.split()
    if hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest:
        raise SystemExit('Different original: '+name)
print('Original files: SHA-256 OK')
tree = ast.parse((ROOT/'test0.2.py').read_text(encoding='utf8'))
# Omit MicroPython imports, device setup and the web page.
nodes = []
for item in tree.body:
    if isinstance(item, ast.Assign) and item.lineno < 54:
        nodes.append(item)
    if isinstance(item, (ast.ClassDef,ast.FunctionDef)) and item.name in {
            'sensor_ohms','pressure10','read_mv','Button','Keys','Monitor','Radio','MinuteLog'}:
        nodes.append(item)
ns = dict(array=array, binascii=binascii, struct=struct, log=lambda *args: None)
exec(compile(ast.Module(body=nodes, type_ignores=[]),'test0.2.py','exec'),ns)
assert ns['ADC_PINS']==(1,2,4,5,6,7,9,8)
assert ns['sensor_ohms'](1650)==6800
class ADC:
    samples = iter([123,1650000,1650000,1650000,1650000,1650000,1650000])
    def read_uv(self):
        return next(self.samples)
assert ns['read_mv'](ADC())==1650
pressure=ns['pressure10']
assert pressure(None) is None and pressure(119)==pressure(120)==0
assert pressure(1650)==219 and pressure(3300)==1548
print('ADC and pressure10:',[(v,pressure(v)) for v in (0,120,206,207,1000,1650,2700,3300)])
from types import SimpleNamespace
class Pin:
    IN = PULL_DOWN = 0
    def __init__(self, *args):
        pass
ns.update(Pin=Pin, time=SimpleNamespace(ticks_ms=lambda: 0, ticks_diff=lambda a,b:a-b))
def test_buttons(p):
    class Input:
        v = 0
        def value(self):
            return self.v
    m = p.Monitor()
    k = p.Keys()
    a = k.one.pin = Input()
    b = k.two.pin = Input()
    def event(t, x, y):
        a.v, b.v = x, y
        k.poll(t, m)
        k.poll(t + 25, m)
    for mode in (0, 1, 2):
        m.info = mode
        for i in range(4):
            t = mode*20000 + i*4000
            event(t, i%2, 1-i%2)
            event(t+55, 1, 1)
            event(t+900, 1, 1)
            assert m.rotation == i
            event(t+3054, 1-i%2, i%2)
            event(t+3250, 0, 0)
            event(t+3700, 0, 0)
            assert (m.info, m.focus, m.plot, m.compare, m.rotation, m.scan_id) == (mode, None, False, False, (i+1)%4, 0)
    m.info = 0
    for _ in range(3):
        m.sample([0,0,300,0,0,0,0,0])
    m.configure({"focus":0})
    event(61000,1,0); event(61050,0,0); event(61500,0,0)
    assert m.focus == 1
    event(62000,0,1); event(62050,0,0); event(62100,0,1); event(62160,0,0)
    assert m.overall
    event(63000,0,1); event(63800,0,1); event(63900,0,0)
    assert m.info == 1
    event(64000,0,1); event(64100,0,0)
    assert m.info == 2
    m.rotation, m.limit, m.compare = 2, 31, True
    marker = object()
    m.archive = m.radio = marker
    for mode in (2, 1, 0):
        m.info = mode
        for j in range(3):
            m.sample([900]*8)
        m.push_history()
        assert m.count == 8
        t = 70000 + (2-mode)*10000
        event(t-150,1,0)
        event(t,1,1)
        event(t+2974,1,1)
        assert m.count == 8 and m.info == mode and m.rotation == 2
        event(t+3000,1,1)
        assert not m.count and not m.info and not m.head and m.scan_id == 3-mode
        assert m.history[0][0] == 65535 and m.mv == [None]*8
        assert m.archive is marker and m.radio is marker
        assert m.rotation == 2 and m.limit == 31 and m.compare and m.overall
        assert [m.pixel_rgb(t+3000+j*140)[2] for j in range(6)] == [0,32,0,32,0,32]
        for j in range(3):
            m.sample([0,0,0,300,0,0,0,0])
        event(t+6600,1,1)
        event(t+7000,1,0)
        event(t+7200,0,0)
        event(t+7700,0,0)
        assert m.count == 4 and m.scan_id == 3-mode and m.rotation == 2 and not m.info
    event(100000,1,1)
    event(103000,0,0)
    assert m.scan_id == 4 and m.rotation == 2
    print('PASS: short through 2999 ms, hold at 3000 ms, no repeat, LED x2, redetect 04, info and single keys')

def test_focus(p):
    def reject(m, values):
        state = m.state()
        try:
            m.configure(values)
        except ValueError:
            assert m.state() == state
        else:
            raise AssertionError('invalid focus accepted')
    m = p.Monitor()
    m.event(1,'tap')
    assert m.focus is None
    reject(m, {'focus':0})
    for n in range(1, 9):
        m.reset_channels()
        for _ in range(3):
            m.sample([0]*(n-1) + [300] + [0]*(8-n))
        m.sample([0]*8)
        assert m.focus==n-1 and m.count==n
        for plot in (False,True):
            m.plot = plot
            for i in range(n):
                m.event(1,'tap')
                assert m.focus == i and m.mv[i]==0
        reject(m, {'limit':42,'focus':n})
        reject(m, {'focus':-1})
        reject(m, {'focus':0,'rescan':1})
        m.configure({'focus':0})
        assert m.focus==0
    m.sample([None,0,None,5,None,None,None,None])
    assert m.focus==1
    m.event(1,'tap')
    assert m.focus==3
    reject(m, {'focus':2})
    m.event(1,'tap')
    assert m.focus==1
    m.sample([None]*8)
    m.event(1,'tap')
    assert m.focus is None and m.status=='NA'
    m.sample([None]*7+[0])
    assert m.focus==7
    m.configure({'rescan':1})
    assert m.focus is None and m.count==0
    print('PASS: focus cycles over 1..8 valid pads, skips N/A, retains zero and rejects invalid web selections')

test_buttons(SimpleNamespace(**ns))
test_focus(SimpleNamespace(**ns))
m=ns['Monitor']()
for i in range(3):
    m.sample([0,0,120,0,0,0,0,0])
    assert m.count==(0 if i<2 else 3)
m.sample([0]*8)
assert m.mv==[0,0,0]+[None]*5 and m.focus==2
m.configure({'compare':1,'focus':0})
for value,status in [(None,'NA'),(179,'OK'),(180,'NEAR'),(199,'NEAR'),(200,'HI')]:
    m.p[0]=value
    m.update_light()
    assert m.status==status
try:
    m.configure({'focus':3,'limit':0})
except ValueError:
    assert m.focus==0
else:
    raise AssertionError('invalid patch')
m.configure({'rescan':1})
assert not m.count and m.mv==[None]*8
print('Detection, LED thresholds, settings and rescan OK')
class Sink:
    def gatts_write(self,handle,packet,notify):
        self.packet=packet
r=ns['Radio']()
r.ble=Sink()
r.handle=1
r.restart=False
r.seq=65535
r.publish([1650,0]+[None]*6)
assert r.seq==0 and r.ble.packet==bytes.fromhex('01 03 ff ff 72 06 00 00'+' ff ff'*6)
print('Live:',r.ble.packet.hex(' '))
with tempfile.TemporaryDirectory() as folder:
    log=object.__new__(ns['MinuteLog'])
    log.ROOT=folder
    log.end=log.first=log.boot_first=log.elapsed=0
    log.identity=1
    log.clock=log.boot_tag=0
    log.minute=1
    log.sums=[3300,0]+[0]*6
    log.counts=[2,1]+[0]*6
    log.append()
    assert log.mean(0)==1650 and log.mean(1)==0 and log.mean(2)==4095
    assert log.header()==struct.pack('<IIIII',1,0,1,0,0)
    frame=log.frame(0)
    assert frame==bytes.fromhex('00 00 00 00 01 00 00 00 72 06 00'+' ff'*9)
    print('History:',frame.hex(' '))
    path=Path(log.path(0))
    row=path.read_bytes()
    path.write_bytes(row[:-1]+bytes([row[-1]^1]))
    try:
        log.frame(0)
    except OSError:
        print('Corrupt record rejected')
    else:
        raise AssertionError('record check')
print('PASS (host only, no device I/O)')
