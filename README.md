# PerfuBand Firmware v0.2

Original application firmware for the PerfuBand R4 eight-channel ESP32-S3 bench prototype. Tap both keys together and release to rotate 90° clockwise. Hold both for 3 seconds to clear the active range and live graph without rotating or losing minute records. Release the pads first. After two blue flashes, press the last pad. This is a MicroPython application, not a complete flash image. Pressure values and thresholds are demonstration estimates. Do not use them for clinical decisions.

本仓库提供 PerfuBand R4 八通道读出器的 v0.2 应用固件。板上需已有兼容的 MicroPython 1.25 运行环境。本仓库不包含整片闪存镜像、设备标识、个人测量数据或热点密码。估算压力和演示阈值不能作为诊疗依据。

Tap SW1 to cycle through active pads with readings. Zero is valid. N/A is skipped in both display modes and cannot be selected on the local page. With no valid pad, the reader shows the connection guide.

单击 SW1 只在有读数的有效通道中循环。松开后读数为零的通道仍可选。条形图、折线图和本地管理页都会跳过 N/A。没有可用通道时显示连接指引。

## Files / 文件

| File | Role |
| --- | --- |
| [test0.2.py](test0.2.py) | Editable application source, including the local web page / 完整应用源码，含本地管理网页 |
| [perfuband.mpy](perfuband.mpy) | Precompiled module / 上传至开发板根目录 |
| [main.py](main.py) | Boot entry point / 上传至开发板根目录 |
| [SHA256SUMS](SHA256SUMS) | Reference hashes for the three original files |
| [verify.py](verify.py) | Host-only tests on synthetic samples / 电脑端离线验证，不上传 |

## Wiring / 接线

Disconnect power before wiring. Orient the display towards you, USB-C up and J1 on the right. Pin 1 is nearest USB-C. Verify the actual pin marking before power-up.

- J1.01 supplies 3.3 V to all eight FSR402 Short sensors. J1.02 is ground on the reader and unconnected on the strip.
- J1.03 through J1.10 return pads 01 through 08 to GPIO 1, 2, 4, 5, 6, 7, 9, 8 in that order. Each return has its own 6.8 kΩ pull-down on the reader.
- 128 × 64 OLED at 100 kHz. The reference unit responds at 0x3C with SCL 11 and SDA 10. The firmware probes SCL 10 and SDA 11 first, then swaps them. It checks 0x3C and 0x3D.
- SW1 uses GPIO13 and SW2 uses GPIO12. Both are active high with internal pull-downs. A single NeoPixel uses GPIO48.

断电接线。屏幕朝前、USB-C 朝上、十针插座在右。J1.01 靠近 USB-C。按实际针号确认方向。八路输入各自使用一个 6.8 kΩ 下拉电阻。注意最后两路的顺序为 GPIO9、GPIO8。

## Install / 安装

Use a compatible ESP32-S3 MicroPython 1.25 build with BLE, WLAN, ADC, framebuf and neopixel. Back up existing startup files and export readings first. These commands replace the two application files. Do not erase the filesystem or remove `/pb-min`. A stale `perfuband.py` in the same folder takes precedence over `perfuband.mpy`.

先备份旧的启动文件并导出记录。执行 `mpremote connect list` 确认端口。在仓库目录打开 PowerShell，替换示例端口。只上传两个运行文件，保留 `/pb-min`。每步成功后再执行下一步。

```powershell
py -m pip install mpremote
mpremote connect list
$port = 'COM16'
mpremote connect $port fs cp perfuband.mpy :/perfuband.mpy
mpremote connect $port resume fs cp main.py :/main.py
mpremote connect $port resume reset
```

Press the last connected pad for about half a second. On a full strip, press 08 and check for 8/8. Press each pad separately to check its response. The active range is inferred, so a broken intermediate wire may still read zero.

双键短按松开后顺时针旋转 90°。先松开测点，双键同按 3 秒可清除识别范围和实时曲线。蓝灯闪两次后，按压最远测点。屏幕方向、当前设置和分钟记录保留。

完整传感条按住 08 约半秒，确认 8/8，再逐路检查。蓝牙连接请使用 [PerfuBand 实时监测](https://cyx728.github.io/PerfuBand/monitor.html)。长按 SW2 查看热点，单击 SW2 切换蓝牙信息页，单击 SW1 退出。请在受控环境测试，当前 BLE 服务不要求配对，附近客户端可以读取数据和提交时间锚点。

## Rebuild and verify / 复编与检查

Run from the repository root with Python 3.10+ and uv. The tests use the unmodified source and synthetic inputs. They do not replace electrical or RF testing. Run the original checks before editing. Rebuild to a separate folder to preserve the original binary.

```powershell
py verify.py
New-Item -ItemType Directory -Force build
uvx --from 'mpy-cross==1.25.0.post2' mpy-cross -march=xtensawin -s test0.2.py -o build/perfuband.mpy test0.2.py
Get-FileHash perfuband.mpy,build/perfuband.mpy
```

The original file and the unchanged rebuild should have the same SHA-256 digest. After edits, expect a new digest. For compatibility details see [MicroPython .mpy files](https://docs.micropython.org/en/v1.25.0/reference/mpyfiles.html).