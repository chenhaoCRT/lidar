# ZWO ASI 相机部署与使用文档

> 当前相机：**ZWO ASI1600MC**（USB `03c3:1600`，2026-12-16 起使用；替代之前的 ASI533MC Pro）
> 运行环境：香橙派 AI Pro（Ubuntu 22.04.5 LTS，aarch64），ZWO Linux SDK V1.42，Python 3.9
> （只依赖系统已有的 `numpy`、`cv2`，不需要再装第三方 Python 包）
> 相关文件：
> - `deploy/install-asi-sdk.sh`、`deploy/99-asi.rules`：系统级驱动与 udev 规则的一键部署脚本
> - `lidar_system/camera.py`：ctypes 绑定 + 高层接口 `AsiCamera` + 命令行工具
> - `lidar_system/_asi_types.py`：SDK 枚举、C 结构体、异常与配置数据类型
> - `tests/test_camera.py`：纯离线单元测试（内存桩，不碰真机）
> - `captures/`：实拍样张

所有 `python3 -m lidar_system.camera ...` 命令都要在仓库根目录下执行（包没有安装到系统里）：

```bash
cd ~/lidar
```

---

## 1. 当前相机 ZWO ASI1600MC

### 1.1 实机规格（`camera info` 实测）

| 项目 | 数值 |
|---|---|
| 型号 / USB 设备号 | ZWO ASI1600MC / `03c3:1600` |
| 序列号 | **不返回**（`ASIGetSerialNumber` 报错），只能按 `--camera` / `--name` 选择相机 |
| 分辨率 | **4656 × 3520**（1639 万像素，4:3） |
| 像元尺寸 | **3.80 μm** |
| ADC 位深 | **12-bit**；`RAW16` 数据已被拉伸到 16 位满量程（见 5.5） |
| Bayer 阵列 | **GRBG**（实测确认，见 5.4） |
| 接口 | USB 3.0 SuperSpeed 5000 Mbps，主机侧也是 USB3 |
| 支持 Binning | `1, 2, 3, 4`（Bin3 的最大画幅是 1552×1172：3520/3 除不尽，高度向下取偶） |
| 支持像素格式 | `RAW8`、`RGB24`、`Y8`、`RAW16` |
| 制冷 / 硬件触发 / 机械快门 | 均无（非 Pro 版）；有 ST4 导星口 |
| 传感器温度 | 只读控制项，SDK 返回 `温度(°C) × 10`，室温下约 31 °C |

### 1.2 控制项

| 控制项 | 范围 | 上电默认 | 说明 |
|---|---|---|---|
| `Gain` | `0 ~ 600` | `0` | 灵敏度随增益连续、平滑地指数增长，实测相对增益 0 约为 `1.0116^gain`：增益 100 ≈ ×3.2，139 ≈ ×5.0，200 ≈ ×10，300 ≈ ×32。在 75 和 139 处**没有**台阶（74/75/76 与 138/139/140 的信号两两相差不到 3%），这台相机上没有测到明显的 HCG 切换点 |
| `Exposure` | `32 μs ~ 2000 s` | `10000 μs`（10 ms） | |
| `WB_R` / `WB_B` | `1 ~ 99` | `52` / `95` | **直接乘在 RAW 数据上的硬件系数**，系数 = WB / 99，99 即不衰减（见 5.3） |
| `Offset` | `0 ~ 100` | `10` | SDK 预设：HighestDR 用 10，UnityGain 用 21，LowestRN（Gain=300）用 50 |
| `BandWidth` | `40 ~ 100` | 上电为 `100 AUTO` | USB 带宽上限。**本机必须 ≤ 90**，模块打开相机时默认写成 80（见 5.1） |
| `Flip` | `0 ~ 3` | `0` | `0` 无 / `1` 水平 / `2` 垂直 / `3` 双向 |
| `AutoExpMaxGain` / `AutoExpMaxExpMS` / `AutoExpTargetBrightness` | `0~600` / `1~60000` / `50~160` | `300` / `30000` / `100` | 仅对 SDK 自带的自动曝光有效；本模块用自己的软件自动曝光，不改这三项 |
| `HardwareBin` / `MonoBin` | `0 / 1` | `0` | 硬件 Bin2、彩色合并成黑白 |
| `HighSpeedMode` | `0 / 1` | `0` | ASI1600 特有；实测打开它救不了短曝光视频流（见 5.2） |
| `Temperature` | `-50.0 ~ 100.0 °C` | — | 只读 |

### 1.3 与 ASI533MC Pro 的差异

| 项目 | ASI1600MC（当前） | ASI533MC Pro（2026-12-14 验证） |
|---|---|---|
| USB 设备号 | `03c3:1600` | `03c3:533f` |
| 分辨率 / 像元 | 4656×3520 / 3.80 μm | 3008×3008 / 3.76 μm |
| 位深（RAW16 拉伸倍数） | 12-bit（×16） | 14-bit（×4） |
| Bayer 阵列 | GRBG | RGGB |
| 序列号 | 无 | `0b2a570434000900` |
| 制冷 | 无 | 有 TEC（需外部 12 V） |
| 上电默认增益 / 偏置 | 0 / 10 | 200 / 1 |
| SDK 预设 LowestRN | Gain=300, Offset=50 | Gain=460, Offset=70 |
| 满幅 RAW16 单帧 | 32.8 MB，约 0.42 s | 18.1 MB，约 0.44 s |
| 静拍一帧最快（最小曝光） | 170 ms（8×2 ROI）/ 200 ms（4656×512）/ 411 ms（满幅 RAW16） | 未测 |
| 满幅视频流 | 帧周期 ≥ 约 150 ms 才稳定 | 20 ms 曝光下 RAW16 9.99 FPS 无丢帧 |

模块不按型号写死任何参数：分辨率、Bayer 阵列、支持的格式与 Bin 都在运行时从相机读取。

---

## 2. 本机部署与重装

### 已安装的系统文件（2026-12-14 部署，对 ZWO 各型号通用）

| 路径 | 说明 |
|---|---|
| `/usr/local/lib/libASICamera2.so.1.42` | ZWO SDK V1.42 `armv8`（aarch64）动态库 |
| `/usr/local/lib/libASICamera2.so` | 软链接，已用 `ldconfig` 注册 |
| `/usr/local/include/ASICamera2.h` | C/C++ SDK 头文件 |
| `/etc/udev/rules.d/99-asi.rules` | 所有 ZWO 设备（`idVendor=03c3`）非 root 可读写（`MODE="0666"`）+ 接入时把 `usbfs_memory_mb` 设为 200 |

udev 规则按设备号匹配，换相机型号不需要重新部署。

### 一键部署 / 重装

源码包在仓库根目录 `ASI_Camera_SDK.zip`（114 MB，不要提交进 git）。重装系统或换机后：

```bash
cd ~/lidar && sudo ./deploy/install-asi-sdk.sh /home/HwHiAiUser/lidar/ASI_Camera_SDK.zip
```

脚本按 `uname -m` 选架构（`aarch64 -> armv8`、`x86_64 -> x64` 等），安装库与头文件、刷新 `ldconfig`、安装并触发 udev 规则，不用重新插拔相机。

### 部署状态自检

```bash
lsusb | grep 03c3                                   # 应看到相机，如 03c3:1600 ZWO ASI1600MC
cat /sys/module/usbcore/parameters/usbfs_memory_mb  # 应为 200（默认 16 装不下一帧 32.8 MB 的 RAW16）
ldconfig -p | grep libASICamera2                    # 应指向 /usr/local/lib
cd ~/lidar && python3 -m lidar_system.camera list   # 不用 sudo 就能列出相机
```

`list` 能看到相机但打开失败时，先看设备节点权限（`ls -l /dev/bus/usb/006/00N`，应是 `crw-rw-rw-`）。

---

## 3. 命令行用法

### 本机显示屏实时预览

在开发板上运行，SSH 登录时也可用 `DISPLAY=:0` 指定本机屏幕。

```bash
DISPLAY=:0 python3 -m lidar_system.camera realtime
```

默认满幅 RAW16、150 ms 曝光，显示时缩放并拉伸亮度，约 6.6 FPS。
按 A 切换亮度拉伸，按 + 或 - 调曝光，按 Q 或 Esc 退出并释放相机。
满幅短曝光可能导致视频超时。程序会尝试重启视频流，连续三次超时后退出。
预览不会保存图像。运行其他采集命令前请先退出预览。

需要更流畅的局部画面时，可预览中央 1280×512 区域。

```bash
DISPLAY=:0 python3 -m lidar_system.camera realtime --width 1280 --height 512 --exposure-ms 10
```

### 高速条带采集

```bash
python3 -m lidar_system.camera fast --frames 600
python3 -m lidar_system.camera fast --height 512 --start-y 1504 --frames 100 -o captures/last.npy
```

`fast` 默认 Bin1、满宽中央 256 行、RAW16、曝光 5 ms、取帧超时 2 秒。
请根据激光线实际位置选取 `--start-y` 和 `--height`，建议使用偶数起点保持 Bayer 排列。
命令只保存末帧。2026-12-17 在 ASI1600MC 上实测 600/600 帧、74.88 FPS、首帧 180 ms、
SDK 报告零丢帧。另一次 1 秒超时测试在第 76 帧后中断，不能保证持续无丢帧。

Python 连续处理可复用数组，避免逐帧读取增益、温度等控制项。

```python
import numpy as np
from lidar_system.camera import AsiCamera

with AsiCamera.open() as cam:
    roi = cam.set_roi(height=256, img_type="raw16")
    cam.set_exposure_us(5000)
    buf = np.empty((roi.height, roi.width), dtype=np.uint16)
    cam.start_video()
    for _ in range(600):
        cam.read_video_into(buf, timeout_ms=2000)
        # 在这里处理 buf。下一帧会覆盖它，需要保留时用 buf.copy()。
```

视频流可能包含排队的旧帧，不能仅凭取帧时刻判定云台位置。严格逐点同步仍使用静拍。


```bash
cd ~/lidar

python3 -m lidar_system.camera list                 # 列出相机
python3 -m lidar_system.camera info                 # 规格、序列号、带宽上限、白平衡、温度、全部控制项

# 自动曝光拍一张：16-bit RAW 存盘，另存一张做了软件白平衡的彩色预览
python3 -m lidar_system.camera snap --auto-exp -o captures/raw16.png --preview captures/preview.jpg --gray-world

# 手动曝光：5 ms、增益 100，输出到 captures/asi1600mc_raw16_<时间>.png
python3 -m lidar_system.camera snap --exposure-ms 5 --gain 100

# 只取激光线经过的条带（满宽 4656、高 512），约 0.21 s 一帧
python3 -m lidar_system.camera snap --width 4656 --height 512 --exposure-ms 5 -o captures/strip.png

# Bin2 + 去马赛克，存 16-bit 彩色 PNG
python3 -m lidar_system.camera snap --bin 2 --demosaic -o captures/color16.png

# 视频流测速（默认 raw8、110 ms，本机稳定）
python3 -m lidar_system.camera video
python3 -m lidar_system.camera video --format raw16 --exposure-ms 150 --frames 20
```

### 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `--exposure-ms MS` / `--exposure-us US` | `snap` 50 ms；`video` 110 ms | 曝光时间，`--exposure-us` 优先 |
| `--auto-exp` / `--auto-target` / `--auto-max-ms` | 关 / `0.25` / `2000` | 仅 `snap`：软件迭代自动曝光，让画面中位数逼近满量程的 `auto-target`，从 `--exposure-ms` 起步 |
| `--gain N` / `--offset N` | 不给则沿用相机当前值 | 命令行不再默认改写增益和偏置 |
| `--wb-r N` / `--wb-b N` | 同上 | 硬件白平衡，99 = 不衰减 |
| `--bandwidth PCT` | `80` | USB 带宽上限，打开相机时写入；不要给到 90 以上 |
| `--format` | `snap` `raw16`；`video` `raw8` | `raw16` / `raw8` / `rgb24` / `y8` |
| `--bin N` | `1` | 像素合并 |
| `--width` / `--height` / `--start-x` / `--start-y` | 满幅 | ROI（宽为 8 的倍数、高为 2 的倍数；不给起点时居中） |
| `--demosaic` | 关 | 主输出存去马赛克的彩色图（`raw16` → 16-bit 彩色 PNG） |
| `--stretch` | 关 | 预览图或 `--demosaic` 彩色输出做百分位对比度拉伸并转 8-bit；**不影响 RAW 主输出** |
| `--gray-world` | 关 | 彩色输出（预览、`--demosaic`）按灰度世界做软件白平衡；不影响 RAW |
| `-o PATH` | `captures/<型号>_<格式>_<时间>.png` | 支持 `.png` / `.tif` / `.jpg` / `.npy` |
| `--preview PATH` | 无 | 另存一张 8-bit 彩色预览图 |
| `--camera INDEX` / `--name SUBSTR` / `--serial HEX` | `--camera 0` | 选择相机；当前相机没有序列号，`--serial` 不可用 |
| `--lib PATH` | 自动查找 | 手动指定 `libASICamera2.so`（也可用环境变量 `ZWO_ASI_LIB`） |
| `snap --timeout SEC` | `max(5 s, 2×曝光 + 5 s)` | 单帧超时 |
| `video --frames N` / `--timeout-ms MS` / `-o PATH` | `10` / `2×曝光 + 500 ms` / 不保存 | 连续取 N 帧测速，可保存最后一帧 |

退出码：`0` 成功；`1` 没有相机；`2` 出错（`stderr` 带「错误 / 提示」）；`130` Ctrl+C。

---

## 4. Python 库用法与云台联动

### 基础用法

```python
from lidar_system import AsiCamera, AsiImgType, save_frame

with AsiCamera.open() as cam:                       # 默认把带宽上限写成 80；bandwidth=None 则沿用相机当前值
    print(cam.info.name, cam.info.bayer_pattern.label, cam.get_temperature_c())
    cam.set_roi(width=4656, height=512, img_type=AsiImgType.RAW16)
    cam.set_gain(100)
    cam.set_white_balance(99, 99)                   # 让 RAW 的红/蓝像素不被硬件压低

    frame = cam.capture_snap(exposure_us=5_000)    # -> CaptureFrame
    print(frame.data.shape, frame.data.dtype, frame.stats())   # (512, 4656) uint16
    save_frame(frame, "captures/strip.png")                      # 原始 Bayer RAW16
    save_frame(frame, "captures/strip.jpg", gray_world=True)    # 8-bit 彩色预览
```

`AsiCamera.open()` 的选相机参数：`index=`（默认 0）、`name=`（型号子串，如 `"1600"`）、`serial=`。
`capture_snap(exposure_us=None, gain=None)` 不给曝光时沿用相机当前曝光；返回的 `frame.data` 是原始数据
（`raw16` / `raw8` / `y8` 为 `uint16` / `uint8` 二维数组，`rgb24` 为 `(H, W, 3)`，字节序 B,G,R）。

### 挂到云台逐点停拍回调上（与 `lidar_system.motor` 配合）

下面的例子只是接口示意，**还没有整机联调验证过**（没接激光器，而且会转动真实云台）：

```python
from pathlib import Path
from jh_foc42v3_driver.jh_foc42v3 import JhFoc42V3
from lidar_system import AsiCamera, AsiImgType, LidarGimbal, ScanPoint, save_frame

out_dir = Path("captures/scan_001")

with JhFoc42V3.open() as motor_dev, AsiCamera.open(name="1600") as cam:
    cam.set_roi(width=4656, height=512, img_type=AsiImgType.RAW16)   # 只留激光线条带，约 0.2 s 一帧
    cam.set_white_balance(99, 99)
    cam.set_gain(100)

    def on_point(pt: ScanPoint):
        # 走到这里云台已闭环到位并消振，pt.actual_deg 是编码器实测角
        # TODO: 亮激光
        frame = cam.capture_snap(exposure_us=5_000)
        # TODO: 关激光
        save_frame(frame, out_dir / ("pt_%04d_%+08.3fdeg.png" % (pt.index, pt.actual_deg)))

    gimbal = LidarGimbal(motor_dev)
    gimbal.setup()                                                 # 进位置环，把当前角记为 0°
    gimbal.scan(span_deg=10, step_deg="0.1", on_point=on_point)   # 先小角度试跑
    gimbal.release()                                               # 释放电机
```

---

## 5. 真机特性与注意事项

### 5.1 USB 带宽上限必须 ≤ 90（模块已默认处理）

相机上电默认 `BandWidth=100`。在本机（香橙派 xHCI → Genesys USB3 Hub）上，带宽 100% 时：

- 满幅或满宽 ROI 的 **RAW16 静拍每次都失败**（`ASI_EXP_FAILED`，约 1.2 s 后返回），Bin2 RAW16 同样失败；
- 满幅 RAW8 静拍能成功，但视频流第 1 帧之后全部超时。

带宽降到 90 及以下即恢复正常：90 / 80 / 70 / 60 四档各连续 12 次满幅 RAW16 静拍全部成功
（单帧 390 / 411 / 442 / 477 ms，带宽越低越慢）。所以 `AsiCamera.open()` 默认把带宽写成 80
（`DEFAULT_BANDWIDTH_PCT`），命令行 `--bandwidth` 也默认 80。静拍报 `ASI_EXP_FAILED` 时先查这一项。

### 5.2 取帧速度：一帧要多久

除特别注明外，都在最小曝光 32 μs、增益 0、带宽上限 80 下实测。曝光不是瓶颈，下面的时间都是相机和 SDK 的开销。

**静拍（`capture_snap`，按需取一帧；扫描采图用这个）**

| ROI / 格式 | 数据量 | 单帧耗时 |
|---|---|---|
| 8×2 RAW16 | 32 B | 170 ms |
| 64×64 RAW16 | 0.01 MB | 175 ms |
| 256×256 RAW16 | 0.13 MB | 183 ms |
| 512×512 RAW16 / RAW8 | 0.52 / 0.26 MB | 197 / 189 ms |
| 1024×1024 RAW16 / RAW8 | 2.10 / 1.05 MB | 234 / 220 ms |
| 4656×64 RAW16 | 0.60 MB | 169 ms |
| 4656×256 RAW16 | 2.38 MB | 187 ms |
| **4656×512 RAW16**（满宽条带） | 4.77 MB | **200 ms** |
| 2328×512 Bin2 RAW16 | 2.38 MB | 279 ms |
| 4656×1376 RAW16 | 12.8 MB | 266 ms |
| Bin2 满幅 RAW16 | 8.2 MB | 582 ms |
| Bin3 满幅 RAW16（1552×1172，20 ms 曝光） | 3.6 MB | 509 ms |
| Bin4 满幅 RAW16 | 2.04 MB | 455 ms |
| 满幅 RAW8 | 16.4 MB | 348 ms |
| **满幅 RAW16** | 32.8 MB | **411 ms** |
| 满幅 RGB24 | 49.2 MB | 461 ms |

- 静拍有约 165 ms 的固定开销：ROI 缩到 8×2 也要 170 ms。每次静拍 SDK 都会复位一次 USB 设备（见 5.6），
  开销来自 SDK 的静拍流程本身，不是曝光或读出；之后随 ROI 高度增加，Bin 模式反而更慢。
- 连续静拍的节奏与单帧耗时相同（满幅 RAW16 406 ms/帧、4656×512 205 ms/帧），帧与帧之间没有额外等待。
- 曝光加长时耗时只略微增加：20 ms 曝光下满幅 RAW16 约 420 ms、4656×512 约 204~214 ms，比 32 μs 时多 10~15 ms。

**视频流（连续取帧）**

| ROI（RAW16，除非注明） | 首帧延迟 | 稳定帧率 | 连续取帧 |
|---|---|---|---|
| 8×2 | 164 ms | **169 FPS（5.9 ms 一帧）** | 845/845 帧，丢帧 0 |
| 64×64、4656×64 | — | 129 FPS（7.7 ms） | 30/30 |
| 256×256 | — | 74.8 FPS（13.4 ms） | 30/30 |
| 512×512 | 191 ms | 48.0 FPS（20.8 ms） | 480/480 帧，丢帧 0 |
| 512×512 RAW8 | — | 61.4 FPS（16.3 ms） | 30/30 |
| 1024×1024 RAW16 / RAW8 | — | 27.9 / 35.7 FPS | 30/30 |
| 4656×256 | 180 ms | 74.9 FPS（13.4 ms） | 750/750 帧（10.2 s），丢帧 0 |
| **4656×512** | 198 ms | **47.9 FPS（20.9 ms）** | 480/480 帧（10.2 s），最大间隔 23.7 ms，丢帧 0 |
| 2328×512 Bin2 | 271 ms | 约 22 FPS（45 ms） | 300/300 帧，SDK 丢帧计数 70 |
| 4656×1376、Bin2 / Bin4 满幅、满幅各格式 | — | 不稳（见下） | — |

- 视频流的第一帧同样要 165~200 ms，之后高度 ≤ 512 行的 ROI 可以按上表帧率背靠背连拍。
- 对扫描的意义：逐点停拍用静拍，满幅一帧 0.41 s、满宽条带 4656×512 一帧 0.2 s。以后如果嫌慢，
  可以改成视频流常开、到位后取下一帧（4656×512 每 21 ms 出一帧），但亮激光后要丢掉正在曝光的那一帧；
  模块里还没有做这种取帧方式。

**视频流的稳定条件**

满幅和高 ROI 在短曝光下会中断：第 1~2 帧之后每次取帧都超时，调低带宽（40%）和打开 `HighSpeedMode` 都无效，
把帧周期拉长才恢复。原因没有查明；高度 ≤ 512 行的 ROI 在早期测试中未复现该中断，但仍可能偶发超时。

| 配置（带宽 80） | 实测结果 |
|---|---|
| RAW8 满幅，曝光 20~80 ms | 1~3 / 10 帧，不稳 |
| RAW8 满幅，曝光 90 ms / 95 ms | 1 / 20、6 / 20，不稳 |
| RAW8 满幅，曝光 100 ms | 5/5、10/10、8/8，稳定 |
| **RAW8 满幅，曝光 110 ms** | **20 / 20，稳定，9.11 FPS**（`video` 的默认值） |
| RAW16 满幅，曝光 32 μs / 100 ms | 1 / 30、1/5（带宽 80）、2/10（带宽 40），不稳 |
| **RAW16 满幅，曝光 150 ms** | **12 / 12，稳定，约 6.7 FPS**；200 / 250 / 300 / 400 ms 均 12/12 |
| RAW16 满幅，曝光 500 / 1000 ms | 8/8、6/6，稳定 |
| RGB24 满幅，曝光 32 μs / 100 ms | 2/30 不稳 / 10/10 稳定 |
| RAW16 4656×1376，曝光 32 μs | 2 / 30 帧，不稳 |
| RAW16 Bin2（2328×1760） | 20 / 32 μs / 100 ms 不稳；150~500 ms 稳定（12/12、8/8） |
| RAW16 Bin4（1160×880） | 20 / 32 μs / 100 ms 不稳；500 ms 稳定（8/8） |
| RAW16 Bin3（1552×1172），曝光 20 ms | 12/12 稳定（约 325 ms 一帧） |
| RAW16 小 ROI（816×616），曝光 20 ms | 12/12 稳定，约 24 ms 一帧 |

**短曝光取满幅单帧请用静拍**（`snap` / `capture_snap`），静拍不受此限，20 ms 曝光满幅 RAW16 每次都成功。
`video` 子命令遇到中途超时会给出提示并以退出码 2 结束。

### 5.3 白平衡系数直接乘在 RAW 上

`WB_R` / `WB_B` 不是只影响彩色输出的显示参数，而是相机输出的 RAW 数据里已经乘上的硬件系数
（系数 = WB / 99）。实测（ROI 1160×880，8 ms，增益 0，各像素位置的均值）：

| WB_R / WB_B | (0,0) 绿 | (0,1) 红 | (1,0) 蓝 | (1,1) 绿 |
|---|---|---|---|---|
| 99 / 99 | 1128 | **2472** | **1655** | 1176 |
| 1 / 99 | 1132 | **19** | 1660 | 1181 |
| 99 / 1 | 1136 | 2491 | **13** | 1186 |
| 52 / 95（默认） | 1124 | **1296**（= 2472 × 52/99） | **1587**（= 1655 × 95/99） | 1173 |

也就是说出厂默认 52 / 95 下，RAW 里的红像素只有不衰减时的 53%、蓝像素 96%。做亮度或弱光测量
（例如提取红色激光线）想用满该通道的动态范围和信噪比时，把对应的 WB 设成 99：

```python
cam.set_white_balance(99, 99)     # 或命令行 --wb-r 99 --wb-b 99
```

反过来，相机默认白平衡下直接去马赛克的预览会偏色（室内实测偏青）。只想看个自然的预览时用
`--gray-world`（灰度世界软件白平衡，只作用于预览图 / `--demosaic` 彩色输出，不动 RAW）。

### 5.4 通道顺序

- **Bayer 阵列**：SDK 报的 `BayerPattern` 就是图像第一行开头两个像素的颜色
  （`RG`→RGGB、`BG`→BGGR、`GR`→GRBG、`GB`→GBRG）。ASI1600MC 报 `GR`，与 5.3 的实测一致：
  (0,1) 是红、(1,0) 是蓝。OpenCV 4.5+ 的四字母命名是字面意思，用合成马赛克验证过：
  真实的 GRBG 数据配 `cv2.COLOR_BayerGRBG2BGR`，输出内部像素是 B=50、G=100、R=200。
- **`ASI_IMG_RGB24` 的字节序是 B, G, R**。同样用 5.3 的方法确认：`WB_R=1` 时第 3 个通道归零、
  `WB_B=1` 时第 1 个通道归零。SDK 的 RGB24 可以直接交给 OpenCV，不用翻转。
  （ASI533MC Pro 在 12-14 只做了通道均值的对比，结论一致；上面的白平衡调制法是 12-16 在 ASI1600MC 上做的。）

### 5.5 RAW16 的满量程是 65535

两款相机的 `BitDepth` 分别是 12 和 14，但 SDK 输出的 `RAW16` 都已拉伸到 16 位满量程：
ASI1600MC 100 ms 曝光时饱和像素落在 65534 / 65535，低位 4 位都有取值；ASI533MC Pro 低位 2 位有取值。
所以按 `0 ~ 65535` 处理 RAW16 即可，`frame.full_scale` 固定返回 65535。

### 5.6 其它

1. **先枚举再打开**：必须先调用过 `ASIGetNumOfConnectedCameras()`，`ASIOpenCamera(0)` 才会成功，否则返回
   `ASI_ERROR_INVALID_ID`。`AsiCamera.open()` 已保证顺序；自己用 ctypes 直接调 SDK 时要注意。
2. **USB 权限不足会被报成错误码 5**：没装 udev 规则时 `ASIGetNumOfConnectedCameras()` 仍返回 1，
   但 `ASIGetCameraProperty` / `ASIOpenCamera` 返回 5（`ASI_ERROR_CAMERA_REMOVED`）。模块收到 5 时会去查
   `/dev/bus/usb` 的读写权限，抛出带部署命令的 `AsiPermissionError`。
3. **官方 `asi.rules` 是 `\r\n` 换行**：部署脚本安装的是仓库里的 `deploy/99-asi.rules`（LF），
   找不到时才退回用 SDK 自带的并去掉 `\r`。
4. **`SupportedVideoFormat` 的尾部哨兵**：C 结构体定长 8 个元素，`-1`（`ASI_IMG_END`）之后的 0 不代表
   `RAW8`。真机返回 `[RAW8, RGB24, Y8, RAW16, -1, 0, 0, 0]`，解析必须在 `-1` 处停。
5. **静拍时内核日志会出现 USB reset**：每次 `ASIStartExposure` 后约 76 ms，`dmesg` 记一条
   `usb 6-1.3: reset SuperSpeed Gen 1 USB device number N using xhci-hcd`。实测 5 次静拍对应 5 次 reset，
   全部成功，属正常现象，不是掉线。真正的掉线是 `USB disconnect`，此时 `list` 会看不到相机。
6. **`Temperature` 首次读数**（ASI533MC Pro）：`ASIInitCamera()` 刚完成时可能读到 `0.0 °C`，
   采集一帧后就是真实温度（当时约 26 °C）。ASI1600MC 一打开就读到正常值。
7. **制冷**（仅 ASI533MC Pro）：TEC 需要外部 12 V 供电，只接 USB 也能正常拍照。模块不会主动打开制冷，
   只有显式调用 `set_cooler(True, target_temp_c=...)` 才会控制。
8. **ROI 与视频流互斥**：SDK 要求改 ROI 前先停视频流。`set_roi()` / `capture_snap()` 在视频流运行时
   会直接报 `AsiConfigError`，`close()` 会先停视频流再关相机。
9. **自动曝光是软件实现的**：`auto_expose()` 靠连续静拍迭代，每帧都要付一帧的代价（满幅 RAW16 约 0.45 s），
   一般 2~4 帧收敛。适合拍前定曝光，不适合放进扫描回调。

---

## 6. 单元测试

```bash
cd ~/lidar && python3 -m unittest discover -s tests -v
```

`tests/test_camera.py`（39 项）用纯内存的 `FakeAsiLib` 和 `FakeClock`，全程离线、不碰真实 USB 相机，
和 `tests/test_motor.py`（31 项，同样不碰 `/dev/ttyLIDARMOTOR`）一起约 14 秒跑完。覆盖：

枚举与哨兵解析、USB 权限诊断、按索引/型号/序列号选相机与无序列号机型、打开时写默认带宽
（含「带宽 100% 时满幅 RAW16 静拍失败、默认 80% 成功」的真机行为复现）、控制项边界、ROI 对齐与越界、
Bin3 高度取偶、四种格式采图与存盘、超时 / 失败 / Ctrl+C 中止曝光、自动曝光收敛、
视频流超时提示与退出码、四种 Bayer 阵列的合成马赛克去马赛克、RGB24 = BGR、灰度世界白平衡、
RAW 主输出不被 `--stretch` / `--gray-world` 改写、命令行默认值（`video` 的默认值不泄漏到 `snap`）、稳定帧率估算。

---

## 7. 真机验证记录

### 7.1 ZWO ASI1600MC（2026-12-16，香橙派 AI Pro，USB 3.0 5000 Mbps，SDK V1.42，带宽上限 80）

| 测试项 | 参数 | 结果 |
|---|---|---|
| 识别 | `list` / `info` | `ZWO ASI1600MC`，4656×3520，12-bit，GRBG，无序列号，温度约 31 °C |
| 静拍可靠性 | 满幅 RAW16，20 ms，增益 0，带宽 90 / 80 / 70 / 60 各 12 次 | 各 12/12 成功，平均 390 / 411 / 442 / 477 ms |
| 静拍失败复现 | 同上，带宽 100 | 每次 `ASI_EXP_FAILED`（约 1.2 s 后返回）；命令行给出带宽提示，退出码 2 |
| 静拍耗时（20 ms 曝光） | RAW16 满幅 / RAW8 满幅 / RGB24 满幅 | 420 / 348 / 459 ms |
| | RAW16 4656×2752 / 4656×1376 / 4656×512 | 354 / 260 / 204 ms |
| | RAW16 Bin2 / Bin3 / Bin4 | 602 / 509 / 453 ms |
| 静拍一帧最快 | 最小曝光 32 μs，各 ROI / 格式，见 5.2 | 满幅 RAW16 411 ms、满幅 RAW8 348 ms、4656×512 200 ms、8×2 170 ms；连续静拍节奏相同 |
| 自动曝光静拍 | `snap --auto-exp`，满幅 RAW16，增益 0 | 现场较亮时收敛到 83.76 ms（mean 24.1%，无饱和，耗时 416 ms）；很暗时收敛到 688.16 ms（mean 26.6%，无饱和，耗时 993 ms） |
| 视频流 | `video`（默认 RAW8 满幅 110 ms，12 帧） | 12/12，首帧延迟 384 ms，稳定 9.11 FPS，丢帧 0 |
| | `video --format raw16 --exposure-ms 150`（12 帧） | 12/12，首帧延迟 484 ms，稳定 6.68 FPS，丢帧 0 |
| | `video --format raw16 --exposure-ms 50`（4 帧） | 1/4 后超时，给出提示，退出码 2（符合预期） |
| 视频流一帧最快 | 最小曝光 32 μs，见 5.2 | 8×2 169 FPS（845 帧丢帧 0）、4656×256 74.9 FPS（750 帧丢帧 0）、4656×512 47.9 FPS（480 帧丢帧 0）；首帧延迟 164~198 ms；满幅与高 ROI 不稳 |
| 白平衡作用于 RAW | 见 5.3 | 红 / 蓝像素分别跟随 WB_R / WB_B，系数 = WB / 99 |
| 增益—灵敏度 | 见 1.2 | 连续指数增长，75 / 139 处无台阶 |

另：开机第 411 秒内核记录过一次 `usb 6-1.3: USB disconnect`（当时还没开始任何采集，之后重新插拔），
采集过程中没有再出现掉线。运行中如果 `list` 突然找不到相机，先看 `dmesg | tail`。

样张：`captures/asi1600mc_raw16.png`（4656×3520 16-bit RAW）、`captures/asi1600mc_preview.jpg`。
样张拍摄时镜头前几厘米处有遮挡物，画面是虚焦的亮带和失焦的灰尘斑，不能代表成像质量；
镜头对准场景并调好焦后再拍。

### 7.2 ZWO ASI533MC Pro（2026-12-14，同一台机器，带宽上限 80）

| 测试项 | 参数 | 结果 |
|---|---|---|
| 识别 | `list` / `info` | `ZWO ASI533MC Pro`（`03c3:533f`，SN `0b2a570434000900`），3008×3008，14-bit，RGGB，带制冷 |
| 单帧静拍（手动） | 满幅 RAW16 / RGB24，20 ms，增益 100 | 成功，442.5 / 465.4 ms，温度 26.0 °C |
| 单帧自动曝光 | `snap --auto-exp`，RAW16 | 收敛到 261.16 ms，mean 29.3%，饱和 4.00%，耗时 625.4 ms |
| 视频流 | 满幅 RAW16 / RAW8，20 ms，增益 100，10 帧 | 9.99 / 11.84 FPS，丢帧 0 |

样张：`captures/asi533_raw16.png`、`captures/asi533_preview.jpg`。
当时命令行默认写增益 100，是照搬网上「ASI533 的 HCG 切换点在增益 100」的说法，本机没有验证过。
