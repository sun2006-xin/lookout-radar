<div align="center">

<img src="assets/logo.png" width="112" alt="瞭望 Lookout">

# 瞭望 · Lookout v2.0

**双工作台架构通用雷达上位机 · 嵌入式硬件真端口解析 · 物理级仿真与算法评测平台**

[![Release](https://img.shields.io/github/v/release/sun2006-xin/lookout-radar?color=2563eb&label=Release)](https://github.com/sun2006-xin/lookout-radar/releases/latest)
[![License](https://img.shields.io/badge/License-MIT-16a34a.svg)](LICENSE)
[![CI](https://github.com/sun2006-xin/lookout-radar/actions/workflows/ci.yml/badge.svg)](https://github.com/sun2006-xin/lookout-radar/actions/workflows/ci.yml)

支持 **31 个注册驱动 / 21 套实测硬件协议 · 24G/77G 毫米波 · 2D/3D 激光雷达 · 超声波 · NMEA/Navico 航海雷达 · ASTERIX/ADS-B · TI DCA1000 原始 ADC · 零代码协议适配**。<br>
软件采用严格的 **「上位机归上位机，仿真归仿真」双工作台架构**：Page 1 专注真实嵌入式雷达串口/网口/BLE 高可靠接入、字节流窥视、`.bin` 抓包与标定；Page 2 自带独立数字孪生雷达显控与真实物理传播实验室（`R⁻⁴`、Swerling 0~4、射线遮挡、二跳多径、降雨衰减、电子战对抗与外部 Socket HIL 发包），互不干扰、不自动自跑。

| Page 1 纯净硬件上位机（浅色） | Page 2 仿真与电子战演练（深色） | Page 2 阶段 B4 相干 ADC→FFT 实验室 |
| :---: | :---: | :---: |
| ![Page 1 纯净硬件上位机](docs/screenshot-v2-host.png) | ![Page 2 电子战与物理仿真](docs/screenshot-v2-sim.png) | ![Page 2 相干 ADC->FFT 实验室](docs/screenshot-v2-dsp.png) |

<br>

![PPI 扫描与航迹跟踪演示](assets/demo-v1.1.gif)

</div>

---

## 为什么选择「瞭望 Lookout」

市面上大多数雷达上位机是**跟硬件型号强绑定**的：换一款模块就要重装另一套上位机，协议字节改一位软件就无法解析。**瞭望**采用「设备驱动 ↔ 信号流水线 ↔ 显控界面」三层解耦架构：

1. **协议封装在驱动与编解码层**：串口、TCP、UDP、BLE 与 `.rad` 文件回放统一收敛在 `transport.py` + `codec.py`，所有硬件与仿真驱动只需输出统一数据契约（`Capabilities` + `RadarFrame` + `Target`）。
2. **界面按设备能力自动裁剪**：界面不认识具体型号，只看设备能力声明——没有多普勒不显示 RD 图，没有俯仰角不占 RHI 高度空间，支持单点、扇区、全向、脉冲多普勒与多站融合形态自由切换。
3. **双工作台完全独立隔离**：
   - **Page 1 `📡 嵌入式雷达上位机`**：启动默认停留「实测模块」待机与空态接线引导，屏蔽内嵌模拟演示项与场景菜单；聚焦 `LinkConsoleWidget` 实时链路遥测（FPS / Rx / Good-Bad / Resyncs）、5s 断流看门狗、HEX/ASCII 原始字节流监视、在线 `.bin` 抓包、航迹 CSV 导出、TX 下行指令与 `SweepCalib` / 载体位姿标定。
   - **Page 2 `🧪 仿真与拓展工作台`**：内置专属仿真雷达显控（独立 `PPI` + `A显/航迹/B显/RD/3D RHI`）与右侧三页签工作室（**场景与电子战** / **物理与事件注入** / **外部协议联调 / 拓展**），打开后默认待机不自跑，点击 **「▶ 开始仿真」** 或一键场景卡片即可直接在 Page 2 原地演练，支持在画布上 `Shift+左键` 直接投放运动目标。
4. **工程级防误触操作**：全局鼠标滚轮防跳变保护，普通上下滑动只平滑滚动工作台面板，不会误改SpinBox数值或下拉驱动/场景选择（按住 `Ctrl + 滚轮` 才允许滚轮微调数值）。

> 设计边界与产品取舍详见 [docs/ADR/0002-product-positioning.md](docs/ADR/0002-product-positioning.md)。

---

## 适用人群与典型用途

| 使用场景 | Lookout 能为你解决什么 |
|---|---|
| **硬件创客 / 嵌入式联调** | 接入 LD2450 / LD2410 / LD19 / 超声波舵机或自制 MCU 板卡，自带 Hex/ASCII 报文窥视、`&record=` 原始字节录制与断流自动重连，快速验证硬件是否出数、坐标方向是否正确。 |
| **私有协议快速接入** | 无需改动 Python 源码，通过 **零代码通用协议适配向导** 可直接加载 `$RATTM` / 77G CSV / 串口定长二进制报文，支持样本实时试解析。 |
| **雷达信号与跟踪算法实验** | 内置合成雷达与相控阵/脉冲多普勒仿真器，实时对比 **CA / GO / OS-CFAR**、静态杂波背景图（Clutter Map）、**M/N 起批确认**、**GNN 匈牙利匹配** 与 **3D Kalman / IMM 机动滤波**。 |
| **高校课程与电子战教学** | 无需射频发射硬件，纯数学建模演示噪波压制、DRFM 假目标、RGPO/VGPO 距离速度拖引、箔条云与 ISRJ 干扰，直观观察 **JSR 干信比、理论烧穿距离圈、ESM 方位弧** 与 **ECCM 频率捷变** 抗干扰效果。 |
| **工程交付与二次开发** | 支持多站 6×60° 拼接与交叉抗欺骗、在线/离线 `.mbtiles` 海图 + AIS + NMEA 本船定位、UDP JSON 广播、WebSocket 大屏与 **ROS 2 / Foxglove `.mcap`** 导出；并可用 Python 插件扩展驱动与告警规则。 |

---

## 核心处理流水线与架构

```mermaid
flowchart LR
    T["传输层 transport.py<br/>Serial / TCP / UDP / BLE / File"] --> D["驱动与切帧 drivers/ + codec.py<br/>LD2450 / LD19 / NMEA / 自定义协议 / 模拟器"]
    D --> M["统一数据契约<br/>RadarFrame + Capabilities + Target"]
    M --> C["杂波抑制 & 掩膜<br/>Clutter Map + Land Mask"]
    C --> CFAR["自适应检测 pipeline.py<br/>CA / GO / OS-CFAR"]
    CFAR --> TRK["多目标跟踪 tracker.py<br/>M/N 起批 + GNN 匈牙利 + 3D Kalman/IMM"]
    TRK --> UI["多维显控台 ui/<br/>PPI · A显 · 瀑布图 · RD · 3D RHI · 航迹表"]
    TRK --> OUT["告警与工程闭环<br/>CPA · 多边形防区 · SQLite · 任务包对比 · UDP/MCAP"]
```

- **硬分层约束（CI / AST 强制校验）**：`radarscope/core/` 禁止导入任何 `PyQt5`，确保核心算法可 100% 脱离界面测试；`radarscope/ui/` 禁止直接出现 `struct.unpack` 或 `serial`，防止协议解析污染界面层。

---

## 独立仿真实验室、场景预设与电子战演练

切换到顶部 **「🧪 仿真与拓展工作台」** 后，所有数字孪生雷达体制与战术场景均在 Page 2 专属雷达上独立加载与运行（**不会跳回 Page 1 干扰硬件显控**）；启动及切入时保持静态待机，点击 **「▶ 开始仿真」** 或任一 **「一键典型仿真场景」** 卡片后开始推演：

| 场景模式 | 自动协同配置 | 核心验证能力 |
|---|---|---|
| **动态巡逻 (`patrol`)** | 标准扇区 / 360° 扫描 · 3D Kalman | 日常算法基线验证、Canvas `Shift+点击` 动态目标注入 |
| **海面避碰 (`marine`)** | 2000m 量程 · Furuno/旋转扫描 · GO-CFAR · 海杂波背景 | 航道交叉 / 追越 / 对遇会遇，CPA/TCPA 碰撞预警 |
| **车载 77G 交通 (`automotive`)** | 60m 量程 · TI AWR1843 / 凝视前向 · OS-CFAR · RD 多普勒 | 多车道前车减速、邻道切入、高速相对径向速度跟踪 |
| **低空无人机 3D (`drone`)** | 120m 量程 · `rhi_3d` 俯仰剖面 · IMM 3D 机动滤波 · `3/5` 起批 | 悬停/机动突防目标跟踪、距离-高度剖面监控 |
| **电子战对抗 (`ew`)** | 右侧电子战控制台 · 6 种干扰样式 + Burn-through / ECCM | 噪波压制 / DRFM / RGPO / VGPO / 箔条云 / ISRJ + 火控引导 |
| **多站协同融合 (`multi`)** | 6×60° 多站交叉定位 + 异步外推 + 欺骗检测 | 多视角拼图、单站虚警/欺骗剔除与交叉融合 |

### 物理传播引擎与外部在环（HIL）发包台

- **真实物理建模（`core/sim_physics.py`）**：支持 `晴空理想` / `城市阴影+多径` / `暴雨强衰高噪` 一键预设，精细控制 **R⁻⁴ 传播衰减、Swerling 0~4 起伏、射线墙体遮挡阴影、二跳镜面多径鬼影、降雨强度 (`mm/h`) 与热噪虚警**，无需硬件即可评估恶劣气象与多径下的 CFAR / 跟踪性能。
- **外部协议 HIL 发包台（`tools/hardware_sim.py`）**：在 Page 2「外部协议联调 / 拓展」页可启动真实 TCP/UDP 字节流发包服务端（TI mmWave TLV / HLK-LD2450 / LD19 / MCU 舵机 `AA55` / 移动载体 / Navico BR24 / ASTERIX CAT048 / ADS-B Beast / 双站 DRFM 欺骗流），并在线注入动态目标、静态杂波墙、CRC 错包与 2.5s 断流，真实考核 Page 1 解析、重同步与看门狗链路。

---

## 主要功能一览

- **多视图与视觉系统**
  - PPI 环视（余晖拖尾、历史尾迹、多普勒趋近着色、真运动/相对运动、北向/艏向切换、2σ 轨迹误差置信椭圆）
  - A 显距离剖面、航迹距离-时间瀑布图、脉冲多普勒距离-多普勒（RD）图、**3D 俯仰 RHI 距离-高度剖面图**
  - **7 套现代 UI 主题**（浅色 / 北欧灰 / 深色 / 石墨 / 海军夜视 / 战术暗夜 / 琥珀作战）× **8 套雷达色板**，支持 `Ctrl + / - / 0` 全局字体缩放
- **画布直接交互操作**
  - **Shift + 左键**：直接在 PPI 画布点选位置注入可运动仿真目标
  - **开启「画警戒区」**：直接在画布绘制圆形/多边形防区，支持拖拽圆心/半径、拖拽多边形顶点微调、右键单个编辑或删除
  - **多站布阵交互**：支持鼠标在画布直接拖动旋转扇区朝向标定偏角，配合 6×60° 拼接与交叉抗欺骗（疑似欺骗目标标黄）
  - **双向锁定**：PPI 点击目标或航迹表选中行实现双向锁定与 CPA/TCPA 实时追踪
- **海图、定位与外部生态**
  - 在线栅格图源（OSM / CARTO，200MB 磁盘缓存配额 + IP 城市定位）与 **离线 `.mbtiles` 瓦片包**
  - NMEA-0183 AIS 船位解析 + `$GPGGA / $GNRMC / $HEHDT / $RARSD` 本船定位航向接入
  - **一键任务包录制与离线对比**：同步封存 `manifest.json`、`frames.rad` 与参数快照，支持回放时对同一段真实回波切换不同 CFAR/杂波/滤波参数重算对比
  - **数据输出**：SQLite 会话/航迹/事件归档、时间轴倍速回放、统计报表（HTML/CSV）、屏幕 PNG 录像、UDP JSON 转发、WebSocket 浏览器看图与 **ROS 2 / Foxglove `.mcap`** 导出

---

## 快速开始

### 方式一：直接运行免安装版（Windows 推荐，无需安装 Python）

- **GitHub Release（推荐）**：前往 [Releases 最新版](https://github.com/sun2006-xin/lookout-radar/releases/latest) 下载 `Lookout-v2.0.0-win64.zip`，解压后双击 **`Lookout.exe`** 即可启动。
- **本地重新打包**：执行 `pyinstaller --noconfirm installer/Lookout.spec` 后，直接运行生成目录中的 **`dist/Lookout/Lookout.exe`**。

软件默认进入 **Page 1「📡 嵌入式雷达上位机」**（`实测模块` 待机状态）：接入串口/TCP/UDP/BLE 雷达并点击 **「连接」** 即可实时解析显示；若无硬件或需开展电子战/物理衰减仿真，切换至顶部 **「🧪 仿真与拓展工作台」** 后点击 **「▶ 开始仿真」** 或右侧一键场景即可体验。

### 方式二：从源码运行与自检

```bat
:: 1. 安装依赖（建议使用虚拟环境）
.venv\Scripts\python.exe -m pip install -r requirements.txt

:: 2. 启动图形界面
.venv\Scripts\python.exe main.py

:: 3. 无窗口自检 / 全量本地验证（编译 + 75 组单元测试 + 自检 + 9 份夹具回归）
.venv\Scripts\python.exe main.py --selftest
.venv\Scripts\python.exe tools\check.py
```

### 方式三：自行打包 Windows 可执行程序

```bat
.venv\Scripts\pyinstaller.exe --noconfirm --clean installer\Lookout.spec
dist\Lookout\Lookout.exe --selftest
```

---

## 硬件接入与协议适配

点击工具栏 **「连接设置」** 即可通过图形向导配置四种链路（支持 `测试连接` 实时窥视 Hex/ASCII 字节流并统计收包字节数）：

| 传输方式 | 端点格式示例 | 说明 |
|---|---|---|
| **串口 / USB** | `serial://COM5?baud=256000` | 自动识别 CH340 / CP210x / FTDI / Pico / STM32 虚拟串口，并按当前所选驱动自动匹配默认波特率 |
| **TCP 客户端** | `tcp://192.168.4.1:8080` | 连接 Wi-Fi / 以太网透传雷达或本地仿真服务端 |
| **UDP 监听** | `udp://0.0.0.0:9000` | 监听雷达主动推送的数据报文 |
| **蓝牙 BLE** | `ble://AA:BB:CC:DD:EE:FF` | 扫描并连接 BLE GATT 设备（需 `bleak`）；经典蓝牙配对后走串口 |
| **帧归档回放** | `file:///path/to/capture.rad` | 重放软件录制的 `.rad` 原始帧归档 |

> 在任意端点末尾追加 `&record=capture.bin`，即可边显示边落盘原始硬件字节流（每 4KB / 1 秒自动 `flush`），方便离线分析私有协议。

### 已内置驱动与协议范围

| 设备 / 协议 | 形态 | 说明 |
|---|---|---|
| 内置合成模拟器 & 模拟电子站 | 扇区 / 全向 / 3D RHI | 旋转/凝视/3D 俯仰三模，支持增益 / STC / FTC 下行控制演示 |
| 相控阵 / 脉冲多普勒仿真 (`sim_aesa`) | RD + PPI | 9 目标 + 距离多普勒热图 + IFF + 威胁分级 |
| TI **IWR6843 / AWR1843 / DCA1000** (`ti_mmwave` / `raw_adc`) | RD + 3D / 相干 FFT | 标准 40B UART TLV（1/2/7/1010..1020）+ **DCA1000 10B UDP 原始 ADC / `RSAD` I/Q 相干 FFT 链路（B4）** |
| 海凌科 **LD2450 / LD2410** | 毫米波 | 24G 存在感应（9 距离门）与三目标跟踪，支持连帧突发缓冲与径向速度矢量投影 |
| 乐动 **LD19 / LD06 / D500** | 激光雷达 | 360° 旋转扫描（默认 230400 bps），CRC 校验 + 碎片重同步 |
| **HC-SR04 + 舵机** & MCU `AA 55` 协议 | 超声波 / 极坐标 | 180° 机械扫描文本协议（`firmware/hc_sr04_servo.ino`）与 `mcu_servo` / `mcu_car` 舵机回差/载体稳态 |
| 航海 **Navico BR24/4G Spoke** (`marine_spoke`) & ARPA (`nmea_ttm`) | 全向 | 8B FrameHeader + 24B SpokeHeader + 4-bit nibble 扫描线与 `0xC1` 下行控制；标准 NMEA-0183 `$RATTM` |
| 空管与无人机监视（`asterix` / `adsb` / `odid`） | 全向 / 3D | ASTERIX CAT 048（含高位 FRN）/ CAT 240、ADS-B SBS-1 / `dump1090` / Mode-S Beast 30005（CRC24 + CPR）、Open Drone ID |
| 77G / 自定义串口或网口设备 | 扇区 / 全向 | 通过 **「工具 → 通用协议雷达适配向导」** 零代码配置 11 套预设或 CSV / 二进制帧 |
| 多站融合 (`multi` / `multi_demo`) | 6×60° 融合 | 多站标定拼接、异步恒速时间外推、最小二乘交会与交叉抗欺骗 |

### 真机联调稳定性机制（v2.0.0）

- **5 秒静默断流看门狗**：实测设备连上后若超过 5 秒无有效目标/扫频帧，自动触发指数退避重连，防止雷达模块掉电或假死后界面僵死。
- **驱动默认波特率自适应**：切换 `LD19 (230400)`、`Ultrasonic (115200)`、`LD2450 (256000)` 等驱动时，自动更新默认串口波特率参数。
- **BLE 读写连接复用与断连感知**：并发下发控制指令时复用同一条活跃 `BleakClient` 事件循环，不与通知订阅抢占连接。

---

## 数据转发、Web 与插件开发

### 1. UDP 实时数据转发

点击工具栏 **「转发」**，填写目标地址（如 `127.0.0.1:9100`），每帧推送一条 JSON 报文：

```json
{
  "type": "radarscope.frame",
  "v": 1,
  "ts": 1700000000.123,
  "seq": 42,
  "range_max": 8.0,
  "targets": [
    {"tid": 1, "x": 1.2, "y": 3.4, "vx": 0.1, "vy": 0.2, "snr": 0.8, "cls": "", "views": 2, "threat": 0}
  ]
}
```

配合仓库工具 [tools/ws_bridge.py](tools/ws_bridge.py) 与 [tools/web_viewer.html](tools/web_viewer.html)，还可将雷达目标流零依赖桥接到浏览器端实时显示。

### 2. Python 插件扩展

将 `.py` 文件放入 `plugins/` 目录并在界面内勾选信任即可扩展自定义告警规则或雷达驱动（内置示例见 [plugins/parking_rules.py](plugins/parking_rules.py) 与 [plugins/example_sweep_ranger.py](plugins/example_sweep_ranger.py)）：

```python
def setup(api):
    api.add_rule(ZoneRule("no_go", cx=0, cy=3, r=1.5))
    api.add_driver(MyRadarDriver)
```

---

## 快捷键与常用画布操作

| 操作 / 快捷键 | 功能 |
|---|---|
| `Space` | 暂停 / 继续实时画面 |
| `L` / `Esc` | 开启点选锁轨 / 解除当前锁定目标 |
| `+` / `-` | 增大 / 减小当前显示量程 |
| `Ctrl` + `+` / `-` / `0` | 全局界面字号缩放 / 复位 |
| `Shift` + 左键点击 PPI | 在指针位置直接投放一个可运动仿真目标 |
| 左键点击 PPI 空白处 | 显示该点极坐标距离与方位读数 |
| 右键点击 PPI / 警戒区 | 放置或清除 EBL/VRM 电子方位距标；右键警戒区可编辑、拖拽顶点或删除 |

---

## 架构文档、测试与路线图

### 项目文档

| 文档 | 内容说明 |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | 系统分层、线程模型、五条数据契约与新驱动扩展规范 |
| [docs/STRUCTURE.md](docs/STRUCTURE.md) | 源码目录树与逐文件核心职责索引 |
| [docs/ROADMAP.md](docs/ROADMAP.md) | 已完成能力清单与后续硬件/算法迭代规划（阶段 A~F） |
| [docs/ADR](docs/ADR) | 核心架构决策记录（技术选型依据与产品定位取舍） |

### 自动化测试与 CI

项目内置 **76 组不打桩（Zero-Mock）核心测试**，直接运行真实信号检测、相干 B4 DSP FFT/Capon、跟踪、SQLite 持久化、离线任务对比、双 TCP 异步抗欺骗 SIL、全局滚轮防误触、全仓 AST 分层门禁与 **10 份**录制夹具回归：

```bat
.venv\Scripts\python.exe tests\test_core.py   :: 76 组单元测试
.venv\Scripts\python.exe tools\check.py       :: 编译 + 76 组单元测试 + 链路自检 + 10 份夹具回归
.venv\Scripts\python.exe tools\eval_sil.py    :: 10 协议全链路 TCP SIL + 双 TCP 异步欺骗闭环考核
.venv\Scripts\python.exe tools\bench.py       :: 算法与相干 FFT 开销（4×32×64 仅 2.1ms）及 2000 目标千点渲染基准
```

GitHub Actions（[.github/workflows/ci.yml](.github/workflows/ci.yml)）在 **`Windows / Ubuntu / macOS` × Python `3.11 / 3.12`**（无头 `QT_QPA_PLATFORM=offscreen`）持续执行全量验证。

### 已落地功能与冻结边界（仅留物理硬件实测）

- [x] **双工作台架构与防误触加固**：Page 1 纯硬件上位机（5s 看门狗/HEX-ASCII/在线 `.bin` 抓包/CSV 导出/`验包指南`）与 Page 2 独立仿真工作台（默认待机不自跑 + 全局滚轮防跳数保护 + `Ctrl+滚轮` 细调）
- [x] **深水区跟踪、电子战与相干 DSP（阶段 B4 软件线完结）**：CA/GO/OS-CFAR、ClutterMap/LandMask、GNN 3D Kalman/IMM、双 TCP 欺骗 SIL（误差 `0.259 m`、召回/精准率 `1.000`）；新增 **`core/dsp.py` + `drivers/rawadc.py`** 打通 1D Range / 2D Doppler / 3D Angle-FFT 与 Capon MVDR（SIL OSPA `0.263 m`，`4×32×64` 仅 `2.14 ms/帧`）与 Page 2 实时 FFT 实验室
- [x] **跨行业标准协议与外部 SIL 闭环**：Navico Spoke（`0.318 m`）、ASTERIX CAT 048 全 FRN（`0.904 m`）、ADS-B Beast（`0.800 m`）、10 份含 `dca1000_raw_adc_sample.bin` 录制夹具回归全过
- [ ] **物理硬件实机验收（当前唯一冻结待实测边界）**：`A1~A4`（LD19/LD06、LD2450/LD2410、BLE `bleak`、≥2 台真机多站组网）与 `B4 实板`（物理 TI IWR6843 + DCA1000 上电 LVDS/UDP 实包录帧标定），均待实体板卡到位后用内置「验包指南」按 `&record=` 录包回归解冻
- **已知小边界**：联网 GIS 栅格瓦片在室外 `>= 30 m` 量程可见街道与岸线，IP 自动定位为城市级精度；`STC/FTC` 下行参数控制目前仅内置模拟器完整响应；AIS 聚焦位置报告（消息类型 1/2/3/18/19）。

---

## 许可与致谢

- 开源协议：[MIT License](LICENSE)，第三方资源与图源归属见 [NOTICE.md](NOTICE.md)。
- 地图瓦片 © OpenStreetMap contributors（ODbL），由 CARTO 渲染；启用联网海图时界面左下角自动保留合规归属信息。

<div align="center">

如果 **瞭望 Lookout** 帮你省下了重写上位机或啃协议手册的时间，欢迎点一个 ⭐ Star 支持！

</div>
