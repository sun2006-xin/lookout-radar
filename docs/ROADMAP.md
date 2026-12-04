# 开发路线图与未来计划

> 版本：v2.0.0（2026-12-03）· 状态：**全部纯软件与物理仿真/协议/DSP 迭代（含 Stage 1~3、双工作台隔离与防误触重构、以及阶段 B4 相干 ADC→1D/2D/3D FFT & Capon MVDR 全链路）已全部开发并经 76 组单元测试 + 10 份夹具 + 10 协议 SIL 验收通过；当前代码功能面已全面封版，仅保留物理实体硬件真机实测（`A1~A4` 外设录包标定 & `B4` 物理 DCA1000 射频上电验包）处于冻结待测状态。**
>
> 配套文档：[ARCHITECTURE.md](ARCHITECTURE.md)（系统分层与数据契约）· [STRUCTURE.md](STRUCTURE.md)（代码文件索引）。

---

## 0. 项目概览与开发环境自检

| 项 | 值 |
|---|---|
| 产品名 | 瞭望 Lookout（Python 包名 `radarscope`，`version.py` `__version__ = "2.0.0"`） |
| 源码规模 | 約 36 000 行 / 98 个 Python 文件 / 76 组单元测试 / 31 个已注册驱动 / 10 份 manifest 夹具（另含 `mcu_servo_backlash_sample.bin`） |
| 主窗口结构 | `ui/mainwindow.py` + `ui/controllers.py` + `ui/scene_controller.py`（双工作台架构：Page 1 `linkconsole.py` 纯硬件上位机 + Page 2 `labworkspace.py` 独立物理仿真实验室） |
| 打包方式 | `pyinstaller --noconfirm --clean installer/Lookout.spec`（本地生成 `dist/Lookout/Lookout.exe`；GitHub Releases 分发便携压缩包） |
| 开源仓库 | https://github.com/sun2006-xin/lookout-radar （MIT） |
| 默认视觉 | 7 套现代 UI 主题 × 8 套雷达色板 + 全局防滚轮误触保护 + 矢量微调控件 |
| 已完成阶段 | v1.4 基座 + v2.0 Stage 1~3 全软件扩展线 + 双工作台隔离重构 + **阶段 B4 相干 ADC→FFT 全软件线**（硬件真机验收 `A1~A4` + `B4 实板` 冻结待测） |

**本地开发检查命令**（提交或发版前确保全部通过）：

```bat
.venv\Scripts\python.exe tests\test_core.py     :: 76 组单元测试（含真实 TCP/UDP Socket、SIL 闭环、B4 FFT 与 AST 分层门禁）
.venv\Scripts\python.exe tools\check.py         :: 字节码编译 + 76 组单元测试 + 无窗口链路自检 + 10 份夹具回归
.venv\Scripts\python.exe tools\eval_sil.py      :: 全链路 TCP Socket SIL 闭环考核（10 单站含 raw_adc + 双 TCP 异步欺骗）
.venv\Scripts\python.exe tools\bench.py         :: 算法固定开销、相干 DSP FFT（2.14ms）与 2000 目标千点 UI 渲染基准
.venv\Scripts\python.exe main.py --selftest     :: 打包前/后无界面自检（退出码 0）
```

---

## 1. 阶段 A —— 真机链路（**最高优先级，先做这个**）

> 为什么排第一：v1.0 早期立项时 9 个驱动里有 **4 个从没接过真实硬件**；截至 v2.0.0 全仓已扩充至 **31 个已注册驱动 ID**（含阶段 B4 `raw_adc`），但 `ldlidar / ld2450 / ld2410 / ble`、真实多站组网（`A1~A4`）及物理 DCA1000 采集板（`B4 实板`）仍尚未接入实体硬件。
> 现在所有"可靠性"结论都建立在模拟器、SIL 端口闭环与录制夹具上，这是整个项目最大的未知数。
> 继续加界面功能的边际收益远低于把真机跑通。

### A1 · LD19 / LD06 旋转激光雷达联调 `难度 ★★★ 硬件`

- **目标**：真实 LD19 通过 USB-TTL 出 360° 点云，PPI 上出现完整扫描圈，好帧/坏帧统计合理。
- **涉及**：`drivers/ldlidar.py`、`core/codec.py`、`core/transport.py`、`ui/linkdialog.py`
- **实现路径**：
  1. 用「连接设置 → 测试连接」确认能收到字节，记下波特率（LD19 常见 230400）。
  2. 端点加 `&record=capture.bin` 录 10 秒原始流，用这个 bin 做回归夹具。
  3. 核对 `ldlidar.py` 里的帧头、点数量、CRC 表、角度跨 0° 处理；现有测试
     `test_lidar_protocol` 只覆盖了造出来的包，没覆盖真机碎片重同步。
  4. 把 `capture.bin` 喂给 `replay` 驱动，确认离线可复现（这样以后不用一直插着板子）。
- **验收**：连续跑 5 分钟，坏帧率 < 1%；拔插 USB 后「自动重连」能恢复；
  PPI 无放射状条纹、无角度跳变。
- **风险**：真机点密度与模拟器不同，`pipeline.synthesize_scan` 的散射插值可能露洞
  （已知解法：`fusion._close_gaps` 的 3×3 闭运算）。

### A2 · LD2450 / LD2410 毫米波联调 `难度 ★★ 硬件`

- **目标**：三目标 x/y 与 9 距离门能量正确显示，符号位不翻。
- **涉及**：`drivers/ld2450.py`、`drivers/ld2410.py`、`core/pipeline.py`
- **实现路径**：录原始流 → 对照厂商协议逐字段核对 → 重点验 `bit15` 独立符号位
  （不是补码，已有测试但只测了构造值）→ 检查多目标时 `Target.tid` 是否稳定。
- **验收**：人手在雷达前左右移动，航迹表 `tid` 不跳号、速度方向不反。
- **风险**：LD2450 的"无目标"帧与"零坐标"帧容易混淆，会画出原点假目标。

### A3 · BLE 链路（bleak 可选依赖） `难度 ★★★ 硬件`

- **目标**：`ble://` 端点能扫描、连接、订阅 notify，断连后自动重连。
- **涉及**：`core/transport.py`、`ui/linkdialog.py`
- **实现路径**：bleak 是异步 API，当前 transport 是同步 `read()`。
  需要一个**后台线程跑 asyncio event loop**，用 `queue.Queue` 把 notify 数据桥回同步接口；
  不要试图把 async 冒泡到 UI 层。
- **验收**：断开设备 10 秒内自动恢复；`test_transport` 增加一组 mock-queue 用例。
- **风险**：Windows 上 bleak 需要 WinRT，打包时 PyInstaller 常漏 hidden import，
  要检查 `--collect-submodules bleak` 是否够。

### A4 · 真实多站组网（≥2 台设备） `难度 ★★★★ 硬件 + 算法`

- **目标**：两台同型雷达按 `sensors.json` 布站，融合出的目标位置优于单站。
- **涉及**：`drivers/multi.py`、`core/fusion.py`、`core/geometry.py`、
  `ui/sensorsdialog.py`、`ui/calibrationwizard.py`
- **实现路径**：
  1. 先跑标定向导，把装偏角写进 `sensors.json`（现在只验过合成数据）。
  2. 用 `geometry` 的最小二乘交会核对 3 站以上的加权结果 —— 当前实现**未加权**，
     2 站时结果与权重无关，3 站以上才有意义（见 STRUCTURE 的"还没做的"）。
  3. 检查盲区计算与 `ppi._draw_coverage` 是否一致。
- **验收**：已知位置的角反射器，融合误差 < 单站误差；盲区标注与实际漏检一致。
- **风险**：不同设备的 `range_min/max` 不一致时，全局距离格对齐会错位。

### [x] A5 · 录制回放作为回归夹具（**已完成，2026-11-26**） `难度 ★★ 纯软件`

- **目标**：把每段真机录制变成可重复的自动化测试输入，以后改协议不用插板子。
- **涉及**：`core/storage.py`（`FrameArchive`）、`drivers/replay.py`、`core/transport.py`、`drivers/ld2410.py`、`tests/test_core.py`、`tools/capture_check.py`、`tools/check.py`
- **实现与实测结论**：
  - 新增 `tools/capture_check.py`（支持单文件 `.bin`/`.rad` CLI 校验与 `tests/fixtures/manifest.json` 批量回归），已接入 `tools/check.py`（4/4）与 `tests/test_core.py`（`test_capture_fixtures`，第 21 组测试）。
  - `tests/fixtures/` 已放置 5 份离线回归样本（`ld19_sample.bin` / `ld2450_sample.bin` / `ld2410_sample.bin` / `ultrasonic_sample.bin` / `sim_sample.rad`，总计 < 10 KB），覆盖帧数、峰值、目标数、CRC 拒绝数与碎片重同步。
  - 夹具回归顺手发现并修复 3 个真实问题：`ReplayDriver` 非循环回放丢最后一帧、`LD2410Driver` 在 `file://` 下发配置命令报错、`FileTransport.read(n)` 忽略 `n` 导致 `readline()` 失效。
  - 后续真机联调（A1~A4）录到真实 `.bin` 后，只需脱敏放进 `tests/fixtures/` 并在 `manifest.json` 追加条目即可。

---

## 2. 阶段 B —— 算法深水区（`难度深` 的主战场）

### [x] B1 · 瀑布图重设计（**已完成，2026-11-26**） `难度 ★★★ 数据形态`

- **问题**：`waterfall.py` 原先用 `range_profile = scan.max(axis=0)`（各方位最大值），6 站融合时目标被抹宽、多站叠加整片饱和。
- **实现与实测结论**：
  - `radarscope/ui/waterfall.py` 已按方案 A 重写为「每条航迹一条距离-时间折线」，背景留空、最新位置标注 `T{tid}`。
  - `MainWindow._on_frame` 已将 `all_tracks` 传入 `waterfall.push_frame(f, all_tracks)`。
  - `tests/test_core.py` 新增 `test_waterfall_projection`（5 个独立目标、8 帧滚动，断言 5 条独立轨迹且静止目标距离恒定）。

### [x] B2 · CFAR 参数随场景自适应（**已完成，2026-11-26**） `难度 ★★★★ 信号处理`

- **实现与实测结论**：
  - `core/pipeline.py` 新增 GO-CFAR（`_go_cfar_background`）、OS-CFAR（`_os_cfar_background`）与局部标准差自适应门限（`cfar_mode="auto"`，使用 `guard=3, train=6` 防宽波束目标旁瓣抬高背景估计）。
  - `tests/test_core.py` 新增 `test_cfar_adaptive`，验证强杂波场抑虚警与安静场抓弱目标均优于固定 0.30 CA-CFAR；`tools/bench.py` 实测单帧耗时：CA 0.40ms、GO 自适应 1.28ms、OS 0.42ms。
  - 「设置 → 检测算法」支持运行时切换 `auto / os / go / ca`。

### [x] B3 · 多站加权融合与航迹级融合（**已完成，2026-11-26**） `难度 ★★★★`

- **实现与实测结论**：
  - `core/geometry.py` 的 `locate(rays, weights=None)` 支持按观测权重求解加权最小二乘交会，继续拒绝平行/共址退化。
  - `core/fusion.py` 新增 `FusionEngine.fusion_mode = "point" | "track"`、`fuse_tracks()` 与 `_obs_weight()`（按 SNR、距离、偏轴几何加权），保留点级融合作为默认分支；`test_track_level_fusion` 验证 3 站共视航迹误差 < 0.25m。

### [x] B4 · 原始 ADC → FFT 距离多普勒链路（**软件/协议/SIL 全线已完成，2026-12-03；仅留实板射频硬件联调冻结**） `难度 ★★★★★`

- **已落地纯软件与字节流闭环**：
  - **`core/dsp.py`（零 PyQt5）**：实现 `FmcwConfig` 参数体制、复数 baseband I/Q 合成器 `synthesize_iq_cube()`、直流消除与慢时间静杂波 MTI 对消、Hann/Blackman/Hamming/Rect 加窗、1D Range-FFT、2D Doppler-FFT (`fftshift`)、二维 CA-CFAR + 8 邻域非极大抑制、以及 3D Angle-FFT / Capon MVDR 测角与方位-距离图反演（`4×32×64` 单帧仅 `2.14 ms`，`4×64×128` Capon 仅 `5.58 ms`，远低于 `< 20 ms` 指标）。
  - **`core/wire_encoders.py` + `drivers/rawadc.py` + `tools/hardware_sim.py`**：打通标准 **TI DCA1000 10B UDP 头分片** 与带 CRC16-Modbus 校验的 `RSAD` 自描述流编解码及抗坏帧重同步；Page 1 可直接选择 `raw_adc` 接入 UDP/TCP 原始 I/Q，Page 2 新增「FMCW ADC → FFT 实时实验室」。
  - **测试与闭环门禁**：第 76 组单测 `test_stage_b4_coherent_dsp_and_raw_adc` 实测距/速/角误差均 `< 1` 个分辨单元；第 10 份夹具 `dca1000_raw_adc_sample.bin` 与 `tools/eval_sil.py` `raw_adc` 真实 TCP SIL（稳态 OSPA `0.263 m`，定位误差 `0.081 m`）全部通过。
- **唯一留存硬件验收项**：待物理 `IWR6843 + DCA1000` 到位后按内置「验包指南」以 `udp://0.0.0.0:4098&record=dca_hw.bin` 录得实机射频 I/Q 样本并校验通道相位差。

---

## 3. 阶段 C —— 架构深水区

### [x] C1 · 渲染与处理后台解耦（**已完成，2026-11-26**） `难度 ★★★★`

- **实现与实测结论**：`ui/controllers.py` 的 `ReaderThread` 在后台线程完成 `pipeline.normalize()`（CFAR / 反投影 / 轴裁剪）并标 `_normalized = True`，主线程 `_on_frame` 只做航迹更新与轻量绘制；`tools/bench.py` 单帧总固定开销 2.44ms（20fps 预算仅占 5%）。

### [x] C2 · 插件沙箱与签名（**已完成，2026-11-26**） `难度 ★★★ 安全`

- **实现与实测结论**：`core/plugins.py` 新增 `file_sha256()` 与 `PluginTrustStore`（`data/trusted_plugins.json`），支持 `require_trust=True` 拦截未确认插件；`ui/pluginsdialog.py` 展示 SHA256 摘要并提供「信任并重载所选」二次确认；`test_plugin_verification` 覆盖。

### [x] C3 · 时间轴轨迹回放（**已完成，2026-11-26**） `难度 ★★★`

- **实现与实测结论**：`core/storage.py` 新增基于 `(sid, ts)` 索引的 `tracks_window()` / `events_until()`；新增 `ui/timeline.py`（`TimelineDialog` 滑块拖动 + 1x/2x/5x 播放 + PPI 与历史事件联动）并接入 `ui/history.py`；`test_timeline_queries` 覆盖。

### [x] C4 · 协议抽象层与版本协商（**已完成，2026-11-26**） `难度 ★★`

- **实现与实测结论**：`core/model.py` 新增 `META_SCHEMA` 与 `validate_frame_meta()`（缺失标准字段补默认值、类型错误直接检出），已接入 `tools/selftest.py` 与 `test_meta_schema`。

---

## 4. 阶段 D —— 产品与工程化

| 编号 | 任务 | 状态 | 实现与验收要点 |
|---|---|---|---|
| D1 | 多边形警戒区 | `[x]` 已完成 | `core/alarm.py` 新增 `poly_zone` + 射线法 `point_in_polygon()`；`ui/ppi.py` 与 `controllers.py` 支持与圆形规则共存及持久化；`test_polygon_zone` 覆盖 |
| D2 | 报表导出 | `[x]` 已完成 | 新增 `core/report.py`（自包含 HTML 含 SVG 航迹图 + CSV 汇总，零重量级依赖），接入 `ui/history.py`；`test_report_export` 覆盖 |
| D3 | 英文界面（i18n） | `[x]` 已完成 | 新增 `core/i18n.py` 与「设置 → 界面语言（中文/English）」实时切换；`test_i18n_and_version` 覆盖 |
| D4 | 安装包脚本 + 版本探测 | `[x]` 已完成 | 新增 `radarscope/version.py`（`__version__` + `check_latest_release` 超时检查 + `帮助 → 检查更新…`），`installer/radarscope.iss` 对齐 `Lookout` |
| D5 | CI 扩展到 Linux / macOS | `[x]` 已完成 | `.github/workflows/ci.yml` 矩阵已覆盖 `windows-latest / ubuntu-latest / macos-latest`（已修复 `cp1252` 与 POSIX `file:///` 解析） |
| D6 | Web 订阅端 | `[x]` 已完成 | 新增零依赖 `tools/ws_bridge.py`（UDP→RFC 6455 WebSocket 桥）+ `tools/web_viewer.html` 单页实时态势；`test_ws_bridge` 覆盖 |

---

## 4.5 阶段 E —— 通用雷达生态、专业显控与教学演练（软件层先做完）

| 编号 | 任务 | 状态 | 实现与验收要点 |
|---|---|---|---|
| E1 | 多普勒趋近着色 & 静态杂波抑制 | `[x]` 已完成 | 借鉴 `OpenCPN radar_pi` 与 `Smart Radar`：`ui/ppi.py` 按径向接近速率着暖红/青蓝；`core/pipeline.py` 新增 `ClutterMap` 学习静态背景杂波并抑制 |
| E2 | 电子对抗 / 无线电干扰教学仿真 | `[x]` 已完成 | **纯软件信号建模，无射频发射**：`core/sim_targets.py` + `ui/simdialog.py` 支持宽带压制/扇区瞄准/DRFM多假目标/RGPO距离拖引，实时对比 `CA/OS/GO-CFAR` |
| E3 | 零代码通用雷达协议适配器 | `[x]` 已完成 | 新增 `core/custom_proto.py`、`drivers/custom_generic.py`、`ui/protodialog.py`，内置 NMEA `$RATTM` 航海雷达、77G `$TGT` CSV 与二进制结构体帧，开箱即用 |
| E4 | 航海 / 车载 / 无人机预设场景 | `[x]` 已完成 | `ElectronicStation` 新增 `marine`（航道避碰）、`automotive`（77G 多车道）、`drone`（低空周界突防）动态演练场景 |
| E5 | 原始报文实时窥视与字节切帧诊断 | `[x]` 已完成 | `ui/linkdialog.py` 新增实时 Hex/ASCII 并排窥视区、常见雷达魔数签名嗅探（LD19/LD2450/LD2410/TF/NMEA/CSV）与唤醒探针发送 |
| E6 | 离线 MBTiles 海图、NMEA 本船定位与陆地掩膜 | `[x]` 已完成 | `core/maptiles.py` 支持离线 `.mbtiles` 读取、`core/nmea_nav.py` 解析 `$GPGGA/$GNRMC/$HEHDT/$RARSD` 同步本船位置航向、`core/pipeline.LandMask` 基于水陆颜色先验/扇区抑制陆地静止杂波 |
| E7 | 3D 俯仰 RHI 显示（Distance-Height） | `[x]` 已完成 | 新增 `ui/rhiscope.py` 距离-高度剖面控件（仰角射线/高度滤除/3D 航迹）、扩展 `model.py`（`Target.z`/`RadarFrame.rhi`）与模拟器 `rhi_3d` 模式 |
| E8 | 机器人与遥测标准协议互通（ROS / Foxglove） | `[x]` 已完成 | 新增 `core/ros_export.py`（`LaserScan`/`PointCloud2` JSON 与标准二进制 `.mcap` v0 封装）、主菜单导出与 `tools/ws_bridge.py --ros` 桥接 |
| E9 | 常用消费/工业雷达零代码模板扩充 | `[x]` 已完成 | 历史期 `core/custom_proto.py` 扩充至 7 套开箱预设（极坐标 `$SCAN`、北醒 TF 系列 9B 帧 `59 59`、77G CAN-UDP 与 Modbus-RTU，补全 `binary_point`），现已在 Stage 1 进一步扩充至 **11 套开箱预设**（`30` 个已注册驱动 ID 之一） |

---

## 4.6 阶段 F —— 军方级模拟电子战与抗干扰教学演练（软件仿真，禁止控制真实武器或物理射频硬件发射）

| 编号 | 任务 | 状态 | 实现与验收要点 |
|---|---|---|---|
| F1 | 进阶电子进攻（EA）与模拟射频波形扩展 | `[x]` 已完成 | 在 `E2` 基础上新增 **VGPO 速度波门拖引**（RD 多普勒维拖引假峰）、**箔条云（Chaff）面状散射** 与 **ISRJ 间歇采样转发干扰**（等距梳状假目标列） |
| F2 | ECCM 抗干扰对照、烧穿曲线与模拟火控推演 | `[x]` 已完成 | `ui/ppi.py` + `core/sim_targets.py` 支持 **烧穿距离圈 + `JSR(dB)`** 实时绘制、**ECCM 模拟频率捷变抗干扰对比** 与 **教学级模拟火控前置引导推演** |
| F3 | 多站交叉抗欺骗与电子侦察（RWR/ESM） | `[x]` 已完成 | `core/fusion.py` 检测共视重叠区单站孤立目标并在 PPI 标黄「疑似欺骗」；PPI 外环同步绘制 ESM 干扰源方位截获扇区弧段 |

---

## 4.7 阶段 G~I —— 地基止血与中长期工业拓展规划（对标 OpenCPN / Stone Soup / Foxglove / TI）

| 编号 | 阶段/版本 | 状态 | 目标与关键事项 |
|---|---|---|---|
| **G0** | v1.3.3 地基止血 | `[x]` 已完成 | 修复二进制通用协议 `_dec.resync_count` 崩溃、数字孪生 `set_control(**params)`、`TimelineDialog` 无 `scan` 渲染、多站融合速度矢量旋转与欺骗扇区几何、360° CFAR 循环边界、慢速雷达 `dt` 放宽至 `10s` 与远距协方差标定、PPI 碰撞最大值与渲染膨胀缓存、RHI `(r,el)→(r,z)` 投影对齐、UDP 组播/按行切分、BLE 线程回收、瓦片清理异步化、`FileTransport` 流式读盘、`ReaderThread` 后台杂波/掩膜/EW 卸载与 `closeEvent` 全资源停止（第 53 组测试覆盖） |
| **G1** | v1.4 行业协议扩容 | `[x]` 已完成 | 新增 4 套标准驱动：**TI IWR6843/AWR1843 UART TLV**（`ti_mmwave.py`）、**ADS-B SBS-1/`dump1090`**（`adsb.py`）、**Open Drone ID ASTM F3411/JSON**（`odid.py`）、**ASTERIX CAT048/CAT240**（`asterix.py`）；`ais.py` / `aisfeed.py` 新增 `AisDecoder` 补全 Type 5/24 多分片船名重组；`CustomProtocolSpec` 已补全多目标循环解包（`multi_target`）与 `sum8`/`xor8`/`crc16_modbus` 二进制校验 |
| **G2** | v1.4 算法定量门禁 | `[x]` 已完成 | `Tracker` 引入 **马氏距离关联门限**（`gating_mode="mahalanobis"`）、可选 **5×6 速度量测融合**（`use_vel_meas`）与 **3 模型 CT-IMM 协同转弯**；修复 `kalman3d`/`imm3d` 双重预测；CFAR 升级 **2D OS-CFAR** 与 **三点抛物线亚像素插值**；新增 `core/metrics.py` 与 `tools/eval_tracker.py`（**OSPA / GOSPA** 量化评估闭环，第 54 组测试覆盖） |
| **H1** | v1.4 归档与原始瀑布 | `[x]` 已完成（硬件除外） | `FrameArchive` 升级 `RSF2`（保留 `rd/rhi/targets/meta` + 单调/UTC 双时钟 + `index_frames` O(1) 跳转并向下兼容 `RSF1`）；`WaterfallWidget` 新增右键切换「原始回波强度瀑布模式 (`raw`)」；OpenGL 大点数迁移留待万级真机点云阶段 |
| **H2** | v1.4 大地坐标与视距 | `[x]` 已完成 | 新增 `core/geodesy.py` 实现 **WGS84 ↔ ECEF ↔ ENU** 高精度坐标转换及 **$4/3 R_e$ 雷达无线电视距与曲率下沉修正**，接入 `ais.py` / `adsb.py` / `odid.py`（第 55 组测试覆盖） |
| **I1** | v1.4 无头引擎与 MCAP | `[x]` 已完成（B4 除外） | 新增无 UI `core/runtime.py`（`RadarEngineRuntime`）与 `main.py --daemon` 后台守护入口；`ros_export.py` 升级为含真实时间戳、zlib Chunk、Statistics 与 SummaryOffset 索引的标准 MCAP；`ws_bridge.py` 增加 `--token` 鉴权与 Ping/Close 控制帧处理；原始 ADC→FFT（B4）待相参硬件到位 |

---

## 4.8 Lookout v2.0 架构重构（Stage 1~2 & Stage 3 扩展线 1~3 已落地）与实机硬件门禁

Lookout v2.0 采用严格递进的三层架构演进路线，确保所有协议、算法与显控能力都先经过**真实物理字节流与定量真值考核**，再向上拓展行业能力：

```
第一层（Stage 1，已落地）          第二层（Stage 2，已落地）            第三层（Stage 3 / M3，软件线 1~3 已落地；实机线 4 待真机）
嵌入式 & MCU 开发者上位机闭环  ──▶  企业级控制台 & SIL 真端口评测  ──▶  跨行业扩展（必须过三件套准入门禁）
```

### 已落地项：Stage 1 —— 嵌入式 & MCU 开发者上位机闭环

| 模块/工具 | 状态 | 真实落地能力 |
|---|---|---|
| `core/wire_encoders.py` + `tools/hardware_sim.py` | `[x]` 已落地 | 独立于 PyQt5 与主控 UI 进程之外，按公开 ICD 编码并通过真实 TCP / UDP / Serial 端口发送 `ti_mmwave`（TLV 1/2/7/1010/1020）、`ld2450`、`ld19`（CRC8 `0x4D`）、`mcu_servo`、`mcu_car`（`AA 55` + CRC16-Modbus）、`marine_spoke`（Navico BR24/4G Spoke + `0xC1` 下行）、`asterix_cat048`、`adsb_beast` 与 `ew_deception` 字节流；支持 `--replay` 分片回放、静态墙体杂波、舵机反向 `backlash`、小车运动推进及同端口下行控制命令响应 |
| 复杂 ICD 补全与抓包夹具 | `[x]` 已落地 | `drivers/ti_mmwave.py` 补全 TLV 1 / 2 / 7 / 1010（28B & 112B）/ 1011 / 1012 / 1020 与 `_pending` 排队及双向 `set_control()`；`drivers/ld2450.py` 支持 `single/multi` 双向指令；`core/custom_proto.py` 扩充至 **11 套预设**；`tests/fixtures/` 纳入 `9` 份 manifest 回归夹具（含 `ti_tlv_1020_sample.bin`、`navico_spoke_sample.bin`、`asterix_cat048_full.bin`、`adsb_beast_sample.bin`）及 `mcu_servo_backlash_sample.bin` |
| `core/calibration.py` 舵机与载体标定 | `[x]` 已落地 | 新增 `SweepCalib`（正/反扫掠回差 + 安装偏移）、`CarrierPose`（车体位姿与自速）、`compensate_ego_doppler()` 与 `apply_sweep_and_pose()`，在 `pipeline.normalize()` 与 `RadarEngineRuntime` 全链路生效 |
| `ui/linkconsole.py` 链路与 MCU 控制台 | `[x]` 已落地 | 右侧停靠 `LinkConsoleWidget`：集成外部 `hardware_sim.py` 启停、实时链路遥测（FPS / Rx / Good-Bad）、当前帧 `meta` 语义树、TX 快捷/自定义下行控制与 `SweepCalib` / `world_frame` 实时开关 |

### 已落地项：Stage 2 —— 企业级控制台 & SIL 真端口评测

| 模块/工具 | 状态 | 真实落地能力 |
|---|---|---|
| `ui/bscope.py` & `ui/ascope.py` 工程显控 | `[x]` 已落地 | 新增工程级 `BScopeWidget`（方位 `-180°..+180°` / 扇区 × 斜距近下远上栅格、纯目标流切换纯航迹叠加、悬停游标）；升级 `AScopeWidget` 支持线性 / `-60~0 dBFS` 对数刻度右键切换、`cfar_envelope` 动态门限包络叠加与距离门游标读数 |
| `core/pipeline.py` & `ui/ppi.py` 物理调理与余晖 | `[x]` 已落地 | 新增 `apply_video_conditioning()`（物理 `gain`/`stc`/`ftc` 视频调理，防重入与双倍衰减）；`PPIWidget` 支持物理时间常数余晖 `set_persistence_seconds()`、`true`/`relative` 双模式尾迹 `set_trail_mode()`、防区自动起批 `set_auto_acquire_zones()` 与载体位姿轨迹 `set_carrier_state()` |
| `tools/eval_sil.py` 真端口 SIL OSPA 闭环 | `[x]` 已落地 | 打通 `HardwareSimServer <-> TCP Socket <-> RadarEngineRuntime` 全链路考核（`c=10 m`）：实测 `ti_mmwave` 稳态 OSPA `0.001 m`、`ld2450` 稳态 OSPA `0.001 m`、`mcu_servo`（`backlash=6°`）开启 `SweepCalib` 后稳态 OSPA 由 `7.547 m` 降至 `0.131 m`（3 航迹收敛并抑制静态墙体杂波）、`mcu_car`（`1 m/s`）稳态 OSPA `0.186 m` |

### 已落地与门禁状态：Stage 3（M3）跨行业「三件套」扩展线

**原则：每一条 Stage 3 扩展线都必须通过「外部线协议编码与发包 + 第三方/标准公开抓包夹具 + `eval_sil.py` OSPA 闭环实测」三件套门禁，严禁仅靠 UI 假数据或内存直塞：**

| Stage 3 扩展线 | 状态 | 真实落地与实测数据 / 仍待真机项 |
|---|---|---|
| **1. 商用航海 / 岸基扫描线** | `[x]` 软件线已落地 | 新增 `drivers/marine_spoke.py`（`marine_spoke`，支持 Navico BR24/4G 8B FrameHeader + 24B SpokeHeader + 4-bit nibble 解码、滑窗重同步与 `0xC1` 量程/发射/增益控制）；`wire_encoders.py` + `hardware_sim.py` 补全 `marine_spoke` TCP/UDP 双向发包；纳入 `navico_spoke_sample.bin` 夹具（`require_scan=true`）；`eval_sil.py` 实测 `marine_spoke` 稳态 OSPA **`0.328 m`**、3 条船只航迹稳定收敛 |
| **2. 空管 / 低空全量标准** | `[x]` 软件线已落地 | 扩展 `drivers/asterix.py`（CAT 048 高位 FRN `I048/220` ICAO、`I048/240` 6-bit 呼号、`I048/161` 航迹号、`I048/200` 地速航向与未知高位 FRN 截断防护）与 `drivers/adsb.py`（Mode-S Beast `0x1A` 字节转义解封 + DF17 CRC24 `0x1FFF409` + 奇偶 CPR→WGS84→ENU）；纳入 `asterix_cat048_full.bin` 与 `adsb_beast_sample.bin` 夹具（`require_3d=true`）；`eval_sil.py` 实测 `asterix_cat048` 稳态 OSPA **`0.858 m`**、`adsb_beast` 稳态 OSPA **`0.775 m`**（均为 3 航迹） |
| **3. 企业级高通量与多站冗余** | `[x]` 软件线已落地 | ① `alarm.py` / `tracker.py` / `runtime.py` / `zonesdialog.py` 打通 `auto_acquire` 防区自动起批单帧确认闭环；② `core/fusion.py` 实现 `FusionEngine(async_extrapolate=True)` 异步恒速时间外推（点级 `poll()` 与航迹级 `fuse_tracks()`）；③ `eval_sil.run_ew_deception_sil` 经真实双 TCP Socket（Station-A `4Hz` 含 DRFM 欺骗假目标 vs Station-B `18Hz` 纯真目标）实测异步融合误差 **`0.240 m`**（`< 1.0 m`）、单站欺骗召回率 **`1.000`**、精准率 **`1.000`**（误报 **`0`**）；④ `ui/ppi.py` 与 `ui/bscope.py` 完成千点批量 `QLineF` 绘制与画笔缓存优化，`tools/bench.py` 无头实测 `2000` 目标 + `360×256` 矩阵下 `PPIWidget` **`13.35 ms/帧`**、`BScopeWidget` **`11.81 ms/帧`**（均 `< 35 ms` 预算；注：千点规模下批量矢量优化已满足实时帧率，未引入 PyOpenGL 重依赖） |
| **4. 实体硬件实机录制（`A1~A4` + `B4`）** | `[ ]` **待真机继续冻结** | `A1`（LD19/LD06）、`A2`（LD2450/LD2410）、`A3`（BLE `bleak`）、`A4`（真实 ≥2 站实体组网）、`B4`（相干 ADC→FFT：`core/dsp.py` + `drivers/rawadc.py`）继续保持冻结，须待对应实体硬件（含 IWR6843 + DCA1000 等采集卡）到位并录得 `&record` 真实 `.bin` 夹具后解冻 |

---

## 5. 明确不做与合规边界（避免下一位 AI 走弯路）

- **软件仿真不设限，真实硬件严禁控武器/发物理干扰**：教学/科研向的模拟电子战（模拟射频链路方程、模拟火控跟踪推演与拦截几何、DRFM/RGPO/VGPO）全部支持；但**禁止向真实无线电功放硬件下发违规频段干扰发射指令，或接入实弹武器火控作动器**。
- **不改名 Python 包**：`radarscope` 是内部标识，产品名 `瞭望 Lookout` 只影响 UI/exe/文档。
  改包名会破坏所有 import、插件、PyInstaller 收集规则，收益为零。
- **不引入账号 / 云端**：定位见 [ADR-0002](ADR/0002-product-positioning.md)，本地工具。
- **不做矢量地图编辑**：在线/离线栅格瓦片（含后续 MBTiles 与掩膜层）可满足显控需求。
- **不追 AIS 静态航程冗余报文**：聚焦位置报告（1/2/3/18/19）与航海 TTM/GGA/HDT 对显控真正有用的报文。

---

## 6. 建议的演进顺序

> **当前最终状态（2026-12-03，全软件功能完成并冻结，仅留真机实测）**：v1.4 全软件基座、Lookout v2.0 Stage 1~3、双页面工作台隔离重构（Page 1 纯硬件上位机 + Page 2 独立物理仿真实验室）、全局滚轮防误触与 **阶段 B4 相干 ADC→1D/2D/3D FFT & Capon MVDR 闭环** 均已完成开发，并通过 **76 组 Zero-Mock 单测**、**10 份**夹具回归、`eval_sil.py` **10+1 闭环 SIL** 与 **Windows / Ubuntu / macOS 6 路 CI**。后续工作全部聚焦实体硬件现场插电录包（`A1~A4` 与物理 DCA1000 实板回归）：

```
已落地并封版：v1.4 基座 ──▶ Stage 1~3 全部软件线 ──▶ 双工作台隔离 & 滚轮防护 ──▶ 阶段 B4 相干 ADC→FFT 全链路
                                                                                      │
   └── [ ] 唯一待实机硬件冻结边界：A1 LD19 → A2 LD2450/2410 → A3 BLE → A4 真多站 → B4 物理 DCA1000 实板录包
```

**开发收尾规范**：
1. 新功能或缺陷修复先补回归断言，确认 `tools/check.py` 全绿；涉及协议/跟踪/标定闭环的改动同步实跑 `tools/eval_sil.py`；
2. 有结构、文件、测试组数或排期变更时同步更新 `docs/STRUCTURE.md`、`docs/ROADMAP.md` 与 `README.md`；
3. 重新打包桌面程序后执行 `Lookout.exe --selftest`（退出码 `0`）；
4. 涉及 `core/model.py` 核心数据契约变更或新增大型运行时依赖时，先补充一条 ADR 说明设计取舍。
