# 项目文件具体解释

> 一个文件只干一件事。想定位模块职责或改动入口可先查下表。
> 源码约 36 000 行 / 98 个 Python 文件 / 74 组核心单元测试（不含依赖与打包产物）。
> 产品名「瞭望 Lookout」，Python 包名 `radarscope`，版本号见 `radarscope/version.py`（当前 `2.0.0`）。
>
> 配套：[ARCHITECTURE.md](ARCHITECTURE.md) 架构与数据契约 · [ROADMAP.md](ROADMAP.md) 开发路线图（含 Stage 1~3 软件线落地与硬件门禁）。

---

## 顶层

| 文件 | 具体职责 | 改动注意 |
|---|---|---|
| `main.py` | 程序入口：日志初始化、全局异常兜底、`--selftest` 分支、设置应用 Logo 图标、创建 MainWindow、套用上次主题 | `--selftest` **不创建窗口**，靠退出码表达成败；自检逻辑已抽到 `core/selftest.py` |
| `radarscope/paths.py` | 包根路径解析：开发/打包两套数据目录解析 | `data_dir()`；打包版落到 `%LOCALAPPDATA%\Lookout\data` |
| `requirements.txt` | 运行时依赖（PyQt5 / numpy / pyserial / bleak） | 新依赖必须确认能进 PyInstaller 包体 |
| `README.md` | 项目门面：Logo、动图、特性表、快速开始、设备表、转发协议、插件、文档索引 | 已知限制与路线图要跟代码同步 |
| `LICENSE` | 纯 MIT 文本 | 别再夹第三方说明，否则 GitHub 识别成 "Other" |
| `NOTICE.md` | 第三方归属：OSM / CARTO 瓦片使用条件 | 用地图功能就必须保留归属（界面左下角也显示） |
| `.gitignore` | 排除 `dist/ build/ data/ .venv/ tiles/ __pycache__/ *.db *.spec`（保留 `installer/Lookout.spec`） | 别把 129MB 产物提交上去 |
| `.gitattributes` | 把 `firmware/**` 标 `linguist-vendored`，避免 `.ino` 把仓库语言统计成 C++ | 纯 GitHub 展示用 |
| `.github/workflows/ci.yml` | Windows / Linux / macOS + Python 3.11/3.12 跑 `tools/check.py` | Linux/macOS 走无头 `QT_QPA_PLATFORM=offscreen` |

### 目录

| 目录 | 内容 |
|---|---|
| `radarscope/` | Python 包：`core/`（34 文件）、`drivers/`（17 文件，注册 31 个驱动 ID）、`ui/`（31 文件）、`paths.py`、`version.py`（`__version__` 与 Release 检查） |
| `assets/` | `logo.png`（512 透明底）、`app.ico`（7 尺寸）、`demo-v1.1.gif`（20 帧演示）；由 `tools/make_*.py` 生成 |
| `dist/Lookout/` | 本地打包产物：`Lookout.exe` + `_internal/`（**不进 Git**，可删并随时重打包生成，Release 提供便携下载） |
| `data/` | 运行时生成，**不进版本库**：见下表 |
| `plugins/` | 用户插件目录，丢 `.py` 即生效 |
| `tools/` | 开发/仿真/基准/检查工具（11 个 Python 脚本 + `web_viewer.html` + `requirements-dev.txt`，下面单列） |
| `tests/` | `test_core.py`（76 组测试）+ `fixtures/`（`manifest.json` 登记 10 份回归夹具 + `mcu_servo_backlash_sample.bin` 与 `README.md`） |
| `docs/` | 全部文档（下面单列） |
| `installer/` | `radarscope.iss` 安装包脚本与 `Lookout.spec` 构建配置 |
| `firmware/` | `hc_sr04_servo.ino`，HC-SR04 + 舵机扫描的 Arduino 示例 |

**`data/` 内容**（打包版在 `%LOCALAPPDATA%\Lookout\data`）：

| 文件 | 内容 |
|---|---|
| `radarscope.db` | SQLite：会话 / 航迹点 / 告警事件（`-wal` `-shm` 是 WAL 临时文件） |
| `*.rad` | 帧归档：强度矩阵 float16 + 轴信息 |
| `rules.json` | 用户编辑/画布新增的告警规则（含自绘警戒区，id 前缀 `zone_user_`） |
| `sensors.json` | 多站布站配置（位置、朝向、视场） |
| `tiles/` | 地图瓦片磁盘缓存，超过 200MB 由 `TileStore.prune()` 自动清最旧 |
| `rec_*/` | 屏幕录像的 PNG 序列（4 帧/秒） |
| `radarscope.log` | 运行日志，崩溃后第一时间看这个 |

---

## `radarscope/core/` —— 与界面无关的心脏

**硬约束：`core/` 里不许出现 `import PyQt5`。** 破坏了就没法无界面测试。

| 文件 | 具体职责 | 关键入口 / 改动注意 |
|---|---|---|
| `__init__.py` | `radarscope.core` 包初始化标记 | 保持轻量，避免在此引入 PyQt5 或重型模块 |
| `model.py` | 三个数据契约：`Target`（x/y/vx/vy/snr/tid/views/threat）、`RadarFrame`（timestamp/scan/az_axis/r_axis/meta）、`Capabilities`（设备能力声明） | **极稳，改要慎重**。全部 `@dataclass(slots=True)`；换设备不改界面靠的就是它。改前读 ARCHITECTURE 第二节 + 写 ADR |
| `driver.py` | 驱动基类 `RadarDriver` + `@register` 注册表 + 可选下行控制钩子 | `resolve_capabilities()` 用 `dataclasses.replace` **一次性合并** `source/form/vendor` 类属性（A2，别再手工补）；`set_control()` 基类返回 False 表示"不支持"是正当答案 |
| `transport.py` | `serial:// / tcp:// / udp:// / ble:// / file://` 端点解析与实际读写 | `open_transport()`、`endpoint_of()`、`TransportError`；BLE 需 bleak（异步→同步桥，见 ROADMAP A3） |
| `codec.py` | 声明式切帧：`FrameSpec` + `StreamDecoder` 处理粘包、半包、数据区假帧头 | 长度字段偏移 = `len(header)`；`_total_of()` 返回 `0` 表示"等数据"、`-1` 才是非法 |
| `pipeline.py` | 物理级视频调理 `apply_video_conditioning()`（`gain`/`stc`/`ftc`）、CA/GO/OS-CFAR 检测（输出 2D `cfar_envelope`）、目标反投影、`synthesize_scan`、`ClutterMap`、`LandMask` 与 `normalize()` | 用 `frame.meta["_video_conditioned"]` 防重入调理；硬件接管由 `MainWindow._hw_video_active` 控制向 `normalize()` 透传 `(1.0, 0.0, 0.0)` 防双倍衰减；`cfar_mode="auto"` 默认 `guard=3, train=6` |
| `tracker.py` | GNN 匈牙利全局匹配 + 马氏距离门限 + M/N 起批确认 + 3D Kalman / CT-IMM 机动滤波 | 保留 `alpha_beta` 模式；输出 3D `vz` 与 2×2 误差协方差 (`cov_x`/`cov_y`/`cov_xy`) |
| `fusion.py` | 多站空间对齐、扇区拼接、盲区计算、异步恒速时间外推、交叉抗欺骗检测与点级/航迹级加权融合 | `_close_gaps()` 3×3 最大值闭运算补散射洞；`async_extrapolate=True`；`_detect_single_station_deception()`；`fusion_mode="point" \| "track"` |
| `geometry.py` | 方位线、加权/普通最小二乘交会（融合与标定共用） | 共址与平行射线要拒绝交会 |
| `calibration.py` | 朝向装偏标定、残差报告、舵机往返角回差 `SweepCalib`、移动载体位姿 `CarrierPose` 与自速多普勒补偿 | `compensate_ego_doppler()` / `apply_sweep_and_pose()`；与 `ui/calibrationwizard.py`、`ui/linkconsole.py`、`core/pipeline.py`、`core/runtime.py` 配套 |
| `viewmath.py` | 视图换算：北向/艏向、屏幕↔极坐标、读数文本格式 | `point_to_polar()`；角度一律用圆均值，不做算术平均 |
| `alarm.py` | 告警引擎（去抖 / 滞回 / 冷却）+ 规则序列化（含多边形射线法 `point_in_polygon()`） | `AlarmRule(id, name, kind, params, level, ...)` 字段名是 **`id`** 不是 `rule_id`；`merge_rules` 优先级：内置 < 插件 < 用户 |
| `storage.py` | `Store`（SQLite 会话/航迹/事件 + 时间轴窗口查询）+ `FrameArchive`（`RSF2`/`RSF1` `.rad` 帧归档） | `flush()` 失败会 `write_errors += 1` 并保留 pending 重试（上限 5000）；状态栏会亮红字。**不许把强度矩阵存 SQLite** |
| `plugins.py` | 运行时插件加载、SHA256 签名信任校验与隔离 | 插件入口统一 `def setup(api)`，别叫 `register`（会撞驱动注册器） |
| `cpa.py` | CPA / TCPA 最近会遇距离与时间 | `evaluate(tracks, speed, heading)`、`worst()`、`own_velocity()`；推导 `t* = -(r·v)/\|v\|²` |
| `forwarder.py` | UDP 数据转发：每帧一个 JSON 包（含 `"v":1`）+ 接收端示例 | `is_public_target()` 判公网，界面二次确认；`sample_receiver()` 可直接跑来验证配置 |
| `ais.py` | AIS NMEA 解析：AIVDM 6bit 装甲、异或校验、类型 1/2/3/18/19 位置报告与 Type 5/24 分片重组 | **按 bit 偏移切字段，不是按字节**；经纬度是有符号 1/10000 分；`make_aivdm()` 用来造测试数据 |
| `aisfeed.py` | UDP 监听线程（默认 10110）+ 目标表 + 6 分钟过期 | `feed_line()` 在 `running=False` 后直接返回（R4）；`snapshot(ref_lat, ref_lon)` 换成本地米制坐标 |
| `maptiles.py` | Web Mercator 换算、瓦片下载、离线 `.mbtiles` 读取与磁盘缓存 | `zoom_for_range()` **从 z=18 往下找**第一个装得下的；`prune(200MB)` 清最旧；UA 与归属见 `PROVIDERS` |
| `selftest.py` | `run_core_checks()`：跑真实驱动 + 算法，返回 `(ok, 摘要)` | 三个入口共用：`main.py --selftest`、帮助菜单、`tools/check.py` |
| `i18n.py` | 轻量中英文双语字典与 `tr(key)` 运行时语言切换（ROADMAP D3） | 零外部 Qt Linguist `.qm` 依赖 |
| `report.py` | 会话汇总报表导出：自包含含 SVG 航迹散点图的 HTML 与 CSV 汇总（ROADMAP D2） | 零 ReportLab/WeasyPrint 重量级依赖 |
| `sim_targets.py` | 模拟电子站引擎：`ElectronicStation` 动态/行业场景 + 多战场电子对抗（空/海/城/车态势、SSJ/SOJ、压制/DRFM/RGPO/VGPO/箔条/ISRJ + ECCM 捷变/SLC 副瓣对消） | `set_scenario()`、`set_ew_environment()`、`inject()`、`merge_into_frame()`、`compute_ew_metrics()` |
| `sim_physics.py` | 高保真外部仿真物理内核（零 PyQt5）：$R^{-4}$ 路径衰减、Swerling 0/1/3 RCS 起伏、射线墙体遮挡阴影、二跳镜面多径鬼影、Marshall-Palmer 雨衰、接收机热噪虚警与量测扰动 | `RealisticPhysicsConfig`、`ray_occluded_by_walls()`、`multipath_ghost_scatterers()`、`radar_eq_swerling_energy()` |
| `dsp.py` | **阶段 B4 相干信号处理核心（零 PyQt5）**：FMCW 参数模型、复数 baseband I/Q 立方体合成、DC/MTI 静杂波对消、加窗（Hann/Blackman/Hamming/Rect）、1D Range-FFT、2D Doppler-FFT、2D CFAR 与 Angle-FFT / Capon MVDR 测角 | `FmcwConfig`、`synthesize_iq_cube()`、`process_iq_cube()`、`4×32×64` 仅 `2.14 ms/帧` |
| `radar_profiles.py` | 真实雷达物理参数数字孪生库（TI AWR1843 / HLK-LD2450 / Furuno X波段 / Ouster OS1-64 / 机载 AESA）+ 雷达方程 / Swerling 起伏 / K-分布海杂波 / Weibull 城市杂波 | `RADAR_PROFILES`、`radar_snr_db()`、`generate_clutter_matrix()` |
| `custom_proto.py` | 零代码通用协议解析引擎：**11 套开箱预设**（NMEA `$--TTM`、CSV/极坐标 `$SCAN`、JSON 行流、TI/TF/CAN-UDP/Modbus 二进制帧、`mcu_servo`/`mcu_car` `AA 55` 变长极坐标+位姿帧）+ `tx_templates` 下行支持 | `builtin_presets()`、`preview_sample()`、`build_driver_class()`、`parse_mcu_polar_packet()` |
| `wire_encoders.py` | 严格对齐公开 ICD 的纯 Python 线协议编码库（TI mmWave TLV 1/2/7/1010/1020、HLK-LD2450 30B、LD19 47B CRC8 `0x4D`、MCU `AA 55` 极坐标/位姿/控制、Navico BR24/4G Spoke + `0xC1`、ASTERIX CAT 048 全量 FRN、ADS-B Beast 30005 + CRC24） | 零 PyQt5，供 `tools/hardware_sim.py`、抓包夹具生成与单元测试共用 |
| `nmea_nav.py` | NMEA 本船定位与航向解析：`$GPGGA/$GNRMC/$HEHDT/$RARSD` 校验与 UDP 监听 | `NmeaOwnShip`、`feed_line()`、`snapshot()` |
| `ros_export.py` | ROS 2 / Foxglove 遥测导出与分块 zlib 压缩二进制 MCAP 日志封装 | `to_ros_laserscan()`、`to_ros_pointcloud2()`、`write_mcap_json_log()` |
| `mission.py` | 一体化任务包录制（`MissionRecorder`）与离线多参数重算对比（`recompute_mission_comparison`） | 同步存档 `manifest.json`、`frames.rad` 与参数快照，支持 CA/GO/OS-CFAR + 杂波/滤波对比 |
| `metrics.py` | 多目标跟踪定量评估：`ospa_distance()`、`gospa_distance()`、`evaluate_tracker_sequence()` | 基于 `linear_sum_assignment_min`，量化定位误差、漏检、虚警与 ID 跳变（G2） |
| `geodesy.py` | WGS84 ↔ ECEF ↔ ENU 高精度大地坐标转换与 $4/3 R_e$ 雷达视距/曲率下沉修正 | 纯标准库数学，零 pyproj 依赖（H2） |
| `runtime.py` | 无界面核心运行时 `RadarEngineRuntime`（采集→`calib`/`pose`/`gain`/`stc`/`ftc` 流水线→杂波抑制→追踪→告警→转发→RSF2/DB） | 零 PyQt5，支撑 `main.py --daemon` 后台守护与 `tools/eval_sil.py` 闭环压测（I1） |

---

## `radarscope/drivers/` —— 每种雷达一个文件

| 文件 | source | form | 具体职责 |
|---|---|---|---|
| `__init__.py` | — | — | 导入即注册所有驱动，**加驱动只需加一行 import** |
| `simulator.py` | sim | sector | 合成雷达：旋转/凝视双模式、底噪、静止杂波；最早提供虚拟层 `set_control()`（gain/STC/FTC）的合成驱动 |
| `sim_aesa.py` | sim | rd | 相控阵/脉冲多普勒：9 目标 + RD 图 + IFF + 威胁分级 |
| `twins.py` | sim | omni/sector/rd | 真实雷达物理参数数字孪生驱动（AWR1843 77G / LD2450 24G / Furuno X波段 / Ouster OS1-64 / 机载 AESA） |
| `multi.py` | sim / fusion | fusion | 多站融合：6×60° 全向演示 + 真实组网入口 |
| `ld2410.py` | device | point | 海凌科存在感应，9 距离门能量 |
| `ld2450.py` | device | sector | 海凌科三目标跟踪，直接给 x/y；**bit15 是独立符号位，不是补码**；支持双向 `set_control(mode="single"\|"multi")` |
| `ldlidar.py` | device | omni | LD19/LD06/D500 旋转激光，360°，CRC8 `0x4D` + 碎片重同步 |
| `ultrasonic.py` | device | sector | HC-SR04 + 舵机，180° 机械扫描，文本协议 |
| `custom_generic.py` | device | omni/sector | 加载 11 套预设与 `custom_drivers.json`，自动注册 NMEA TTM / 77G CSV / JSON / 通用二进制 / `mcu_servo` / `mcu_car`（支持 `set_control()`） |
| `ti_mmwave.py` | device | rd | TI IWR6843 / AWR1843 / AWR2944 标准 40B Header + UART TLV（Type 1 / 2 / 7 / 1010 [28B&112B] / 1011 / 1012 / 1020）+ `_pending` 排队与双向 `set_control()` |
| `adsb.py` | device | omni | ADS-B 航空监视：SBS-1 30003 文本流、`dump1090`/`readsb` `aircraft.json` 与 Mode-S Beast 30005 (`0x1A` 转义 + DF17 CRC24 + CPR→ENU) 二进制流 |
| `odid.py` | device | omni | Open Drone ID（ASTM F3411 25B Location 报文与 MAVLink/JSON）无人机远程识别驱动 |
| `asterix.py` | device | omni | EUROCONTROL ASTERIX CAT 048（含 `I048/220` ICAO、`I048/240` 呼号、`I048/161`、`I048/200` 等高位 FRN）与 CAT 240 雷达视频块二进制解码 |
| `marine_spoke.py` | device | omni | Navico BR24/4G 以太网 Spoke 驱动（8B FrameHeader + 24B SpokeHeader + 4-bit nibble 极坐标扇区回波 + `0xC1` 量程/发射/增益控制） |
| `rawadc.py` | device | rd | 原始相干 ADC / TI DCA1000 I/Q 流驱动（支持 `RSAD` 带 CRC16 字节流与原生 10B UDP 头分片流；实时 1D/2D/3D FFT & Capon） |
| `replay.py` | replay | sector | 回放 `.rad` 帧归档；到文件尾标记 `_finished`，下一轮再抛，不丢最后一帧 |

**驱动里不许操作界面、不许按型号写 `if did == "..."`。** 型号只出现在 `label`/`vendor` 字符串。

> **A1~A4 待办**：`ldlidar / ld2450 / ld2410 / ble` 与真实多站组网都还没接过硬件。
> 详见 [ROADMAP.md](ROADMAP.md) 阶段 A。

---

## `radarscope/ui/` —— 只负责画和交互

**硬约束：`ui/` 里不许出现 `struct.unpack` 或 `serial`。** 协议解析漏到界面就是分层破了。

| 文件 | 具体职责 | 关键入口 / 改动注意 |
|---|---|---|
| `__init__.py` | `radarscope.ui` 包导出入口（导出 `MainWindow`） | 保持轻量，禁止在此引入串口或二进制解包逻辑 |
| `mainwindow.py` | 编排与双页导航：Page 1「嵌入式雷达上位机」（默认硬件直连就绪）与 Page 2「仿真实验室与拓展中心」切换、`switch_page()`、顶部数据来源徽标与工具栏/停靠区联动 | 继承四个控制器 mixin。**新功能优先放进 `controllers.py` 或 `scene_controller.py`**，别让这里再膨胀 |
| `controllers.py` | 三个 mixin + `ReaderThread` + `PRESET_ENDPOINTS` + `ALARM_STYLE*` 常量 | `ConnectionController`（连接/重连/回放/`hardware_sim` 子进程管理/看门狗/在线 `.bin` 抓包/事件注入 `send_hardware_sim_command`）、`ExportController`（转发/录像/航迹 CSV·HTML·ROS·MCAP导出）、`AlarmBarController` |
| `scene_controller.py` | `SceneAndMapController` mixin | 管理场景预设/模拟器热切换（`rotating`/`staring`/`rhi_3d`）、电子战模式直连自启、非模态模拟电子站联动、GIS 底图、陆地掩膜与 AIS 对话框 |
| `theme.py` | 8 套雷达色板 + 7 套现代 UI 主题 + QSS 卡片/按钮样式 | `PALETTES`（daylight/ocean_teal/ice/aurora/mono/green/amber/cyan）、`THEMES`（light/nordic/dark/graphite/marine_night/tactical/amber_ops）、`is_dark_theme(mode)`、`theme_palette(mode)`、`build_stylesheet(mode, scale)` 用 `@bg@` 占位符替换（**不要用 f-string，QSS 全是花括号**）；`LIGHT_PALETTE_KEYS` 用于浅色/深色主题配对 |
| `ppi.py` | 环视显示器：LUT 光栅、物理时间常数余晖、True/Relative 双模式尾迹、防区自动起批、载体位姿与轨迹、警戒区、AIS、地图、EBL/VRM、真运动、点击锁定与千点批量 `QLineF` 绘制 | 最复杂的控件。`set_persistence_seconds()`（半衰期秒）、`set_trail_mode()`、`set_auto_acquire_zones()`、`set_carrier_state()`；`_ctable_for()` 把低电平(<26)设**透明**；`zoneDeleteRequested(rule_id)` |
| `bscope.py` | **工程级 B 显**（方位-斜距矩形栅格与纯航迹叠加，横轴方位 `-180°..+180°` 或扇区、纵轴斜距近下远上 + 悬停游标读数 + 千点批量绘制） | `set_capabilities()` / `push_frame(frame, tracks)` / `set_range()` / `set_palette()`；纯点迹设备自动切换纯航迹叠加 |
| `ascope.py` | **工程级 A 显**（距离剖面）：支持线性 / `-60~0 dBFS` 对数刻度切换、CFAR 动态门限包络叠加与悬停距离门游标读数 | `set_capabilities()` / `set_threshold()` / `set_db_scale()` / `push_frame(frame, cfar_envelope)` |
| `waterfall.py` | 距离-时间瀑布图（按航迹 `tid` 画独立距离折线 + 右键切换原始回波瀑布模式 `raw`） | `push_frame(frame, tracks)` / `track_series()` |
| `rdscope.py` | 距离-多普勒热图 | 数组第 0 行是 `-V_MAX`，显示前 `arr[::-1]` |
| `rhiscope.py` | 3D 俯仰 RHI 距离-高度剖面图（`has_elevation` 设备自动显示） | 支持 0°~45° 仰角网格、高度分层过滤与 3D 航迹投影 |
| `tracktable.py` | 航迹表，列随 `Capabilities` 变化 | `configure(caps)` / `refresh(tracks)` / `set_locked(tid)` |
| `sensorpanel.py` | 多站传感器状态表 | `update_sensors(list[dict])`；单站驱动由主窗口合成一行回退数据，避免空表 |
| `eventlog.py` | 事件日志 + 导出 | `push(level, text)`；告警条与日志同源 |
| `history.py` | 历史会话查库 + CSV/HTML 导出 + 时间轴入口 | 接入 `ui/timeline.py` 与 `core/report.py` |
| `timeline.py` | 历史会话时间轴拖动回放对话框 `TimelineDialog`（1x/2x/5x 播放与 PPI/告警联动，ROADMAP C3） | 与 `core/storage.py` `tracks_window()` / `events_until()` 配套 |
| `statsdialog.py` | 统计分析：KPI / 活动量图 / 告警汇总 / 事件检索 | 少于 2 个时间桶要提示"数据太少"，别画成整块色块 |
| `linkdialog.py` | 连接设置：串口枚举（识别 CH340/CP210x）、BLE 扫描、TCP/UDP、文件回放、Hex/ASCII 原始流窥视 | `测试连接` 走 **QTimer 20ms 非阻塞轮询**，按钮再点即停；`closeEvent` 收尾别把端口留后台 |
| `linkconsole.py` | **链路与 MCU 协议控制台 Dock**：实时链路遥测（FPS/Rx/Good-Bad/Resyncs）、心跳断流看门狗、HEX/ASCII 原始字节流监视、在线 `.bin` 抓包、航迹 CSV 导出、当前帧 `meta` 语义树、TX 下行与 `SweepCalib`/`world_frame` | `LinkConsoleWidget`；严格与底层串口/解包隔离，通过信号与主窗口/控制器通信 |
| `labworkspace.py` | **Page 2 仿真与拓展工作台**：独立数字孪生雷达显控工作站（专属 `PPIWidget` + `A显/航迹/B显/RD/RHI` + `ElectronicStation`/`Tracker` 闭环，默认静态待机不自跑，需显式开始或点场景启动）、3-Tab 右侧控制台（场景与电子战 / 物理衰落与事件注入 / 外部 Socket 联调与拓展）及画布 `Shift+点击` 直接投放目标 | `LabWorkspaceWidget`；完全独立运行与调参，不跳回 Page 1；仅外部 Socket HIL 台显式按需接入 Page 1 |
| `rulesdialog.py` | 告警规则编辑器 | 与 `alarm.py` 的序列化配套 |
| `sensorsdialog.py` | 多站布站配置 → `sensors.json` | 朝向/视场写错会让融合整体偏 |
| `calibrationwizard.py` | 标定向导：采集 → 计算 → 写入 | 对应 `core/calibration.py` |
| `pluginsdialog.py` | 插件管理（含琥珀色"任意代码"警示） | `reloaded` 信号通知主窗口 |
| `extra.py` | 小配置对话框：`ControlDialog`（增益/STC/FTC）、`AisDialog`（端口+经纬度）、`MapLocationDialog`（地图图源+IP自动定位+手动经纬度） | 设备不支持下行控制时**控件置灰并说明原因**；IP 自动定位走后台线程 |
| `maplayer.py` | 瓦片拼图 + 后台 `_Fetcher` 线程 | `stop()` 会 `requestInterruption()`；地图按 `-heading` 反向旋转对齐雷达 |
| `winstyle.py` | Windows 标题栏深浅色（DWM）+ 代码生成图标 + 全局对话框标题栏跟随 + 全局鼠标滚轮防误触保护 | `enable_dark_titlebar()` 属性号 **20/19 都试**；`install_dialog_titlebar()` 与 `install_wheel_guard()`（屏蔽未按 `Ctrl` 时的 SpinBox/Combo/Slider 滚轮跳变并透传外层滚动条） |
| `simdialog.py` | 模拟电子站组件与对话框：`SimStationWidget` / `SimStationDialog`（可独立弹出或停靠右边栏） | 对应 `core/sim_targets.py`；支持实时修改与 `patrol/marine/automotive/drone` 联动配置 |
| `zonespanel.py` | 可停靠「防区与滤波快速台」：`ZonesOpsWidget`（3D Kalman/IMM、M/N 起批、防区列表与画布标定开关） | 与 `ppi.py` 顶点拖拽/扇区旋转实时双向同步 |
| `missiondialog.py` | 一体化任务包回放与离线重算对比对话框：`MissionCompareDialog` + `_CurveChart` | 对比基准 vs 优选 CFAR/杂波/滤波参数，并支持一键载入主窗口回放 |
| `protodialog.py` | 通用协议雷达适配向导：`ProtoWizardDialog` 零代码配置并在线试解析样本报文 | 对应 `core/custom_proto.py`；保存后实时刷新主窗口驱动列表 |

---

## `plugins/` —— 用户扩展

| 文件 | 演示什么 |
|---|---|
| `example_sweep_ranger.py` | 用插件注册一台新雷达（单波束测距） |
| `parking_rules.py` | 用插件注册一组告警规则（泊车分区，`zone` 类规则会直接画到 PPI 上） |

插件是**任意 Python 代码，加载即执行**（ROADMAP C2 要做沙箱/校验）。

---

## `tools/` —— 开发 / 文档工具

| 文件 | 具体职责 |
|---|---|
| `check.py` | **提交前必跑**：编译 + 76 组单元测试 + 链路自检 + 10 份录制夹具回归，判据与 CI 一致 |
| `hardware_sim.py` | **独立外部虚拟硬件与场景发包台**（零 PyQt5）：支持 TCP / UDP / Serial 与 `--replay` 分片回放；覆盖十协议（含 `raw_adc`）；内置 `--realistic` $R^{-4}$/Swerling/遮挡/多径/雨衰物理内核、动态目标/杂波/CRC 错帧/断流事件注入与下行命令处理 |
| `eval_sil.py` | **全链路 SIL 真端口闭环考核门禁**：`HardwareSimServer <-> TCP Socket <-> RadarEngineRuntime / FusionEngine` 实测 10 套单站协议（含 `raw_adc`）与 `ew_deception` 双 TCP 异步外推 + 交叉抗欺骗 OSPA / GOSPA Markdown 汇总 |
| `eval_tracker.py` | 基于 `core/metrics.py` 对比 `alpha_beta` / `kalman3d` / `imm3d` / 马氏门限的 GOSPA / OSPA 量化基准 |
| `selftest.py` | 独立的无界面链路自检（含 `validate_frame_meta` 校验） |
| `capture_check.py` | 离线校验 `.bin`/`.rad` 录制夹具（支持 `--import-bin`、帧数/峰值/目标数/CRC 拒绝数/`require_scan`/`require_3d` 强断言），默认批量跑 `tests/fixtures/manifest.json`（9 份夹具） |
| `ws_bridge.py` | 零依赖 UDP→WebSocket 桥接与静态页服务器（配合 `web_viewer.html` 做 Web 订阅端） |
| `web_viewer.html` | 单页浏览器实时 PPI 订阅示例（ROADMAP D6） |
| `requirements-dev.txt` | 开发/文档工具依赖（Pillow、PyInstaller） |
| `bench.py` | 性能基准（覆盖 CA / GO 自适应 / OS CFAR、融合、PPI 数学、SQLite 与 2000 目标千点 PPI/BScope UI 渲染压测） |
| `make_icon.py` | 离屏画 `assets/logo.png` + `assets/app.ico`（手写多尺寸 ICO 头 + PNG 负载） |
| `make_shortcut.py` | 生成 `桌面\瞭望 Lookout.lnk`（优先 WScript.Shell，COM 被拦时回退 MS-SHLLINK） |
| `make_demo.py` | 离屏渲染 20 帧 PPI → `assets/demo.gif`（需要 Pillow，见 `tools/requirements-dev.txt`） |

> 三个 `make_*.py` 都用 `QT_QPA_PLATFORM=offscreen`，**不弹窗口**；
> 截图/动图必须设 `QT_QPA_FONTDIR=C:\Windows\Fonts`，否则渲染出来完全没有文字。

---

## `tests/` —— 测试即规格

`tests/test_core.py` 共 **76 组**，不依赖 pytest，直接 `python tests/test_core.py`。
**不打桩、不 mock**：直接跑真实算法、真实 SQLite 与本地真实 TCP/UDP Socket。

| 组 | 盯的是什么 |
|---|---|
| 帧解码 | 碎片、粘包、数据区里的假帧头 |
| LD2450 符号位 | bit15 独立符号位，不是补码 |
| 流水线闭环 | 目标 → 矩阵 → CFAR → 目标，位置能还原 |
| 告警 | 去抖、不刷屏、恢复、滞回 |
| 数据库 | 会话/航迹/事件往返，威胁与分类不丢 |
| 帧归档 | 写入/读回/轴一致性（`RSF1` / `RSF2`） |
| 端点解析 | 串口/TCP/UDP/BLE/文件 |
| 文件传输 | 按块回放且不丢尾巴 |
| 多站融合 | 坐标变换、目标上抬、盲区判定 |
| 融合交会 | 两站共视更准、共址时拒绝交会 |
| 标定 | 装偏反推、交会、病态判定、误差换算 |
| 激光雷达协议 | 角步长、跨 0°、CRC 拒收、碎片重同步 |
| 视图换算 | 北向/艏向、极坐标往返、文本格式 |
| 统计检索 | 分桶计数、告警汇总、级别与规则过滤 |
| CPA/TCPA | 接近 / 远离 / 本舰运动 / 侧向掠过 |
| 数据转发 | 载荷 / 速率限制 / 开关 |
| AIS | 位置报告 / 校验拒收 / 非位置报文 / 经纬度换算 |
| 下行控制 | 模拟器生效 / 基类明确返回不支持 |
| 地图瓦片 | 分辨率 / 级别 / 坐标 / 覆盖范围 |
| 底噪稳定性 | 多帧后不抬升（防 `scan += noise` 回归） |
| Stage A~I 专项（第 21~55 组） | 夹具回归、BLE 桥接、B1 瀑布图、自适应 CFAR、航迹级加权融合、插件 SHA256、时间轴、Meta Schema、多边形防区、报表、i18n/版本、WS 桥、电子站、地图定位、EW 干扰与杂波抑制、通用协议/向导、多主题、F1~F3 抗欺骗、MBTiles/NMEA/LandMask、ROS2/MCAP、3D RHI、GNN/Kalman3D/IMM、任务录制对比、数字孪生、G0/G1/G2/H1/H2/I1 |
| 线协议与仿真台（第 56~58 组） | `wire_encoders` ICD 编码、`hardware_sim.py` TCP/UDP 收发与 `backlash` 滞后、复杂 ICD 抓包重同步夹具（`ti_tlv_1020_sample.bin` / `mcu_servo_backlash_sample.bin`） |
| 双向控制与移动标定（第 59~60 组） | TI TLV 1020/2/1011/1012 + 双向 `set_control()`、`SweepCalib` 往返角回差、Body/World 稳态切换与 `compensate_ego_doppler()` 自速补偿 |
| 工程显控联动（第 61~63 组） | `LinkConsoleWidget` 控制台集成、工程级 B-Scope 与 dBFS/CFAR 包络 A-Scope、PPI 物理余晖 / True-Relative 尾迹 / 防区自动起批 / 载体稳态与 `apply_video_conditioning()` 物理 STC/FTC |
| SIL 真端口闭环（第 64~65 组） | `HardwareSimServer <-> TCP Socket <-> RadarEngineRuntime` 全链路闭环 OSPA/GOSPA 门禁（`ti_mmwave` / `mcu_servo` 回差对照 / `mcu_car` 自速补偿）、M1~M6 最终加固（65） |
| Stage 3 跨行业软件扩展（第 66~70 组） | `auto_acquire` 防区自动起批与多站异步时间外推（66）、Navico BR24/4G `marine_spoke` 协议与 SIL（67）、ASTERIX CAT 048 高位 FRN + ADS-B Beast 30005 闭环（68）、外部双 TCP 异步电子战欺骗 SIL（`deception_recall=1.0`、`deception_fp=0`）与 `2000` 目标高通量 PPI/BScope 渲染基准（69）、全仓 AST 分层门禁：`core/` 零 `PyQt5` 与 `ui/` 零 `serial`/`struct.unpack`（70） |

| Stage B4 & UX 加固（第 71~76 组） | 真实物理注入/看门狗/HEX 监视/.bin 抓包（71~72）、Page 2 独立仿真工作台/不自启/双页隔离闭环（73~74）、全局滚轮防误触透传（75）、Stage B4 相干 I/Q→1D/2D/3D FFT/Capon & DCA1000 UDP 分片与 Page 2 DSP 实验室（76） |

**`tests/fixtures/` 夹具清单：**
- `manifest.json` 登记 **10 份**自动回归夹具：`ld19_sample.bin`（521 B）、`ld2450_sample.bin`（157 B）、`ld2410_sample.bin`（215 B）、`ultrasonic_sample.bin`（76 B）、`sim_sample.rad`（91 060 B）、`ti_tlv_1020_sample.bin`（440 B）、`navico_spoke_sample.bin`（13 890 B）、`asterix_cat048_full.bin`（582 B）、`adsb_beast_sample.bin`（1 289 B）与 `dca1000_raw_adc_sample.bin`（65 694 B，阶段 B4 `raw_adc` 含坏帧重同步与 `require_scan`）；
- 另含 `mcu_servo_backlash_sample.bin`（239 B，MCU `AA 55` 舵机往返扫掠 + 小车位姿 + 假帧头重同步，在 `test_complex_icd_resync_fixtures` 与 `test_ti_tlv1020_and_bidirectional_control` 中回归）及说明文档 `README.md`。

---

## `docs/` —— 公开文档

| 文件 | 内容 | 说明 |
|---|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | 系统分层、数据契约、扩展点与线程模型 | 扩展核心数据/架构前必读 |
| [STRUCTURE.md](STRUCTURE.md) | 逐文件职责解释与目录导航 | 定位源码入口 |
| [ROADMAP.md](ROADMAP.md) | 开发计划与未来路线图（阶段 A~F） | 查看已落地能力与后续排期 |
| [ADR/0001-language-choice.md](ADR/0001-language-choice.md) | 技术栈选型依据（Python + PyQt5 + NumPy 性能剖析） | — |
| [ADR/0002-product-positioning.md](ADR/0002-product-positioning.md) | 产品定位与取舍原则 | — |
| `screenshot-v2-host.png` | Page 1 纯净硬件上位机展示截图（v2.0.0） | 用于 README 展示 |
| `screenshot-v2-sim.png` | Page 2 深色电子战对抗与物理仿真展示截图 | 用于 README 展示 |
| `screenshot-v2-dsp.png` | Page 2 阶段 B4 相干 ADC→FFT 实时实验室展示截图 | 用于 README 展示 |

---

## 已知边界与待验证项

| 项 | 状态 | 详见 |
|---|---|---|
| Stage 1~3 软件闭环、双工作台重构与阶段 B4 相干 ADC→FFT 全软件线 | **软件线全部完成并冻结**（76 组 Zero-Mock 单测 + 10 份夹具 + 10 协议 SIL + DSP `2.14 ms/帧` 基准达标） | [ROADMAP.md](ROADMAP.md) |
| 实体外设实机现场联调（`A1~A4` + `B4 实板`：LD19 / LD2450 / LD2410 / BLE / ≥2 站真机 / IWR6843+DCA1000 实机射频采样） | **当前唯一冻结边界**：需实体硬件到位并按 `&record=` 录得真包夹具后现场实测验证 | [ROADMAP.md](ROADMAP.md) 阶段 A / B4 |

---

## 本地构建与运行时目录（不进 Git）

| 路径 | 说明 |
|---|---|
| `build/` | PyInstaller 编译临时缓存，可随时删除 |
| `dist/Lookout/` | Windows 便携可执行版（`Lookout.exe` + `_internal/`），**不进 Git**，由 GitHub Release 发布或本地 `installer/Lookout.spec` 重建 |
| `data/` | 开发期运行时数据（SQLite、帧归档、`rules.json`、`custom_drivers.json`）；打包版位于 `%LOCALAPPDATA%\Lookout\data` |
| `data/tiles/` | 地图瓦片磁盘缓存（上限 200 MB 自动清理） |
| `__pycache__/` | Python 字节码缓存，可随时删除 |
| `.venv/` | 虚拟环境，`1-安装依赖.bat` 可重建 |
