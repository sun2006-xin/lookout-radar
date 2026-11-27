# 瞭望 Lookout v2.0「回归雷达上位机本质」重构与演进实现计划

> **面向 AI 代理的工作者：** 必需子技能：使用 `subagent-driven-development`（推荐）或 `executing-plans` 逐任务实现此计划。步骤使用复选框（`- [ ]`）语法来跟踪进度。

**目标：** 将 Lookout 从"进程内自嗨演示工具"彻底转正为"以物理字节流接入与专业显控为核心的通用雷达 / MCU 上位机控制台"，补齐**真实外部协议发包仿真台、嵌入式 MCU 与舵机/移动小车工程标定、专业多视图控制台**，并构建从**个人/嵌入式好用到企业团队再到多行业生态**的扎实演进链路。

**架构：** 严守 [ARCHITECTURE.md](file:///d:/workbudy/2026-11-25-19-11-27/radarscope/docs/ARCHITECTURE.md) 单向依赖，实行**仿真发射端与上位机本体物理隔离**：新增独立的 `wire_encoders.py` + `tools/hardware_sim.py` 在外部模拟真实场景与舵机/小车物理规律并按标准 ICD 往真实 `TCP / UDP / Serial` 发包（同时支持回放第三方公开真机抓包）；Lookout 本体收紧并夯实同一条接收管线（`Transport -> StreamDecoder -> Driver -> Calibration/Pipeline -> Tracker -> Console UI`）与双向 TX 指令通道。既有 v1.4.0 电子战/多主题/商店/空海拓展模块在 Stage 1~2 期间维持冻结，Stage 3 按门禁逐步解冻接入。

**技术栈：** Python 3.11+、NumPy、PyQt5、PySerial、SQLite WAL、`tools/check.py`（全平台零新增重型三方依赖，保持 PyInstaller 单包体积可控）。

**规格基准：** [ARCHITECTURE.md](file:///d:/workbudy/2026-11-25-19-11-27/radarscope/docs/ARCHITECTURE.md)、[STRUCTURE.md](file:///d:/workbudy/2026-11-25-19-11-27/radarscope/docs/STRUCTURE.md)、[ROADMAP.md](file:///d:/workbudy/2026-11-25-19-11-27/radarscope/docs/ROADMAP.md)（v1.4.0 冻结基线 `61b4068`）。

---

## 三阶段演进定位（用户好用 → 企业好用 → 多行业好用）

| 阶段 | 面向对象 | 核心命题 | 包含任务 |
|---|---|---|---|
| **Stage 1：嵌入式 & 个人好用** | 硬件/MCU 开发者、个人极客 | 插上板子/开起仿真就能稳定收包、看得懂字节错在哪、调得了舵机回差与小车坐标、发得出去控制指令 | Task 1 ~ Task 6 |
| **Stage 2：控制台 & 企业好用** | 研发团队、测试验收、企业交付 | B 显/A 显 CFAR 门限/PPI 物理余晖与真实 STC-FTC、外部 SIL 真值打分基准、可审计回放与自动化门禁 | Task 7 ~ Task 9 |
| **Stage 3：多行业生态解冻** | 航海、空管/低空、车载/周界企业 | 按"先过外部真实抓包 + 独立发射台"红线，逐步解冻并深度重构航海 Spoke、全量 ASTERIX、OpenGL/多站冗余 | Task 10（解冻规范） |

---

## 全局约束

- `radarscope/core/` 严禁出现 `import PyQt5`；所有编码、标定、位姿变换与统计逻辑必须可在 `--daemon` / 无界面脚本中独立运行。
- `radarscope/ui/` 严禁出现 `struct.unpack` 或 `serial` 直接读写；UI 层只能通过 `Driver.set_control()` / 控制接口与 `LinkConsoleWidget` 信号区传递指令负载。
- **反自娱自乐红线**：协议编码器与 `hardware_sim.py` 必须严格按照公开硬件手册 / 标准字节定义独立编写；严禁为了通过测试修改解码器去迎合自写编码器 bug，每个重点协议均须包含第三方/公开格式结构测试字节向量与真实局部 Socket 碎片粘包回环测试。
- 保持 `radarscope/core/model.py` 中 `Target` / `RadarFrame` / `Capabilities` 既有字段完全向后兼容，新增字段必须带安全默认值。
- 每次改动后运行 `tools/check.py`（字节码编译 + 全部单元测试 + 无界面自检 + 夹具回归）并保证 Windows / Ubuntu / macOS CI 全绿。

---

## 审查重点（Review Focus）

1. **半包/粘包与假同步破坏**：串口或 TCP 单次返回半个包头、负载内部恰好出现 `AA 55` 或 TI 魔数时，普通人期待 `StreamDecoder` 滑窗重同步不卡死且精确累加 `resync_count`（对应 Task 2 & Task 3 碎片抖动与噪声注入测试）。
2. **舵机往返扫描双影（Backlash / Lag）**：云台顺/逆时针扫掠同一静止目标时因齿轮回差或测距延时左右分裂成两个假目标，普通人期待配置正反向补偿角 $\Delta\theta_+ / \Delta\theta_-$ 后双影立即叠合成单一点迹（对应 Task 5 舵机往返校准测试）。
3. **移动小车速度混叠与地图旋转**：小车前向行驶时前方静止墙体出现 $-v_{\text{ego}}\cos\theta$ 径向速度且车体转向导致整幅画面乱转，普通人期待接入位姿包后可在「相对车体（Head-Up）」与「世界固定（World-Up）」间无跳变切换并正确剔除本车自速（对应 Task 5 & Task 8 移动载体联测）。
4. **未证实物理控制的假反馈**：实体硬件或外部仿真台连接时，拖动增益 / STC / 量程却只改本地画布像素亮度未向底层发控制帧，普通人期待控件真实下发指令帧并收到硬件回执状态，不支持下行控制的协议则诚实置灰标注"仅软件后处理"（对应 Task 4 & Task 8 双向控制回执测试）。
5. **未知 TLV / 压缩点云静默丢弃**：TI IWR6843 / AWR1843 固件输出 `TLV 1020`（球坐标压缩点云）或 `TLV 2`（Range Profile 距离像）时旧驱动静默忽略导致画面空白，普通人期待正确按官方缩放因子还原三维坐标并在 A 显画出原始距离像（对应 Task 3 & Task 4 TI 实包测试）。

---

## Stage 1：嵌入式雷达与 MCU 上位机基础（个人 / 硬件开发者好用）

### 任务 1：建立严格对齐公开 ICD 的真实线协议编码库（`wire_encoders.py`）

**文件：**
- 创建：`radarscope/core/wire_encoders.py`
- 修改：`radarscope/drivers/ti_mmwave.py`（仅复用魔数常量说明，保持编码逻辑独立参照器件手册）
- 测试：`tests/test_core.py`

- [ ] **步骤 1：编写失败测试 `test_wire_encoders_icd()`**

```python
def test_wire_encoders_icd():
    from radarscope.core.wire_encoders import (
        encode_ti_tlv_packet, encode_ld2450_frame, encode_ld19_packet,
        encode_mcu_polar_frame, encode_car_pose_frame, parse_host_command,
    )
    pkt = encode_ti_tlv_packet(
        frame_no=7, points=[(1.5, 4.2, 0.3, -1.2, 18.0)],
        range_profile=[0.1] * 16, include_compressed=True,
    )
    assert pkt[:8] == b"\x02\x01\x04\x03\x06\x05\x08\x07" and len(pkt) >= 40
    ld_pkt = encode_ld2450_frame([(350, 1200, -45, 200)])
    assert len(ld_pkt) == 30 and ld_pkt[:4] == b"\xaa\xff\x03\x00" and ld_pkt[-2:] == b"\x55\xcc"
    assert len(encode_ld19_packet(120.0, 126.0, [2.5] * 12, speed_dps=2160)) == 47
    mcu_pkt = encode_mcu_polar_frame(ts_ms=1024, az_deg=45.0, direction=1, samples=[(2.0, 0.85)])
    pose_pkt = encode_car_pose_frame(ts_ms=1024, x=1.2, y=3.4, yaw_deg=15.0, vx=0.0, vy=1.5)
    assert len(mcu_pkt) >= 12 and len(pose_pkt) >= 22
    assert parse_host_command(b"sensorStop\n")["cmd"] == "sensorStop"
```

- [ ] **步骤 2：运行测试确认失败**

运行：`python -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_wire_encoders_icd; test_wire_encoders_icd()"`
预期：FAIL，报错 `ModuleNotFoundError: No module named 'radarscope.core.wire_encoders'`

- [ ] **步骤 3：实现 `radarscope/core/wire_encoders.py`**

定义以下公开函数（严格按器件文档与小端/大端规范，含 CRC8/CRC16-Modbus 校验，零 PyQt5）：
- `encode_ti_tlv_packet(frame_no: int, points: list[tuple[float, float, float, float, float]], range_profile: list[float] | None = None, tracks: list[tuple] | None = None, include_compressed: bool = False) -> bytes`：构造 TI SDK 40B FrameHeader + TLV `1`/`7`/`2`/`1010`/`1020`（其中 `1020` 按 `pointUnit` 球坐标 `elevation/azimuth/doppler/range` 压缩编码）。
- `encode_ld2450_frame(targets_mm_cms: list[tuple[int, int, int, int]]) -> bytes`：按 HLK-LD2450 手册将坐标与速度编码为 **bit15 独立符号位 + 低15位绝对值**（非补码），填充至 30B。
- `encode_ld19_packet(start_deg: float, end_deg: float, ranges_m: list[float], speed_dps: int = 2160, ts_ms: int = 0) -> bytes`：按 LD19 47B 手册（`0x54 0x2C` + 12 点 × 3B + 查表 CRC8）。
- `encode_mcu_polar_frame(ts_ms: int, az_deg: float, direction: int, samples: list[tuple[float, float]]) -> bytes`：定义并实现开放透明的 MCU 极坐标舵机扫描二进制帧（`AA 55 01` + uint16 总长 + `ts_ms/az_001deg/dir_int8` + 点列 + CRC16-Modbus），供 STM32/ESP32 固件与仿真共用。
- `encode_car_pose_frame(ts_ms: int, x: float, y: float, yaw_deg: float, vx: float, vy: float) -> bytes`：同帧族小车里程计/IMU 位姿帧（`AA 55 02` + float32 × 5 + CRC16-Modbus）。
- `parse_host_command(raw: bytes) -> dict`：解析上位机下行指令（TI `.cfg` 文本命令行、LD2450 开启/关闭工程模式指令、MCU `SET GAIN/STC/RANGE/RATE` 文本或二进制指令）。

- [ ] **步骤 4：运行测试验证通过并 Commit**

运行：`$env:PYTHONUTF8='1'; .venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_wire_encoders_icd; test_wire_encoders_icd()"`
预期：PASS
Commit：`git add radarscope/core/wire_encoders.py tests/test_core.py && git commit -m "feat(core): add strict ICD wire protocol encoders for TI/LD2450/LD19/MCU"`

---

### 任务 2：独立外部虚拟硬件与场景发包台（`tools/hardware_sim.py`）

**文件：**
- 创建：`tools/hardware_sim.py`
- 修改：`radarscope/ui/controllers.py`（增加一键拉起/停止外部仿真发射子进程辅助方法，不走内存捷径）
- 测试：`tests/test_core.py`

- [ ] **步骤 1：编写失败测试 `test_hardware_sim_tcp_roundtrip()`**

```python
def test_hardware_sim_tcp_roundtrip():
    import socket, time
    from tools.hardware_sim import HardwareSimServer
    srv = HardwareSimServer(
        protocol="mcu_servo", transport="tcp", host="127.0.0.1", port=0,
        rate_hz=25.0, backlash_deg=3.0, car_speed=1.0,
    )
    srv.start()
    try:
        cli = socket.create_connection(("127.0.0.1", srv.bound_port), timeout=2.0)
        cli.sendall(b"SET GAIN 1.5\n")
        buf = bytearray()
        deadline = time.monotonic() + 2.0
        while len(buf) < 40 and time.monotonic() < deadline:
            chunk = cli.recv(512)
            if chunk:
                buf.extend(chunk)
        cli.close()
        assert b"\xaa\x55" in bytes(buf) and abs(srv.state()["gain"] - 1.5) < 1e-6
    finally:
        srv.stop()
```

- [ ] **步骤 2：运行测试确认失败**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_hardware_sim_tcp_roundtrip; test_hardware_sim_tcp_roundtrip()"`
预期：FAIL，报错 `No module named 'tools.hardware_sim'`

- [ ] **步骤 3：实现 `tools/hardware_sim.py` 与真实传输链路闭环**

- 实现 `HardwareSimServer(protocol, transport, host, port, rate_hz=20.0, chunk_jitter=False, drop_rate=0.0, backlash_deg=0.0, car_speed=0.0, replay_file=None)`：
  - 内置二维/三维物理世界推进器（多运动目标、静态墙体杂波、RCS Swerling 起伏、舵机 360° 连续或往复扫掠含可设 `backlash_deg`、移动小车轨迹与 `car_speed`、以及单/多字节碎片分包与随机丢包注入）；
  - 调用 Task 1 的 `wire_encoders` 按所选协议（`ti_mmwave` / `ld2450` / `ld19` / `mcu_servo` / `mcu_car`）实时吐出字节流，或从 `replay_file` 按块原速重放外部录包；
  - 通过真实 `TCP Server`、`UDP` 或 `serial`（配合虚拟串口 `COMx`）读写：收齐并发包的同时持续监听同一链路回传的上行控制指令（`parse_host_command`），按指令真实改变内部 `gain` / `range_max` / `rate_hz` / `paused` 状态；
  - 可直接提供 `truth_snapshot()`（仅作测试/评估对比基准）与独立 CLI `python tools/hardware_sim.py --protocol ti_mmwave --port 9100`。
- 在 `radarscope/ui/controllers.py` 中增加 `launch_hardware_sim(...)` / `stop_hardware_sim()`，仅以独立 `subprocess.Popen` 启动并回填对应真实 `tcp://127.0.0.1:<port>` 给连接栏，绝不跨进程内存传帧。

- [ ] **步骤 4：运行测试验证通过并 Commit**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_hardware_sim_tcp_roundtrip; test_hardware_sim_tcp_roundtrip()"`
预期：PASS
Commit：`git add tools/hardware_sim.py radarscope/ui/controllers.py tests/test_core.py && git commit -m "feat(sim): add standalone external wire-protocol hardware simulator"`

---

### 任务 3：真实抓包与复杂 ICD 回归语料库（打破自造小样本）

**文件：**
- 修改：`tools/capture_check.py`、`tests/fixtures/manifest.json`
- 新增测试夹具：`tests/fixtures/ti_tlv_1020_sample.bin`、`tests/fixtures/mcu_servo_backlash_sample.bin`
- 测试：`tests/test_core.py`

- [ ] **步骤 1：编写失败断言并扩展 `manifest.json`**

在 `tests/fixtures/manifest.json` 增加 `ti_tlv_1020_sample.bin`（含 40B 头 + TLV 2 距离像 + TLV 1020 压缩点云 + TLV 1010 目标，叠加前置脏字节检验帧重同步）与 `mcu_servo_backlash_sample.bin`（含顺逆往返扫描 + `AA 55` 假同步字节 + 小车位姿包），同时要求 `tools/capture_check.py` 校验 `min_bad >= 1`（检验重同步不卡死）与 `has_scan` / 3D `z` 字段非空。

- [ ] **步骤 2：运行夹具校验确认失败**

运行：`.venv\Scripts\python.exe tools/capture_check.py`
预期：FAIL，缺失夹具文件及 TLV `1020` / 舵机角度未识别。

- [ ] **步骤 3：补齐夹具构建脚本与 `capture_check.py` 扩展字段校验**

- 生成严格符合外部 TI SDK 字节规格与 MCU 帧格式的二进制抓包夹具（附带生成/来源说明注释与校验哈希，预留脚本入口支持直接导入从网上获取的第三方 TI `.dat` / 公开 `pcap` payload）。
- 在 `tools/capture_check.py` 新增 `require_scan`、`require_3d`、`min_bad` 检查项，使假同步/坏包场景成为持续 CI 门禁。

- [ ] **步骤 4：运行 `capture_check.py` 验证通过并 Commit**

运行：`.venv\Scripts\python.exe tools/capture_check.py`
预期：PASS，7 份夹具全部通过。
Commit：`git add tests/fixtures tools/capture_check.py && git commit -m "test(fixtures): add TI TLV1020 and noisy resync binary capture fixtures"`

---

### 任务 4：补全 TI mmWave / LD2450 / 通用 MCU 双向协议与指令下发能力

**文件：**
- 修改：`radarscope/drivers/ti_mmwave.py`（补全 TLV `2` Range Profile、TLV `1020` 球坐标压缩点云、TLV `1011`/`1012`、及 `set_control()` 下发 `.cfg` CLI 命令）
- 修改：`radarscope/core/custom_proto.py`（新增 `binary_mcu_polar`、`car_pose` 位姿帧提取、TX 控制命令模板序列化与发送方法）
- 修改：`radarscope/drivers/custom_generic.py`、`radarscope/drivers/ld2450.py`（补齐 `set_control()` 工程指令序列化）
- 测试：`tests/test_core.py`

- [ ] **步骤 1：编写失败测试 `test_ti_tlv1020_and_bidirectional_control()`**

```python
def test_ti_tlv1020_and_bidirectional_control():
    from radarscope.core.wire_encoders import encode_ti_tlv_packet
    from radarscope.drivers.ti_mmwave import parse_ti_tlv_packet, TIMmWaveDriver
    pkt = encode_ti_tlv_packet(
        frame_no=12, points=[(2.0, 5.0, 1.2, -2.0, 20.0)],
        range_profile=[0.2 + 0.05 * i for i in range(16)], include_compressed=True,
    )
    targets, meta = parse_ti_tlv_packet(pkt)
    assert len(targets) == 1 and abs(targets[0].z - 1.2) < 0.25 and "range_profile" in meta
    assert len(meta["range_profile"]) == 16
```

- [ ] **步骤 2：运行测试确认失败**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_ti_tlv1020_and_bidirectional_control; test_ti_tlv1020_and_bidirectional_control()"`
预期：FAIL，当前 `parse_ti_tlv_packet` 未解 TLV `1020` 与 `range_profile`。

- [ ] **步骤 3：实现完整 TI TLV 解码与双向控制通道**

- `ti_mmwave.py`：新增 `TLV 1020` 球坐标压缩点云解码（读 20B `pointUnit` 5 × `float32` + 每点 8B `<bbhh>`）、`TLV 2` Range Profile 存入 `meta["range_profile"]` 并填充 `RadarFrame.scan` 与 `r_axis`、`TLV 1011/1012` 目标索引/高度扩展；新增 `supports_control = True` 与 `set_control(cmd=..., cli_endpoint=...)`，通过真实串口或当前连接向硬件/仿真台下发 `.cfg` 或控制行并记录回执。
- `custom_proto.py`：在 `CustomProtocolSpec` 新增 `sweep_dir_col` / `car_pose` 支持与 `tx_templates: list[dict]`；使接收 MCU 发来含 `ts_ms/az_deg/dir/range/snr` 的扫掠点包和 `car_pose` 位姿帧后，自动填入 `RadarFrame.meta["sweep_dir"]` 与 `RadarFrame.meta["carrier_pose"]`。
- `ld2450.py`：实现标准 LD2450 指令协议帧发送（开启/关闭蓝牙、读取版本、配置单/多目标模式），不再留空。

- [ ] **步骤 4：运行测试验证通过并 Commit**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_ti_tlv1020_and_bidirectional_control; test_ti_tlv1020_and_bidirectional_control()"`
预期：PASS
Commit：`git add radarscope/drivers/ti_mmwave.py radarscope/drivers/ld2450.py radarscope/core/custom_proto.py radarscope/drivers/custom_generic.py tests/test_core.py && git commit -m "feat(drivers): complete TI TLV 1020/2 parsing, MCU pose/sweep frames, and TX control"`

---

### 任务 5：舵机往返角回差标定、移动小车坐标系稳态与多普勒自速补偿

**文件：**
- 修改：`radarscope/core/calibration.py`
- 修改：`radarscope/core/pipeline.py`
- 测试：`tests/test_core.py`

- [ ] **步骤 1：编写失败测试 `test_servo_backlash_and_mobile_car_stabilization()`**

```python
def test_servo_backlash_and_mobile_car_stabilization():
    from radarscope.core.calibration import (
        SweepCalib, CarrierPose, apply_sweep_and_pose, compensate_ego_doppler,
    )
    from radarscope.core.model import Target
    sc = SweepCalib(forward_offset_deg=-2.5, reverse_offset_deg=2.5, mount_dx_m=0.0, mount_dy_m=0.3, mount_yaw_deg=0.0)
    pose = CarrierPose(x=10.0, y=5.0, yaw_deg=90.0, vx=0.0, vy=2.0)
    t_fwd = Target(x=5.0 * 0.0436, y=5.0, vx=0.0, vy=-2.0)  # +2.5° 滞后 + 小车向前2m/s
    t_rev = Target(x=-5.0 * 0.0436, y=5.0, vx=0.0, vy=-2.0) # -2.5° 滞后
    w_fwd = apply_sweep_and_pose(t_fwd, sweep_dir=1, calib=sc, pose=pose, world_frame=True)
    w_rev = apply_sweep_and_pose(t_rev, sweep_dir=-1, calib=sc, pose=pose, world_frame=True)
    assert abs(w_fwd.x - w_rev.x) < 0.05 and abs(w_fwd.y - w_rev.y) < 0.05
    v_true = compensate_ego_doppler(t_fwd, pose)
    assert abs(v_true[1]) < 0.1  # 静止墙体经自速补偿后真实世界速度归零
```

- [ ] **步骤 2：运行测试确认失败**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_servo_backlash_and_mobile_car_stabilization; test_servo_backlash_and_mobile_car_stabilization()"`
预期：FAIL，`SweepCalib` 未定义。

- [ ] **步骤 3：实现 `SweepCalib`、`CarrierPose` 与流水线挂接**

- 在 `radarscope/core/calibration.py` 定义 `@dataclass(slots=True) SweepCalib` 与 `CarrierPose`、`apply_sweep_and_pose(...)`、`compensate_ego_doppler(...)`：
  - 先按 `sweep_dir`（`+1` 正扫 / `-1` 反扫 / `0` 无往返）做角度回差旋转补偿；
  - 叠加安装偏心 `(mount_dx_m, mount_dy_m)` 与安装偏角 `mount_yaw_deg` 转换到车体坐标系（Body Frame）；
  - 若 `world_frame=True`，进一步结合 `CarrierPose` 刚体旋转平移映射为世界稳定坐标（World Frame），并在需要时扣除本车航行多普勒投影矢量。
- 在 `radarscope/core/pipeline.py` 的 `normalize()` 支持传入可选 `calib: SweepCalib` / `pose: CarrierPose` 参数，对 `frame.az_axis` 与 `frame.targets` 统一做校准变换，不破坏未传参时的默认行为。

- [ ] **步骤 4：运行测试验证通过并 Commit**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_servo_backlash_and_mobile_car_stabilization; test_servo_backlash_and_mobile_car_stabilization()"`
预期：PASS
Commit：`git add radarscope/core/calibration.py radarscope/core/pipeline.py tests/test_core.py && git commit -m "feat(calib): add servo backlash compensation, mobile carrier World/Body transforms, and ego-Doppler cancellation"`

---

### 任务 6：链路与 MCU 协议控制台 Dock（`linkconsole.py`）与签名库扩展

**文件：**
- 创建：`radarscope/ui/linkconsole.py`
- 修改：`radarscope/ui/linkdialog.py`（`KNOWN_SIGNATURES` 补充 TI 魔数、ASTERIX CAT048/240、NMEA AIS `!AIVDM`、SBS-1 `MSG,`）
- 修改：`radarscope/ui/mainwindow.py`（注册可停靠的 `LinkConsoleWidget` 及“启动/停止外部硬件仿真台”入口，默认可折叠不抢主雷达画面）
- 测试：`tests/test_core.py`

- [ ] **步骤 1：编写无头 Qt 测试 `test_link_console_widget()`**

```python
def test_link_console_widget():
    from PyQt5.QtWidgets import QApplication
    from radarscope.ui.linkconsole import LinkConsoleWidget
    from radarscope.ui.linkdialog import detect_frame_hints
    _app = QApplication.instance() or QApplication([])
    hits = detect_frame_hints(b"\x02\x01\x04\x03\x06\x05\x08\x07!AIVDM,1,1,,B")
    assert any("TI" in h for h in hits) and any("AIS" in h for h in hits)
    w = LinkConsoleWidget()
    w.update_telemetry(rx_bps=12800.0, fps=20.0, good_frames=100, bad_frames=2, resyncs=1, meta={"ti_frame": 12})
    w.sendRequested.emit(b"SET GAIN 1.2\n")
    w.grab()
```

- [ ] **步骤 2：运行测试确认失败**

运行：`$env:QT_QPA_PLATFORM='offscreen'; .venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_link_console_widget; test_link_console_widget()"`
预期：FAIL，模块 `radarscope.ui.linkconsole` 不存在。

- [ ] **步骤 3：实现 `LinkConsoleWidget` 与主窗口联接**

- `radarscope/ui/linkconsole.py`：纯展示与发信部件（禁止出现 `serial` 或 `struct.unpack`）：
  - 链路健康卡：RX B/s、帧率、好帧/坏帧/重同步计数；
  - 当前帧解包语义树（展示 `frame.meta` 关键字段、耗时、设备回执状态）；
  - 快捷指令与 HEX/ASCII 发送栏（通过 `sendRequested(bytes)` 与 `calibChanged(object)` 信号发出，由 `ConnectionController` 发往底层驱动或 `tools/hardware_sim.py`）；
  - 舵机往返角偏置 $\Delta\theta_+ / \Delta\theta_-$、装偏 `(dx, dy, yaw)` 微调与「车体相对 / 世界稳定」切换开关。

- [ ] **步骤 4：运行测试验证通过并 Commit**

运行：`$env:QT_QPA_PLATFORM='offscreen'; $env:QT_QPA_FONTDIR='C:\Windows\Fonts'; .venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_link_console_widget; test_link_console_widget()"`
预期：PASS
Commit：`git add radarscope/ui/linkconsole.py radarscope/ui/linkdialog.py radarscope/ui/mainwindow.py tests/test_core.py && git commit -m "feat(ui): add LinkConsoleWidget dock for MCU TX/RX telemetry and servo/carrier calibration"`

---

## Stage 2：专业显控台与企业级闭环验收（控制台规格 & 团队可用）

### 任务 7：工程级 B-Scope 视图与 dB/CFAR 包络 A-Scope

**文件：**
- 创建：`radarscope/ui/bscope.py`
- 修改：`radarscope/ui/ascope.py`、`radarscope/ui/mainwindow.py`
- 测试：`tests/test_core.py`

- [ ] **步骤 1：编写无头 Qt 测试 `test_bscope_and_engineering_ascope()`**

```python
def test_bscope_and_engineering_ascope():
    import numpy as np
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.model import RadarFrame, Target
    from radarscope.ui.bscope import BScopeWidget
    from radarscope.ui.ascope import AScopeWidget
    _app = QApplication.instance() or QApplication([])
    az = np.radians(np.linspace(-60.0, 60.0, 25, dtype=np.float32))
    r = np.linspace(0.5, 20.0, 32, dtype=np.float32)
    sc = np.full((25, 32), 0.1, dtype=np.float32)
    sc[12, 16] = 0.9
    fr = RadarFrame(timestamp=1.0, scan=sc, az_axis=az, r_axis=r, targets=[Target(x=0.0, y=10.5, snr=0.9, tid=1)])
    bs = BScopeWidget(); bs.resize(360, 220); bs.push_frame(fr, fr.targets); bs.grab()
    asc = AScopeWidget(); asc.set_db_scale(True); asc.push_frame(fr, cfar_envelope=np.full(32, 0.25, dtype=np.float32)); asc.grab()
```

- [ ] **步骤 2：运行测试确认失败**

运行：`$env:QT_QPA_PLATFORM='offscreen'; .venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_bscope_and_engineering_ascope; test_bscope_and_engineering_ascope()"`
预期：FAIL，模块 `radarscope.ui.bscope` 不存在。

- [ ] **步骤 3：实现 `BScopeWidget` 并增强 `AScopeWidget`**

- `radarscope/ui/bscope.py`：横轴方位角（度）、纵轴斜距（米）直角热图 + 叠加当前 `Target` 标记与波束中心准星 + 鼠标悬停精确读数，极利于观察近距分辨、旁瓣及舵机往返双影是否重合。
- `radarscope/ui/ascope.py`：保留原有兼容签名，支持可选 `cfar_envelope` 虚线包络绘制、`set_db_scale(enabled: bool)` 切换（$-60 \sim 0\,\text{dBFS}$）以及鼠标十字距门游标读数。

- [ ] **步骤 4：运行测试验证通过并 Commit**

运行：`$env:QT_QPA_PLATFORM='offscreen'; $env:QT_QPA_FONTDIR='C:\Windows\Fonts'; .venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_bscope_and_engineering_ascope; test_bscope_and_engineering_ascope()"`
预期：PASS
Commit：`git add radarscope/ui/bscope.py radarscope/ui/ascope.py radarscope/ui/mainwindow.py tests/test_core.py && git commit -m "feat(ui): add B-Scope azimuth-range display and dB/CFAR-envelope A-Scope"`

---

### 任务 8：PPI 控制台专业化与真实物理 STC/FTC 链路反馈

**文件：**
- 修改：`radarscope/ui/ppi.py`、`radarscope/core/pipeline.py`、`radarscope/ui/controllers.py`
- 测试：`tests/test_core.py`

- [ ] **步骤 1：编写无头测试 `test_ppi_persistence_trails_and_stc()`**

```python
def test_ppi_persistence_trails_and_stc():
    import numpy as np
    from radarscope.core.pipeline import apply_video_conditioning
    raw = np.ones((16, 64), dtype=np.float32) * 0.8
    out = apply_video_conditioning(raw, r_axis=np.linspace(1.0, 64.0, 64, dtype=np.float32), gain=1.0, stc=0.7, ftc=0.0)
    assert out[:, 0].mean() < out[:, -1].mean() * 0.7  # STC 近距压制生效，远距保留
```

- [ ] **步骤 2：运行测试确认失败**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_ppi_persistence_trails_and_stc; test_ppi_persistence_trails_and_stc()"`
预期：FAIL，`apply_video_conditioning` 未定义。

- [ ] **步骤 3：实现物理视频调理与 PPI 专业显控元素**

- `radarscope/core/pipeline.py`：实现 `apply_video_conditioning(scan, r_axis, gain, stc, ftc)`（STC 按近距指数/平方反比衰减抑制近程强杂波，FTC 沿距离轴高通微分抑制雨雪/大面积平缓杂波，在 CFAR 检测**前**生效，而不是仅改 UI 亮度）。
- `radarscope/ui/ppi.py`：新增可配置余晖半衰期（秒级扫描淡出）、True/Relative 航迹尾迹点列、可勾选自动捕获防区（`auto_acquire` 进入圈内强制起批）、以及移动载体 `World Frame` 下小车实时位姿与已行进轨迹线渲染。
- `radarscope/ui/controllers.py`：调整 Gain/STC/FTC 时若当前驱动支持控制则同步发包至设备/外部仿真台，同时刷新软件侧物理信号链路并状态栏回显模式。

- [ ] **步骤 4：运行测试验证通过并 Commit**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_ppi_persistence_trails_and_stc; test_ppi_persistence_trails_and_stc()"`
预期：PASS
Commit：`git add radarscope/core/pipeline.py radarscope/ui/ppi.py radarscope/ui/controllers.py tests/test_core.py && git commit -m "feat(console): add physical STC/FTC video conditioning, phosphor trails, and carrier world trail"`

---

### 任务 9：全链路 SIL 闭环考核门禁（`tools/eval_sil.py` + `core/runtime.py` 真端口验证）

**文件：**
- 创建：`tools/eval_sil.py`
- 修改：`radarscope/core/runtime.py`（支持挂接 `SweepCalib` / `CarrierPose` 与读取统计回执）
- 测试：`tests/test_core.py`、`tools/check.py`

- [ ] **步骤 1：编写端到端测试 `test_sil_external_hardware_closed_loop()`**

```python
def test_sil_external_hardware_closed_loop():
    from tools.eval_sil import run_sil_benchmark
    res = run_sil_benchmark(protocol="ti_mmwave", duration_s=1.2)
    assert res["frames"] >= 8 and res["bad_frames"] == 0 and res["mean_ospa"] < 2.5
    res_servo = run_sil_benchmark(protocol="mcu_servo", duration_s=1.2, backlash_deg=3.0)
    assert res_servo["frames"] >= 8 and res_servo["mean_ospa"] < 2.0
```

- [ ] **步骤 2：运行测试确认失败**

运行：`.venv\Scripts\python.exe -c "import sys; sys.path.insert(0,'.'); from tests.test_core import test_sil_external_hardware_closed_loop; test_sil_external_hardware_closed_loop()"`
预期：FAIL，模块 `tools.eval_sil` 不存在。

- [ ] **步骤 3：实现 `tools/eval_sil.py` 并集成至全量检验**

- `tools/eval_sil.py`：在独立线程/端口拉起 `HardwareSimServer`（TCP 真实网络字节流 + 舵机往返回差），同时用完整 `RadarEngineRuntime` 通过 `tcp://127.0.0.1:<port>` 以对应正式驱动（`ti_mmwave` / `ld2450` / `mcu_servo`）接入、追踪并启用 `SweepCalib` 标定；
- 用 `core/metrics.py` 的 `ospa_distance()` / `gospa_distance()` 将上位机最终恢复出的航迹实时对比仿真台内部物理真值，输出端到端指标报告。
- 更新 `tools/check.py`（保留 `eval_tracker` 同时将 `test_sil_external_hardware_closed_loop` 纳入 `tests/test_core.py`）。

- [ ] **步骤 4：运行全量验证 `tools/check.py` 确认全部通过并 Commit**

运行：`$env:QT_QPA_PLATFORM='offscreen'; $env:QT_QPA_FONTDIR='C:\Windows\Fonts'; $env:PYTHONUTF8='1'; .venv\Scripts\python.exe tools/eval_sil.py && .venv\Scripts\python.exe tools/check.py`
预期：SIL 闭环与全部单元测试、`selftest.py`、录制夹具回归全部通过，退出码 `0`。
Commit：`git add tools/eval_sil.py radarscope/core/runtime.py tests/test_core.py && git commit -m "test(sil): add real-socket end-to-end SIL closed-loop OSPA accuracy gate"`

---

## Stage 3：多行业生态解冻与企业化扩展接口（不同行业好用）

### 任务 10：制定行业协议扩展、性能演进与既有拓展模块解冻门禁

**文件：**
- 修改：`docs/ROADMAP.md`、`docs/STRUCTURE.md`

- [ ] **步骤 1：更新 `docs/ROADMAP.md` 与 `docs/STRUCTURE.md` 建立 M3 准入红线**

明确 Stage 1~2 完成后，**M3 多行业扩展与既有功能解冻**的顺序与准入标准（每项扩展必须附带：① `wire_encoders.py` / `tools/hardware_sim.py` 外部仿真器真报文发射实现、② 第三方真实公开抓包 `.pcap`/`.bin` 夹具、③ `tools/eval_sil.py` OSPA 闭环达标）：
1. **商用航海 / 岸基扫描线扩展**：Navico (Simrad/Lowrance HALO) & Furuno UDP Spoke 原始视频解码驱动 + 组播控制指令闭环，结合已冻结的 `MBTiles` 海图、`LandMask` 与 `AIS/CPA` 解冻联动。
2. **空管 / 低空全量标准监视**：`asterix.py` 补全 CAT 048 高位 FRN（`I048/161`、`I048/200`、`I048/220`、`I048/240` 等全项变长跳读与完整速度矢/呼号）及 CAT 240 实包；`adsb.py` 补全 Beast 二进制端口（`30005`）；结合 `Open Drone ID` 接入低空监视场景。
3. **企业级高通量与多站运维**：`PPI` 大点数 OpenGL 加速渲染（万点以上 `< 16ms`）、多站时间对齐外推、插件/配置工程备份与回滚、既有电子战模拟台解冻并改造为通过外部干扰/电磁仿真数据包注入而非内存直写。
4. **实物硬件实测与相参 ADC（`A1~A4` + `B4`）**：真机到位后第一时间录制原始流追加进 `tests/fixtures/`，完成零差错实机验证。

- [ ] **步骤 2：审校文档一致性并 Commit**

运行：`.venv\Scripts\python.exe tools/check.py`
预期：退出码 `0`。
Commit：`git add docs/ROADMAP.md docs/STRUCTURE.md && git commit -m "docs: align v2.0 roadmap with host-first foundation and phased industry unfreeze"`
