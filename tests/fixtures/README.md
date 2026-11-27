# 复杂 ICD 抓包回归语料说明

本目录保存用于 `tools/capture_check.py` 与 `tests/test_core.py` 的离线二进制回归夹具（体积均 < 20 KB）。

## 新增复杂 ICD 样本

### 1. `ti_tlv_1020_sample.bin`（440 B，TI mmWave SDK UART TLV）
- **生成来源**：由 `radarscope/core/wire_encoders.py::encode_ti_tlv_packet()` 按 TI IWR6843/AWR1843 SDK 40B FrameHeader + TLV 规范构造。
- **字节布局**：
  1. 前置半个假魔数碎片：`02 01 99 FF`（4 B，触发 `_TiPacketDecoder` 重同步计数 `bad >= 1`）
  2. Frame 1：标准 `TLV 1`（Detected Points）+ `TLV 7`（Side Info）+ `TLV 1010`（3D Tracker Target List，2D 坐标 `z=0.0`）
  3. Frame 2：标准 `TLV 1` + `TLV 7` + `TLV 1010`（2 个跟踪目标，`z=0.0`）
  4. Frame 3：`TLV 1020`（球坐标压缩三维点云，`z=1.25 / 0.95`）+ `TLV 2`（Range Profile 距离剖面）
  5. 尾部截断半帧：40B TI 报头截断为前 28 B，校验断包收尾不崩溃。
- **回归约定（Ruling 3）**：Task 3 阶段在 `manifest.json` 登记基础帧同步与可读断言（`chunk=17`, `min_frames=3`, `min_targets=2`, `min_bad=1`）；完整 `TLV 1020` 与 `TLV 2` 解码就绪后（Task 4）追加 `require_scan` 与 `require_3d` 强断言。

### 2. `mcu_servo_backlash_sample.bin`（239 B，通用 MCU `AA 55` 舵机扫掠 + 小车位姿）
- **生成来源**：由 `encode_mcu_polar_frame()`（`msg_type=0x01`）与 `encode_car_pose_frame()`（`msg_type=0x02`）构造，尾部附带小端 CRC16-Modbus。
- **字节布局**：
  1. 前置随机噪声：`13 37 DE AD BE EF`（6 B）
  2. 超长假帧头碎片：`AA 55 FF 7F 01 00 00`（长度字段 `0x7FFF > max_total`，触发 `StreamDecoder` 丢字节重同步）
  3. 正向扫掠（`direction=+1`）3 帧 + 反向滞后扫掠（`direction=-1`）3 帧 + 小车位姿帧（`0x02`）与极坐标帧（`0x01`）粘包混排共 9 帧合法报文。
- **回归验证**：在 `tests/test_core.py::test_complex_icd_resync_fixtures()` 中以 `chunk=11` 非对齐切片喂入 `StreamDecoder(FrameSpec(header=b"\xaa\x55", length_size=2))`，校验 `resync_count >= 1` 且 9 帧全部通过 CRC16-Modbus 校验。
