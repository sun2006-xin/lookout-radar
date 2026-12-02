# 瞭望 Lookout Stage 3「多行业协议解冻与企业级闭环」实现计划

> **面向 AI 代理的工作者：** 按 Stage 3「三件套」准入门禁（外部真协议发包 + 抓包夹具验证 + `eval_sil.py` OSPA 闭环达标）依次实现并经过多视角审查。

**目标：** 在 Stage 1~2 嵌入式上位机地基上，解冻并实装 Stage 3 三大纯软件行业扩展线（商用航海 Spoke、空管全量 ASTERIX/Beast、企业级异步融合与外部欺骗注入），并完成 Stage 2 遗留的 `auto_acquire` 强起批闭环。

---

## 任务分解与「三件套」门禁映射

### Task S3-1：Stage 2 收尾闭环（`auto_acquire` 持久化/强起批 + 多站异步时间外推）
- **文件：** `radarscope/core/tracker.py`、`radarscope/core/fusion.py`、`radarscope/core/runtime.py`、`radarscope/ui/rulesdialog.py`、`radarscope/ui/controllers.py`、`radarscope/ui/mainwindow.py`、`tests/test_core.py`
- **目标：**
  1. `ZoneEditDialog` 增加「进入防区自动捕获 (`auto_acquire`)」勾选；`_edit_zone` / `_update_zone_geometry` / `_update_poly_zone_geometry` 保留并持久化 `params["auto_acquire"]`。
  2. `Tracker.update(..., auto_acquire_zones=...)` 支持新落入自动捕获区（圆/多边形）的检测首帧即 `tentative = False` 强起批；在 `MainWindow` 与 `RadarEngineRuntime` 全链路透传。
  3. `FusionEngine` 对异步子站在 `(0 < now - c.last_frame_t <= stale_s)` 时先按 `(t.vx, t.vy) * dt_age` 前向位置外推再融合（含开关可测），显著降低异步多站定位残差。

### Task S3-2：Stage 3 扩展线 1 —— 商用航海 Navico BR24/4G UDP Spoke 协议闭环
- **文件：** `radarscope/core/wire_encoders.py`、`radarscope/drivers/marine_spoke.py`（新建）、`radarscope/drivers/__init__.py`、`tools/hardware_sim.py`、`tools/eval_sil.py`、`tests/fixtures/navico_spoke_sample.bin`（新建）、`tests/fixtures/manifest.json`、`tests/test_core.py`
- **三件套交付：**
  1. **编码与外部发包**：`encode_navico_spoke_packet(...)`（8B 帧头 + 多根 24B SpokeHeader + 512×4-bit nibble 距离回波）及 `SET GAIN/RANGE/TX` 下行控制；`tools/hardware_sim.py` 支持 `protocol="marine_spoke"`（含海杂波与航道交叉目标）。
  2. **真协议驱动与夹具**：`MarineSpokeDriver` (`id="marine_spoke"`, `supports_control=True`) 解码完整扫描线矩阵与控制指令发送；`navico_spoke_sample.bin` 含脏字节重同步与多扇区校验纳入 `manifest.json` (`require_scan: true`)。
  3. **SIL 闭环**：`eval_sil.py` 跑通 `marine_spoke` 场景 OSPA/GOSPA 达标收敛。

### Task S3-3：Stage 3 扩展线 2 —— 空管全量 ASTERIX CAT 048 与 ADS-B Mode-S Beast `30005`
- **文件：** `radarscope/core/wire_encoders.py`、`radarscope/drivers/asterix.py`、`radarscope/drivers/adsb.py`、`tools/hardware_sim.py`、`tools/eval_sil.py`、`tests/fixtures/asterix_cat048_full.bin`（新建）、`tests/fixtures/adsb_beast_sample.bin`（新建）、`tests/fixtures/manifest.json`、`tests/test_core.py`
- **三件套交付：**
  1. **编码与外部发包**：`encode_asterix_cat048_block` 补全 FSPEC FRN 1~13（含 `I048/220` ICAO 24-bit、`I048/240` IA5 呼号、`I048/161` 航迹号、`I048/200` 地速与航向）；`encode_adsb_beast_frame` 实现标准 Mode-S Beast `0x1A` 转义二进制帧 + DF17 (ICAO Annex 10 24-bit CRC `0xFFF409` + CPR 位置/速度/呼号)；`hardware_sim.py` 新增 `asterix_cat048`、`adsb_beast`。
  2. **真协议驱动与夹具**：`asterix.py` 完整提取 `tid`/`cls`/`vx`/`vy`；`adsb.py` 新增 Beast 二进制解帧 + 单参考邻近 CPR 解码 + DF17 CRC24 校验，与原有 SBS-1/JSON 兼容共存；两份夹具纳入 `manifest.json`。
  3. **SIL 闭环**：`eval_sil.py` 跑通 `asterix_cat048` 与 `adsb_beast`（WGS84-ENU 投影 + OSPA 收敛）。

### Task S3-4：Stage 3 扩展线 3 —— 外部电子战欺骗注入 SIL、高通量基准与最终发布
- **文件：** `radarscope/core/wire_encoders.py`、`tools/hardware_sim.py`、`tools/eval_sil.py`、`tools/bench.py`、`radarscope/ui/ppi.py`（必要性能微调）、`docs/ROADMAP.md`、`docs/STRUCTURE.md`、`README.md`、`tests/test_core.py`
- **三件套交付：**
  1. **外部电子战欺骗协议注入**：新增多站异步+外部单站欺骗流模式，通过外部 `FusionEngine` + 真实字节/异步帧验证交叉抗欺骗召回与异步外推精度（不再依赖内存直塞）。
  2. **千点级高通量压测**：`tools/bench.py` 与回归测试实测 >= 2000 目标/大扫描矩阵下 `PPIWidget` 与 `BScopeWidget` 渲染耗时。
  3. **全量验证、文档对齐、打包与发布**：全部检查通过，更新便携版 `dist/Lookout/Lookout.exe` 并验证 `--selftest`，更新桌面快捷方式与 GitHub Release。
