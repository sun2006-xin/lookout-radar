# 双页面雷达上位机与真实物理事件仿真实施计划

> **面向 AI 代理的工作者：** 按任务顺序执行（TDD 先写失败测试或先做精确契约验证），每完成一个独立任务后跑单测验证并 commit，全部结束后运行完整回归与 `windows-mcp` 实机桌面端到端测试。

**目标：** 把 Lookout 升级为“第 1 页强专业嵌入式雷达上位机 + 第 2 页真实物理仿真实验室与拓展中心”双页面架构，并补齐硬件在环物理引擎（$R^{-4}$ 衰减 / Swerling 起伏 / 墙体射线遮挡 / 多径鬼影 / 热噪虚警 / 降雨衰减）与实时动态事件注入（目标/杂波/CRC 错帧/回差/车速）。

**架构：** 物理建模放进纯 NumPy 的 `radarscope/core/sim_physics.py`；命令解析在 `radarscope/core/wire_encoders.py`；外部发包台在 `tools/hardware_sim.py`；第 1 页控制台加强在 `radarscope/ui/linkconsole.py`；第 2 页独立工作台封装在 `radarscope/ui/labworkspace.py`；`MainWindow` 通过顶层切换栏 + `QStackedWidget` 无缝承载两页并保持 `controllers.py` 托管子进程控制通路。

**技术栈：** Python 3.11+、NumPy、PyQt5、PyInstaller、GitHub Actions、`windows-mcp`。

**规格：** [2026-12-03-two-page-host-architecture-design.md](file:///d:/workbudy/2026-11-25-19-11-27/radarscope/docs/superpowers/specs/2026-12-03-two-page-host-architecture-design.md)

## 全局约束

1. **严格分层 AST 门禁**：`radarscope/core/` 绝对零 `PyQt5` 导入；`radarscope/ui/` 绝对零 `serial` 与 `struct.unpack`。
2. **既有回归零破坏**：保留 `eval_sil.py` 基准兼容性（`HardwareSimServer(..., realistic_physics=False)` 默认兼容既有精度门禁；UI 拉起默认 `realistic_physics=True` 或 `--realistic` 开启真实物理）；保留 `MainWindow` 既有可测属性（`dock_scope`, `dock_link`, `dock_ew`, `dock_zones`, `dock_near`, `link_console`, `src_combo`, `drv_combo`）。
3. **打包态一致性**：修改 `radarscope/` 后同步用 `installer/Lookout.spec` 重打包 `dist/Lookout/Lookout.exe`，验证 `--selftest` 与 `--hardware-sim`。

## 审查重点（Review Focus）

1. **多径与遮挡在无墙体协议（如 `ld2450` / `asterix`）下不得崩溃或误遮挡目标。**
2. **`INJECT TARGET / CLUTTER / FAULT` 传入 NaN / Inf / 越界参数时必须返回清晰 error，不得阻塞或崩掉 `HardwareSimServer` 主发包线程。**
3. **`crc_burst` 故障注入完成后必须自动恢复正常帧流，且第 1 页断流/错帧看门狗能恢复绿灯状态。**
4. **切到第 2 页操作或注入事件时，不得意外断开正在运行第 1 页监听的真实/仿真连接；切回第 1 页画面立即同步。**
5. **窄窗口（`330 px` 停靠区 / `1280×760` 笔记本）与无字体 CI 环境下零水平截断、零按钮重叠。**

---

### 任务 1：真实物理仿真内核 + 命令解析 + `HardwareSimServer` 事件注入

**文件：**
- 创建：`radarscope/core/sim_physics.py`
- 修改：`radarscope/core/wire_encoders.py`（`_parse_text_command` 增加 `kv` 字符串键值字典，解析 `INJECT` / `SET PHYSICS`）
- 修改：`tools/hardware_sim.py`（接入 `sim_physics`、动态目标/杂波/CRC 错帧故障队列、`--realistic` 参数）
- 测试：`tests/test_core.py`（`test_realistic_sim_physics_and_event_injection`）

- [ ] 编写 `sim_physics.py` 单元测试与 `HardwareSimServer` 动态事件注入 + `crc_burst` 测试断言（确认遮挡、`R^-4` / Swerling、多径鬼影、`INJECT TARGET/CLUTTER/FAULT` 与 NaN 防护）。
- [ ] 实现 `radarscope/core/sim_physics.py`（`RealisticPhysicsConfig`, `ray_occluded_by_walls`, `multipath_ghost_scatterers`, `radar_eq_swerling_energy`, `sample_thermal_false_alarms`, `apply_sensor_noise`）。
- [ ] 扩展 `wire_encoders.py` 的 `_parse_text_command` 导出 `kv` 文本键值对并保持现有指令 100% 兼容。
- [ ] 在 `tools/hardware_sim.py` 支持 `realistic_physics`、`_injected_targets`、`_injected_clutter`、`_fault_crc_remaining`、`SET BACKLASH/CAR_SPEED/PHYSICS`、`INJECT TARGET/CLUTTER/FAULT`、`CLEAR INJECTED` 与 `--realistic`。
- [ ] 运行单元与 SIL 检查通过并 commit。

### 任务 2：第 1 页强大专业上位机增强（看门狗 + 一键抓包 + 导出）

**文件：**
- 修改：`radarscope/ui/linkconsole.py`
- 修改：`radarscope/ui/controllers.py`
- 测试：`tests/test_core.py`

- [ ] 在 `LinkConsoleWidget` 增加链路看门狗状态徽章（在线 FPS / `>1.5s` 断流告警 / 错帧重同步提示）、一键 `.bin` 原始字节抓包录制按钮（直接调控制器 `recordRawRequested`）与一键导出航迹 CSV/JSON 按钮（`exportTracksRequested`），保持 330px 无裁切。
- [ ] 在 `controllers.py` 实现真实字节流 `.bin` 抓包启停状态联动与心跳定时检测更新（无数据超时显式黄灯警告，来帧自动复绿）。
- [ ] 运行单测并 commit。

### 任务 3：第 2 页 `仿真实验室与拓展中心` 组件 (`LabWorkspaceWidget`)

**文件：**
- 创建：`radarscope/ui/labworkspace.py`
- 测试：`tests/test_core.py`

- [ ] 实现 `LabWorkspaceWidget`（纯界面组件，零 `serial` 与 `struct.unpack`）：
  - 左栏：外部发包台协议/端口配置、一键“启动并接入第 1 页”、物理真实性开关与参数调节（Swerling / 遮挡 / 多径 / 热噪 / 降雨 / 回差 / 车速）、实时事件注入按钮（目标/墙体/`crc_burst`/丢包/清除）与命令回执日志；
  - 右栏：数字孪生高保真驱动快速体验卡 + 场景预设按钮 + 航海/空管/未来基带 `ADC→FFT` 扩展槽位。
- [ ] 编写 `LabWorkspaceWidget` 无头渲染、信号与交互单元测试并跑通 commit。

### 任务 4：主窗口双页面集成（顶层切换条 + 上下文工具栏 + `send_hardware_sim_command`）

**文件：**
- 修改：`radarscope/ui/mainwindow.py`
- 修改：`radarscope/ui/controllers.py`
- 测试：`tests/test_core.py`

- [ ] 在 `controllers.py` 新增 `send_hardware_sim_command(cmd_line: str) -> bool`（向托管外部 `HardwareSimServer` 发送 TCP/UDP 控制报文并处理短超时/异常日志）。
- [ ] 在 `mainwindow.py` 落地顶部双页面切换条（`📡 嵌入式雷达上位机` ⇄ `🧪 仿真实验室与拓展中心`）+ `QStackedWidget`：
  - 默认落地第 1 页，只暴露硬件/回放链路工具（隐藏内置场景混淆项）；
  - 切第 2 页呈现 `LabWorkspaceWidget`（可与电子战控制台无缝交互），并通过信号一键启动 `--realistic` 外部发包台并跳连第 1 页；
  - 所有已有测试引用属性保持完整。
- [ ] 编写双页面切换、事件下发贯通、数据状态标示、AST 门禁测试并跑通 commit。

### 任务 5：全量回归、文档更新、重打包与 `windows-mcp` 实机桌面操控验证

**文件：**
- 修改：`docs/ROADMAP.md`、`docs/STRUCTURE.md`、`docs/ARCHITECTURE.md`（如有新增模块同步）
- 重打包：`dist/Lookout/`

- [ ] 运行 `.venv\Scripts\python.exe tools\check.py`、`tools/eval_sil.py`、`tools/bench.py` 全绿通过。
- [ ] 重打包 `dist/Lookout/Lookout.exe` 并验证 `--selftest` 与 `--hardware-sim --realistic`。
- [ ] 启动打包后的桌面 `Lookout.exe`，**调用 `windows-mcp`（`App` / `Snapshot` / `Screenshot` / `Click` / `Type`）**实机点验双页面、无硬件仿真推流、事件注入、回差标定消重影、错帧恢复并核查截图无错位遮挡。
- [ ] 更新 release 压缩包并提交清理收尾。
