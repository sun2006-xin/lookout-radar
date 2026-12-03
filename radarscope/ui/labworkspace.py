"""Page 2：高保真物理仿真实验室与拓展中心工作区。

与 Page 1（纯嵌入式硬件上位机显控台）彻底解耦：
  - 左侧：外部真实进程级硬件仿真发射台、Swerling/R^-4/遮挡/多径/雨衰在线调控、
          动态目标/杂波/CRC故障/断流事件注入台；
  - 右侧：内置数字孪生与电子战对抗沙盘入口、协议逆向向导/任务重算等高级工具，
          以及面向未来 FMCW ADC->FFT / ROS2 / CAN-FD 插件的拓展接口说明。
"""
from __future__ import annotations

from typing import Any

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox,
    QHBoxLayout, QLabel, QPlainTextEdit, QPushButton, QScrollArea,
    QSizePolicy, QSpinBox, QVBoxLayout, QWidget,
)

from .theme import mono_font

_LAB_PROTOCOLS: tuple[tuple[str, str], ...] = (
    ("ti_mmwave", "TI mmWave TLV (IWR/AWR 系列)"),
    ("ld2450", "海凌科 LD2450 (24G 多目标串口帧)"),
    ("ld19", "思岚/乐动 LD19 (360° 激光扫描)"),
    ("mcu_servo", "MCU 舵机往复扫掠 (AA55 极坐标)"),
    ("mcu_car", "MCU 移动载体+舵机 (Pose + Polar)"),
    ("marine_spoke", "航海 Navico BR24/4G Spoke"),
    ("asterix_cat048", "空管 ASTERIX CAT048 二进制块"),
    ("adsb_beast", "ADS-B Mode-S Beast (TCP 30005)"),
    ("ew_deception", "双站电子战 DRFM 欺骗仿真流"),
)

_DIGITAL_TWIN_SCENARIOS: tuple[tuple[str, str, str, str], ...] = (
    ("sim", "patrol", "标准巡检数字孪生", "通用单站雷达运动目标 + CFAR + 卡尔曼跟踪闭环"),
    ("sim", "marine", "海面多船只与海杂波", "含 CPA/TCPA 会遇评估、海岸杂波与 NMEA 本船导航"),
    ("sim", "automotive", "车载城市场景与运动补偿", "含路牌/护栏静态杂波、迎面会车多普勒与世界稳定"),
    ("sim", "drone", "低空无人机与微多普勒", "高机动小 RCS 旋翼目标探测、防区入侵告警"),
    ("sim_rhi", "drone", "3D 俯仰 RHI 剖面雷达", "距离-方位-俯仰高度三维立体扫描与剖面显示"),
    ("multi_demo", "patrol", "多站融合与协同抗欺骗", "双站异步航迹加权融合、误差Ellipse 与 DRFM 真假判别"),
)


class LabWorkspaceWidget(QWidget):
    """Page 2 仿真实验室与拓展中心主视图。"""

    launchSimRequested = pyqtSignal(str, int, dict)
    stopSimRequested = pyqtSignal()
    simCommandRequested = pyqtSignal(str)
    scenarioLaunchRequested = pyqtSignal(str, str)
    openToolRequested = pyqtSignal(str)
    switchToHostRequested = pyqtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._build_ui()

    def _build_ui(self) -> None:
        mfont = mono_font(8, bold=True)

        content = QWidget()
        root = QVBoxLayout(content)
        root.setContentsMargins(16, 14, 16, 16)
        root.setSpacing(12)

        # ---- 顶部导航与说明横幅 ----
        banner = QWidget()
        banner_lay = QHBoxLayout(banner)
        banner_lay.setContentsMargins(0, 0, 0, 0)
        banner_lay.setSpacing(12)

        title_col = QVBoxLayout()
        title_col.setSpacing(2)
        lbl_title = QLabel("仿真实验室与算法拓展中心")
        lbl_title.setStyleSheet("font-size:16px;font-weight:bold;")
        lbl_sub = QLabel(
            "左栏负责真实字节流外部硬件仿真（支持 R⁻⁴ 传播衰减、Swerling 起伏、射线遮挡、二跳多径与在线故障注入）；"
            "右栏集中管理内置数字孪生、电子战沙盘与扩展工具。"
        )
        lbl_sub.setObjectName("hintLabel")
        lbl_sub.setWordWrap(True)
        title_col.addWidget(lbl_title)
        title_col.addWidget(lbl_sub)

        self.btn_back_host = QPushButton("前往上位机监控页 →")
        self.btn_back_host.setObjectName("primaryBtn")
        self.btn_back_host.setMinimumWidth(148)
        self.btn_back_host.clicked.connect(self.switchToHostRequested.emit)

        banner_lay.addLayout(title_col, 1)
        banner_lay.addWidget(self.btn_back_host, 0, Qt.AlignVCenter)
        root.addWidget(banner)

        # ---- 双栏主体 Grid ----
        cols = QHBoxLayout()
        cols.setSpacing(14)

        left_col = QVBoxLayout()
        left_col.setSpacing(12)
        left_col.addWidget(self._build_hw_sim_group(mfont))
        left_col.addWidget(self._build_physics_group())
        left_col.addWidget(self._build_injector_group())
        left_col.addStretch(1)

        right_col = QVBoxLayout()
        right_col.setSpacing(12)
        right_col.addWidget(self._build_digital_twin_group())
        right_col.addWidget(self._build_tools_and_slots_group())
        right_col.addStretch(1)

        cols.addLayout(left_col, 3)
        cols.addLayout(right_col, 2)
        root.addLayout(cols, 1)

        scroll = QScrollArea(self)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setWidget(content)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addWidget(scroll)

    def _build_hw_sim_group(self, mfont) -> QGroupBox:
        box = QGroupBox("1. 外部硬件在环发包台（真实 Socket 字节流驱动上位机）")
        g = QGridLayout(box)
        g.setContentsMargins(12, 16, 12, 12)
        g.setSpacing(8)

        self.cb_protocol = QComboBox()
        for pid, plabel in _LAB_PROTOCOLS:
            self.cb_protocol.addItem(plabel, pid)

        self.cb_transport = QComboBox()
        self.cb_transport.addItem("TCP 服务端", "tcp")
        self.cb_transport.addItem("UDP 数据报", "udp")

        self.sp_port = QSpinBox()
        self.sp_port.setRange(1024, 65535)
        self.sp_port.setValue(9100)

        self.sp_rate = QDoubleSpinBox()
        self.sp_rate.setRange(1.0, 100.0)
        self.sp_rate.setSingleStep(5.0)
        self.sp_rate.setDecimals(1)
        self.sp_rate.setValue(20.0)
        self.sp_rate.setSuffix(" Hz")

        self.sp_backlash = QDoubleSpinBox()
        self.sp_backlash.setRange(-10.0, 10.0)
        self.sp_backlash.setSingleStep(0.5)
        self.sp_backlash.setDecimals(1)
        self.sp_backlash.setValue(0.0)
        self.sp_backlash.setSuffix("°")

        self.sp_car_speed = QDoubleSpinBox()
        self.sp_car_speed.setRange(0.0, 20.0)
        self.sp_car_speed.setSingleStep(0.5)
        self.sp_car_speed.setDecimals(1)
        self.sp_car_speed.setValue(0.0)
        self.sp_car_speed.setSuffix(" m/s")

        self.chk_realistic = QCheckBox("开启高保真雷达物理引擎 (R⁻⁴ / Swerling / 墙体遮挡 / 多径鬼影)")
        self.chk_realistic.setChecked(True)

        self.btn_launch_sim = QPushButton("启动仿真并接入上位机")
        self.btn_launch_sim.setObjectName("primaryBtn")
        self.btn_launch_sim.clicked.connect(self._emit_launch)

        self.btn_stop_sim = QPushButton("停止仿真台")
        self.btn_stop_sim.clicked.connect(self.stopSimRequested.emit)

        self.lbl_sim_state = QLabel("未启动")
        self.lbl_sim_state.setFont(mfont)
        self.lbl_sim_state.setObjectName("hintLabel")
        self.lbl_sim_state.setWordWrap(True)

        g.addWidget(QLabel("模拟协议"), 0, 0)
        g.addWidget(self.cb_protocol, 0, 1, 1, 3)
        g.addWidget(QLabel("传输通道"), 1, 0)
        g.addWidget(self.cb_transport, 1, 1)
        g.addWidget(QLabel("端口"), 1, 2)
        g.addWidget(self.sp_port, 1, 3)

        g.addWidget(QLabel("发包率"), 2, 0)
        g.addWidget(self.sp_rate, 2, 1)
        g.addWidget(QLabel("舵机回差"), 2, 2)
        g.addWidget(self.sp_backlash, 2, 3)

        g.addWidget(QLabel("载体速度"), 3, 0)
        g.addWidget(self.sp_car_speed, 3, 1)
        g.addWidget(self.chk_realistic, 3, 2, 1, 2)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(8)
        btn_row.addWidget(self.btn_launch_sim, 2)
        btn_row.addWidget(self.btn_stop_sim, 1)
        g.addLayout(btn_row, 4, 0, 1, 4)
        g.addWidget(self.lbl_sim_state, 5, 0, 1, 4)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(3, 1)
        return box

    def _build_physics_group(self) -> QGroupBox:
        box = QGroupBox("2. 在线雷达传播物理与环境噪声控制")
        g = QGridLayout(box)
        g.setContentsMargins(12, 16, 12, 12)
        g.setSpacing(8)

        self.cb_swerling = QComboBox()
        self.cb_swerling.addItem("Swerling 0（稳恒点目标 RCS）", 0)
        self.cb_swerling.addItem("Swerling 1（扫描间指数慢起伏）", 1)
        self.cb_swerling.addItem("Swerling 3（四自由度 Gamma 起伏）", 3)
        self.cb_swerling.setCurrentIndex(1)

        self.chk_occlusion = QCheckBox("射线墙体遮挡阴影")
        self.chk_occlusion.setChecked(True)
        self.chk_multipath = QCheckBox("墙面二跳多径鬼影")
        self.chk_multipath.setChecked(True)

        self.sp_rain = QDoubleSpinBox()
        self.sp_rain.setRange(0.0, 100.0)
        self.sp_rain.setSingleStep(5.0)
        self.sp_rain.setDecimals(1)
        self.sp_rain.setValue(0.0)
        self.sp_rain.setSuffix(" mm/h")

        self.sp_noise = QDoubleSpinBox()
        self.sp_noise.setRange(0.0, 0.8)
        self.sp_noise.setSingleStep(0.05)
        self.sp_noise.setDecimals(2)
        self.sp_noise.setValue(0.12)

        self.btn_apply_physics = QPushButton("实时下发物理环境参数")
        self.btn_apply_physics.clicked.connect(self._emit_physics_cmd)

        g.addWidget(QLabel("RCS 起伏模型"), 0, 0)
        g.addWidget(self.cb_swerling, 0, 1, 1, 3)
        g.addWidget(self.chk_occlusion, 1, 0, 1, 2)
        g.addWidget(self.chk_multipath, 1, 2, 1, 2)
        g.addWidget(QLabel("降雨强度"), 2, 0)
        g.addWidget(self.sp_rain, 2, 1)
        g.addWidget(QLabel("热噪虚警系数"), 2, 2)
        g.addWidget(self.sp_noise, 2, 3)
        g.addWidget(self.btn_apply_physics, 3, 0, 1, 4)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(3, 1)
        return box

    def _build_injector_group(self) -> QGroupBox:
        box = QGroupBox("3. 硬件事件与故障脉冲注入（即时生效）")
        g = QGridLayout(box)
        g.setContentsMargins(12, 16, 12, 12)
        g.setSpacing(8)

        def _spin(lo: float, hi: float, val: float, step: float, suf: str) -> QDoubleSpinBox:
            sp = QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setValue(val)
            sp.setSingleStep(step)
            sp.setDecimals(2)
            sp.setSuffix(suf)
            return sp

        self.sp_inj_x = _spin(-50.0, 50.0, 1.2, 0.5, " m")
        self.sp_inj_y = _spin(0.5, 100.0, 4.2, 0.5, " m")
        self.sp_inj_vx = _spin(-20.0, 20.0, 0.35, 0.1, " m/s")
        self.sp_inj_vy = _spin(-20.0, 20.0, -0.25, 0.1, " m/s")

        self.btn_inject_target = QPushButton("注入动态目标")
        self.btn_inject_target.clicked.connect(self._emit_inject_target)
        self.btn_inject_clutter = QPushButton("注入强杂波掩体")
        self.btn_inject_clutter.clicked.connect(self._emit_inject_clutter)

        self.btn_inject_crc = QPushButton("注入 5 帧 CRC 错包")
        self.btn_inject_crc.clicked.connect(
            lambda: self._emit_cmd("INJECT FAULT kind=crc_burst count=5")
        )
        self.btn_inject_drop = QPushButton("注入 5 帧链路丢包")
        self.btn_inject_drop.clicked.connect(
            lambda: self._emit_cmd("INJECT FAULT kind=drop_burst count=5")
        )
        self.btn_inject_stall = QPushButton("模拟断流 2.5s（触发看门狗）")
        self.btn_inject_stall.clicked.connect(
            lambda: self._emit_cmd("INJECT FAULT kind=stall sec=2.5")
        )
        self.btn_clear_injected = QPushButton("清空全部注入事件")
        self.btn_clear_injected.clicked.connect(lambda: self._emit_cmd("CLEAR INJECTED"))

        self.event_log = QPlainTextEdit()
        self.event_log.setReadOnly(True)
        self.event_log.setMaximumBlockCount(150)
        self.event_log.setFont(mono_font(8))
        self.event_log.setMinimumHeight(88)
        self.event_log.setMaximumHeight(130)
        self.event_log.setPlaceholderText("事件注入与仿真指令时序日志…")

        g.addWidget(QLabel("目标 X"), 0, 0)
        g.addWidget(self.sp_inj_x, 0, 1)
        g.addWidget(QLabel("目标 Y"), 0, 2)
        g.addWidget(self.sp_inj_y, 0, 3)
        g.addWidget(QLabel("速度 Vx"), 1, 0)
        g.addWidget(self.sp_inj_vx, 1, 1)
        g.addWidget(QLabel("速度 Vy"), 1, 2)
        g.addWidget(self.sp_inj_vy, 1, 3)

        g.addWidget(self.btn_inject_target, 2, 0, 1, 2)
        g.addWidget(self.btn_inject_clutter, 2, 2, 1, 2)
        g.addWidget(self.btn_inject_crc, 3, 0, 1, 2)
        g.addWidget(self.btn_inject_drop, 3, 2, 1, 2)
        g.addWidget(self.btn_inject_stall, 4, 0, 1, 2)
        g.addWidget(self.btn_clear_injected, 4, 2, 1, 2)
        g.addWidget(self.event_log, 5, 0, 1, 4)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(3, 1)
        return box

    def _build_digital_twin_group(self) -> QGroupBox:
        box = QGroupBox("4. 内置雷达数字孪生场景（无需外接设备）")
        v = QVBoxLayout(box)
        v.setContentsMargins(12, 16, 12, 12)
        v.setSpacing(8)

        hint = QLabel("适合算法对比、电子战演练与教学演示；点击任一场景将自动加载对应虚拟驱动并接入显控。")
        hint.setObjectName("hintLabel")
        hint.setWordWrap(True)
        v.addWidget(hint)

        self.scenario_buttons: list[QPushButton] = []
        grid = QGridLayout()
        grid.setSpacing(8)
        for idx, (drv_id, sc_id, title, desc) in enumerate(_DIGITAL_TWIN_SCENARIOS):
            btn = QPushButton(title)
            btn.setToolTip(desc)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
            btn.clicked.connect(
                lambda _c=False, d=drv_id, s=sc_id: self.scenarioLaunchRequested.emit(d, s)
            )
            self.scenario_buttons.append(btn)
            grid.addWidget(btn, idx // 2, idx % 2)
        v.addLayout(grid)
        return box

    def _build_tools_and_slots_group(self) -> QGroupBox:
        box = QGroupBox("5. 高级调试工具与未来模块拓展槽")
        v = QVBoxLayout(box)
        v.setContentsMargins(12, 16, 12, 12)
        v.setSpacing(8)

        self.btn_open_ew = QPushButton("打开电子战与干扰注入控制台")
        self.btn_open_ew.clicked.connect(lambda: self.openToolRequested.emit("ew"))
        self.btn_open_proto = QPushButton("打开通用协议逆向 / 解析向导")
        self.btn_open_proto.clicked.connect(lambda: self.openToolRequested.emit("proto_wizard"))
        self.btn_open_mission = QPushButton("打开多参数任务回放与对比实验室")
        self.btn_open_mission.clicked.connect(lambda: self.openToolRequested.emit("mission_compare"))

        for btn in (self.btn_open_ew, self.btn_open_proto, self.btn_open_mission):
            v.addWidget(btn)

        slot_lbl = QLabel(
            "拓展接口预留（架构可扩展层）：\n"
            "• FMCW 原始 ADC/IF 中频 -> 1D Range-FFT -> 2D Doppler-FFT 处理管线槽位\n"
            "• 自定义硬件驱动插件热发现（plugins/*.py）与 ROS 2 / Foxglove MCAP 导出桥\n"
            "• 多雷达时间同步融合与实车 CAN-FD / NMEA-0183 惯导扩展口"
        )
        slot_lbl.setObjectName("hintLabel")
        slot_lbl.setWordWrap(True)
        v.addWidget(slot_lbl)
        return box

    def _build_launch_opts(self) -> dict[str, Any]:
        return {
            "transport": str(self.cb_transport.currentData() or "tcp"),
            "rate_hz": float(self.sp_rate.value()),
            "backlash_deg": float(self.sp_backlash.value()),
            "car_speed": float(self.sp_car_speed.value()),
            "realistic": bool(self.chk_realistic.isChecked()),
            "rain_mmh": float(self.sp_rain.value()),
            "noise_level": float(self.sp_noise.value()),
            "swerling_case": int(self.cb_swerling.currentData() or 1),
        }

    def _emit_launch(self) -> None:
        proto = str(self.cb_protocol.currentData() or "ti_mmwave")
        port = int(self.sp_port.value())
        self.launchSimRequested.emit(proto, port, self._build_launch_opts())

    def _emit_physics_cmd(self) -> None:
        cmd = (
            f"SET PHYSICS enabled={1 if self.chk_realistic.isChecked() else 0} "
            f"swerling={int(self.cb_swerling.currentData() or 1)} "
            f"occlusion={1 if self.chk_occlusion.isChecked() else 0} "
            f"multipath={1 if self.chk_multipath.isChecked() else 0} "
            f"rain={self.sp_rain.value():.1f} "
            f"noise={self.sp_noise.value():.2f}"
        )
        self._emit_cmd(cmd)

    def _emit_inject_target(self) -> None:
        cmd = (
            f"INJECT TARGET x={self.sp_inj_x.value():.2f} y={self.sp_inj_y.value():.2f} "
            f"vx={self.sp_inj_vx.value():.2f} vy={self.sp_inj_vy.value():.2f} rcs=0.95"
        )
        self._emit_cmd(cmd)

    def _emit_inject_clutter(self) -> None:
        cmd = (
            f"INJECT CLUTTER x={self.sp_inj_x.value():.2f} "
            f"y={self.sp_inj_y.value():.2f} rcs=0.80"
        )
        self._emit_cmd(cmd)

    def _emit_cmd(self, cmd: str) -> None:
        self.append_event_log(f"> {cmd}")
        self.simCommandRequested.emit(cmd)

    def set_sim_status(self, text: str, running: bool = False) -> None:
        """同步外部仿真台状态文本与配色。"""
        self.lbl_sim_state.setText(str(text or "未启动"))
        self.lbl_sim_state.setStyleSheet("color:#16A34A;font-weight:bold;" if running else "")

    def append_event_log(self, text: str) -> None:
        """向事件注入日志追加记录。"""
        if text:
            self.event_log.appendPlainText(str(text))
