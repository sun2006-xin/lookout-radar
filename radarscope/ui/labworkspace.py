"""Page 2：独立仿真与拓展专用工作台（自带完整雷达显控 + 场景/电子战/物理实验室 + HIL 发包）。

设计原则（“仿真做仿真，上位机做上位机”）：
  - 左侧：专属仿真 PPI 环视雷达（支持 Shift+左键直接点放目标）+ 底部切换式 A显/航迹/B显/RD/3D RHI；
  - 右侧：分三页工作台（1. 场景与电子战；2. 实时物理传播与事件；3. 外部协议 HIL 发包联调与拓展槽）；
  - 与 Page 1（纯硬件上位机）完全独立运行，绝不打断或覆盖用户的真实硬件连接。
"""
from __future__ import annotations

import math
import random
import time
from typing import Any

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QKeySequence
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFrame, QGridLayout, QGroupBox,
    QHBoxLayout, QLabel, QPlainTextEdit, QPushButton, QScrollArea,
    QShortcut, QSizePolicy, QSpinBox, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

from ..core import pipeline
from ..core.driver import available_drivers
from ..core.dsp import FmcwConfig, process_iq_cube, synthesize_iq_cube
from ..core.model import Capabilities, RadarFrame, Target
from ..core.sim_physics import RealisticPhysicsConfig, apply_realistic_physics_to_frame
from ..core.sim_targets import ElectronicStation, SCENARIO_PROFILES
from ..core.tracker import Tracker
from .ascope import AScopeWidget
from .bscope import BScopeWidget
from .ppi import PPIWidget
from .rdscope import RDScopeWidget
from .rhiscope import RHIScopeWidget
from .simdialog import SimStationWidget
from .theme import DEFAULT_PALETTE, mono_font
from .tracktable import TrackTable

_TWIN_DRIVERS: tuple[tuple[str, str], ...] = (
    ("sim", "模拟器 · 合成标准雷达 (sim)"),
    ("sim_awr1843", "数字孪生 · TI AWR1843 (77G 车载 FMCW)"),
    ("sim_furuno", "数字孪生 · Furuno FAR-2xx8 (X波段航海)"),
    ("sim_ld2450", "数字孪生 · HLK-LD2450 (24G 室内)"),
    ("sim_ouster", "数字孪生 · Ouster OS1-64 (64线 3D 激光)"),
    ("sim_air_aesa", "数字孪生 · 机载 X 波段 AESA (3D+RD)"),
    ("sim_aesa", "模拟器 · 相控阵 / 脉冲多普勒 (AESA)"),
    ("multi_demo", "多站协同融合 · 6×60° 全向演示"),
    ("raw_adc_lab", "相干中频 FMCW ADC → 1D/2D/3D FFT 实验室"),
)

_SCENARIO_CHOICES: tuple[tuple[str, str, str, str], ...] = (
    ("sim", "patrol", "动态巡逻", "单站常规运动目标 + GO-CFAR + 3D 卡尔曼跟踪"),
    ("sim_furuno", "marine", "海面避碰", "多船只航道会遇 + 海杂波 + 2 km 量程"),
    ("sim_awr1843", "automotive", "车载 77G 交通", "80 m 前向多车道交通流 + OS-CFAR"),
    ("sim_ouster", "drone", "低空无人机 3D", "3D 俯仰 RHI 剖面 + IMM3D 机动滤波"),
    ("sim_aesa", "ew", "电子战对抗", "默认开启箔条/DRFM 等干扰，实时对比烧穿与 CFAR"),
    ("multi_demo", "crossing", "多站协同融合", "多站交叉关联 + 2σ 航迹误差椭圆"),
)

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
    ("raw_adc", "原始 ADC / DCA1000 相干 I/Q (1D/2D FFT)"),
)


class LabWorkspaceWidget(QWidget):
    """Page 2 独立仿真与拓展专用工作台（含专属雷达画布与闭环引擎）。"""

    launchSimRequested = pyqtSignal(str, int, dict)
    stopSimRequested = pyqtSignal()
    simCommandRequested = pyqtSignal(str)
    scenarioLaunchRequested = pyqtSignal(str, str)
    openToolRequested = pyqtSignal(str)
    switchToHostRequested = pyqtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._rng = random.Random(2026)
        self._station = ElectronicStation(seed=2026)
        self._tracker = Tracker()
        self._clutter = pipeline.ClutterMap()
        self._physics_cfg = RealisticPhysicsConfig(enabled=True, swerling_case=1, rain_mmh=0.0, noise_level=0.08)
        self._dsp_cfg = FmcwConfig()
        self._dsp_targets: list[Target] = []
        self._walls: list[tuple[float, float, float, float]] = []
        self._cfar_mode = "auto"

        self._sim_drv = None
        self._sim_caps = Capabilities()
        self._sim_drv_id = "sim"
        self._sim_running = False
        self._last_step_t = time.monotonic()
        self._last_fps_t = time.monotonic()
        self._fps_count = 0
        self._fps_val = 0.0

        self._sim_timer = QTimer(self)
        self._sim_timer.setInterval(50)
        self._sim_timer.timeout.connect(self._step_simulation)

        self._build_ui()
        self._load_twin_driver("sim", "patrol")

    def _build_ui(self) -> None:
        mfont = mono_font(8, bold=True)
        root = QVBoxLayout(self)
        root.setContentsMargins(12, 8, 12, 10)
        root.setSpacing(8)

        # ---- 1. 专属仿真雷达顶部控制条 ----
        ctrl_card = QFrame()
        ctrl_card.setObjectName("panelCard")
        ctrl_lay = QHBoxLayout(ctrl_card)
        ctrl_lay.setContentsMargins(12, 6, 12, 6)
        ctrl_lay.setSpacing(8)

        ctrl_lay.addWidget(QLabel("雷达"))
        self.cb_twin = QComboBox()
        self.cb_twin.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.cb_twin.setMinimumContentsLength(8)
        self.cb_twin.setMinimumWidth(96)
        self.cb_twin.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        for did, dlabel in _TWIN_DRIVERS:
            self.cb_twin.addItem(dlabel, did)
        self.cb_twin.currentIndexChanged.connect(self._on_twin_combo_changed)
        ctrl_lay.addWidget(self.cb_twin, 2)

        ctrl_lay.addWidget(QLabel("场景"))
        self.cb_scenario = QComboBox()
        self.cb_scenario.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.cb_scenario.setMinimumContentsLength(4)
        self.cb_scenario.setMinimumWidth(72)
        self.cb_scenario.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        for _d, sc_id, sc_name, _desc in _SCENARIO_CHOICES:
            self.cb_scenario.addItem(sc_name, sc_id)
        self.cb_scenario.currentIndexChanged.connect(self._on_scenario_combo_changed)
        ctrl_lay.addWidget(self.cb_scenario, 1)

        ctrl_lay.addWidget(QLabel("量程"))
        self.sp_sim_range = QDoubleSpinBox()
        self.sp_sim_range.setRange(0.5, 100000.0)
        self.sp_sim_range.setSingleStep(2.0)
        self.sp_sim_range.setDecimals(1)
        self.sp_sim_range.setValue(10.0)
        self.sp_sim_range.setSuffix(" m")
        self.sp_sim_range.setMinimumWidth(68)
        self.sp_sim_range.valueChanged.connect(self._on_sim_range_changed)
        ctrl_lay.addWidget(self.sp_sim_range)

        self.lbl_sim_fps = QLabel("待机 · 0 目标")
        self.lbl_sim_fps.setObjectName("hintLabel")
        self.lbl_sim_fps.setFont(mfont)
        self.lbl_sim_fps.setMinimumWidth(0)
        self.lbl_sim_fps.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        ctrl_lay.addWidget(self.lbl_sim_fps, 1)

        self.btn_sim_reset = QPushButton("重置")
        self.btn_sim_reset.clicked.connect(self._reset_simulation)
        ctrl_lay.addWidget(self.btn_sim_reset)

        self.btn_sim_toggle = QPushButton("▶ 开始仿真")
        self.btn_sim_toggle.setObjectName("primaryBtn")
        self.btn_sim_toggle.setCheckable(True)
        self.btn_sim_toggle.setChecked(False)
        self.btn_sim_toggle.clicked.connect(self._on_toggle_sim)
        ctrl_lay.addWidget(self.btn_sim_toggle)

        self._space_sc = QShortcut(QKeySequence(Qt.Key_Space), self)
        self._space_sc.setContext(Qt.WidgetWithChildrenShortcut)
        self._space_sc.activated.connect(self.btn_sim_toggle.click)

        root.addWidget(ctrl_card)

        # ---- 2. 左右分栏工作区（左侧专属雷达显示 | 右侧 3 页签实验室台） ----
        main_split = QSplitter(Qt.Horizontal)
        main_split.setChildrenCollapsible(False)

        # 左侧雷达显控区
        left_panel = QWidget()
        lv = QVBoxLayout(left_panel)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.setSpacing(8)

        left_vsplit = QSplitter(Qt.Vertical)
        left_vsplit.setChildrenCollapsible(False)

        ppi_card = QFrame()
        ppi_card.setObjectName("panelCard")
        pl = QVBoxLayout(ppi_card)
        pl.setContentsMargins(6, 6, 6, 6)
        self.sim_ppi = PPIWidget()
        self.sim_ppi.setMinimumSize(280, 280)
        self.sim_ppi.set_empty_hint(
            "仿真雷达已就绪",
            "选择雷达体制与场景后点击右上角「▶ 开始仿真」，\n或直接点击右侧「一键典型仿真场景」按钮立即演练（支持 Shift+左键点放目标）。",
        )
        self.sim_ppi.simTargetInjectRequested.connect(self._on_ppi_inject)
        pl.addWidget(self.sim_ppi)
        left_vsplit.addWidget(ppi_card)

        self.sim_view_tabs = QTabWidget()
        self.sim_view_tabs.setMinimumHeight(175)
        self.sim_ascope = AScopeWidget()
        self.sim_table = TrackTable()
        self.sim_bscope = BScopeWidget()
        self.sim_rd = RDScopeWidget()
        self.sim_rhi = RHIScopeWidget()
        self.sim_view_tabs.addTab(self.sim_ascope, "A 显 (距离回波)")
        self.sim_view_tabs.addTab(self.sim_table, "航迹列表")
        self.sim_view_tabs.addTab(self.sim_bscope, "B 显 (方位-斜距)")
        self.sim_view_tabs.addTab(self.sim_rd, "距离-多普勒")
        self.sim_view_tabs.addTab(self.sim_rhi, "3D 俯仰 RHI")
        left_vsplit.addWidget(self.sim_view_tabs)
        left_vsplit.setStretchFactor(0, 3)
        left_vsplit.setStretchFactor(1, 2)
        left_vsplit.setSizes([430, 210])
        lv.addWidget(left_vsplit, 1)

        # 右侧 3 页签控制实验室
        self.studio_tabs = QTabWidget()
        self.studio_tabs.setMinimumWidth(260)
        self.studio_tabs.addTab(self._build_scene_ew_tab(), "场景与电子战")
        self.studio_tabs.addTab(self._build_physics_events_tab(), "物理与事件注入")
        self.studio_tabs.addTab(self._build_hil_expansion_tab(mfont), "外部协议联调 / 拓展")

        main_split.addWidget(left_panel)
        main_split.addWidget(self.studio_tabs)
        main_split.setStretchFactor(0, 3)
        main_split.setStretchFactor(1, 2)
        main_split.setSizes([740, 480])
        root.addWidget(main_split, 1)

    def _wrap_scroll(self, inner: QWidget) -> QScrollArea:
        sc = QScrollArea()
        sc.setWidgetResizable(True)
        sc.setFrameShape(QFrame.NoFrame)
        sc.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        inner.setAutoFillBackground(False)
        if sc.viewport() is not None:
            sc.viewport().setAutoFillBackground(False)
        sc.setWidget(inner)
        return sc

    def _build_scene_ew_tab(self) -> QScrollArea:
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(10, 10, 10, 10)
        v.setSpacing(10)

        sc_box = QGroupBox("一键典型仿真场景（直接在左侧仿真雷达运行）")
        sg = QGridLayout(sc_box)
        sg.setContentsMargins(10, 14, 10, 10)
        sg.setSpacing(8)
        self.scenario_buttons: list[QPushButton] = []
        for idx, (drv_id, sc_id, title, desc) in enumerate(_SCENARIO_CHOICES):
            btn = QPushButton(title)
            btn.setToolTip(desc)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
            btn.clicked.connect(
                lambda _c=False, d=drv_id, s=sc_id: self.apply_scenario(d, s)
            )
            self.scenario_buttons.append(btn)
            sg.addWidget(btn, idx // 2, idx % 2)
        v.addWidget(sc_box)

        self.ew_panel = SimStationWidget(self._station, range_max=10.0, show_done=False, parent=self)
        self.ew_panel.changed.connect(self._on_ew_panel_changed)
        self.ew_panel.scenarioSelected.connect(lambda sc: self.apply_scenario(self._sim_drv_id, sc))
        self.ew_panel.ewEnvSelected.connect(self._on_ew_env_selected)
        self.ew_panel.jamModeSelected.connect(self._on_jam_selected)
        v.addWidget(self.ew_panel, 1)
        return self._wrap_scroll(page)

    def _build_physics_events_tab(self) -> QScrollArea:
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(10, 10, 10, 10)
        v.setSpacing(10)

        preset_box = QGroupBox("环境复杂度一键预设")
        pl = QHBoxLayout(preset_box)
        pl.setContentsMargins(10, 14, 10, 10)
        pl.setSpacing(8)
        for label, enabled, sw, rain, noise, occ, mp in (
            ("晴空理想", False, 0, 0.0, 0.0, False, False),
            ("城市阴影+多径", True, 1, 2.0, 0.12, True, True),
            ("暴雨强衰高噪", True, 3, 45.0, 0.35, True, True),
        ):
            b = QPushButton(label)
            b.clicked.connect(
                lambda _c=False, e=enabled, s=sw, r=rain, n=noise, o=occ, m=mp:
                self._apply_physics_preset(e, s, r, n, o, m)
            )
            pl.addWidget(b, 1)
        v.addWidget(preset_box)

        phys_box = QGroupBox("物理传播与检测参数（实时作用于当前仿真雷达）")
        pg = QGridLayout(phys_box)
        pg.setContentsMargins(10, 14, 10, 10)
        pg.setSpacing(8)

        self.chk_realistic = QCheckBox("开启 R⁻⁴ / Swerling / 墙体阴影与多径物理")
        self.chk_realistic.setChecked(True)
        self.chk_realistic.toggled.connect(self._sync_local_physics)

        self.cb_swerling = QComboBox()
        self.cb_swerling.addItem("Swerling 0（稳恒 RCS）", 0)
        self.cb_swerling.addItem("Swerling 1（慢起伏）", 1)
        self.cb_swerling.addItem("Swerling 3（快起伏 Gamma）", 3)
        self.cb_swerling.setCurrentIndex(1)
        self.cb_swerling.currentIndexChanged.connect(self._sync_local_physics)

        self.chk_occlusion = QCheckBox("射线墙体遮挡阴影")
        self.chk_occlusion.setChecked(True)
        self.chk_occlusion.toggled.connect(self._sync_local_physics)

        self.chk_multipath = QCheckBox("二跳镜面多径鬼影")
        self.chk_multipath.setChecked(True)
        self.chk_multipath.toggled.connect(self._sync_local_physics)

        self.sp_rain = QDoubleSpinBox()
        self.sp_rain.setRange(0.0, 100.0)
        self.sp_rain.setSingleStep(5.0)
        self.sp_rain.setDecimals(1)
        self.sp_rain.setValue(0.0)
        self.sp_rain.setSuffix(" mm/h")
        self.sp_rain.valueChanged.connect(self._sync_local_physics)

        self.sp_noise = QDoubleSpinBox()
        self.sp_noise.setRange(0.0, 0.8)
        self.sp_noise.setSingleStep(0.05)
        self.sp_noise.setDecimals(2)
        self.sp_noise.setValue(0.08)
        self.sp_noise.valueChanged.connect(self._sync_local_physics)

        self.cb_sim_cfar = QComboBox()
        for ck, ct in (("auto", "GO-CFAR 自适应"), ("os", "OS-CFAR 抗干扰"), ("ca", "CA-CFAR 固定门限")):
            self.cb_sim_cfar.addItem(ct, ck)
        self.cb_sim_cfar.currentIndexChanged.connect(self._sync_local_physics)

        self.chk_clutter_map = QCheckBox("杂波抑制 (ClutterMap)")
        self.chk_clutter_map.toggled.connect(self._on_clutter_map_toggled)

        pg.addWidget(self.chk_realistic, 0, 0, 1, 2)
        pg.addWidget(QLabel("起伏模型"), 1, 0)
        pg.addWidget(self.cb_swerling, 1, 1)
        pg.addWidget(self.chk_occlusion, 2, 0)
        pg.addWidget(self.chk_multipath, 2, 1)
        pg.addWidget(QLabel("降雨强度"), 3, 0)
        pg.addWidget(self.sp_rain, 3, 1)
        pg.addWidget(QLabel("热噪虚警"), 4, 0)
        pg.addWidget(self.sp_noise, 4, 1)
        pg.addWidget(QLabel("CFAR 检测"), 5, 0)
        pg.addWidget(self.cb_sim_cfar, 5, 1)
        pg.addWidget(self.chk_clutter_map, 6, 0, 1, 2)
        pg.setColumnStretch(1, 1)
        v.addWidget(phys_box)

        inj_box = QGroupBox("仿真画布事件与障碍物交互")
        ig = QGridLayout(inj_box)
        ig.setContentsMargins(10, 14, 10, 10)
        ig.setSpacing(8)
        tip = QLabel("提示：可在左侧仿真雷达 PPI 上按住 Shift + 左键，直接在鼠标位置投放运动目标。")
        tip.setObjectName("hintLabel")
        tip.setWordWrap(True)
        b_add_tgt = QPushButton("随机投放闯入目标")
        b_add_tgt.clicked.connect(self._inject_local_target)
        b_add_wall = QPushButton("放置近距墙体障碍")
        b_add_wall.clicked.connect(self._inject_local_wall)
        b_clr = QPushButton("清空自设障碍/目标")
        b_clr.clicked.connect(self._clear_local_injected)
        ig.addWidget(tip, 0, 0, 1, 2)
        ig.addWidget(b_add_tgt, 1, 0)
        ig.addWidget(b_add_wall, 1, 1)
        ig.addWidget(b_clr, 2, 0, 1, 2)
        v.addWidget(inj_box)
        v.addStretch(1)
        return self._wrap_scroll(page)

    def _build_hil_expansion_tab(self, mfont) -> QScrollArea:
        page = QWidget()
        v = QVBoxLayout(page)
        v.setContentsMargins(10, 10, 10, 10)
        v.setSpacing(10)

        hil_box = QGroupBox("外部硬件协议发包台（无真实硬件时测试 Page 1 上位机）")
        hg = QGridLayout(hil_box)
        hg.setContentsMargins(10, 14, 10, 10)
        hg.setSpacing(8)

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
        self.sp_rate.setValue(20.0)
        self.sp_rate.setSuffix(" Hz")

        self.sp_backlash = QDoubleSpinBox()
        self.sp_backlash.setRange(-10.0, 10.0)
        self.sp_backlash.setValue(0.0)
        self.sp_backlash.setSuffix("°")

        self.sp_car_speed = QDoubleSpinBox()
        self.sp_car_speed.setRange(0.0, 20.0)
        self.sp_car_speed.setValue(0.0)
        self.sp_car_speed.setSuffix(" m/s")

        self.btn_launch_sim = QPushButton("启动外部发包台并送往 Page 1")
        self.btn_launch_sim.setObjectName("primaryBtn")
        self.btn_launch_sim.clicked.connect(self._emit_launch)

        self.btn_stop_sim = QPushButton("停止发包台")
        self.btn_stop_sim.clicked.connect(self.stopSimRequested.emit)

        self.lbl_sim_state = QLabel("未启动")
        self.lbl_sim_state.setFont(mfont)
        self.lbl_sim_state.setObjectName("hintLabel")
        self.lbl_sim_state.setWordWrap(True)

        self.btn_back_host = QPushButton("前往 Page 1 查看解析链路 →")
        self.btn_back_host.clicked.connect(self.switchToHostRequested.emit)

        hg.addWidget(QLabel("模拟协议"), 0, 0)
        hg.addWidget(self.cb_protocol, 0, 1, 1, 3)
        hg.addWidget(QLabel("通道"), 1, 0)
        hg.addWidget(self.cb_transport, 1, 1)
        hg.addWidget(QLabel("端口"), 1, 2)
        hg.addWidget(self.sp_port, 1, 3)
        hg.addWidget(QLabel("速率"), 2, 0)
        hg.addWidget(self.sp_rate, 2, 1)
        hg.addWidget(QLabel("回差"), 2, 2)
        hg.addWidget(self.sp_backlash, 2, 3)
        hg.addWidget(QLabel("车速"), 3, 0)
        hg.addWidget(self.sp_car_speed, 3, 1)
        hg.addWidget(self.btn_back_host, 3, 2, 1, 2)
        hg.addWidget(self.btn_launch_sim, 4, 0, 1, 2)
        hg.addWidget(self.btn_stop_sim, 4, 2, 1, 2)
        hg.addWidget(self.lbl_sim_state, 5, 0, 1, 4)
        hg.setColumnStretch(1, 1)
        hg.setColumnStretch(3, 1)
        v.addWidget(hil_box)

        fault_box = QGroupBox("HIL 在线事件与故障脉冲注入（测 Page 1 重同步/看门狗）")
        fg = QGridLayout(fault_box)
        fg.setContentsMargins(10, 14, 10, 10)
        fg.setSpacing(6)

        self.sp_inj_x = QDoubleSpinBox()
        self.sp_inj_x.setRange(-50.0, 50.0)
        self.sp_inj_x.setValue(1.2)
        self.sp_inj_x.setSuffix(" m")
        self.sp_inj_y = QDoubleSpinBox()
        self.sp_inj_y.setRange(0.5, 100.0)
        self.sp_inj_y.setValue(4.2)
        self.sp_inj_y.setSuffix(" m")
        self.sp_inj_vx = QDoubleSpinBox()
        self.sp_inj_vx.setRange(-20.0, 20.0)
        self.sp_inj_vx.setValue(0.35)
        self.sp_inj_vx.setSuffix(" m/s")
        self.sp_inj_vy = QDoubleSpinBox()
        self.sp_inj_vy.setRange(-20.0, 20.0)
        self.sp_inj_vy.setValue(-0.25)
        self.sp_inj_vy.setSuffix(" m/s")

        self.btn_apply_physics = QPushButton("同步物理参数到发包台")
        self.btn_apply_physics.clicked.connect(self._emit_physics_cmd)
        self.btn_inject_target = QPushButton("注入动态目标")
        self.btn_inject_target.clicked.connect(self._emit_inject_target)
        self.btn_inject_clutter = QPushButton("注入强杂波掩体")
        self.btn_inject_clutter.clicked.connect(self._emit_inject_clutter)
        self.btn_inject_crc = QPushButton("注入 5 帧 CRC 错包")
        self.btn_inject_crc.clicked.connect(lambda: self._emit_cmd("INJECT FAULT kind=crc_burst count=5"))
        self.btn_inject_drop = QPushButton("注入 5 帧链路丢包")
        self.btn_inject_drop.clicked.connect(lambda: self._emit_cmd("INJECT FAULT kind=drop_burst count=5"))
        self.btn_inject_stall = QPushButton("模拟断流 2.5s")
        self.btn_inject_stall.clicked.connect(lambda: self._emit_cmd("INJECT FAULT kind=stall sec=2.5"))
        self.btn_clear_injected = QPushButton("清空全部注入")
        self.btn_clear_injected.clicked.connect(lambda: self._emit_cmd("CLEAR INJECTED"))

        self.event_log = QPlainTextEdit()
        self.event_log.setReadOnly(True)
        self.event_log.setMaximumBlockCount(120)
        self.event_log.setFont(mono_font(8))
        self.event_log.setMinimumHeight(72)
        self.event_log.setMaximumHeight(110)
        self.event_log.setPlaceholderText("HIL 控制/故障注入日志…")

        fg.addWidget(QLabel("X"), 0, 0)
        fg.addWidget(self.sp_inj_x, 0, 1)
        fg.addWidget(QLabel("Y"), 0, 2)
        fg.addWidget(self.sp_inj_y, 0, 3)
        fg.addWidget(self.btn_inject_target, 1, 0, 1, 2)
        fg.addWidget(self.btn_inject_clutter, 1, 2, 1, 2)
        fg.addWidget(self.btn_inject_crc, 2, 0, 1, 2)
        fg.addWidget(self.btn_inject_drop, 2, 2, 1, 2)
        fg.addWidget(self.btn_inject_stall, 3, 0, 1, 2)
        fg.addWidget(self.btn_clear_injected, 3, 2, 1, 2)
        fg.addWidget(self.btn_apply_physics, 4, 0, 1, 4)
        fg.addWidget(self.event_log, 5, 0, 1, 4)
        fg.setColumnStretch(1, 1)
        fg.setColumnStretch(3, 1)
        v.addWidget(fault_box)

        dsp_box = QGroupBox("相干 FMCW 中频 ADC → 1D/2D/3D FFT 实验室 (B4)")
        dg = QGridLayout(dsp_box)
        dg.setContentsMargins(10, 14, 10, 10)
        dg.setSpacing(6)
        self.cb_dsp_window = QComboBox()
        for wk, wl in (("hann", "Hann 汉宁窗"), ("blackman", "Blackman 布莱克曼窗"), ("hamming", "Hamming 汉明窗"), ("rect", "Rectangular 矩形窗")):
            self.cb_dsp_window.addItem(wl, wk)
        self.cb_dsp_window.currentIndexChanged.connect(self._sync_dsp_config)

        self.cb_dsp_angle = QComboBox()
        self.cb_dsp_angle.addItem("3D Angle-FFT 波束", "fft")
        self.cb_dsp_angle.addItem("Capon MVDR 超分辨测角", "capon")
        self.cb_dsp_angle.currentIndexChanged.connect(self._sync_dsp_config)

        self.chk_dsp_mti = QCheckBox("静态杂波 MTI 对消")
        self.chk_dsp_mti.setChecked(True)
        self.chk_dsp_mti.toggled.connect(self._sync_dsp_config)

        self.btn_enter_dsp_lab = QPushButton("进入 FMCW ADC → FFT 实时实验室")
        self.btn_enter_dsp_lab.setObjectName("primaryBtn")
        self.btn_enter_dsp_lab.clicked.connect(self._enter_dsp_lab)

        dg.addWidget(QLabel("FFT 窗函数"), 0, 0)
        dg.addWidget(self.cb_dsp_window, 0, 1)
        dg.addWidget(QLabel("空域测角"), 1, 0)
        dg.addWidget(self.cb_dsp_angle, 1, 1)
        dg.addWidget(self.chk_dsp_mti, 2, 0, 1, 2)
        dg.addWidget(self.btn_enter_dsp_lab, 3, 0, 1, 2)
        dg.setColumnStretch(1, 1)
        v.addWidget(dsp_box)

        exp_box = QGroupBox("快捷实验工具与扩展入口")
        ev = QVBoxLayout(exp_box)
        ev.setContentsMargins(10, 14, 10, 10)
        ev.setSpacing(6)
        self.btn_export_sim_snap = QPushButton("保存当前仿真雷达画面截图…")
        self.btn_export_sim_snap.clicked.connect(self._export_sim_snapshot)
        self.btn_open_ew = QPushButton("展开独立电子战参数窗")
        self.btn_open_ew.clicked.connect(lambda: self.openToolRequested.emit("ew"))
        self.btn_open_proto = QPushButton("打开自定义协议逆向 / 解析向导")
        self.btn_open_proto.clicked.connect(lambda: self.openToolRequested.emit("proto_wizard"))
        self.btn_open_mission = QPushButton("打开多参数任务回放与对比实验室")
        self.btn_open_mission.clicked.connect(lambda: self.openToolRequested.emit("mission_compare"))
        for btn in (self.btn_export_sim_snap, self.btn_open_ew, self.btn_open_proto, self.btn_open_mission):
            ev.addWidget(btn)
        v.addWidget(exp_box)
        return self._wrap_scroll(page)

    # ------------------------------------------------------------------ #
    # 独立仿真雷达闭环引擎
    # ------------------------------------------------------------------ #
    def set_palette(self, key: str) -> None:
        """同步雷达色板到 Page 2 专属显示控件。"""
        for w in (self.sim_ppi, self.sim_ascope, self.sim_bscope, self.sim_rd, self.sim_rhi):
            w.set_palette(key)

    def set_page_active(self, active: bool) -> None:
        """切换离开 Page 2 时自动节流暂停后台计时器，切入 Page 2 时仅在已启动状态恢复仿真。"""
        if active and self.btn_sim_toggle.isChecked():
            self._sim_running = True
            self._sim_timer.start()
            self._step_simulation()
        else:
            self._sim_running = False
            self._sim_timer.stop()

    def apply_scenario(self, drv_id: str, sc_id: str, *, auto_start: bool = True) -> None:
        """直接在 Page 2 仿真雷达加载指定数字孪生与战术/物理场景。"""
        prof = SCENARIO_PROFILES.get(sc_id, {})
        want_drv = "raw_adc_lab" if drv_id == "raw_adc_lab" else str(prof.get("sim_driver") or drv_id or "sim")
        self._load_twin_driver(want_drv, sc_id)
        if sc_id == "drone":
            self.sim_view_tabs.setCurrentWidget(self.sim_rhi)
        elif want_drv in ("sim_aesa", "sim_air_aesa", "sim_awr1843", "raw_adc_lab"):
            self.sim_view_tabs.setCurrentWidget(self.sim_rd)
        else:
            self.sim_view_tabs.setCurrentWidget(self.sim_ascope)
        if auto_start and not self.btn_sim_toggle.isChecked():
            self.btn_sim_toggle.setChecked(True)
            self._on_toggle_sim(True)
        self.scenarioLaunchRequested.emit(want_drv, sc_id)

    def _sync_dsp_config(self, *_args) -> None:
        self._dsp_cfg.window = str(self.cb_dsp_window.currentData() or "hann")
        self._dsp_cfg.mti_cancel = bool(self.chk_dsp_mti.isChecked())
        self._dsp_cfg.angle_method = str(self.cb_dsp_angle.currentData() or "fft")
        if self._sim_drv_id == "raw_adc_lab" and self.btn_sim_toggle.isChecked():
            self._step_simulation()

    def _enter_dsp_lab(self) -> None:
        ti = self.cb_twin.findData("raw_adc_lab")
        if ti >= 0 and self.cb_twin.currentIndex() != ti:
            self.cb_twin.blockSignals(True)
            self.cb_twin.setCurrentIndex(ti)
            self.cb_twin.blockSignals(False)
        self.apply_scenario("raw_adc_lab", "patrol", auto_start=True)
        self.sim_view_tabs.setCurrentWidget(self.sim_rd)

    def _export_sim_snapshot(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self,
            "保存仿真雷达画面截图",
            f"lookout-sim-{self._sim_drv_id}.png",
            "PNG 图片 (*.png)",
        )
        if not path:
            return
        ok_save = self.sim_ppi.grab().save(path, "PNG")
        self.append_event_log(f"{'✅ 已保存截图' if ok_save else '❌ 截图保存失败'}: {path}")

    def _on_twin_combo_changed(self) -> None:
        did = str(self.cb_twin.currentData() or "sim")
        sc = str(self.cb_scenario.currentData() or "patrol")
        self._load_twin_driver(did, sc)

    def _on_scenario_combo_changed(self) -> None:
        did = str(self.cb_twin.currentData() or "sim")
        sc = str(self.cb_scenario.currentData() or "patrol")
        self.apply_scenario(did, sc, auto_start=self.btn_sim_toggle.isChecked())

    def _load_twin_driver(self, drv_id: str, sc_id: str) -> None:
        if self._sim_drv is not None:
            try:
                self._sim_drv.close()
            except Exception:
                pass
            self._sim_drv = None

        if drv_id == "raw_adc_lab":
            self._sim_drv_id = "raw_adc_lab"
            self._sync_dsp_config()
            caps = self._dsp_cfg.capabilities(name="相干 FMCW ADC → FFT 实验室", source="sim")
            self._dsp_targets = [
                Target(x=2.1, y=6.2, vx=0.35, vy=1.4, snr=0.92),
                Target(x=-3.0, y=10.4, vx=-0.25, vy=-2.1, snr=0.88),
                Target(x=1.6, y=14.5, vx=0.15, vy=2.6, snr=0.86),
            ]
            prof = SCENARIO_PROFILES.get(sc_id, {})
            rmax = float(caps.range_max)
            self._sim_caps = caps
        else:
            drivers = available_drivers()
            cls = drivers.get(drv_id) or drivers.get("sim")
            if cls is None:
                return
            self._sim_drv_id = str(getattr(cls, "id", drv_id))
            drv = cls()
            try:
                mode = "rhi_3d" if sc_id == "drone" else ("staring" if sc_id == "automotive" else "rotating")
                drv.open(mode=mode)
            except Exception:
                drv.open()
            self._sim_drv = drv
            caps = drv.resolve_capabilities()
            prof = SCENARIO_PROFILES.get(sc_id, {})

            rmax = float(prof.get("range_m", 0.0) or 0.0)
            if rmax <= 0.0:
                rmax = float(getattr(caps, "range_max", 12.0) or 12.0)
            caps.range_max = rmax
            self._sim_caps = caps

        self.sp_sim_range.blockSignals(True)
        self.sp_sim_range.setValue(rmax)
        self.sp_sim_range.blockSignals(False)

        ti = self.cb_twin.findData(self._sim_drv_id)
        if ti >= 0 and self.cb_twin.currentIndex() != ti:
            self.cb_twin.blockSignals(True)
            self.cb_twin.setCurrentIndex(ti)
            self.cb_twin.blockSignals(False)

        si = self.cb_scenario.findData(sc_id)
        if si >= 0 and self.cb_scenario.currentIndex() != si:
            self.cb_scenario.blockSignals(True)
            self.cb_scenario.setCurrentIndex(si)
            self.cb_scenario.blockSignals(False)

        if drv_id == "raw_adc_lab":
            self._station.objects.clear()
            self._station.jam_mode = "none"
        else:
            self._station.set_scenario(sc_id, range_max=rmax)
            jam = str(prof.get("default_jam", "none") or "none")
            self._station.jam_mode = jam
        if hasattr(self, "ew_panel"):
            self.ew_panel.sync_from_station(rmax)

        self._cfar_mode = str(prof.get("cfar_mode", "auto") or "auto")
        ci = self.cb_sim_cfar.findData(self._cfar_mode)
        if ci >= 0:
            self.cb_sim_cfar.blockSignals(True)
            self.cb_sim_cfar.setCurrentIndex(ci)
            self.cb_sim_cfar.blockSignals(False)

        self._tracker = Tracker(
            filter_mode=str(prof.get("filter_mode", "kalman3d")),
            confirm_hits=int(prof.get("confirm_hits", 2)),
            confirm_window=int(prof.get("confirm_window", 3)),
        )
        self._clutter.reset()
        self._tracker.gate_m = float(prof.get("gate_m", max(1.5, rmax * 0.08)))

        for w in (self.sim_ppi, self.sim_ascope, self.sim_bscope, self.sim_rd, self.sim_rhi):
            if hasattr(w, "set_capabilities"):
                w.set_capabilities(caps)
        self.sim_table.configure(caps)
        self.sim_bscope.set_range(rmax)
        self.sim_rhi.set_range(rmax)
        self.sim_ppi.show_cov = bool(prof.get("show_cov", False))
        self.sim_ppi.reset_empty_state()

        self._last_fps_t = time.monotonic()
        self._fps_count = 0
        if self.btn_sim_toggle.isChecked():
            self._step_simulation()
        else:
            self.lbl_sim_fps.setText("待机 · 0 目标")

    def _on_sim_range_changed(self, val: float) -> None:
        rmax = max(0.5, float(val))
        self._sim_caps.range_max = rmax
        if self._sim_drv is not None and hasattr(self._sim_drv, "set_control"):
            try:
                self._sim_drv.set_control(range_max=rmax)
            except Exception:
                pass
        self._tracker.gate_m = max(1.5, min(2500.0, rmax * 0.10))
        self._tracker.merge_m = max(0.6, min(600.0, rmax * 0.025))
        self.sim_ppi.set_capabilities(self._sim_caps)
        self.sim_bscope.set_range(rmax)
        self.sim_rhi.set_range(rmax)
        if hasattr(self, "ew_panel"):
            self.ew_panel.sync_from_station(rmax)

    def _on_toggle_sim(self, running: bool) -> None:
        self._sim_running = bool(running)
        self.btn_sim_toggle.setText("⏸ 暂停仿真" if running else "▶ 开始仿真")
        if running:
            self._last_step_t = time.monotonic()
            self._sim_timer.start()
            self._step_simulation()
        else:
            self._sim_timer.stop()
            if not self.sim_ppi._has_drawn_frame:
                self.lbl_sim_fps.setText("待机 · 0 目标")

    def _reset_simulation(self) -> None:
        did = str(self.cb_twin.currentData() or "sim")
        sc = str(self.cb_scenario.currentData() or "patrol")
        self._walls.clear()
        self._load_twin_driver(did, sc)

    def _on_ew_panel_changed(self) -> None:
        if self.btn_sim_toggle.isChecked():
            self._step_simulation()

    def _on_ew_env_selected(self, env_key: str) -> None:
        self._station.set_ew_environment(env_key, range_max=self._sim_caps.range_max)
        self.ew_panel.sync_from_station(self._sim_caps.range_max)

    def _on_jam_selected(self, jm_key: str) -> None:
        self._station.jam_mode = jm_key
        if jm_key != "none" and not self._station.objects:
            self._station.set_scenario("ew", range_max=self._sim_caps.range_max)
        self.ew_panel.sync_from_station(self._sim_caps.range_max)

    def _apply_physics_preset(
        self, enabled: bool, sw: int, rain: float, noise: float, occ: bool, mp: bool
    ) -> None:
        for w in (self.chk_realistic, self.cb_swerling, self.sp_rain, self.sp_noise, self.chk_occlusion, self.chk_multipath):
            w.blockSignals(True)
        self.chk_realistic.setChecked(enabled)
        idx = self.cb_swerling.findData(sw)
        if idx >= 0:
            self.cb_swerling.setCurrentIndex(idx)
        self.sp_rain.setValue(rain)
        self.sp_noise.setValue(noise)
        self.chk_occlusion.setChecked(occ)
        self.chk_multipath.setChecked(mp)
        for w in (self.chk_realistic, self.cb_swerling, self.sp_rain, self.sp_noise, self.chk_occlusion, self.chk_multipath):
            w.blockSignals(False)
        self._sync_local_physics()

    def _sync_local_physics(self, *_args) -> None:
        self._physics_cfg = RealisticPhysicsConfig(
            enabled=bool(self.chk_realistic.isChecked()),
            swerling_case=int(self.cb_swerling.currentData() or 1),
            occlusion=bool(self.chk_occlusion.isChecked()),
            multipath=bool(self.chk_multipath.isChecked()),
            rain_mmh=float(self.sp_rain.value()),
            noise_level=float(self.sp_noise.value()),
        )
        self._cfar_mode = str(self.cb_sim_cfar.currentData() or "auto")

    def _on_clutter_map_toggled(self, on: bool) -> None:
        self._clutter.enabled = bool(on)
        self._clutter.reset()

    def _on_ppi_inject(self, x_m: float, y_m: float) -> None:
        ang = self._rng.uniform(0.0, 2.0 * math.pi)
        spd = max(0.2, self._sim_caps.range_max * 0.05)
        self._station.inject(x_m, y_m, spd * math.cos(ang), spd * math.sin(ang), 0.92)
        if hasattr(self, "ew_panel"):
            self.ew_panel.sync_from_station(self._sim_caps.range_max)
        self._step_simulation()

    def _inject_local_target(self) -> None:
        rmax = max(2.0, self._sim_caps.range_max)
        r = self._rng.uniform(rmax * 0.2, rmax * 0.75)
        a = self._rng.uniform(-math.pi * 0.7, math.pi * 0.7)
        self._on_ppi_inject(r * math.sin(a), r * math.cos(a))

    def _inject_local_wall(self) -> None:
        rmax = max(2.0, self._sim_caps.range_max)
        r = rmax * 0.42
        a = self._rng.uniform(-0.6, 0.6)
        self._walls.append((r * math.sin(a), r * math.cos(a), 0.0, 0.85))
        self._step_simulation()

    def _clear_local_injected(self) -> None:
        self._walls.clear()
        self._station.objects.clear()
        if hasattr(self, "ew_panel"):
            self.ew_panel.sync_from_station(self._sim_caps.range_max)
        self._step_simulation()

    def _step_simulation(self) -> RadarFrame | None:
        now = time.monotonic()
        dt = max(0.005, min(0.5, now - self._last_step_t))
        self._last_step_t = now
        rmax = self._sim_caps.range_max

        if self._sim_drv_id == "raw_adc_lab":
            for t in self._dsp_targets:
                t.x += t.vx * dt
                t.y += t.vy * dt
                r = math.hypot(t.x, t.y)
                az = abs(math.degrees(math.atan2(t.x, max(1e-3, t.y))))
                if r < 1.8 or r > rmax * 0.92 or az > 52.0:
                    t.vx = -t.vx
                    t.vy = -t.vy
                    t.x = max(-rmax * 0.65, min(rmax * 0.65, t.x))
                    t.y = max(2.2, min(rmax * 0.88, t.y))
            extra = [
                Target(x=obj.x, y=obj.y, vx=obj.vx, vy=obj.vy, snr=obj.amp)
                for obj in self._station.objects
            ]
            clutter_amp = 0.55 if self._walls else 0.35
            noise_lvl = 0.03 + (self._physics_cfg.noise_level * 0.25 if self._physics_cfg.enabled else 0.0)
            cube = synthesize_iq_cube(
                self._dsp_cfg,
                list(self._dsp_targets) + extra,
                snr_noise=noise_lvl,
                clutter_amp=clutter_amp,
            )
            raw_fr = process_iq_cube(
                cube,
                self._dsp_cfg,
                timestamp=now,
                source="相干 FMCW ADC → FFT 实验室",
            )
        else:
            if self._sim_drv is None:
                return None
            raw_fr = self._sim_drv.read()
            if raw_fr is None:
                return None
            if self._station.active():
                raw_fr = self._station.merge_into_frame(
                    raw_fr,
                    self._sim_caps,
                    dt,
                    threshold=0.28,
                    cfar_mode=self._cfar_mode,
                )

        if self._physics_cfg.enabled:
            apply_realistic_physics_to_frame(
                raw_fr,
                self._physics_cfg,
                self._walls,
                self._rng,
                fov_deg=float(getattr(self._sim_caps, "az_fov", 360.0) or 360.0),
                range_max=rmax,
            )

        norm = pipeline.normalize(raw_fr, self._sim_caps, threshold=0.28, cfar_mode=self._cfar_mode)
        if self._clutter.enabled:
            self._clutter.apply(norm)
        tracks = self._tracker.update(norm.targets, dt)

        self.sim_ppi.push_frame(norm, tracks)
        self.sim_ascope.push_frame(norm, norm.meta.get("cfar_envelope"))
        self.sim_bscope.push_frame(norm, tracks)
        self.sim_rd.push_frame(norm)
        self.sim_rhi.push_frame(norm, tracks)
        self.sim_table.refresh(tracks)

        self._fps_count += 1
        el = now - self._last_fps_t
        if el >= 0.5:
            self._fps_val = self._fps_count / el
            self._fps_count = 0
            self._last_fps_t = now
        self.lbl_sim_fps.setText(f"{self._fps_val:.1f} fps · {len(tracks)} 目标")
        return norm

    # ------------------------------------------------------------------ #
    # HIL 外部发包台与主窗口接口保持兼容
    # ------------------------------------------------------------------ #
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
        """同步外部 HIL 发包台状态文本。"""
        self.lbl_sim_state.setText(str(text or "未启动"))
        self.lbl_sim_state.setStyleSheet("color:#16A34A;font-weight:bold;" if running else "")

    def append_event_log(self, text: str) -> None:
        """向事件日志追加记录。"""
        if text:
            self.event_log.appendPlainText(str(text))

    def shutdown(self) -> None:
        """关闭定时器并回收内置仿真驱动句柄。"""
        self._sim_timer.stop()
        if self._sim_drv is not None:
            try:
                self._sim_drv.close()
            except Exception:
                pass
            self._sim_drv = None
