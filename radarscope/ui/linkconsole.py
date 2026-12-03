"""链路与 MCU 协议控制台 Dock 组件。

集中提供外部硬件仿真发射台启停、实时链路遥测、当前帧解包语义树、
MCU/雷达 TX 指令下发与舵机回差/车载坐标系微调，严格与底层串口/解包隔离。
"""
from __future__ import annotations

from typing import Any

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMessageBox, QPlainTextEdit,
    QPushButton, QScrollArea, QSizePolicy, QSpinBox, QTreeWidget, QTreeWidgetItem,
    QVBoxLayout, QWidget,
)

from ..core.calibration import SweepCalib
from .theme import mono_font

_SIM_PROTOCOLS: tuple[tuple[str, str], ...] = (
    ("ti_mmwave", "TI mmWave TLV (ti_mmwave)"),
    ("ld2450", "海凌科 LD2450 (ld2450)"),
    ("ld19", "思岚/乐动 LD19 (ld19)"),
    ("mcu_servo", "MCU 舵机扫掠 (mcu_servo)"),
    ("mcu_car", "MCU 小车位姿 (mcu_car)"),
    ("marine_spoke", "航海 Navico Spoke (marine_spoke)"),
    ("asterix_cat048", "空管 ASTERIX CAT048"),
    ("adsb_beast", "ADS-B Mode-S Beast"),
    ("raw_adc", "原始 ADC / DCA1000 I/Q (raw_adc)"),
)

_QUICK_CMDS: tuple[tuple[str, bytes], ...] = (
    ("sensorStart", b"sensorStart\n"),
    ("sensorStop", b"sensorStop\n"),
    ("Gain 1.5", b"SET GAIN 1.5\n"),
)


def _format_rate(rx_bps: float) -> str:
    val = max(0.0, float(rx_bps))
    if val >= 1024.0 * 1024.0:
        return f"{val / (1024.0 * 1024.0):.2f} MB/s"
    if val >= 1024.0:
        return f"{val / 1024.0:.1f} KB/s"
    return f"{val:.0f} B/s"


def _format_scalar(val: Any) -> str:
    if isinstance(val, float):
        return f"{val:.4g}"
    if isinstance(val, (list, tuple)):
        if len(val) <= 6:
            return "[" + ", ".join(_format_scalar(x) for x in val) + "]"
        return f"[{len(val)} items]"
    return str(val)


def _add_meta_items(parent: QTreeWidget | QTreeWidgetItem, data: dict[str, Any]) -> None:
    for key in sorted(data.keys()):
        if str(key).startswith("_"):
            continue
        val = data[key]
        if isinstance(val, dict):
            node = QTreeWidgetItem(parent, [str(key), f"({len(val)} 字段)"])
            _add_meta_items(node, val)
            node.setExpanded(True)
        elif isinstance(val, (list, tuple)) and len(val) > 8:
            QTreeWidgetItem(parent, [str(key), f"[{len(val)} 项]"])
        else:
            QTreeWidgetItem(parent, [str(key), _format_scalar(val)])


class LinkConsoleWidget(QWidget):
    """右侧停靠链路与 MCU 协议控制台（紧凑防截断设计）。"""

    sendRequested = pyqtSignal(bytes)
    calibChanged = pyqtSignal(object, bool)
    simLaunchRequested = pyqtSignal(str, int)
    simStopRequested = pyqtSignal()
    recordRawRequested = pyqtSignal(bool)
    exportTracksRequested = pyqtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        mfont = mono_font(8, bold=True)

        # ---- 1. 链路与硬件仿真器控制条 ----
        self.sim_box = QGroupBox("硬件仿真发射台")
        sim_box = self.sim_box
        sg = QGridLayout(sim_box)
        sg.setContentsMargins(8, 12, 8, 8)
        sg.setSpacing(6)

        self.cb_sim_proto = QComboBox()
        self.cb_sim_proto.setMinimumWidth(80)
        self.cb_sim_proto.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.cb_sim_proto.setMinimumContentsLength(6)
        self.cb_sim_proto.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        for pid, plabel in _SIM_PROTOCOLS:
            self.cb_sim_proto.addItem(plabel, pid)

        self.sp_sim_port = QSpinBox()
        self.sp_sim_port.setRange(1, 65535)
        self.sp_sim_port.setValue(9100)
        self.sp_sim_port.setMinimumWidth(56)
        self.sp_sim_port.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)

        self.btn_sim_start = QPushButton("启动仿真台")
        self.btn_sim_start.setObjectName("primaryBtn")
        self.btn_sim_start.setMinimumWidth(64)
        self.btn_sim_start.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_sim_start.clicked.connect(self._emit_sim_launch)

        self.btn_sim_stop = QPushButton("停止")
        self.btn_sim_stop.setMinimumWidth(44)
        self.btn_sim_stop.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_sim_stop.clicked.connect(self.simStopRequested.emit)

        self.lbl_sim_state = QLabel("未启动")
        self.lbl_sim_state.setObjectName("hintLabel")
        self.lbl_sim_state.setWordWrap(True)
        self.lbl_sim_state.setMinimumWidth(0)
        self.lbl_sim_state.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Minimum)

        sg.addWidget(QLabel("协议"), 0, 0)
        sg.addWidget(self.cb_sim_proto, 0, 1, 1, 2)
        sg.addWidget(QLabel("端口"), 1, 0)
        sg.addWidget(self.sp_sim_port, 1, 1, 1, 2)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(6)
        btn_row.addWidget(self.btn_sim_start, 2)
        btn_row.addWidget(self.btn_sim_stop, 1)
        sg.addLayout(btn_row, 2, 0, 1, 3)
        sg.addWidget(self.lbl_sim_state, 3, 0, 1, 3)
        sg.setColumnStretch(1, 1)
        sg.setColumnStretch(2, 1)

        # ---- 2. 实时链路遥测卡 ----
        tele_box = QGroupBox("实时链路遥测")
        tg = QGridLayout(tele_box)
        tg.setContentsMargins(8, 12, 8, 8)
        tg.setSpacing(6)

        self.lbl_rx_bps = QLabel("0 B/s")
        self.lbl_fps = QLabel("0.0 fps")
        self.lbl_good = QLabel("0")
        self.lbl_bad = QLabel("0")
        self.lbl_resyncs = QLabel("0")
        self.lbl_cmd_status = QLabel("--")
        self.lbl_cmd_status.setWordWrap(True)
        self.lbl_watchdog = QLabel("未连接")
        self.lbl_raw_bytes = QLabel("0 B")
        for lbl in (
            self.lbl_rx_bps, self.lbl_fps, self.lbl_good,
            self.lbl_bad, self.lbl_resyncs, self.lbl_cmd_status,
            self.lbl_watchdog, self.lbl_raw_bytes,
        ):
            lbl.setFont(mfont)
            lbl.setMinimumWidth(0)
            lbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)

        tg.addWidget(QLabel("RX 速率"), 0, 0)
        tg.addWidget(self.lbl_rx_bps, 0, 1)
        tg.addWidget(QLabel("帧率"), 0, 2)
        tg.addWidget(self.lbl_fps, 0, 3)
        tg.addWidget(QLabel("好帧"), 1, 0)
        tg.addWidget(self.lbl_good, 1, 1)
        tg.addWidget(QLabel("错帧"), 1, 2)
        tg.addWidget(self.lbl_bad, 1, 3)
        tg.addWidget(QLabel("重同步"), 2, 0)
        tg.addWidget(self.lbl_resyncs, 2, 1)
        tg.addWidget(QLabel("回执"), 2, 2)
        tg.addWidget(self.lbl_cmd_status, 2, 3)
        tg.addWidget(QLabel("看门狗"), 3, 0)
        tg.addWidget(self.lbl_watchdog, 3, 1)
        tg.addWidget(QLabel("录盘"), 3, 2)
        tg.addWidget(self.lbl_raw_bytes, 3, 3)

        cap_row = QHBoxLayout()
        cap_row.setSpacing(6)
        self.btn_raw_rec = QPushButton("录制原始 .bin")
        self.btn_raw_rec.setCheckable(True)
        self.btn_raw_rec.setMinimumWidth(52)
        self.btn_raw_rec.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_raw_rec.toggled.connect(self.recordRawRequested.emit)
        self.btn_export_tracks = QPushButton("导出航迹")
        self.btn_export_tracks.setMinimumWidth(48)
        self.btn_export_tracks.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_export_tracks.clicked.connect(self.exportTracksRequested.emit)
        self.btn_hw_checklist = QPushButton("验包指南")
        self.btn_hw_checklist.setMinimumWidth(48)
        self.btn_hw_checklist.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_hw_checklist.clicked.connect(self._show_hw_checklist)
        cap_row.addWidget(self.btn_raw_rec, 2)
        cap_row.addWidget(self.btn_export_tracks, 2)
        cap_row.addWidget(self.btn_hw_checklist, 2)
        tg.addLayout(cap_row, 4, 0, 1, 4)
        tg.setColumnStretch(1, 1)
        tg.setColumnStretch(3, 1)

        # ---- 2b. 原始报文 HEX / ASCII 监视器 ----
        hex_box = QGroupBox("原始报文 (HEX/ASCII)")
        hv = QVBoxLayout(hex_box)
        hv.setContentsMargins(8, 12, 8, 8)
        hv.setSpacing(4)
        self.rx_hex_view = QPlainTextEdit()
        self.rx_hex_view.setReadOnly(True)
        self.rx_hex_view.setMaximumBlockCount(40)
        self.rx_hex_view.setFont(mono_font(8))
        self.rx_hex_view.setMinimumWidth(0)
        self.rx_hex_view.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.rx_hex_view.setMinimumHeight(56)
        self.rx_hex_view.setMaximumHeight(82)
        self.rx_hex_view.setPlaceholderText("等待原始字节流… (HEX / ASCII)")
        hv.addWidget(self.rx_hex_view)

        # ---- 3. 当前帧解包语义树 ----
        tree_box = QGroupBox("当前帧解包语义树")
        tv = QVBoxLayout(tree_box)
        tv.setContentsMargins(8, 12, 8, 8)
        tv.setSpacing(4)
        self.meta_tree = QTreeWidget()
        self.meta_tree.setColumnCount(2)
        self.meta_tree.setHeaderLabels(["字段", "值"])
        self.meta_tree.setAlternatingRowColors(True)
        self.meta_tree.setUniformRowHeights(True)
        self.meta_tree.setEditTriggers(QTreeWidget.NoEditTriggers)
        self.meta_tree.setMinimumWidth(0)
        self.meta_tree.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.meta_tree.setMinimumHeight(130)
        self.meta_tree.setMaximumHeight(220)
        hh = self.meta_tree.header()
        hh.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        hh.setSectionResizeMode(1, QHeaderView.Stretch)
        tv.addWidget(self.meta_tree)

        # ---- 4. MCU TX 指令下发栏 ----
        tx_box = QGroupBox("MCU / 雷达 TX 下行指令")
        txv = QVBoxLayout(tx_box)
        txv.setContentsMargins(8, 12, 8, 8)
        txv.setSpacing(6)

        tx_row = QHBoxLayout()
        tx_row.setSpacing(6)
        self.cb_tx_mode = QComboBox()
        self.cb_tx_mode.addItem("ASCII", "ascii")
        self.cb_tx_mode.addItem("HEX", "hex")
        self.cb_tx_mode.setMinimumWidth(52)
        self.cb_tx_mode.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.ed_tx = QLineEdit()
        self.ed_tx.setMinimumWidth(60)
        self.ed_tx.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.ed_tx.setPlaceholderText("输入指令如 sensorStart 或 AA 55 ...")
        self.ed_tx.returnPressed.connect(self._send_current_input)
        self.btn_send = QPushButton("发送")
        self.btn_send.setMinimumWidth(44)
        self.btn_send.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_send.clicked.connect(self._send_current_input)
        tx_row.addWidget(self.cb_tx_mode, 1)
        tx_row.addWidget(self.ed_tx, 3)
        tx_row.addWidget(self.btn_send, 1)
        txv.addLayout(tx_row)

        quick_row = QHBoxLayout()
        quick_row.setSpacing(4)
        self.quick_buttons: list[QPushButton] = []
        for label, payload in _QUICK_CMDS:
            btn = QPushButton(label)
            btn.setMinimumWidth(40)
            btn.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            btn.clicked.connect(lambda _c=False, p=payload, lbl=label: self._emit_quick(lbl, p))
            quick_row.addWidget(btn, 1)
            self.quick_buttons.append(btn)
        txv.addLayout(quick_row)

        self.tx_log = QPlainTextEdit()
        self.tx_log.setReadOnly(True)
        self.tx_log.setMaximumBlockCount(200)
        self.tx_log.setFont(mono_font(8))
        self.tx_log.setMinimumWidth(0)
        self.tx_log.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.tx_log.setMinimumHeight(64)
        self.tx_log.setMaximumHeight(96)
        self.tx_log.setPlaceholderText("TX 下发与链路口回执日志…")
        txv.addWidget(self.tx_log)

        # ---- 5. 舵机回差与车载坐标系微调 ----
        cal_box = QGroupBox("舵机回差与车载坐标系微调")
        cg = QGridLayout(cal_box)
        cg.setContentsMargins(8, 12, 8, 8)
        cg.setSpacing(6)

        self.sp_fwd_bias = self._make_spin(-45.0, 45.0, 0.5, 2, "°")
        self.sp_rev_bias = self._make_spin(-45.0, 45.0, 0.5, 2, "°")
        self.sp_mount_yaw = self._make_spin(-180.0, 180.0, 1.0, 1, "°")
        self.sp_mount_dx = self._make_spin(-20.0, 20.0, 0.05, 2, " m")
        self.sp_mount_dy = self._make_spin(-20.0, 20.0, 0.05, 2, " m")

        for sp in (
            self.sp_fwd_bias, self.sp_rev_bias, self.sp_mount_yaw,
            self.sp_mount_dx, self.sp_mount_dy,
        ):
            sp.valueChanged.connect(self._emit_calib)

        self.chk_world_frame = QCheckBox("世界稳定 (World)")
        self.chk_world_frame.setToolTip("开启后结合载具位姿将雷达回波/目标稳态映射至世界坐标系并补偿自速多普勒")
        self.chk_world_frame.setMinimumWidth(60)
        self.chk_world_frame.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.chk_world_frame.toggled.connect(self._emit_calib)

        self.btn_reset_calib = QPushButton("归零")
        self.btn_reset_calib.setMinimumWidth(44)
        self.btn_reset_calib.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.btn_reset_calib.clicked.connect(self._reset_calib)

        cg.addWidget(QLabel("Δθ+"), 0, 0)
        cg.addWidget(self.sp_fwd_bias, 0, 1)
        cg.addWidget(QLabel("Δθ-"), 0, 2)
        cg.addWidget(self.sp_rev_bias, 0, 3)
        cg.addWidget(QLabel("ψ0"), 1, 0)
        cg.addWidget(self.sp_mount_yaw, 1, 1)
        cg.addWidget(QLabel("dx"), 1, 2)
        cg.addWidget(self.sp_mount_dx, 1, 3)
        cg.addWidget(QLabel("dy"), 2, 0)
        cg.addWidget(self.sp_mount_dy, 2, 1)
        cg.addWidget(self.chk_world_frame, 2, 2, 1, 2)
        cg.addWidget(self.btn_reset_calib, 3, 3)
        cg.setColumnStretch(1, 1)
        cg.setColumnStretch(3, 1)

        inner = QWidget()
        inner.setMinimumWidth(0)
        lay = QVBoxLayout(inner)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.setSpacing(8)
        lay.addWidget(sim_box)
        lay.addWidget(tele_box)
        lay.addWidget(hex_box)
        lay.addWidget(tree_box)
        lay.addWidget(tx_box)
        lay.addWidget(cal_box)
        lay.addStretch(1)

        self._scroll = QScrollArea(self)
        self._scroll.setWidgetResizable(True)
        self._scroll.setFrameShape(QScrollArea.NoFrame)
        self._scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self._scroll.setWidget(inner)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addWidget(self._scroll)

    @staticmethod
    def _make_spin(lo: float, hi: float, step: float, decimals: int, suffix: str) -> QDoubleSpinBox:
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setDecimals(decimals)
        sp.setSuffix(suffix)
        sp.setMinimumWidth(44)
        sp.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        return sp

    def _emit_sim_launch(self) -> None:
        proto = str(self.cb_sim_proto.currentData() or "ti_mmwave")
        port = int(self.sp_sim_port.value())
        self.simLaunchRequested.emit(proto, port)

    def _show_hw_checklist(self) -> None:
        QMessageBox.information(
            self,
            "真机上电 3 分钟验包指南（A1~A4 / B4）",
            "1. 选对应硬件驱动，端口自动匹配默认波特率：\n"
            "   • A1 LD19 / LD06：serial://COMx?baud=230400\n"
            "   • A2 HLK-LD2450 / LD2410：serial://COMx?baud=256000\n"
            "   • A3 BLE GATT（bleak）：ble://AA:BB:CC:DD:EE:FF\n"
            "   • B4 TI DCA1000 原始 ADC：udp://0.0.0.0:4098\n\n"
            "2. 在端点末尾追加 &record=capture.bin 或点击「录制原始 .bin」，录 10 秒原始字节流。\n\n"
            "3. 运行回归校验并纳入 tests/fixtures/manifest.json：\n"
            "   python tools/capture_check.py capture.bin --driver <id>",
        )

    def _emit_quick(self, label: str, payload: bytes) -> None:
        self.append_tx_log(f"> {label}")
        self.sendRequested.emit(payload)

    def _send_current_input(self) -> None:
        raw_text = self.ed_tx.text().strip()
        if not raw_text:
            self.append_tx_log("TX 忽略：输入为空")
            return
        mode = str(self.cb_tx_mode.currentData() or "ascii")
        if mode == "hex":
            cleaned = "".join(
                ch for ch in raw_text.replace("0x", "").replace("0X", "")
                if not ch.isspace()
            )
            if not cleaned or len(cleaned) % 2 != 0:
                self.append_tx_log(f"HEX 格式错误：{raw_text}")
                return
            try:
                payload = bytes.fromhex(cleaned)
            except ValueError as exc:
                self.append_tx_log(f"HEX 解析失败：{exc}")
                return
        else:
            line = raw_text if raw_text.endswith(("\n", "\r")) else (raw_text + "\n")
            payload = line.encode("utf-8")
        self.append_tx_log(f"> {raw_text} ({mode.upper()})")
        self.sendRequested.emit(payload)

    def _emit_calib(self, *_args) -> None:
        calib, world = self.current_calib()
        self.calibChanged.emit(calib, world)

    def _reset_calib(self) -> None:
        spins = (
            self.sp_fwd_bias, self.sp_rev_bias, self.sp_mount_yaw,
            self.sp_mount_dx, self.sp_mount_dy,
        )
        for sp in spins:
            sp.blockSignals(True)
            sp.setValue(0.0)
            sp.blockSignals(False)
        self.chk_world_frame.blockSignals(True)
        self.chk_world_frame.setChecked(False)
        self.chk_world_frame.blockSignals(False)
        self._emit_calib()

    def set_sim_status(self, text: str, running: bool = False) -> None:
        """更新仿真发射台运行状态摘要。"""
        self.lbl_sim_state.setText(str(text or "未启动"))
        self.lbl_sim_state.setStyleSheet("color:#4ADE80;" if running else "")

    def set_sim_section_visible(self, visible: bool) -> None:
        """控制上位机侧栏内嵌仿真发射台区显隐（纯上位机主视角下默认迁至实验室页）。"""
        self.sim_box.setVisible(bool(visible))

    def set_watchdog(self, text: str, level: str = "idle") -> None:
        """更新链路心跳与断流看门狗告警徽标。"""
        palette = {
            "ok": "color:#16A34A;font-weight:bold;",
            "warn": "color:#D97706;font-weight:bold;",
            "crit": "color:#DC2626;font-weight:bold;",
            "idle": "",
        }
        self.lbl_watchdog.setText(str(text or "未连接"))
        self.lbl_watchdog.setStyleSheet(palette.get(level, ""))

    def set_raw_capture_state(self, active: bool, byte_count: int = 0, filename: str = "") -> None:
        """同步原始 .bin 抓包按钮状态与已录盘字节统计。"""
        if self.btn_raw_rec.isChecked() != bool(active):
            self.btn_raw_rec.blockSignals(True)
            self.btn_raw_rec.setChecked(bool(active))
            self.btn_raw_rec.blockSignals(False)
        self.btn_raw_rec.setText("停止抓包 .bin" if active else "录制原始 .bin")
        if byte_count >= 1024 * 1024:
            sz = f"{byte_count / (1024.0 * 1024.0):.2f} MB"
        elif byte_count >= 1024:
            sz = f"{byte_count / 1024.0:.1f} KB"
        else:
            sz = f"{int(byte_count)} B"
        self.lbl_raw_bytes.setText(f"● {sz}" if active else sz)
        self.lbl_raw_bytes.setStyleSheet("color:#DC2626;font-weight:bold;" if active else "")
        if filename:
            self.btn_raw_rec.setToolTip(f"当前原始抓包：{filename}")

    def update_rx_preview(self, raw_bytes: bytes) -> None:
        """格式化最近收到的原始字节流，以 8 字节一行展示 HEX + ASCII 字符预览。"""
        data = bytes(raw_bytes or b"")
        if not data:
            return
        view = data[-48:]
        lines: list[str] = []
        for off in range(0, len(view), 8):
            chunk = view[off:off + 8]
            hex_part = " ".join(f"{b:02X}" for b in chunk)
            asc_part = "".join(chr(b) if 32 <= b <= 126 else "." for b in chunk)
            lines.append(f"{hex_part:<23} |{asc_part}|")
        self.rx_hex_view.setPlainText("\n".join(lines))

    def set_cmd_status(self, cmd_status: str) -> None:
        """仅更新指令回执文本，不重置链路计数。"""
        if cmd_status:
            self.lbl_cmd_status.setText(str(cmd_status))

    def update_telemetry(
        self,
        rx_bps: float = 0.0,
        fps: float = 0.0,
        good_frames: int = 0,
        bad_frames: int = 0,
        resyncs: int = 0,
        meta: dict | None = None,
        cmd_status: str = "",
    ) -> None:
        """刷新链路速率、帧计数、指令回执与当前帧解包语义树。"""
        self.lbl_rx_bps.setText(_format_rate(rx_bps))
        self.lbl_rx_bps.setToolTip(f"{float(rx_bps):.1f} B/s")
        self.lbl_fps.setText(f"{float(fps):.1f} fps")
        self.lbl_good.setText(str(int(good_frames)))
        self.lbl_bad.setText(str(int(bad_frames)))
        self.lbl_resyncs.setText(str(int(resyncs)))
        if cmd_status:
            self.lbl_cmd_status.setText(str(cmd_status))

        if meta is not None:
            self.meta_tree.clear()
            if isinstance(meta, dict) and meta:
                _add_meta_items(self.meta_tree, meta)

    def append_tx_log(self, text: str) -> None:
        """向 TX 控制台日志区追加一行提示或回执。"""
        if text:
            self.tx_log.appendPlainText(str(text))

    def current_calib(self) -> tuple[SweepCalib, bool]:
        """返回当前舵机回差/安装偏置参数与世界稳定模式开关。"""
        calib = SweepCalib(
            forward_offset_deg=float(self.sp_fwd_bias.value()),
            reverse_offset_deg=float(self.sp_rev_bias.value()),
            mount_dx_m=float(self.sp_mount_dx.value()),
            mount_dy_m=float(self.sp_mount_dy.value()),
            mount_yaw_deg=float(self.sp_mount_yaw.value()),
        )
        return calib, bool(self.chk_world_frame.isChecked())
