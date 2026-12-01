"""A 显（距离剖面）。

战机上 A 显示的是沿天线视线的回波强度，横轴距离、纵轴幅度。
这里取"所有方位上的最大值"，所以不管雷达有没有方位信息，这条曲线都成立。
支持线性 / dBFS 对数刻度切换、CFAR 自适应门限包络叠加与鼠标悬停距门游标读数。
"""
from __future__ import annotations

import math

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import QMenu, QSizePolicy, QWidget

from ..core.model import Capabilities, RadarFrame
from ..core.pipeline import range_profile
from .theme import PALETTES, fmt_range, mono_font, nice_step


class AScopeWidget(QWidget):
    _DB_FLOOR = -60.0

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(96)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(True)
        self._caps = Capabilities()
        self._prof = np.zeros(1, dtype=np.float32)
        self._r = np.zeros(1, dtype=np.float32)
        self._palette_name = "green"
        self._threshold = 0.30
        self._db_scale = False
        self._cfar_env: np.ndarray | None = None
        self._hover_pos: QPointF | None = None

    def set_capabilities(self, caps: Capabilities) -> None:
        self._caps = caps
        self.reset()

    def set_palette(self, name: str) -> None:
        self._palette_name = name
        self.update()

    def set_threshold(self, v: float) -> None:
        self._threshold = float(v)
        self.update()

    def set_db_scale(self, enabled: bool) -> None:
        self._db_scale = bool(enabled)
        self.update()

    def reset(self) -> None:
        self._prof = np.zeros(1, dtype=np.float32)
        self._r = np.zeros(1, dtype=np.float32)
        self._cfar_env = None
        self._hover_pos = None
        self.update()

    def push_frame(
        self,
        frame: RadarFrame,
        cfar_envelope: np.ndarray | None = None,
    ) -> None:
        self._prof = range_profile(frame)
        if frame.r_axis is not None and frame.r_axis.size == self._prof.size:
            self._r = frame.r_axis
        else:
            self._r = None
        env = cfar_envelope
        if env is None and isinstance(frame.meta, dict):
            env = frame.meta.get("cfar_envelope")
        self._cfar_env = self._sanitize_envelope(env, frame)
        self.update()

    def _sanitize_envelope(
        self, env: object, frame: RadarFrame
    ) -> np.ndarray | None:
        if env is None:
            return None
        try:
            arr = np.asarray(env, dtype=np.float32)
        except Exception:
            return None
        if arr.ndim != 1 or arr.size < 2:
            return None
        expected_len = (
            int(frame.r_axis.size)
            if frame.r_axis is not None and frame.r_axis.size >= 2
            else int(self._prof.size)
        )
        if arr.size != expected_len:
            return None
        return np.where(np.isfinite(arr), arr, 0.0).astype(np.float32, copy=False)

    def _to_norm_y(self, amp: np.ndarray) -> np.ndarray:
        if not self._db_scale:
            return np.clip(amp, 0.0, 1.0)
        db = 20.0 * np.log10(np.clip(amp, 1e-3, 1.0))
        return np.clip((db - self._DB_FLOOR) / (-self._DB_FLOOR), 0.0, 1.0)

    def _scalar_to_norm_y(self, amp: float) -> float:
        if not self._db_scale:
            return max(0.0, min(1.0, float(amp)))
        db = 20.0 * math.log10(max(1e-3, min(1.0, float(amp))))
        return max(0.0, min(1.0, (db - self._DB_FLOOR) / (-self._DB_FLOOR)))

    def mouseMoveEvent(self, ev) -> None:
        self._hover_pos = QPointF(ev.pos())
        self.update()
        super().mouseMoveEvent(ev)

    def leaveEvent(self, ev) -> None:
        self._hover_pos = None
        self.update()
        super().leaveEvent(ev)

    def contextMenuEvent(self, ev) -> None:
        menu = QMenu(self)
        act_lin = menu.addAction("线性刻度 (0.0 ~ 1.0)")
        act_db = menu.addAction("dBFS 对数刻度 (-60 ~ 0 dBFS)")
        act_lin.setCheckable(True)
        act_db.setCheckable(True)
        act_lin.setChecked(not self._db_scale)
        act_db.setChecked(self._db_scale)
        chosen = menu.exec_(ev.globalPos())
        if chosen == act_lin:
            self.set_db_scale(False)
        elif chosen == act_db:
            self.set_db_scale(True)

    def paintEvent(self, _ev) -> None:
        pal = PALETTES[self._palette_name]
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.fillRect(self.rect(), QColor(*pal["bg"]))

        rc = QRectF(self.rect().adjusted(44, 18, -10, -18))
        if rc.width() < 20 or rc.height() < 20:
            p.end()
            return

        gd = QColor(*pal["grid_dim"])
        txt = QColor(*pal["text"])

        p.setFont(mono_font(8))
        p.setPen(QPen(txt))
        scale_tag = "dBFS" if self._db_scale else "线性"
        p.drawText(QPointF(8, 13), f"A 显 / RANGE PROFILE [{scale_tag}]")

        # 纵轴网格与刻度标签（线性 0~1 vs 对数 -60~0 dBFS）
        y_labels = (
            ("0dB", "-15", "-30", "-45", "-60")
            if self._db_scale
            else ("1.0", "0.75", "0.50", "0.25", "0.0")
        )
        for i, lbl in enumerate(y_labels):
            y = rc.top() + rc.height() * i / 4.0
            if 0 < i < 4:
                p.setPen(QPen(gd, 1, Qt.DotLine))
                p.drawLine(QPointF(rc.left(), y), QPointF(rc.right(), y))
            p.setPen(QPen(txt))
            p.drawText(QPointF(4, min(rc.bottom() + 3, max(rc.top() + 8, y + 3))), lbl)

        # 横轴距离网格
        rmax = self._caps.range_max
        rmin = self._caps.range_min
        if self._r is not None and self._r.size >= 2 and rmax <= 6.0 and float(self._r[-1]) > rmax:
            rmin, rmax = float(self._r[0]), float(self._r[-1])
        r_span = max(1e-6, rmax - rmin)
        step = nice_step(r_span, 6)
        r = math.ceil(rmin / step) * step
        while r < rmax:
            x = rc.left() + rc.width() * (r - rmin) / r_span
            p.setPen(QPen(gd, 1, Qt.DotLine))
            p.drawLine(QPointF(x, rc.top()), QPointF(x, rc.bottom()))
            p.setPen(QPen(txt))
            p.drawText(QPointF(x - 10, rc.bottom() + 13), fmt_range(r, rmax))
            r += step

        p.setPen(QPen(QColor(*pal["grid"]), 1))
        p.drawRect(rc)

        # 固定检测门限线
        p.setPen(QPen(QColor(200, 90, 60, 150), 1, Qt.DashLine))
        ty = rc.bottom() - rc.height() * self._scalar_to_norm_y(self._threshold)
        p.drawLine(QPointF(rc.left(), ty), QPointF(rc.right(), ty))

        # 曲线（填充 + 描边）
        prof_lin = np.clip(self._prof, 0.0, 1.0)
        prof_y = self._to_norm_y(prof_lin)
        n = prof_y.size
        if n >= 2:
            xs = np.linspace(rc.left(), rc.right(), n)
            ys = rc.bottom() - prof_y * rc.height()
            poly = [QPointF(rc.left(), rc.bottom())]
            poly += [QPointF(float(x), float(y)) for x, y in zip(xs, ys)]
            poly.append(QPointF(rc.right(), rc.bottom()))

            c = pal["stops"][2][1]
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(c[0], c[1], c[2], 68))
            p.drawPolygon(QPolygonF(poly))

            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(*pal["stops"][3][1]), 1.8))
            path = QPainterPath()
            path.moveTo(float(xs[0]), float(ys[0]))
            for x, y in zip(xs[1:], ys[1:]):
                path.lineTo(float(x), float(y))
            p.drawPath(path)

            # 峰值标记（按线性门限判别，保持切换刻度时一致）
            p.setPen(QPen(QColor(*pal["target"]), 1.2))
            for i in range(1, n - 1):
                if prof_lin[i] > self._threshold and prof_lin[i] >= prof_lin[i - 1] and prof_lin[i] >= prof_lin[i + 1]:
                    x, y = float(xs[i]), float(ys[i])
                    p.drawLine(QPointF(x, y - 6), QPointF(x, y - 1))
                    p.drawLine(QPointF(x, rc.bottom()), QPointF(x, rc.bottom() + 3))

        # CFAR 自适应门限包络线（与 r_axis 等长）
        if self._cfar_env is not None and self._cfar_env.size >= 2:
            env_y_norm = self._to_norm_y(self._cfar_env)
            env_xs = np.linspace(rc.left(), rc.right(), env_y_norm.size)
            env_ys = rc.bottom() - env_y_norm * rc.height()
            env_col = QColor(56, 189, 248, 225) if self._palette_name == "amber" else QColor(245, 158, 11, 225)
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(env_col, 1.6, Qt.DashLine))
            env_path = QPainterPath()
            env_path.moveTo(float(env_xs[0]), float(env_ys[0]))
            for x, y in zip(env_xs[1:], env_ys[1:]):
                env_path.lineTo(float(x), float(y))
            p.drawPath(env_path)

        # 鼠标悬停垂直距门游标与读数
        if self._hover_pos is not None and rc.contains(self._hover_pos):
            hx = float(self._hover_pos.x())
            frac = max(0.0, min(1.0, (hx - rc.left()) / rc.width()))
            r_m = rmin + frac * r_span
            p.setPen(QPen(txt, 1.0, Qt.DashDotLine))
            p.drawLine(QPointF(hx, rc.top()), QPointF(hx, rc.bottom()))

            if n >= 2:
                idx = min(n - 1, max(0, int(round(frac * (n - 1)))))
                amp_val = float(prof_lin[idx])
                db_val = 20.0 * math.log10(max(1e-3, amp_val))
                cy = rc.bottom() - float(prof_y[idx]) * rc.height()
                p.setBrush(QColor(*pal["target"]))
                p.setPen(Qt.NoPen)
                p.drawEllipse(QPointF(hx, cy), 3.2, 3.2)
                readout = (
                    f"R {r_m:.2f} m · {db_val:.1f} dBFS"
                    if self._db_scale
                    else f"R {r_m:.2f} m · {amp_val:.2f} ({db_val:.1f} dBFS)"
                )
            else:
                readout = f"R {r_m:.2f} m"
            p.setPen(QPen(txt))
            p.drawText(QPointF(max(rc.left(), rc.right() - 210), 13), readout)

        p.end()
