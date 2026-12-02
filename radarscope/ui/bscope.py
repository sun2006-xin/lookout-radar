"""工程级 B 显（方位-斜距矩形栅格与航迹显示，Task 7）。

横轴为方位角（度，左→右；360° 全向取 -180°..+180°），
纵轴为斜距（米，下 r_min → 上 r_max，符合雷达 B 显近下远上标准）。
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np
from PyQt5.QtCore import QLineF, QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QImage, QPainter, QPen
from PyQt5.QtWidgets import QSizePolicy, QWidget

from ..core.model import Capabilities, RadarFrame, Target
from .theme import DEFAULT_PALETTE, PALETTES, color_table, fmt_range, mono_font, nice_step


class BScopeWidget(QWidget):
    """方位-距离（B-Scope）显示器，支持栅格回波、纯航迹叠加与悬停游标读数。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(115)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(True)
        self._caps = Capabilities()
        self._caps_explicit = False
        self._palette_name = DEFAULT_PALETTE
        self._ctable = color_table(self._palette_name)
        self._scan: np.ndarray | None = None
        self._az_axis: np.ndarray | None = None
        self._r_axis: np.ndarray | None = None
        self._tracks: list[Target] = []
        self._hover_pos: QPointF | None = None

    def set_capabilities(self, caps: Capabilities) -> None:
        self._caps = caps
        self._caps_explicit = True
        self.reset()

    def set_range(self, rmax: float) -> None:
        self._caps = replace(self._caps, range_max=max(0.5, float(rmax)))
        self.update()

    def set_palette(self, name: str) -> None:
        if name not in PALETTES:
            return
        self._palette_name = name
        self._ctable = color_table(name)
        self.update()

    def reset(self) -> None:
        self._scan = None
        self._az_axis = None
        self._r_axis = None
        self._tracks = []
        self._hover_pos = None
        self.update()

    def push_frame(self, frame: RadarFrame, tracks: list[Target] | None = None) -> None:
        self._scan = frame.scan if frame.has_scan else None
        self._az_axis = frame.az_axis
        self._r_axis = frame.r_axis
        self._tracks = list(tracks if tracks is not None else frame.targets)
        self.update()

    def mouseMoveEvent(self, ev) -> None:
        self._hover_pos = QPointF(ev.pos())
        self.update()
        super().mouseMoveEvent(ev)

    def leaveEvent(self, ev) -> None:
        self._hover_pos = None
        self.update()
        super().leaveEvent(ev)

    def _plot_rect(self) -> QRectF:
        return QRectF(self.rect().adjusted(46, 20, -12, -22))

    def _resolve_axes(
        self,
    ) -> tuple[float, float, float, float, np.ndarray | None, np.ndarray | None]:
        """解析方位/斜距坐标轴范围并按 -180°..+180°/升序对齐扫描矩阵行。"""
        if self._caps_explicit:
            r_min = float(self._caps.range_min)
            r_max = max(r_min + 0.1, float(self._caps.range_max))
        elif self._r_axis is not None and self._r_axis.size >= 2:
            r_min = float(np.min(self._r_axis))
            r_max = max(r_min + 0.1, float(np.max(self._r_axis)))
        elif self._tracks:
            r_min = float(self._caps.range_min)
            r_max = max(float(self._caps.range_max), max(t.rng for t in self._tracks) * 1.15)
        else:
            r_min = float(self._caps.range_min)
            r_max = max(r_min + 0.1, float(self._caps.range_max))

        is_omni = (self._caps.az_fov >= 359.0) or (self._caps.form == "omni")
        scan_sorted = self._scan
        az_sorted: np.ndarray | None = None

        if self._az_axis is not None and self._az_axis.size >= 2:
            az_deg = np.degrees(self._az_axis).astype(np.float64)
            span = float(np.max(az_deg) - np.min(az_deg))
            if is_omni or span >= 340.0 or np.max(az_deg) > 180.0 or np.min(az_deg) < -180.0:
                az_wrapped = ((az_deg + 180.0) % 360.0) - 180.0
                order = np.argsort(az_wrapped, kind="stable")
                az_sorted = az_wrapped[order]
                if scan_sorted is not None and scan_sorted.shape[0] == az_deg.size:
                    scan_sorted = scan_sorted[order, :]
                if is_omni or span >= 340.0:
                    az_min, az_max = -180.0, 180.0
                else:
                    az_min, az_max = float(az_sorted[0]), float(az_sorted[-1])
            else:
                if az_deg[-1] < az_deg[0]:
                    order = np.argsort(az_deg, kind="stable")
                    az_sorted = az_deg[order]
                    if scan_sorted is not None and scan_sorted.shape[0] == az_deg.size:
                        scan_sorted = scan_sorted[order, :]
                else:
                    az_sorted = az_deg
                az_min, az_max = float(az_sorted[0]), float(az_sorted[-1])

            if az_max - az_min < 1e-3:
                half = max(1.0, float(self._caps.az_fov) * 0.5)
                az_min, az_max = (-180.0, 180.0) if is_omni else (-half, half)
        else:
            if is_omni:
                az_min, az_max = -180.0, 180.0
            else:
                half = max(1.0, float(self._caps.az_fov) * 0.5)
                az_min, az_max = -half, half
                if not self._caps_explicit and self._tracks:
                    if max(abs(t.az_deg) for t in self._tracks) > half:
                        az_min, az_max = -180.0, 180.0

        return az_min, az_max, r_min, r_max, scan_sorted, az_sorted

    def paintEvent(self, _ev) -> None:
        pal = PALETTES[self._palette_name]
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.fillRect(self.rect(), QColor(*pal["bg"]))
        p.setFont(mono_font(8))
        p.setPen(QPen(QColor(*pal["text"])))
        p.drawText(QPointF(8, 13), "B 显 / AZIMUTH-RANGE")

        rc = self._plot_rect()
        if rc.width() < 20 or rc.height() < 20:
            p.end()
            return

        az_min, az_max, r_min, r_max, scan_sorted, az_sorted = self._resolve_axes()
        az_span = max(1e-6, az_max - az_min)
        r_span = max(1e-6, r_max - r_min)

        # 1. 强度栅格图（横轴方位左→右，纵轴斜距下 r_min → 上 r_max）
        if scan_sorted is not None and scan_sorted.size > 0:
            n_az, n_rng = scan_sorted.shape
            clean_scan = np.where(np.isfinite(scan_sorted), scan_sorted, 0.0)
            arr = np.ascontiguousarray(
                (np.clip(clean_scan.T[::-1, :], 0.0, 1.0) * 255.0).astype(np.uint8)
            )
            img = QImage(arr.data, n_az, n_rng, n_az, QImage.Format_Indexed8)
            img.setColorTable(self._ctable)

            if az_sorted is not None and az_sorted.size >= 2 and n_az > 1:
                sa0, sa1 = float(az_sorted[0]), float(az_sorted[-1])
            else:
                sa0, sa1 = az_min, az_max
            if self._r_axis is not None and self._r_axis.size >= 2 and n_rng > 1:
                sr0, sr1 = float(self._r_axis[0]), float(self._r_axis[-1])
            else:
                sr0, sr1 = r_min, r_max

            x0 = rc.left() + rc.width() * (sa0 - az_min) / az_span
            x1 = rc.left() + rc.width() * (sa1 - az_min) / az_span
            y_bot = rc.bottom() - rc.height() * (sr0 - r_min) / r_span
            y_top = rc.bottom() - rc.height() * (sr1 - r_min) / r_span

            p.save()
            p.setClipRect(rc)
            p.drawImage(
                QRectF(x0, y_top, max(1.0, x1 - x0), max(1.0, y_bot - y_top)),
                img,
            )
            p.restore()

        # 2. 坐标网格与刻度（斜距近下远上，方位左→右）
        txt = QColor(*pal["text"])
        gd = QColor(*pal["grid_dim"])
        step_r = nice_step(r_span, 5)
        r_tick = np.ceil(r_min / step_r) * step_r
        while r_tick <= r_max + 1e-6:
            y = rc.bottom() - rc.height() * ((r_tick - r_min) / r_span)
            p.setPen(QPen(gd, 1, Qt.DotLine))
            p.drawLine(QPointF(rc.left(), y), QPointF(rc.right(), y))
            p.setPen(QPen(txt))
            p.drawText(QPointF(4, min(rc.bottom() + 3, max(rc.top() + 8, y + 3))), fmt_range(r_tick, r_max))
            r_tick += step_r

        step_az = nice_step(az_span, 6)
        az_tick = np.ceil(az_min / step_az) * step_az
        while az_tick <= az_max + 1e-6:
            x = rc.left() + rc.width() * ((az_tick - az_min) / az_span)
            is_zero = abs(az_tick) < 1e-3
            p.setPen(QPen(QColor(*pal["grid"]) if is_zero else gd, 1, Qt.DashLine if is_zero else Qt.DotLine))
            p.drawLine(QPointF(x, rc.top()), QPointF(x, rc.bottom()))
            p.setPen(QPen(txt))
            lbl = "0°" if is_zero else f"{az_tick:+.0f}°"
            lx = min(rc.right() - 24, max(rc.left() - 6, x - 12))
            p.drawText(QPointF(lx, rc.bottom() + 14), lbl)
            az_tick += step_az

        p.setPen(QPen(QColor(*pal["grid"]), 1))
        p.drawRect(rc)

        # 3. 航迹 / 点迹叠加（即使 scan is None 也能独立呈现）
        if self._tracks:
            p.save()
            p.setClipRect(rc)
            c_lock = QColor(*pal["lock"])
            c_dim = QColor(*pal["dim"])
            c_tgt = QColor(*pal["target"])
            pen_lock = QPen(c_lock, 1.6)
            pen_dim = QPen(c_dim, 1.6)
            pen_tgt = QPen(c_tgt, 1.6)
            tpen_lock = QPen(c_lock)
            tpen_dim = QPen(c_dim)
            tpen_tgt = QPen(c_tgt)

            dense_mode = len(self._tracks) > 120
            label_budget = 60 if dense_mode else len(self._tracks)
            labels_drawn = 0
            lines_dim: list[QLineF] = []
            lines_tgt: list[QLineF] = []
            left = rc.left()
            bottom = rc.bottom()
            width = rc.width()
            height = rc.height()
            wrap_az = az_min >= -180.0 and az_max <= 180.0

            for t in self._tracks:
                az_d = float(t.az_deg)
                if wrap_az:
                    az_d = ((az_d + 180.0) % 360.0) - 180.0
                rng_m = float(t.rng)
                if az_d < az_min - 1.0 or az_d > az_max + 1.0 or rng_m < r_min - 0.5 or rng_m > r_max * 1.05:
                    continue
                tx = left + width * ((az_d - az_min) / az_span)
                ty = bottom - height * ((rng_m - r_min) / r_span)
                if t.locked:
                    p.setPen(pen_lock)
                    p.setBrush(c_lock)
                    p.drawEllipse(QPointF(tx, ty), 4.2, 4.2)
                    p.drawLine(QPointF(tx - 6, ty), QPointF(tx + 6, ty))
                    p.drawLine(QPointF(tx, ty - 6), QPointF(tx, ty + 6))
                    tpen = tpen_lock
                elif dense_mode:
                    bucket = lines_dim if t.tentative else lines_tgt
                    bucket.append(QLineF(tx - 6, ty, tx + 6, ty))
                    bucket.append(QLineF(tx, ty - 6, tx, ty + 6))
                    bucket.append(QLineF(tx, ty - 4.2, tx + 4.2, ty))
                    bucket.append(QLineF(tx + 4.2, ty, tx, ty + 4.2))
                    bucket.append(QLineF(tx, ty + 4.2, tx - 4.2, ty))
                    bucket.append(QLineF(tx - 4.2, ty, tx, ty - 4.2))
                    tpen = tpen_dim if t.tentative else tpen_tgt
                else:
                    p.setPen(pen_dim if t.tentative else pen_tgt)
                    p.setBrush(Qt.NoBrush)
                    p.drawEllipse(QPointF(tx, ty), 4.2, 4.2)
                    p.drawLine(QPointF(tx - 6, ty), QPointF(tx + 6, ty))
                    p.drawLine(QPointF(tx, ty - 6), QPointF(tx, ty + 6))
                    tpen = tpen_dim if t.tentative else tpen_tgt

                if (not dense_mode) or t.locked or labels_drawn < label_budget:
                    labels_drawn += 1
                    lab = f"T{t.tid}" if t.tid >= 0 else f"{rng_m:.1f}m"
                    p.setPen(tpen)
                    p.drawText(
                        QPointF(min(rc.right() - 32, tx + 7), max(rc.top() + 11, ty - 4)),
                        lab,
                    )

            if dense_mode:
                p.setBrush(Qt.NoBrush)
                if lines_dim:
                    p.setPen(pen_dim)
                    p.drawLines(lines_dim)
                if lines_tgt:
                    p.setPen(pen_tgt)
                    p.drawLines(lines_tgt)
            p.restore()
        elif scan_sorted is None or scan_sorted.size == 0:
            p.setPen(QPen(QColor(*pal["dim"])))
            p.drawText(rc, Qt.AlignCenter, "等待扫描矩阵或航迹…")

        # 4. 鼠标悬停游标与精读数
        if self._hover_pos is not None and rc.contains(self._hover_pos):
            hx = float(self._hover_pos.x())
            hy = float(self._hover_pos.y())
            az_val = az_min + ((hx - rc.left()) / rc.width()) * az_span
            r_val = r_min + ((rc.bottom() - hy) / rc.height()) * r_span
            p.save()
            p.setClipRect(rc)
            p.setPen(QPen(QColor(*pal["text"]), 1.0, Qt.DashDotLine))
            p.drawLine(QPointF(hx, rc.top()), QPointF(hx, rc.bottom()))
            p.drawLine(QPointF(rc.left(), hy), QPointF(rc.right(), hy))
            p.restore()

            p.setPen(QPen(txt))
            readout = f"Az {az_val:.1f}° · R {r_val:.2f} m"
            p.drawText(QPointF(max(rc.left(), rc.right() - 185), 13), readout)

        p.end()
