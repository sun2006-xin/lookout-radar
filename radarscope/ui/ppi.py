"""PPI 环视显示器。

性能关键：不做逐点 QPainter 绘制，而是
    1. 预计算 LUT：(方位格, 距离格) -> 画布像素下标   （只在轴变化时算一次）
    2. 每帧一次 numpy 花式赋值把整幅图铺进 float 画布
    3. 整幅转 QImage + 256 色调色板，一次 drawImage 贴上去
    4. 余晖 = 画布按时间常数衰减（不是按帧数，否则不同雷达帧率不同，拖尾长度会不一样）

这套做法的开销基本恒定，20~50 帧/秒无压力。
"""
from __future__ import annotations

import time
from collections import deque
from math import atan2, cos, degrees, exp, hypot, log, radians, sin, sqrt
from typing import TYPE_CHECKING, Iterable

import numpy as np
from PyQt5.QtCore import QLineF, QPointF, QRect, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import QMenu, QSizePolicy, QWidget

from ..core.alarm import point_in_polygon
from ..core.model import Capabilities, RadarFrame, Target
from ..core.viewmath import fmt_bearing, fmt_distance, point_to_polar
from .theme import DEFAULT_PALETTE, PALETTES, color_table, mono_font

if TYPE_CHECKING:
    from ..core.calibration import CarrierPose


def _fmt_rng(m: float, rmax: float) -> str:
    """量程过千米就按公里显示，否则 20000m 这种数字在屏幕上会挤成一团。"""
    if rmax >= 1000.0:
        return f"{m / 1000.0:.1f}km"
    return f"{m:.1f}m"


def _dilate3(a: np.ndarray) -> np.ndarray:
    """3x3 最大值滤波（可分离实现，两趟一维）。

    必要性：扫描矩阵只有一万多个格子，画布有十几万像素，一格只点亮一个像素，
    看上去就是一堆散点而不是一块回波。做一次最大值膨胀把格子之间填上，
    亮度不会被拉低（用的是 max 不是平均），同时保留边缘。
    """
    b = a.copy()
    np.maximum(b[1:, :], a[:-1, :], out=b[1:, :])
    np.maximum(b[:-1, :], a[1:, :], out=b[:-1, :])
    c = b.copy()
    np.maximum(c[:, 1:], b[:, :-1], out=c[:, 1:])
    np.maximum(c[:, :-1], b[:, 1:], out=c[:, :-1])
    return c


class PPIWidget(QWidget):
    RES = 512          # 内部画布分辨率，与外框解耦

    #: 点中某个目标时抛出航迹号；点在空白处抛 -1（表示解除锁定）
    targetPicked = pyqtSignal(int)
    zoneDrawn = pyqtSignal(float, float, float)   # 圆心 x, y, 半径（米）
    zoneMoved = pyqtSignal(str, float, float, float)  # rule_id, cx, cy, r（米）
    polyZoneMoved = pyqtSignal(str, object)           # rule_id, list[[x, y], ...]
    zoneEditRequested = pyqtSignal(str)
    zoneDeleted = pyqtSignal()
    zoneDeleteRequested = pyqtSignal(str)   # 指定 rule_id，删"我点的那个"
    zoneModeRequested = pyqtSignal(bool)
    simTargetInjectRequested = pyqtSignal(float, float)  # Shift+左键直点放置模拟目标 (x_m, y_m)
    sensorBearingEdited = pyqtSignal(int, float)         # 画布拖动校准多站扇区朝向 (idx, bearing_deg)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(380, 380)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setAutoFillBackground(False)
        self.setMouseTracking(True)

        self._caps = Capabilities()
        self._palette_name = DEFAULT_PALETTE
        self._ctable = self._ctable_for(self._palette_name)

        self._radius_px = self.RES * 0.47
        self._cflat = np.zeros(self.RES * self.RES, dtype=np.float32)
        self._lut = np.zeros((1, 1), dtype=np.int32)
        self._valid = np.zeros((1, 1), dtype=bool)
        self._expand = np.zeros(1, dtype=np.int64)
        self._az_eff = np.zeros(1, dtype=np.float32)
        self._r_axis: np.ndarray | None = None
        self._n_rng = 0

        self._tracks: list[Target] = []
        #: 尾迹：每个航迹号最近若干个位置。船用/岸基雷达都有，用于判断运动趋势
        self._trails: dict[int, deque] = {}
        self._rel_trails: dict[int, deque] = {}
        self.trail_len = 36
        self.show_trails = True
        self.trail_mode = "true"    # "true" (真运动/世界固定轨迹) | "relative" (相对本平台轨迹)
        self.doppler_color = True
        self.show_cov = False
        #: 告警禁入区 (cx, cy, r, level)，与 alarm 规则里的 zone 同源
        #: (cx, cy, r, level, rule_id[, auto_acquire])
        self._zones: list[tuple] = []
        self._poly_zones: list[tuple] = []
        self._auto_acquire_zone_ids: set[str] = set()
        self._zone_selected: str = ""
        self.show_zones = False
        #: 电子方位线 (方位°, 距离m)：经典雷达的 EBL/VRM
        self._ebl: tuple[float, float] | None = None
        self.show_ebl = True
        #: 画禁入区模式：按下拖拽出一个圆，或拖拽已有警戒区移动/改半径/改多边形顶点
        self.zone_mode = False
        self.calib_mode = False
        self._zone_drag: tuple[float, float, float, float] | None = None
        self._zone_op: list | None = None
        self._poly_op: list | None = None
        self._calib_drag: int | None = None
        #: 真运动显示时本舰已行驶的距离（米），画面按它整体平移
        self.origin = (0.0, 0.0)
        self.true_motion = False
        #: 移动载体世界/车体稳态参考状态
        self._carrier_pose: CarrierPose | None = None
        self._world_frame = False
        self._carrier_trail: list[tuple[float, float]] = []
        #: AIS 目标（本地米制坐标 + 名称）
        self.map_layer = None      # 由主窗口注入，需提供 image/mpp/anchor_px
        self._map_pix_cache: QPixmap | None = None
        self._map_pix_key: tuple | None = None
        self._ais: list[tuple[float, float, str, float]] = []
        self.show_ais = True
        self._sweep_az: float | None = None
        self._coverage: list[dict] | None = None
        self._gaps: list[tuple[float, float]] | None = None
        self._ew_meta: dict | None = None
        self._fc_sol: dict | None = None
        self._deception_pts: list[tuple[float, float]] = []
        #: 点击测距的读数：(屏幕x, 屏幕y, 距离m, 方位度)
        self._probe: tuple[float, float, float, float] | None = None
        self._rot = 0.0             # 朝向旋转（弧度），北向朝上时 = 航向
        self._rot_deg = 0.0
        self._heading_deg = 0.0   # 平台航向，画地图时要用
        self._north_up = False
        self._t_prev = 0.0
        self._persistence_sec = 1.1
        self.tau = 1.1 / log(2.0)   # 余晖时间常数（半衰期 1.1 s），秒
        self._disp_buf: np.ndarray | None = None
        self._img_dirty = True
        self._has_drawn_frame = False
        self._empty_hint_title = ""
        self._empty_hint_sub = ""

    def set_persistence_seconds(self, sec: float) -> None:
        """设置物理余晖半衰期（秒），内部换算指数衰减时间常数 tau = sec / ln(2)。"""
        val = max(0.0, float(sec))
        self._persistence_sec = val
        self.tau = max(1e-3, val / log(2.0)) if val > 0.0 else 1e-3
        self.update()

    def set_trail_mode(self, mode: str) -> None:
        """切换航迹尾迹参考系：'true'（真运动/世界固定）或 'relative'（相对载体）。"""
        norm = "relative" if str(mode or "").strip().lower().startswith("rel") else "true"
        if norm != self.trail_mode:
            self.trail_mode = norm
            self.update()

    def set_auto_acquire_zones(self, rule_ids: Iterable[str]) -> None:
        """设置启用防区自动起批标记的警戒区 rule_id 集合。"""
        self._auto_acquire_zone_ids = {str(rid) for rid in (rule_ids or ())}
        self.update()

    def set_carrier_state(
        self,
        pose: CarrierPose | None,
        world_frame: bool,
        trail_xy: list[tuple[float, float]] | None = None,
    ) -> None:
        """更新移动载体位姿与坐标模式（BODY FRAME / WORLD FRAME）及已行进轨迹。"""
        prev_world = bool(self._world_frame)
        new_world = bool(world_frame)
        self._carrier_pose = pose
        self._world_frame = new_world
        if new_world != prev_world:
            # 切换 BODY / WORLD 参考系时清理混合坐标系的旧尾迹与载体轨迹
            self._trails.clear()
            self._rel_trails.clear()
            self._carrier_trail.clear()
        if not new_world:
            self._carrier_trail.clear()
        elif trail_xy is not None:
            self._carrier_trail = [(float(x), float(y)) for x, y in trail_xy]
        elif pose is not None:
            px, py = float(pose.x), float(pose.y)
            if not self._carrier_trail or hypot(
                px - self._carrier_trail[-1][0], py - self._carrier_trail[-1][1]
            ) > 1e-3:
                self._carrier_trail.append((px, py))
                if len(self._carrier_trail) > 300:
                    self._carrier_trail = self._carrier_trail[-300:]
        self.update()

    # ------------------------------------------------------------------ #
    def set_capabilities(self, caps: Capabilities) -> None:
        self._caps = caps
        self._r_axis = None         # 强制重建 LUT
        if self._ebl is not None and self._ebl[1] > caps.range_max * 1.05:
            self._ebl = None
        if self._probe is not None and self._probe[2] > caps.range_max * 1.05:
            self._probe = None
        self.reset()

    def set_palette(self, name: str) -> None:
        if name not in PALETTES:
            return
        self._palette_name = name
        self._ctable = self._ctable_for(name)
        self.update()

    @staticmethod
    def _ctable_for(name: str) -> list[int]:
        """取调色板，把**低电平做成透明**。

        两个作用：
        1. 叠加地图底图时，底图能从"没有回波"的地方透出来；
            否则整块光栅是不透明的，地图永远被盖住。
        2. 顺手去掉了北向旋转时露出的方形边角（透明的角不显眼）。
        阈值以下全透明，等于给显示加了一道很低的门限 —— 真实雷达的
        STC 在显示端也是这么干的。
        """
        tbl = color_table(name)
        for i in range(18):
            tbl[i] = 0x00000000
        return tbl

    def reset(self) -> None:
        self._cflat[:] = 0.0
        self._tracks = []
        self._trails.clear()
        self._rel_trails.clear()
        self._carrier_trail.clear()
        self._carrier_pose = None
        self._sweep_az = None
        self._t_prev = 0.0
        self._ew_meta = None
        self._fc_sol = None
        self._deception_pts = []
        self._img_dirty = True
        self.update()

    # ------------------------------------------------------------------ #
    def push_frame(self, frame: RadarFrame, tracks: list[Target]) -> None:
        now = frame.timestamp or time.monotonic()
        dt = (now - self._t_prev) if self._t_prev else 0.05
        self._t_prev = now
        self._cflat *= exp(-max(1e-3, min(dt, 10.0)) / self.tau)

        if frame.has_scan and frame.az_axis is not None and frame.r_axis is not None:
            if (self._r_axis is None
                    or self._r_axis.shape != frame.r_axis.shape
                    or not np.array_equal(self._r_axis, frame.r_axis)
                    or self._az_eff.shape[0] != self._predict_az_eff_size(frame.az_axis)):
                self._build_lut(frame.az_axis, frame.r_axis)

            try:
                vals = frame.scan[self._expand, :]
            except IndexError:
                return
            if vals.shape != self._valid.shape:
                return
            valid_idx = self._lut[self._valid]
            # 保留按 dt 指数衰减后的余晖能量，再用当前帧回波做 max 保持（防噪声累加）
            np.maximum.at(self._cflat, valid_idx, vals[self._valid])

            fresh = frame.meta.get("fresh_az")
            if isinstance(fresh, tuple) and len(self._az_eff) > 1:
                a0, a1 = fresh
                idx = int((a0 + (a1 - a0) / 2) % len(self._az_eff))
                self._sweep_az = float(self._az_eff[idx])
            else:
                self._sweep_az = None
        else:
            self._sweep_az = None

        self._coverage = frame.meta.get("coverage")
        self._gaps = frame.meta.get("gaps")
        self._ew_meta = frame.meta.get("ew")
        self._fc_sol = frame.meta.get("fc_solution")
        self._deception_pts = list(frame.meta.get("deception_points") or [])

        self._tracks = list(tracks)
        self._update_trails(self._tracks)
        self._has_drawn_frame = True
        self._img_dirty = True
        self.update()

    # ------------------------------------------------------------------ #
    def _predict_az_eff_size(self, az_axis: np.ndarray) -> int:
        if az_axis.size == 1 and self._caps.az_fov > 0:
            return 61
        return az_axis.size

    def _build_lut(self, az_axis: np.ndarray, r_axis: np.ndarray) -> None:
        n_az = az_axis.size
        if n_az == 1 and self._caps.az_fov > 0:
            span = radians(min(359.0, self._caps.az_fov))
            az_eff = np.linspace(-span / 2, span / 2, 61, dtype=np.float32)
            expand = np.zeros(61, dtype=np.int64)
        else:
            az_eff = az_axis.astype(np.float32)
            expand = np.arange(n_az, dtype=np.int64)

        rmin, rmax = self._caps.range_min, self._caps.range_max
        r_px = (r_axis.astype(np.float32) - rmin) / max(1e-6, rmax - rmin) * self._radius_px
        px = self.RES / 2 + np.outer(np.sin(az_eff), r_px)
        py = self.RES / 2 - np.outer(np.cos(az_eff), r_px)
        ix = np.clip(px, 0, self.RES - 1).astype(np.int32)
        iy = np.clip(py, 0, self.RES - 1).astype(np.int32)

        self._lut = iy * self.RES + ix
        self._valid = np.broadcast_to(
            (r_px > 0.5)[None, :] & (r_px <= self._radius_px)[None, :], px.shape
        ).copy()
        self._expand = expand
        self._az_eff = az_eff
        self._r_axis = r_axis.copy()
        self._n_rng = r_axis.size

    # ------------------------------------------------------------------ #
    def paintEvent(self, _ev) -> None:
        pal = PALETTES[self._palette_name]
        w, h = self.width(), self.height()
        side = min(w, h)
        ox, oy = (w - side) / 2.0, (h - side) / 2.0
        cx, cy, R = ox + side / 2.0, oy + side / 2.0, side * 0.47

        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.fillRect(self.rect(), QColor(*pal["bg"]))

        # 仅在帧数据变化时重建膨胀光栅缓冲；悬停/拖拽重绘直接复用缓存
        if self._img_dirty or self._disp_buf is None:
            arr = (np.clip((self._cflat - 0.015) / 0.985, 0.0, 1.0) * 255).astype(np.uint8)
            arr = arr.reshape(self.RES, self.RES)
            self._disp_buf = np.ascontiguousarray(_dilate3(_dilate3(arr)))
            self._img_dirty = False
        arr = self._disp_buf
        img = QImage(arr.data, self.RES, self.RES, self.RES, QImage.Format_Indexed8)
        img.setColorTable(self._ctable)
        # 光栅按"圆的直径"铺，而不是按整个方框铺。
        # 原来方框边长是 2R/0.94，最外圈回波会比距离环还大出一圈，
        # 看起来就像"圆画歪了"。
        # 真运动：画面整体按本舰位移反向平移，本舰标记自己跑。
        # 网格保持不动 —— 真运动显示里，网格代表"屏幕空间"，运动的是回波。
        offpx, offpy = self._zone_offset_px(cx, cy, R)

        box = QRectF(cx - R, cy - R, 2.0 * R, 2.0 * R)
        # 裁剪 = 屏幕可视圆 ∩ 天线覆盖圆。
        # 只取前者会在真运动时露出"数据被切掉"的直角；
        # 只取后者会画到控件外面。取交集得到的"透镜"形状才是物理上正确的：
        # 天线只覆盖它自己那一圈，屏幕只显示它这一块。
        screen_clip = QPainterPath()
        screen_clip.addEllipse(QPointF(cx, cy), R, R)
        if offpx or offpy:
            ant_clip = QPainterPath()
            ant_clip.addEllipse(QPointF(cx - offpx, cy - offpy), R, R)
            clip = screen_clip.intersected(ant_clip)
        else:
            clip = screen_clip

        p.save()
        if offpx or offpy:
            p.translate(-offpx, -offpy)
        self._draw_map(p, cx, cy, R, pal)
        p.setClipPath(clip)
        if self._rot:
            p.translate(cx, cy)
            p.rotate(self._rot_deg)
            p.translate(-cx, -cy)
        p.drawImage(box, img)
        p.restore()

        # 天线覆盖圈：告诉用户"为什么数据到这儿就没了"
        if self.true_motion:
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(*pal["grid"]), 1, Qt.DotLine))
            p.drawEllipse(QPointF(cx - offpx, cy - offpy), R, R)

        p.save()
        p.setClipPath(screen_clip)
        self._draw_fov(p, cx, cy, R, pal)
        p.restore()
        self._draw_grid(p, cx, cy, R, pal)
        if self._north_up:
            p.setFont(QFont("Consolas", 10, QFont.Bold))
            p.setPen(QPen(QColor(*pal["text"])))
            p.drawText(QPointF(cx - 4, cy - R * 1.02), "N")
        self._draw_coverage(p, cx, cy, R, pal)

        # 这些是"挂在雷达上的东西"，真运动时要跟着平移，且严格裁剪在显示圆内（切换 2m 小量程不溢出）
        p.save()
        p.setClipPath(screen_clip)
        if offpx or offpy:
            p.translate(-offpx, -offpy)
        self._draw_zones(p, cx, cy, R, pal)
        self._draw_ew_overlays(p, cx, cy, R, pal)
        self._draw_sweep(p, cx, cy, R, pal)
        self._draw_carrier_state(p, cx, cy, R, pal)
        self._draw_trails(p, cx, cy, R, pal)
        self._draw_targets(p, cx, cy, R, pal)
        self._draw_ais(p, cx, cy, R, pal)
        self._draw_zone_drag(p, pal)
        p.restore()

        if self.true_motion:
            self._draw_own_ship(p, QPointF(cx - offpx, cy - offpy), pal)

        self._draw_ebl(p, cx, cy, R, pal)
        self._draw_probe(p, pal)
        self._draw_frame_badge(p, pal)
        if not self._has_drawn_frame and self._empty_hint_title:
            self._draw_empty_hint(p, cx, cy, R, pal)

        p.setPen(QPen(QColor(0, 0, 0, 0)))
        p.end()

    def set_empty_hint(self, title: str, subtitle: str = "") -> None:
        """设置无信号接入时的空态引导文案。"""
        self._empty_hint_title = str(title or "")
        self._empty_hint_sub = str(subtitle or "")
        self.update()

    def reset_empty_state(self) -> None:
        """断开链路后恢复空态引导展示。"""
        self._has_drawn_frame = False
        self._tracks.clear()
        self._trails.clear()
        self._rel_trails.clear()
        self._cflat.fill(0.0)
        self._img_dirty = True
        self.update()

    def _draw_empty_hint(self, p: QPainter, cx: float, cy: float, R: float, pal: dict) -> None:
        cw = min(max(280.0, R * 1.25), 420.0)
        title_f = QFont("Microsoft YaHei UI", 10, QFont.Bold)
        sub_f = QFont("Microsoft YaHei UI", 8)
        p.save()
        p.setFont(title_f)
        title_h = float(p.fontMetrics().height() + 4)
        sub_h = 0.0
        if self._empty_hint_sub:
            p.setFont(sub_f)
            sub_bounds = p.fontMetrics().boundingRect(
                QRect(0, 0, int(cw - 32), 240),
                Qt.AlignHCenter | Qt.TextWordWrap,
                self._empty_hint_sub,
            )
            sub_h = float(sub_bounds.height() + 4)
        pad_y = 14.0
        gap = 8.0 if sub_h > 0 else 0.0
        ch = pad_y * 2.0 + title_h + gap + sub_h
        rect = QRectF(cx - cw * 0.5, cy - ch * 0.5, cw, ch)
        bg_c = QColor(*pal["bg"])
        light_bg = bg_c.lightness() > 140
        card_fill = QColor(255, 255, 255, 224) if light_bg else QColor(15, 23, 42, 214)
        border_col = QColor(*pal["grid"])
        p.setPen(QPen(border_col, 1.0))
        p.setBrush(card_fill)
        p.drawRoundedRect(rect, 10.0, 10.0)
        p.setFont(title_f)
        p.setPen(QPen(QColor(*pal["text"])))
        p.drawText(
            QRectF(rect.left() + 14, rect.top() + pad_y, rect.width() - 28, title_h),
            Qt.AlignCenter,
            self._empty_hint_title,
        )
        if self._empty_hint_sub:
            p.setFont(sub_f)
            sub_col = QColor(*pal["dim"]) if "dim" in pal else QColor(*pal["text"])
            p.setPen(QPen(sub_col))
            p.drawText(
                QRectF(rect.left() + 16, rect.top() + pad_y + title_h + gap, rect.width() - 32, sub_h),
                Qt.AlignHCenter | Qt.AlignTop | Qt.TextWordWrap,
                self._empty_hint_sub,
            )
        p.restore()

    # ------------------------------------------------------------------ #
    def set_alarm_zones(
        self,
        zones: list[tuple],
        poly_zones: list[tuple] | None = None,
        auto_acquire_ids: Iterable[str] | None = None,
    ) -> None:
        """告警规则里的圆形与多边形禁入区，画到屏上（支持自动起批防区高亮）。"""
        self._zones = list(zones or [])
        if poly_zones is not None:
            self._poly_zones = list(poly_zones)
        acq = {str(rid) for rid in (auto_acquire_ids or ())}
        for z in self._zones:
            if len(z) >= 6 and bool(z[5]) and len(z) >= 5:
                acq.add(str(z[4]))
        for pz in self._poly_zones:
            if len(pz) >= 4 and bool(pz[3]) and len(pz) >= 3:
                acq.add(str(pz[2]))
        if auto_acquire_ids is not None or acq:
            self._auto_acquire_zone_ids = acq
        self.update()

    def set_ebl(self, az_deg: float | None, rng: float = 0.0) -> None:
        self._ebl = None if az_deg is None else (float(az_deg), float(rng))
        self.clear_probe()
        self.update()

    def _update_trails(self, tracks: list[Target]) -> None:
        if not self.show_trails:
            return
        alive: set[int] = set()
        pose = self._carrier_pose if self._world_frame else None
        for t in tracks:
            if t.tid < 0:
                continue
            alive.add(t.tid)
            if pose is not None:
                tx_true, ty_true = float(t.x), float(t.y)
                dx, dy = tx_true - float(pose.x), ty_true - float(pose.y)
                yaw = radians(float(pose.yaw_deg))
                cy_w, sy_w = cos(yaw), sin(yaw)
                tx_rel = dx * cy_w - dy * sy_w
                ty_rel = dx * sy_w + dy * cy_w
            else:
                tx_rel, ty_rel = float(t.x), float(t.y)
                if self.true_motion:
                    tx_true = tx_rel + self.origin[0]
                    ty_true = ty_rel + self.origin[1]
                else:
                    tx_true, ty_true = tx_rel, ty_rel

            dq_true = self._trails.get(t.tid)
            if dq_true is None:
                dq_true = deque(maxlen=self.trail_len)
                self._trails[t.tid] = dq_true
            if not dq_true or abs(dq_true[-1][0] - tx_true) > 1e-3 or abs(dq_true[-1][1] - ty_true) > 1e-3:
                dq_true.append((tx_true, ty_true))

            dq_rel = self._rel_trails.get(t.tid)
            if dq_rel is None:
                dq_rel = deque(maxlen=self.trail_len)
                self._rel_trails[t.tid] = dq_rel
            if not dq_rel or abs(dq_rel[-1][0] - tx_rel) > 1e-3 or abs(dq_rel[-1][1] - ty_rel) > 1e-3:
                dq_rel.append((tx_rel, ty_rel))

        for tid in [k for k in self._trails if k not in alive]:
            del self._trails[tid]
        for tid in [k for k in self._rel_trails if k not in alive]:
            del self._rel_trails[tid]

    def _draw_trails(self, p: QPainter, cx, cy, R, pal) -> None:
        if not self.show_trails:
            return
        use_rel = self.trail_mode == "relative"
        src_map = self._rel_trails if (use_rel and self._rel_trails) else self._trails
        if not src_map:
            return
        rmax = max(1e-6, self._caps.range_max)
        base = QColor(*pal["dim"]) if "dim" in pal else QColor(90, 120, 104)
        pose = self._carrier_pose if (use_rel and self._world_frame) else None
        if pose is not None:
            yaw = radians(float(pose.yaw_deg))
            cy_w, sy_w = cos(yaw), sin(yaw)
        else:
            cy_w, sy_w = 1.0, 0.0

        pen_base = QPen(QColor(base.red(), base.green(), base.blue(), 90), 1.2)
        pen_recent = QPen(QColor(base.red(), base.green(), base.blue(), 170), 1.6)
        dense_trails = len(src_map) > 250
        p.setBrush(Qt.NoBrush)

        for _tid, pts in src_map.items():
            if len(pts) < 2:
                continue
            pts_iter = pts if not dense_trails or len(pts) <= 6 else (pts[0], pts[len(pts) // 2], pts[-2], pts[-1])
            poly = QPolygonF()
            for (px, py) in pts_iter:
                if pose is not None:
                    x = px * cy_w + py * sy_w + float(pose.x)
                    y = -px * sy_w + py * cy_w + float(pose.y)
                elif not use_rel and self.true_motion:
                    x = px - self.origin[0]
                    y = py - self.origin[1]
                else:
                    x, y = px, py
                r = hypot(x, y)
                if r > rmax:
                    continue
                poly.append(self._pt(cx, cy, r / rmax * R, atan2(x, y)))
            if poly.size() < 2:
                continue
            p.setPen(pen_base)
            p.drawPolyline(poly)
            # 最近几段再描一遍，做出"越旧越淡"的效果
            if not dense_trails and poly.size() >= 8:
                recent = QPolygonF([poly.at(i) for i in range(poly.size() - 8, poly.size())])
                p.setPen(pen_recent)
                p.drawPolyline(recent)

    def _draw_carrier_state(self, p: QPainter, cx: float, cy: float, R: float, pal: dict) -> None:
        """在 WORLD FRAME 下绘制移动载体当前世界坐标轮廓箭头与已行进轨迹线。"""
        if not self._world_frame:
            return
        rmax = max(1e-6, self._caps.range_max)
        trail_col = QColor(56, 189, 248, 195)
        if len(self._carrier_trail) >= 2:
            poly = QPolygonF()
            for wx, wy in self._carrier_trail:
                rr = hypot(wx, wy)
                if rr <= rmax * 1.15:
                    poly.append(self._pt(cx, cy, rr / rmax * R, atan2(wx, wy)))
            if poly.size() >= 2:
                p.save()
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(trail_col, 1.8, Qt.DashLine))
                p.drawPolyline(poly)
                p.restore()

        pose = self._carrier_pose
        if pose is not None:
            rr = hypot(pose.x, pose.y)
            if rr <= rmax * 1.15:
                pt = self._pt(cx, cy, rr / rmax * R, atan2(pose.x, pose.y))
                a = radians(float(pose.yaw_deg)) + self._rot
                s = 10.5
                arrow = QPolygonF([
                    QPointF(pt.x() + s * sin(a), pt.y() - s * cos(a)),
                    QPointF(pt.x() + (s * 0.85) * sin(a + 2.35), pt.y() - (s * 0.85) * cos(a + 2.35)),
                    QPointF(pt.x() - (s * 0.30) * sin(a), pt.y() + (s * 0.30) * cos(a)),
                    QPointF(pt.x() + (s * 0.85) * sin(a - 2.35), pt.y() - (s * 0.85) * cos(a - 2.35)),
                ])
                p.save()
                p.setBrush(QColor(56, 189, 248, 80))
                p.setPen(QPen(QColor(56, 189, 248, 240), 1.8))
                p.drawPolygon(arrow)
                p.setFont(mono_font(7, bold=True))
                p.drawText(QPointF(pt.x() + 11.0, pt.y() + 3.0), "CAR")
                p.restore()

    def _draw_frame_badge(self, p: QPainter, pal: dict) -> None:
        """在 PPI 顶部角标清晰标明当前坐标参考系（BODY FRAME / WORLD FRAME）。"""
        p.save()
        p.setFont(mono_font(8, bold=True))
        if self._world_frame:
            if self._carrier_pose is not None:
                txt = (
                    f"WORLD FRAME · ({self._carrier_pose.x:.1f}, {self._carrier_pose.y:.1f})m "
                    f"{self._carrier_pose.yaw_deg:05.1f}°"
                )
            else:
                txt = "WORLD FRAME"
            fg = QColor(56, 189, 248, 245)
            border = QColor(56, 189, 248, 190)
        else:
            txt = "BODY FRAME"
            fg = QColor(*pal["text"])
            border = QColor(*pal["grid"])
        if self.show_trails:
            txt += " · T-TRAIL" if self.trail_mode == "true" else " · R-TRAIL"
        fm = p.fontMetrics()
        tw = fm.horizontalAdvance(txt)
        bx, by = 10.0, 10.0
        bg = QColor(*pal["bg"])
        bg.setAlpha(215)
        p.setBrush(bg)
        p.setPen(QPen(border, 1.0))
        p.drawRoundedRect(QRectF(bx, by, tw + 14.0, 20.0), 4.0, 4.0)
        p.setPen(QPen(fg))
        p.drawText(QPointF(bx + 7.0, by + 14.0), txt)
        p.restore()

    def _is_auto_acquire_zone(self, rid: str, item: tuple) -> bool:
        if str(rid) in self._auto_acquire_zone_ids:
            return True
        if len(item) >= 6 and bool(item[5]):
            return True
        if len(item) == 4 and bool(item[3]) and isinstance(item[0], (list, tuple)):
            return True
        return False

    def _point_in_auto_acq_zone(self, tx: float, ty: float) -> bool:
        for z in self._zones:
            rid = str(z[4]) if len(z) > 4 else ""
            if not self._is_auto_acquire_zone(rid, z):
                continue
            cx_z, cy_z, r_z = float(z[0]), float(z[1]), float(z[2])
            if hypot(tx - cx_z, ty - cy_z) <= r_z:
                return True
        for pz in self._poly_zones:
            pts, _lvl, rid = pz[0], pz[1], pz[2]
            if self._is_auto_acquire_zone(str(rid), pz) and point_in_polygon(tx, ty, pts):
                return True
        return False

    def _draw_zones(self, p: QPainter, cx, cy, R, pal) -> None:
        if not self.show_zones or (not self._zones and not self._poly_zones):
            return
        rmax = max(1e-6, self._caps.range_max)
        colors = {"crit": QColor(240, 70, 55, 180), "warn": QColor(232, 163, 58, 160),
                  "info": QColor(120, 190, 150, 140)}
        p.setBrush(Qt.NoBrush)
        p.setFont(mono_font(8))
        for z in self._zones:
            x, y, r, level = z[0], z[1], z[2], z[3]
            rid = str(z[4]) if len(z) > 4 else ""
            if self._zone_op and self._zone_op[1] == rid:
                x, y, r = self._zone_op[2], self._zone_op[3], self._zone_op[4]
            rr = hypot(x, y)
            ctr = self._pt(cx, cy, rr / rmax * R, atan2(x, y))
            rad = max(3.0, r / rmax * R)
            auto_acq = self._is_auto_acquire_zone(rid, z)
            col = QColor(56, 189, 248, 220) if auto_acq else colors.get(level, colors["warn"])
            selected = bool(rid) and rid == self._zone_selected
            p.setBrush(QColor(56, 189, 248, 26) if auto_acq else Qt.NoBrush)
            p.setPen(QPen(QColor(255, 190, 80) if selected else col,
                          2.4 if selected else (1.8 if auto_acq else 1.2),
                          Qt.SolidLine if (selected or auto_acq) else Qt.DashLine))
            p.drawEllipse(ctr, rad, rad)
            p.setBrush(Qt.NoBrush)
            if auto_acq:
                p.setPen(QPen(QColor(56, 189, 248, 235)))
                p.drawText(QPointF(ctr.x() - 28.0, ctr.y() - rad - 4.0), "AUTO-ACQ")
            # 圆心画个小十字；编辑模式下在边缘画拖拽手柄
            p.setPen(QPen(col, 1))
            p.drawLine(QPointF(ctr.x() - 3, ctr.y()), QPointF(ctr.x() + 3, ctr.y()))
            p.drawLine(QPointF(ctr.x(), ctr.y() - 3), QPointF(ctr.x(), ctr.y() + 3))
            if self.zone_mode or selected:
                p.setBrush(QColor(255, 190, 80))
                p.drawEllipse(QPointF(ctr.x() + rad, ctr.y()), 4.0, 4.0)
                p.setBrush(Qt.NoBrush)
        for pz in self._poly_zones:
            pts, level, rid = pz[0], pz[1], pz[2]
            if len(pts) < 3:
                continue
            s_rid = str(rid)
            live_pts = self._poly_op[2] if (self._poly_op and self._poly_op[0] == s_rid) else pts
            scr_pts = [self._pt(cx, cy, hypot(x, y) / rmax * R, atan2(x, y)) for x, y in live_pts]
            poly = QPolygonF(scr_pts)
            auto_acq = self._is_auto_acquire_zone(s_rid, pz)
            col = QColor(56, 189, 248, 220) if auto_acq else colors.get(level, colors["warn"])
            selected = bool(s_rid) and s_rid == self._zone_selected
            p.setBrush(QColor(56, 189, 248, 24) if auto_acq else Qt.NoBrush)
            p.setPen(QPen(QColor(255, 190, 80) if selected else col,
                          2.2 if selected else (1.8 if auto_acq else 1.4),
                          Qt.SolidLine if (selected or auto_acq) else Qt.DashLine))
            p.drawPolygon(poly)
            p.setBrush(Qt.NoBrush)
            if auto_acq and scr_pts:
                p.setPen(QPen(QColor(56, 189, 248, 235)))
                p.drawText(QPointF(scr_pts[0].x() - 20.0, scr_pts[0].y() - 6.0), "AUTO-ACQ")
            if self.zone_mode or selected:
                p.setBrush(QColor(255, 190, 80))
                p.setPen(QPen(QColor(40, 40, 40), 1))
                for sp in scr_pts:
                    p.drawRect(QRectF(sp.x() - 3.5, sp.y() - 3.5, 7.0, 7.0))
                p.setBrush(Qt.NoBrush)

    def _draw_ebl(self, p: QPainter, cx, cy, R, pal) -> None:
        """EBL（电子方位线）+ VRM（可变距离圈）。

        真实雷达上的标配：拿它量"那个回波在多少度、多远"。
        我们已经有网格，但量一个具体位置还是得有根可动的线。
        """
        if not self.show_ebl or self._ebl is None:
            return
        az, rng = self._ebl
        txt_rgb = pal["text"]
        col = QColor(txt_rgb[0], txt_rgb[1], txt_rgb[2], 210)
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(col, 1, Qt.DashLine))
        p.drawLine(QPointF(cx, cy), self._pt(cx, cy, R, radians(az)))

        rmax = max(1e-6, self._caps.range_max)
        if rng > 0:
            ring = max(2.0, min(rng, rmax) / rmax * R)
            p.setPen(QPen(QColor(txt_rgb[0], txt_rgb[1], txt_rgb[2], 140), 1, Qt.DotLine))
            p.drawEllipse(QPointF(cx, cy), ring, ring)

        p.setFont(mono_font(9))
        txt = f"EBL {az:05.1f}°  VRM {rng:.2f} m"
        tw = p.fontMetrics().horizontalAdvance(txt)
        p.setPen(QPen(col))
        p.drawText(QPointF(max(4.0, cx + R * 0.30 - tw / 2), cy + R * 0.52 + 12), txt)

    # ------------------------------------------------------------------ #
    def _draw_coverage(self, p: QPainter, cx, cy, R, pal) -> None:
        """多站融合时画扇区边界、传感器编号和盲区。

        "6 个 60° 拼 360°"这件事，光说没用，得能一眼看出哪块是哪个模块管的、
        哪里还有洞。盲区用红色弧段标出来，这是验收"无死角"的唯一依据。
        """
        if not self._coverage:
            return

        f = mono_font(8)
        p.setFont(f)
        fm = p.fontMetrics()
        dim = QColor(*pal["grid_dim"])

        for i, s in enumerate(self._coverage):
            bearing = float(s.get("bearing", 0.0))
            fov = float(s.get("fov", 120.0))
            online = bool(s.get("online", True))
            col = dim if online else QColor(120, 60, 55, 170)

            for a_deg in (bearing - fov / 2.0, bearing + fov / 2.0):
                p.setPen(QPen(col, 1, Qt.DotLine))
                p.drawLine(QPointF(cx, cy), self._pt(cx, cy, R, radians(a_deg)))

            lab = str(s.get("name", f"S{i + 1}"))
            tw = fm.horizontalAdvance(lab)
            p.setPen(QPen(QColor(*pal["text"]) if online else QColor(170, 100, 90)))
            lp = self._pt(cx, cy, R * 0.90, radians(bearing))
            p.drawText(QPointF(lp.x() - tw / 2, lp.y() + 3), lab)

        # 盲区：外圈红色弧段
        if not self._gaps:
            return
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor(240, 60, 48, 210), 4))
        rect = QRectF(cx - R * 0.985, cy - R * 0.985, R * 1.97, R * 1.97)
        for a0, a1 in self._gaps:
            span = (a1 - a0) % 360.0
            if span <= 0.2:
                continue
            # Qt 的角从 3 点钟起算、逆时针为正；本工程的方位角从 12 点起算、顺时针为正。
            # 北向朝上时整幅图转了 _rot_deg，弧段也要跟着转。
            p.drawArc(rect, int((90.0 - a1 - self._rot_deg) * 16), int(span * 16))

    # ------------------------------------------------------------------ #
    def _draw_fov(self, p: QPainter, cx, cy, R, pal) -> None:
        if len(self._az_eff) <= 1:
            return
        a_lo = float(self._az_eff[0])
        a_hi = float(self._az_eff[-1])
        if abs(a_hi - a_lo) > radians(350):
            return
        poly = [QPointF(cx, cy)]
        for k in range(49):
            a = a_lo + (a_hi - a_lo) * k / 48.0
            poly.append(self._pt(cx, cy, R, a))
        c = pal["grid_dim"]
        p.setBrush(QColor(c[0], c[1], c[2], 40))
        p.setPen(QPen(QColor(pal["grid"][0], pal["grid"][1], pal["grid"][2], 120), 1))
        p.drawPolygon(QPolygonF(poly))
        p.setBrush(Qt.NoBrush)

    def _draw_grid(self, p: QPainter, cx, cy, R, pal) -> None:
        g = QColor(*pal["grid"])
        gd = QColor(*pal["grid_dim"])
        p.setFont(mono_font(9))

        # 距离环
        for i in range(1, 5):
            rr = R * i / 4.0
            p.setPen(QPen(gd, 1, Qt.DashLine))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(QPointF(cx, cy), rr, rr)
            if i % 2 == 0:
                rng = self._caps.range_min + (self._caps.range_max - self._caps.range_min) * i / 4.0
                p.setPen(QPen(g))
                p.drawText(QPointF(cx + rr * 0.72, cy - rr * 0.72),
                           _fmt_rng(rng, self._caps.range_max))

        # 十字
        p.setPen(QPen(gd, 1))
        p.drawLine(QPointF(cx - R, cy), QPointF(cx + R, cy))
        p.drawLine(QPointF(cx, cy - R), QPointF(cx, cy + R))

        # 方位刻度
        if len(self._az_eff) <= 1:
            return
        a_lo = degrees(float(self._az_eff[0]))
        a_hi = degrees(float(self._az_eff[-1]))
        full = abs(a_hi - a_lo) > 350
        span = 360.0 if full else (a_hi - a_lo)
        step = 30.0 if full else 15.0
        n = int(span / step) + 1
        for k in range(n):
            ang_deg = (a_lo + step * k) if not full else (-180.0 + step * k)
            a = radians(ang_deg)
            p.setPen(QPen(g, 1))
            p.drawLine(self._pt(cx, cy, R * 0.94, a), self._pt(cx, cy, R, a))
            if k % 2 == 0:
                # 刻度数字要跟着转：北向朝上时"000"应该出现在北边
                lab = f"{(ang_deg + self._rot_deg + 360) % 360:03.0f}"
                p.setPen(QPen(QColor(*pal["text"])))
                tw = p.fontMetrics().horizontalAdvance(lab)
                lp = self._pt(cx, cy, R * 0.845, a)
                p.drawText(QPointF(lp.x() - tw / 2, lp.y() + 4), lab)

    def _draw_ew_overlays(self, p: QPainter, cx: float, cy: float, R: float, pal: dict) -> None:
        """F2/F3：烧穿距离圈、ESM 干扰方位截获弧段、模拟火控前置角引导与多站疑似欺骗警示。"""
        rmax = max(1e-6, self._caps.range_max)
        rmin = self._caps.range_min
        span = max(1e-6, rmax - rmin)
        p.setFont(mono_font(8))

        ew = self._ew_meta
        if isinstance(ew, dict) and ew.get("jam_mode") not in (None, "none"):
            bt = float(ew.get("burn_through_m", 0.0) or 0.0)
            jsr_db = float(ew.get("jsr_db", 0.0) or 0.0)
            if rmin <= bt <= rmax:
                rad = max(8.0, (bt - rmin) / span * R)
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor(245, 158, 11, 195), 1.3, Qt.DashDotLine))
                p.drawEllipse(QPointF(cx, cy), rad, rad)
                ag = " [捷变ECCM]" if ew.get("eccm_agility") else ""
                p.setPen(QPen(QColor(245, 158, 11, 230)))
                p.drawText(QPointF(cx + rad * 0.70, cy + rad * 0.70),
                           f"烧穿 {bt:.1f}m · JSR {jsr_db:+.1f}dB{ag}")

            # F3 ESM / RWR 外环干扰源方位截获扇区
            az_c = float(ew.get("jam_az_deg", 0.0) or 0.0)
            bw = max(8.0, float(ew.get("jam_bw_deg", 30.0) or 30.0))
            if ew.get("jam_mode") in ("spot", "chaff", "drfm", "rgpo", "isrj"):
                a_hi = az_c + bw * 0.5
                rect = QRectF(cx - R * 0.985, cy - R * 0.985, R * 1.97, R * 1.97)
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor(244, 63, 94, 210), 3.5))
                p.drawArc(rect, int((90.0 - a_hi - self._rot_deg) * 16), int(bw * 16))
                lp = self._pt(cx, cy, R * 0.90, radians(az_c))
                p.setPen(QPen(QColor(244, 63, 94, 235)))
                p.drawText(QPointF(lp.x() - 26, lp.y() - 4), f"ESM {az_c:.0f}°")

        fc = self._fc_sol
        if isinstance(fc, dict) and fc.get("simulated_only"):
            tx, ty = float(fc.get("tx", 0.0)), float(fc.get("ty", 0.0))
            ix, iy = float(fc.get("ix", 0.0)), float(fc.get("iy", 0.0))
            pr_t = hypot(tx, ty)
            pr_i = hypot(ix, iy)
            if pr_t > 1e-3 and pr_i <= rmax * 1.15:
                pt_t = self._pt(cx, cy, max(0.0, (pr_t - rmin) / span) * R, atan2(tx, ty))
                pt_i = self._pt(cx, cy, min(R, max(0.0, (pr_i - rmin) / span) * R), atan2(ix, iy))
                lead_col = QColor(6, 182, 212, 220)
                p.setPen(QPen(lead_col, 1.3, Qt.DashLine))
                p.drawLine(QPointF(cx, cy), pt_i)
                p.setPen(QPen(QColor(6, 182, 212, 150), 1.0, Qt.DotLine))
                p.drawLine(pt_t, pt_i)
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(lead_col, 1.5))
                p.drawPolygon(QPolygonF([
                    QPointF(pt_i.x(), pt_i.y() - 5), QPointF(pt_i.x() + 5, pt_i.y()),
                    QPointF(pt_i.x(), pt_i.y() + 5), QPointF(pt_i.x() - 5, pt_i.y()),
                ]))
                p.drawText(QPointF(pt_i.x() + 7, pt_i.y() + 4),
                           f"模拟前置 {fc.get('lead_deg', 0.0):+.1f}° ({fc.get('tti_s', 0.0):.1f}s)")

        for dx, dy in self._deception_pts:
            rr = hypot(dx, dy)
            if rmin <= rr <= rmax:
                pt = self._pt(cx, cy, (rr - rmin) / span * R, atan2(dx, dy))
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor(245, 158, 11, 225), 1.6, Qt.DashLine))
                p.drawEllipse(pt, 10.0, 10.0)
                p.drawText(QPointF(pt.x() + 12, pt.y() - 6), "疑似欺骗")

    def _draw_sweep(self, p: QPainter, cx, cy, R, pal) -> None:
        if self._sweep_az is None or self._caps.scan_mode != "rotating":
            return
        c = pal["stops"][-1][1]
        p.setPen(QPen(QColor(c[0], c[1], c[2], 190), 1.4))
        p.drawLine(QPointF(cx, cy), self._pt(cx, cy, R, self._sweep_az))

    def _draw_targets(self, p: QPainter, cx, cy, R, pal) -> None:
        if not self._tracks:
            return
        caps = self._caps
        tc_rgb = tuple(pal["target"])
        lc_rgb = tuple(pal["lock"])
        f = mono_font(9)
        p.setFont(f)
        fm = p.fontMetrics()
        span = max(1e-6, caps.range_max - caps.range_min)
        r_min = caps.range_min
        px_per_m = R / span
        dense_mode = len(self._tracks) > 120
        label_budget = 60 if dense_mode else len(self._tracks)
        labels_drawn = 0
        placed: list[tuple[float, float, float, float]] = []

        recede_rgb = (2, 132, 199) if sum(pal["bg"]) > 384 else (56, 189, 248)
        approach_rgb = (235, 82, 58)
        color_cache: dict[tuple[int, int, int], QColor] = {}
        sym_pen_cache: dict[tuple[int, int, int], QPen] = {}
        txt_pen_cache: dict[tuple[int, int, int], QPen] = {}
        batch_lines: dict[tuple[int, int, int], list[QLineF]] = {}
        batch_ellipses: list[tuple[tuple[int, int, int], float, float, float, bool]] = []

        bg_rgb = pal["bg"]
        shadow_pen = QPen(QColor(bg_rgb[0], bg_rgb[1], bg_rgb[2], 200))
        tentative_pen = QPen(QColor(150, 162, 178, 175), 1.1, Qt.DotLine)
        tentative_txt_pen = QPen(QColor(150, 162, 178, 175))
        auto_acq_pen = QPen(QColor(56, 189, 248, 230), 1.3)

        def _color_for(rgb: tuple[int, int, int]) -> QColor:
            c = color_cache.get(rgb)
            if c is None:
                c = QColor(*rgb)
                color_cache[rgb] = c
            return c

        def _sym_pen(rgb: tuple[int, int, int]) -> QPen:
            pen = sym_pen_cache.get(rgb)
            if pen is None:
                pen = QPen(_color_for(rgb), 1.3)
                sym_pen_cache[rgb] = pen
            return pen

        def _txt_pen(rgb: tuple[int, int, int]) -> QPen:
            pen = txt_pen_cache.get(rgb)
            if pen is None:
                pen = QPen(_color_for(rgb))
                txt_pen_cache[rgb] = pen
            return pen

        for t in self._tracks:
            r = (t.rng - r_min) * px_per_m
            if r < 0 or r > R:
                continue
            a = t.az + self._rot
            x = cx + r * sin(a)
            y = cy - r * cos(a)

            if getattr(t, "tentative", False):
                if dense_mode:
                    batch_ellipses.append((pal["dim"], x, y, 4.0, True))
                else:
                    p.setBrush(Qt.NoBrush)
                    p.setPen(tentative_pen)
                    p.drawEllipse(QPointF(x, y), 4.0, 4.0)
                    p.setPen(tentative_txt_pen)
                    p.drawText(QPointF(x + 7, y + 3), f"P{t.tid}")
                continue

            # 颜色：锁定 > 威胁等级 > 多普勒趋近/远离着色 > 默认色
            if t.locked:
                rgb = lc_rgb
            elif t.threat >= 3:
                rgb = (255, 52, 40)
            elif t.threat == 2:
                rgb = (255, 138, 40)
            elif t.threat == 1:
                rgb = (232, 176, 66)
            elif self.doppler_color and t.speed >= 0.08 and t.rng > 1e-4:
                # 径向接近速率 >0 表示靠近本平台（暖红告警），远离表示拉开（青蓝安全）
                vr = -(t.x * t.vx + t.y * t.vy) / t.rng
                if vr > 0.08:
                    rgb = approach_rgb
                elif vr < -0.08:
                    rgb = recede_rgb
                else:
                    rgb = tc_rgb
            else:
                rgb = tc_rgb

            # 2σ 航迹误差置信椭圆（根据 3D Kalman 协方差阵 [cov_x, cov_xy; cov_xy, cov_y] 特征分解）
            cov_x = float(getattr(t, "cov_x", 0.0))
            cov_y = float(getattr(t, "cov_y", 0.0))
            cov_xy = float(getattr(t, "cov_xy", 0.0))
            if self.show_cov and (cov_x > 1e-4 or cov_y > 1e-4):
                tr_c = cov_x + cov_y
                disc = sqrt(max(0.0, (cov_x - cov_y) ** 2 + 4.0 * cov_xy * cov_xy))
                lam1 = max(1e-4, 0.5 * (tr_c + disc))
                lam2 = max(1e-4, 0.5 * (tr_c - disc))
                rx_px = max(4.0, min(R * 0.45, 2.0 * sqrt(lam1) * px_per_m))
                ry_px = max(3.0, min(R * 0.45, 2.0 * sqrt(lam2) * px_per_m))
                ang_body = degrees(0.5 * atan2(2.0 * cov_xy, cov_x - cov_y))
                scr_deg = -ang_body + self._rot_deg
                p.save()
                p.translate(x, y)
                p.rotate(scr_deg)
                p.setBrush(QColor(rgb[0], rgb[1], rgb[2], 22))
                p.setPen(QPen(QColor(rgb[0], rgb[1], rgb[2], 135), 1.0, Qt.DashLine))
                p.drawEllipse(QPointF(0.0, 0.0), rx_px, ry_px)
                p.restore()
                p.setBrush(Qt.NoBrush)

            if t.locked:
                h = 7.0
                p.setPen(QPen(_color_for(rgb), 1.4))
                for sx, sy in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
                    x0, y0 = x + sx * h, y + sy * h
                    p.drawLine(QPointF(x0, y0 - sy * 5), QPointF(x0, y0))
                    p.drawLine(QPointF(x0, y0), QPointF(x0 - sx * 5, y0))
                p.drawLine(QPointF(cx, cy), QPointF(x, y))
            elif (not dense_mode or self._auto_acquire_zone_ids) and self.show_zones and self._point_in_auto_acq_zone(t.x, t.y):
                p.setPen(auto_acq_pen)
                p.setBrush(Qt.NoBrush)
                p.drawEllipse(QPointF(x, y), 7.5, 7.5)

            if dense_mode and not t.locked:
                if t.cls == "友":
                    batch_ellipses.append((rgb, x, y, 4.4, False))
                else:
                    lines = batch_lines.get(rgb)
                    if lines is None:
                        lines = []
                        batch_lines[rgb] = lines
                    if t.cls == "敌":
                        lines.append(QLineF(x, y - 5.2, x + 5.2, y + 3.6))
                        lines.append(QLineF(x + 5.2, y + 3.6, x - 5.2, y + 3.6))
                        lines.append(QLineF(x - 5.2, y + 3.6, x, y - 5.2))
                    elif t.cls == "未知":
                        lines.append(QLineF(x, y - 5.4, x + 5.4, y))
                        lines.append(QLineF(x + 5.4, y, x, y + 5.4))
                        lines.append(QLineF(x, y + 5.4, x - 5.4, y))
                        lines.append(QLineF(x - 5.4, y, x, y - 5.4))
                    else:
                        lines.append(QLineF(x, y - 4.5, x + 4.5, y + 3.5))
                        lines.append(QLineF(x + 4.5, y + 3.5, x - 4.5, y + 3.5))
                        lines.append(QLineF(x - 4.5, y + 3.5, x, y - 4.5))
            else:
                p.setPen(_sym_pen(rgb))
                p.setBrush(Qt.NoBrush)
                # 符号按 IFF 分类走：敌三角、友圆、未知菱形，和真实显控的约定一致
                if t.cls == "敌":
                    p.drawPolygon(QPolygonF([QPointF(x, y - 5.2), QPointF(x + 5.2, y + 3.6),
                                             QPointF(x - 5.2, y + 3.6)]))
                elif t.cls == "友":
                    p.drawEllipse(QPointF(x, y), 4.4, 4.4)
                elif t.cls == "未知":
                    p.drawPolygon(QPolygonF([QPointF(x, y - 5.4), QPointF(x + 5.4, y),
                                             QPointF(x, y + 5.4), QPointF(x - 5.4, y)]))
                else:
                    p.drawPolygon(QPolygonF([QPointF(x, y - 4.5), QPointF(x + 4.5, y + 3.5),
                                             QPointF(x - 4.5, y + 3.5)]))

            want_label = (not dense_mode) or t.locked or t.threat >= 2 or labels_drawn < label_budget
            if not want_label:
                continue
            labels_drawn += 1

            lab = f"T{t.tid} {_fmt_rng(t.rng, caps.range_max)}"
            if caps.has_velocity and t.speed >= 0.05:
                lab += f" {t.speed:.0f}m/s"
            tw = fm.horizontalAdvance(lab)
            tx = x + 9 if x < cx + R * 0.6 else x - 9 - tw
            ty = y - 9 if y > cy else y + 16

            # 标签避让：多目标挤在一起时标签会糊成一团，往下错开直到不重叠。
            # 真实显控台也有这个问题，标准做法就是错位 + 引线。
            for _ in range(6):
                rect = (tx - 2, ty - 10, tw + 4, 13)
                clash = any(
                    not (rect[0] + rect[2] < r_b[0] or r_b[0] + r_b[2] < rect[0]
                         or rect[1] + rect[3] < r_b[1] or r_b[1] + r_b[3] < rect[1])
                    for r_b in placed)
                if not clash:
                    break
                ty += 12
            placed.append((tx - 2, ty - 10, tw + 4, 13))

            if abs(ty - (y - 9 if y > cy else y + 16)) > 1.0:
                p.setPen(QPen(QColor(rgb[0], rgb[1], rgb[2], 110), 1, Qt.DotLine))
                p.drawLine(QPointF(x + (5 if tx > x else -5), y),
                           QPointF(tx + (0 if tx > x else tw), ty - 3))

            p.setPen(shadow_pen)
            p.drawText(QPointF(tx + 1, ty + 1), lab)
            p.setPen(_txt_pen(rgb))
            p.drawText(QPointF(tx, ty), lab)

        if batch_lines or batch_ellipses:
            p.setBrush(Qt.NoBrush)
            for rgb, lines in batch_lines.items():
                p.setPen(_sym_pen(rgb))
                p.drawLines(lines)
            for rgb, ex, ey, er, is_tentative in batch_ellipses:
                p.setPen(tentative_pen if is_tentative else _sym_pen(rgb))
                p.drawEllipse(QPointF(ex, ey), er, er)

    # ------------------------------------------------------------------ #
    def _geometry(self) -> tuple[float, float, float]:
        w, h = self.width(), self.height()
        side = min(w, h)
        ox, oy = (w - side) / 2.0, (h - side) / 2.0
        return ox + side / 2.0, oy + side / 2.0, side * 0.47

    # ------------------------------------------------------------------ #
    # 北向 / 艏向
    # ------------------------------------------------------------------ #
    def set_orientation(self, north_up: bool, heading_deg: float = 0.0) -> None:
        """切换"艏向朝上 / 北向朝上"。

        实现只在一处：把所有方位加一个固定旋转量 `_rot`。
        图像用 QPainter 旋转，矢量元素统一走 `_pt()` —— 漏一处就会错位，
        所以下面所有绘制函数都不再直接写 sin/cos。
        """
        rot = (heading_deg % 360.0) if north_up else 0.0
        self._north_up = bool(north_up)
        self._heading_deg = float(heading_deg) % 360.0
        new_rot = radians(rot)
        if abs(new_rot - self._rot) > 1e-9:
            self._rot = new_rot
            self._rot_deg = rot
            self.update()

    def _pt(self, cx: float, cy: float, r: float, az_rad: float) -> QPointF:
        """极坐标 → 屏幕点，自动叠加朝向旋转。"""
        a = az_rad + self._rot
        return QPointF(cx + r * sin(a), cy - r * cos(a))

    def pick_target(self, pos) -> int:
        """屏幕坐标 -> 最近的目标航迹号，超出 14 像素算没点中。"""
        cx, cy, R = self._geometry()
        offpx, offpy = self._zone_offset_px(cx, cy, R)
        caps = self._caps
        span = max(1e-6, caps.range_max - caps.range_min)
        best: tuple[float, int] | None = None
        for t in self._tracks:
            if getattr(t, "tentative", False):
                continue
            r = (t.rng - caps.range_min) / span * R
            pt = self._pt(cx, cy, r, t.az)
            d = hypot(pos.x() - (pt.x() - offpx), pos.y() - (pt.y() - offpy))
            if d <= 14.0 and (best is None or d < best[0]):
                best = (d, t.tid)
        return best[1] if best else -1

    def _hit_sensor_ray(self, pos) -> int | None:
        if not self.calib_mode or not self._coverage:
            return None
        cx, cy, R = self._geometry()
        dx, dy = pos.x() - cx, pos.y() - cy
        pr = hypot(dx, dy)
        if pr < R * 0.15 or pr > R * 1.02:
            return None
        for i, s in enumerate(self._coverage):
            bearing = float(s.get("bearing", 0.0))
            lp = self._pt(cx, cy, pr, radians(bearing))
            if hypot(pos.x() - lp.x(), pos.y() - lp.y()) <= 16.0:
                return i
        return None

    def _zone_offset_px(self, cx: float, cy: float, R: float) -> tuple[float, float]:
        if not self.true_motion:
            return 0.0, 0.0
        rmax = max(1e-6, self._caps.range_max)
        ox, oy = self.origin[0], self.origin[1]
        if not self._north_up and abs(self._heading_deg) > 1e-6:
            h = radians(self._heading_deg)
            ch, sh = cos(h), sin(h)
            ox, oy = ox * ch - oy * sh, oy * ch + ox * sh
        return ox / rmax * R, -oy / rmax * R

    def _hit_zone_handle(self, pos) -> tuple[str, object] | None:
        """命中检测：优先多边形顶点，其次圆边缘调半径（resize），最后圆内移动（move）。"""
        if not self.show_zones or (not self._zones and not self._poly_zones):
            return None
        cx, cy, R = self._geometry()
        offpx, offpy = self._zone_offset_px(cx, cy, R)
        rmax = max(1e-6, self._caps.range_max)
        for pz in reversed(self._poly_zones):
            pts, _level, rid = pz[0], pz[1], pz[2]
            s_rid = str(rid)
            for idx, (vx, vy) in enumerate(pts):
                sp = self._pt(cx, cy, hypot(vx, vy) / rmax * R, atan2(vx, vy))
                sp = QPointF(sp.x() - offpx, sp.y() - offpy)
                if hypot(pos.x() - sp.x(), pos.y() - sp.y()) <= 10.0:
                    return "poly_vtx", (s_rid, idx, [[float(a), float(b)] for a, b in pts])
        for z in reversed(self._zones):
            if len(z) < 5:
                continue
            x, y, r = float(z[0]), float(z[1]), float(z[2])
            ctr = self._pt(cx, cy, hypot(x, y) / rmax * R, atan2(x, y))
            ctr = QPointF(ctr.x() - offpx, ctr.y() - offpy)
            rad_px = max(3.0, r / rmax * R)
            dist_px = hypot(pos.x() - ctr.x(), pos.y() - ctr.y())
            if abs(dist_px - rad_px) <= 10.0:
                return "resize", z
            if dist_px < rad_px:
                return "move", z
        return None

    def _show_zone_menu(self, global_pos, rid: str) -> None:
        menu = QMenu(self)
        act_move = menu.addAction("移动 / 调整大小")
        act_edit = menu.addAction("编辑参数（名称 / 位置 / 半径）…")
        menu.addSeparator()
        act_del = menu.addAction("删除此警戒区")
        chosen = menu.exec_(global_pos)
        if chosen == act_move:
            self._zone_selected = rid
            self.zoneModeRequested.emit(True)
            self.update()
        elif chosen == act_edit:
            self._zone_selected = rid
            self.zoneEditRequested.emit(rid)
        elif chosen == act_del:
            self._zone_selected = rid
            self.zoneDeleteRequested.emit(rid)

    def mousePressEvent(self, ev) -> None:
        if ev.button() == Qt.RightButton and self.show_zones:
            hit = self._zone_at(ev.pos())
            if hit:
                self._zone_selected = hit
                self.update()
                self._show_zone_menu(ev.globalPos(), hit)
                return
        if self.calib_mode and ev.button() == Qt.LeftButton:
            s_idx = self._hit_sensor_ray(ev.pos())
            if s_idx is not None:
                self._calib_drag = s_idx
                self.setCursor(Qt.ClosedHandCursor)
                return
        if self.zone_mode:
            # 画区/调整模式：点中已有警戒区（多边形顶点/圆移动/半径）则拖拽，点空白则新拖一个圆
            if ev.button() == Qt.LeftButton:
                hit = self._hit_zone_handle(ev.pos())
                if hit is not None:
                    op, payload = hit
                    if op == "poly_vtx":
                        rid, idx, pts_copy = payload
                        self._zone_selected = rid
                        self._poly_op = [rid, idx, pts_copy]
                        self.update()
                        return
                    z = payload
                    rid = str(z[4])
                    cx0, cy0, r0 = float(z[0]), float(z[1]), float(z[2])
                    self._zone_selected = rid
                    body = self._screen_to_body(QPointF(ev.pos())) or (cx0, cy0)
                    self._zone_op = [op, rid, cx0, cy0, r0, body[0] - cx0, body[1] - cy0]
                    self.update()
                    return
                pos = ev.pos()
                self._zone_drag = (pos.x(), pos.y(), pos.x(), pos.y())
                self.update()
                return
            if ev.button() == Qt.RightButton:
                self._zone_selected = ""
                self.update()
                return
        if ev.button() == Qt.LeftButton and (ev.modifiers() & Qt.ShiftModifier):
            body = self._screen_to_body(QPointF(ev.pos()))
            if body is not None:
                self.simTargetInjectRequested.emit(body[0], body[1])
                return
        if ev.button() == Qt.LeftButton:
            tid = self.pick_target(ev.pos())
            if tid >= 0:
                # 点到目标：锁定，读数层清掉
                self._probe = None
                self.targetPicked.emit(tid)
            else:
                # 点到空白：不解除锁定，只给一个"这里有多远、多少度"的读数
                cx, cy, R = self._geometry()
                rng, az, inside = point_to_polar(
                    ev.pos().x(), ev.pos().y(), cx, cy, R,
                    self._caps.range_min, self._caps.range_max)
                # 北向朝上时屏幕上量到的是"世界方位"，减回航向才是本体方位
                az = (az - self._rot_deg) % 360.0
                self._probe = (ev.pos().x(), ev.pos().y(), rng, az) if inside else None
                self.update()
        elif ev.button() == Qt.RightButton:
            # 右键放 EBL/VRM（右键点在盘外则清除）
            self._place_ebl(ev.pos())
        super().mousePressEvent(ev)

    def mouseMoveEvent(self, ev) -> None:
        if self.calib_mode and self._calib_drag is not None:
            cx, cy, _R = self._geometry()
            az_scr = (degrees(atan2(ev.pos().x() - cx, -(ev.pos().y() - cy))) - self._rot_deg) % 360.0
            if 0 <= self._calib_drag < len(self._coverage or []):
                self._coverage[self._calib_drag]["bearing"] = round(az_scr, 1)
                self.update()
            return
        if self.calib_mode:
            self.setCursor(Qt.OpenHandCursor if self._hit_sensor_ray(ev.pos()) is not None else Qt.ArrowCursor)
        if self.zone_mode and self._poly_op is not None:
            _rid, idx, pts_copy = self._poly_op
            body = self._screen_to_body(QPointF(ev.pos()))
            if body is not None and 0 <= idx < len(pts_copy):
                pts_copy[idx] = [round(body[0], 3), round(body[1], 3)]
                self.update()
            return
        if self.zone_mode and self._zone_op is not None:
            op, _rid, cx0, cy0, r0, ox, oy = self._zone_op
            body = self._screen_to_body(QPointF(ev.pos()))
            if body is not None:
                if op == "move":
                    self._zone_op[2] = body[0] - ox
                    self._zone_op[3] = body[1] - oy
                else:
                    self._zone_op[4] = max(0.2, hypot(body[0] - cx0, body[1] - cy0))
                self.update()
            return
        if self.zone_mode and self._zone_drag is not None:
            sx, sy = self._zone_drag[0], self._zone_drag[1]
            self._zone_drag = (sx, sy, ev.pos().x(), ev.pos().y())
            self.update()
            return
        if self.zone_mode:
            hit = self._hit_zone_handle(ev.pos())
            if hit is not None:
                self.setCursor(Qt.SizeAllCursor if hit[0] == "poly_vtx"
                               else Qt.SizeFDiagCursor if hit[0] == "resize"
                               else Qt.OpenHandCursor)
            else:
                self.setCursor(Qt.CrossCursor)
        super().mouseMoveEvent(ev)

    def mouseReleaseEvent(self, ev) -> None:
        if self.calib_mode and self._calib_drag is not None and ev.button() == Qt.LeftButton:
            idx = self._calib_drag
            self._calib_drag = None
            self.setCursor(Qt.ArrowCursor)
            if 0 <= idx < len(self._coverage or []):
                self.sensorBearingEdited.emit(idx, float(self._coverage[idx]["bearing"]))
            return
        if self.zone_mode and self._poly_op is not None and ev.button() == Qt.LeftButton:
            rid, _idx, pts_copy = self._poly_op
            self._poly_op = None
            self.update()
            self.polyZoneMoved.emit(rid, pts_copy)
            return
        if self.zone_mode and self._zone_op is not None and ev.button() == Qt.LeftButton:
            _op, rid, cx1, cy1, r1, _ox, _oy = self._zone_op
            self._zone_op = None
            self.update()
            self.zoneMoved.emit(rid, cx1, cy1, r1)
            return
        if (self.zone_mode and self._zone_drag is not None
                and ev.button() == Qt.LeftButton):
            sx, sy, ex, ey = self._zone_drag
            self._zone_drag = None
            self.update()
            c = self._screen_to_body(QPointF(sx, sy))
            _, _, R = self._geometry()
            span = max(1e-6, self._caps.range_max - self._caps.range_min)
            rad_m = (((ex - sx) ** 2 + (ey - sy) ** 2) ** 0.5) / max(1e-6, R) * span
            if c is not None and rad_m >= 0.2:
                self.zoneDrawn.emit(c[0], c[1], rad_m)
            return
        super().mouseReleaseEvent(ev)

    def clear_probe(self) -> None:
        self._probe = None
        self.update()

    def _place_ebl(self, pos) -> None:
        """右键放 EBL/VRM：量这个方向的方位，和这个圈的距离。"""
        cx, cy, R = self._geometry()
        rng, az, inside = point_to_polar(
            pos.x(), pos.y(), cx, cy, R, self._caps.range_min, self._caps.range_max)
        if not inside:
            self.set_ebl(None)
            return
        self.set_ebl((az - self._rot_deg) % 360.0, rng)

    # ------------------------------------------------------------------ #
    # 外部数据与显示模式
    # ------------------------------------------------------------------ #
    def set_ais(self, items) -> None:
        """AIS 目标：[(x, y, 名称, 航向度)]，本地米制坐标。"""
        self._ais = list(items or [])
        self.update()

    def set_origin(self, x: float, y: float) -> None:
        """真运动时本舰已行驶的位移（米）。"""
        if abs(x - self.origin[0]) > 1e-3 or abs(y - self.origin[1]) > 1e-3:
            self.origin = (x, y)
            self.update()

    def set_zone_mode(self, on: bool) -> None:
        """画禁入区模式：左键拖出圆/拖多边形顶点，右键编辑/删。"""
        self.zone_mode = bool(on)
        self._zone_drag = None
        self._poly_op = None
        self.setCursor(Qt.CrossCursor if on else Qt.ArrowCursor)
        self.update()

    def set_calib_mode(self, on: bool) -> None:
        """画布拖动传感器朝向偏角模式。"""
        self.calib_mode = bool(on)
        self._calib_drag = None
        self.setCursor(Qt.OpenHandCursor if on else Qt.ArrowCursor)
        self.update()

    def _zone_at(self, pos) -> str:
        """返回点击位置落在哪个警戒区里（像素坐标对齐绘制，重叠时取最小半径的）。"""
        if not self.show_zones:
            return ""
        cx, cy, R = self._geometry()
        offpx, offpy = self._zone_offset_px(cx, cy, R)
        rmax = max(1e-6, self._caps.range_max)
        best, best_r = "", 1e18
        for z in self._zones:
            if len(z) < 5:
                continue
            x, y, r, _level, rid = float(z[0]), float(z[1]), float(z[2]), z[3], z[4]
            ctr = self._pt(cx, cy, hypot(x, y) / rmax * R, atan2(x, y))
            ctr = QPointF(ctr.x() - offpx, ctr.y() - offpy)
            rad_px = max(3.0, r / rmax * R)
            if hypot(pos.x() - ctr.x(), pos.y() - ctr.y()) <= rad_px + 10.0 and r < best_r:
                best, best_r = str(rid), r
        if best:
            return best
        for pz in self._poly_zones:
            pts, _level, rid = pz[0], pz[1], pz[2]
            if len(pts) < 3:
                continue
            poly = QPolygonF([
                QPointF(self._pt(cx, cy, hypot(x, y) / rmax * R, atan2(x, y)).x() - offpx,
                        self._pt(cx, cy, hypot(x, y) / rmax * R, atan2(x, y)).y() - offpy)
                for x, y in pts
            ])
            if poly.containsPoint(QPointF(pos), Qt.OddEvenFill):
                return str(rid)
        return ""

    def _screen_to_body(self, pt: QPointF) -> tuple[float, float] | None:
        cx, cy, R = self._geometry()
        offpx, offpy = self._zone_offset_px(cx, cy, R)
        rng, az, inside = point_to_polar(pt.x() + offpx, pt.y() + offpy, cx, cy, R,
                                         self._caps.range_min, self._caps.range_max)
        if not inside:
            return None
        az = (az - self._rot_deg) % 360.0
        return rng * sin(radians(az)), rng * cos(radians(az))

    def _draw_ais(self, p: QPainter, cx, cy, R, pal) -> None:
        if not self.show_ais or not self._ais:
            return
        rmax = max(1e-6, self._caps.range_max)
        col = QColor(110, 190, 255, 235)
        p.setFont(mono_font(8))
        for item in self._ais:
            x, y, name, cog = item[0], item[1], item[2], item[3]
            r = hypot(x, y)
            if r > rmax:
                continue
            pt = self._pt(cx, cy, r / rmax * R, atan2(x, y))
            a = radians(cog + self._rot_deg)
            # 三角形指向航向，和雷达目标（圆点）区分开
            s = 7.5
            tri = QPolygonF([
                QPointF(pt.x() + s * sin(a), pt.y() - s * cos(a)),
                QPointF(pt.x() + s * sin(a + 2.5), pt.y() - s * cos(a + 2.5)),
                QPointF(pt.x() + s * sin(a - 2.5), pt.y() - s * cos(a - 2.5)),
            ])
            p.setBrush(QColor(110, 190, 255, 55))
            p.setPen(QPen(col, 1.2))
            p.drawPolygon(tri)
            p.setBrush(Qt.NoBrush)
            if name:
                p.setPen(QPen(col))
                p.drawText(QPointF(pt.x() + 7, pt.y() - 5), name)

    def _draw_zone_drag(self, p: QPainter, pal) -> None:
        if self._zone_drag is None:
            return
        sx, sy, ex, ey = self._zone_drag
        rad = ((ex - sx) ** 2 + (ey - sy) ** 2) ** 0.5
        c = QColor(255, 214, 110, 210)
        p.setBrush(QColor(255, 214, 110, 28))
        p.setPen(QPen(c, 1.4, Qt.DashLine))
        p.drawEllipse(QPointF(sx, sy), rad, rad)
        p.setBrush(Qt.NoBrush)
        p.drawLine(QPointF(sx, sy), QPointF(ex, ey))

    def _draw_own_ship(self, p: QPainter, pt: QPointF, pal) -> None:
        """真运动下本舰会移动，必须画出来，否则不知道自己在哪。"""
        c = QColor(240, 246, 240, 225)
        p.setBrush(QColor(240, 246, 240, 45))
        p.setPen(QPen(c, 1.4))
        p.drawPolygon(QPolygonF([
            QPointF(pt.x(), pt.y() - 7),
            QPointF(pt.x() - 5, pt.y() + 5),
            QPointF(pt.x() + 5, pt.y() + 5),
        ]))
        p.setBrush(Qt.NoBrush)

    def _draw_map(self, p: QPainter, cx, cy, R, pal) -> None:
        """把地图瓦片当背景铺在回波下面。

        坐标系对齐方式：地图是"北朝上"的，而画布可能已经按航向转过。
        所以这里要再反向转 -heading —— 艏向模式下净旋转是 -heading（船头朝上），
        北向模式下净旋转是 0（正北朝上）。漏掉这一步地图就会和回波错开。
        """
        m = self.map_layer
        if m is None or not getattr(m, "enabled", True):
            return
        img = getattr(m, "image", None)
        rmax = max(1e-6, self._caps.range_max)
        if img is not None:
            mpp = float(getattr(m, "mpp", 0.0))
            if mpp > 0:
                scale = R / rmax                        # 屏幕像素 / 米
                w = img.width() * mpp * scale
                h = img.height() * mpp * scale
                ax, ay = getattr(m, "anchor_px", (img.width() / 2, img.height() / 2))
                m_rev = int(getattr(m, "revision", 0))
                w_i = max(8, min(2048, int(round(w))))
                h_i = max(8, min(2048, int(round(h))))
                cache_key = (id(img), m_rev, w_i, h_i)
                if self._map_pix_key != cache_key or self._map_pix_cache is None:
                    self._map_pix_cache = QPixmap.fromImage(
                        img.scaled(w_i, h_i, Qt.IgnoreAspectRatio, Qt.SmoothTransformation)
                    )
                    self._map_pix_key = cache_key

                p.save()
                p.translate(cx, cy)
                p.rotate(-self._heading_deg)
                p.translate(-cx, -cy)
                p.setOpacity(0.9)
                p.drawPixmap(QRectF(cx - ax * mpp * scale, cy - ay * mpp * scale, w, h), self._map_pix_cache, QRectF(0, 0, w_i, h_i))
                p.setOpacity(1.0)
                p.restore()

        # 图源归属与在线/量程状态提示，避免离线或超近距时用户误以为没有响应
        attr = getattr(m, "attribution", "")
        st = getattr(m, "status", "")
        if rmax < 80.0:
            note = f"地图已开启（{st or '已就绪'}）· 当前 {rmax:.0f}m 量程仅覆盖房屋大小，调到 ≥200m 可看清街道岸线"
        elif img is None:
            note = st or "正在拉取联网地图瓦片…"
        else:
            note = attr
        if note:
            p.setFont(mono_font(7))
            p.setPen(QPen(QColor(*pal["muted"]) if "muted" in pal else QColor(140, 150, 165, 200)))
            p.drawText(QPointF(cx - R * 0.72, cy + R * 0.99), note)

    def _draw_probe(self, p: QPainter, pal) -> None:
        """点击测距的十字与读数，就地画，不弹窗。

        做成"点一下看到数字、再点一下就换地方"的形式，比弹对话框快得多——
        操作员量距离是高频动作，不能每次都走一次弹窗。
        """
        if self._probe is None:
            return
        x, y, rng, az = self._probe
        col = QColor(*pal["text"])
        p.setPen(QPen(QColor(col.red(), col.green(), col.blue(), 130), 1, Qt.DashLine))
        p.drawLine(QPointF(x - 9, y), QPointF(x + 9, y))
        p.drawLine(QPointF(x, y - 9), QPointF(x, y + 9))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(QPointF(x, y), 12, 12)

        txt = f"{fmt_distance(rng)}  {fmt_bearing(az)}"
        p.setFont(mono_font(9))
        fm = p.fontMetrics()
        tw = fm.horizontalAdvance(txt)
        bx = min(max(4.0, x + 14), self.width() - tw - 12)
        by = max(18.0, y - 12)
        badge = QRectF(bx - 5, by - 12, tw + 10, 17)
        bg = QColor(*pal["bg"])
        bg.setAlpha(235)
        p.setBrush(bg)
        p.setPen(QPen(QColor(*pal["grid"]), 1))
        p.drawRoundedRect(badge, 4, 4)
        p.setPen(QPen(col))
        p.drawText(QPointF(bx, by), txt)
