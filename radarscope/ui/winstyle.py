"""Windows 外观适配：深色标题栏 + 程序图标。

PyQt 只管客户区，窗口标题栏是 Windows 画的。深色界面配一条浅色标题栏
非常割裂，所以要走 DWM 的沉浸式深色模式。

坑：DWMWA_USE_IMMERSIVE_DARK_MODE 这个属性号在不同 Windows 版本里不一样。
Win10 1809~1909 是 19，Win10 2004 之后和 Win11 是 20。两个都试一遍最稳。
"""
from __future__ import annotations

import sys

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QIcon, QPainter, QPen, QPixmap


def enable_dark_titlebar(hwnd: int, dark: bool = True) -> bool:
    """把标题栏切成深色（dark=False 则切回浅色）。失败不影响功能。"""
    if sys.platform != "win32":
        return False
    try:
        import ctypes
        from ctypes import wintypes

        dwm = ctypes.windll.dwmapi
        on = ctypes.c_int(1 if dark else 0)
        for attr in (20, 19):          # 新版本优先，老版本回退
            hr = dwm.DwmSetWindowAttribute(
                wintypes.HWND(hwnd), attr, ctypes.byref(on), ctypes.sizeof(on))
            if hr == 0:
                return True
    except Exception:
        pass
    return False


def make_app_icon() -> QIcon:
    """优先加载项目 logo（assets/app.ico 或 assets/logo.png），找不到再退回代码绘制。"""
    from pathlib import Path

    roots = [Path(__file__).resolve().parents[2]]
    meipass = getattr(sys, "_MEIPASS", None)
    if meipass:
        roots.insert(0, Path(meipass))
    for root in roots:
        for rel in ("assets/app.ico", "assets/logo.png"):
            p = root / rel
            if p.exists():
                ic = QIcon(str(p))
                if not ic.isNull():
                    return ic

    icon = QIcon()
    for size in (16, 24, 32, 48, 64, 128):
        pm = QPixmap(size, size)
        pm.fill(QColor(11, 14, 12))
        p = QPainter(pm)
        p.setRenderHint(QPainter.Antialiasing, True)
        c = size / 2.0
        r = size * 0.40

        # 外环
        p.setPen(QPen(QColor(58, 120, 86), max(1.0, size * 0.045)))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(QPointF(c, c), r, r)
        if size >= 32:
            p.setPen(QPen(QColor(40, 78, 58), 1))
            p.drawEllipse(QPointF(c, c), r * 0.55, r * 0.55)

        # 扫描扇区（右上 45°）
        if size >= 24:
            p.setBrush(QColor(60, 200, 120, 70))
            p.setPen(Qt.NoPen)
            p.drawPie(QRectF(c - r, c - r, 2 * r, 2 * r), 15 * 16, 45 * 16)

        # 扫描线
        p.setPen(QPen(QColor(120, 245, 165), max(1.0, size * 0.05)))
        p.drawLine(QPointF(c, c), QPointF(c + r * 0.92, c - r * 0.42))

        # 两个目标点
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(255, 120, 90))
        p.drawEllipse(QPointF(c - r * 0.42, c - r * 0.30), size * 0.055, size * 0.055)
        p.setBrush(QColor(255, 190, 70))
        p.drawEllipse(QPointF(c + r * 0.20, c + r * 0.52), size * 0.045, size * 0.045)
        p.end()
        icon.addPixmap(pm)
    return icon


def install_wheel_guard(app=None):
    """全局屏蔽未按 Ctrl 的鼠标滚轮误触参数跳变，并把滚轮透传给外层滚动容器。"""
    from PyQt5.QtCore import QEvent, QObject
    from PyQt5.QtWidgets import (
        QAbstractSpinBox,
        QApplication,
        QComboBox,
        QDial,
        QLineEdit,
        QScrollArea,
        QSlider,
    )

    target_app = app if app is not None else QApplication.instance()
    if target_app is None:
        return None
    existing = getattr(target_app, "_lookout_wheel_filter", None)
    if existing is not None:
        return existing

    class _WheelGuardFilter(QObject):
        def eventFilter(self, obj, ev):
            if ev is None or ev.type() != QEvent.Wheel:
                return False
            if ev.modifiers() & Qt.ControlModifier:
                return False
            ctrl = obj
            if isinstance(ctrl, QLineEdit) and isinstance(ctrl.parent(), (QAbstractSpinBox, QComboBox)):
                ctrl = ctrl.parent()
            if not isinstance(ctrl, (QAbstractSpinBox, QComboBox, QSlider, QDial)):
                return False
            if isinstance(ctrl, QComboBox):
                try:
                    view = ctrl.view()
                    if view is not None and view.isVisible():
                        return False
                except Exception:
                    pass
            anc = ctrl.parentWidget()
            while anc is not None:
                if isinstance(anc, QScrollArea):
                    vsb = anc.verticalScrollBar()
                    hsb = anc.horizontalScrollBar()
                    dy = ev.angleDelta().y()
                    dx = ev.angleDelta().x()
                    if vsb is not None and vsb.maximum() > vsb.minimum() and dy != 0:
                        step = max(24, int(vsb.singleStep()) * 2)
                        vsb.setValue(int(round(vsb.value() - (dy / 120.0) * step)))
                    elif hsb is not None and hsb.maximum() > hsb.minimum() and dx != 0:
                        step = max(24, int(hsb.singleStep()) * 2)
                        hsb.setValue(int(round(hsb.value() - (dx / 120.0) * step)))
                    ev.accept()
                    return True
                anc = anc.parentWidget()
            ev.accept()
            return True

    wf = _WheelGuardFilter(target_app)
    target_app.installEventFilter(wf)
    setattr(target_app, "_lookout_wheel_filter", wf)
    return wf


def install_dialog_titlebar(theme_getter):
    """让所有对话框的标题栏都跟随当前主题。

    QDialog 是独立原生窗口，主窗口设过一次 DWM 属性不会传下去；
    逐个对话框去改容易漏（新增一个就白一条）。这里在应用级事件过滤器里
    统一处理 —— 任何 QDialog 一显示就跟着上色。
    """
    from PyQt5.QtCore import QEvent, QObject
    from PyQt5.QtWidgets import QApplication, QDialog
    from .theme import is_dark_theme

    app = QApplication.instance()
    if app is None:
        return None
    install_wheel_guard(app)

    class _Filter(QObject):
        def __init__(self, parent, getter) -> None:
            super().__init__(parent)
            self._theme_getter = getter

        def eventFilter(self, obj, ev):
            if ev is not None and ev.type() == QEvent.Show and isinstance(obj, QDialog):
                try:
                    enable_dark_titlebar(int(obj.winId()), is_dark_theme(self._theme_getter()))
                except Exception:
                    pass
            return False

    existing = getattr(app, "_lookout_dlg_filter", None)
    if existing is not None:
        existing._theme_getter = theme_getter
        return existing
    f = _Filter(app, theme_getter)
    app.installEventFilter(f)
    setattr(app, "_lookout_dlg_filter", f)
    return f


def apply_modern_style(app) -> None:
    """安装现代控件矢量代理样式，替代 Windows 经典 3D 凸起微调按钮与粗糙三角箭头。"""
    if app is None or getattr(app, "_lookout_modern_style", False):
        return
    from PyQt5.QtWidgets import QProxyStyle, QStyle, QStyleFactory

    base = QStyleFactory.create("Fusion")

    class _ModernControlStyle(QProxyStyle):
        def drawPrimitive(self, element, option, painter, widget=None):
            if element in (
                QStyle.PE_IndicatorSpinUp,
                QStyle.PE_IndicatorSpinDown,
                QStyle.PE_IndicatorArrowDown,
                QStyle.PE_IndicatorArrowUp,
            ):
                rc = option.rect
                if rc.width() >= 4 and rc.height() >= 4:
                    painter.save()
                    painter.setRenderHint(QPainter.Antialiasing, True)
                    enabled = bool(option.state & QStyle.State_Enabled)
                    col = option.palette.text().color() if enabled else option.palette.mid().color()
                    if not (option.state & QStyle.State_MouseOver):
                        col.setAlpha(185 if enabled else 110)
                    pen = QPen(col, 1.55, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
                    painter.setPen(pen)
                    painter.setBrush(Qt.NoBrush)
                    cx = rc.center().x() + 0.5
                    cy = rc.center().y() + 0.5
                    dx = min(3.4, rc.width() * 0.28)
                    dy = min(2.2, rc.height() * 0.24)
                    up = element in (QStyle.PE_IndicatorSpinUp, QStyle.PE_IndicatorArrowUp)
                    if up:
                        painter.drawLine(QPointF(cx - dx, cy + dy), QPointF(cx, cy - dy))
                        painter.drawLine(QPointF(cx, cy - dy), QPointF(cx + dx, cy + dy))
                    else:
                        painter.drawLine(QPointF(cx - dx, cy - dy), QPointF(cx, cy + dy))
                        painter.drawLine(QPointF(cx, cy + dy), QPointF(cx + dx, cy - dy))
                    painter.restore()
                    return
            if element == QStyle.PE_IndicatorCheckBox and (option.state & QStyle.State_On):
                super().drawPrimitive(element, option, painter, widget)
                rc = option.rect
                painter.save()
                painter.setRenderHint(QPainter.Antialiasing, True)
                painter.setPen(QPen(QColor(255, 255, 255), 1.8, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
                x0, y0 = rc.left(), rc.top()
                w, h = rc.width(), rc.height()
                painter.drawLine(QPointF(x0 + w * 0.24, y0 + h * 0.52),
                                 QPointF(x0 + w * 0.44, y0 + h * 0.72))
                painter.drawLine(QPointF(x0 + w * 0.44, y0 + h * 0.72),
                                 QPointF(x0 + w * 0.78, y0 + h * 0.30))
                painter.restore()
                return
            super().drawPrimitive(element, option, painter, widget)

    style = _ModernControlStyle(base)
    app.setStyle(style)
    install_wheel_guard(app)
    from PyQt5.QtGui import QFont

    f = QFont()
    f.setFamilies(["Microsoft YaHei UI", "Segoe UI", "PingFang SC"])
    f.setPointSize(9)
    f.setWeight(QFont.Normal)
    f.setStyleStrategy(QFont.PreferAntialias)
    app.setFont(f)
    setattr(app, "_lookout_modern_style", True)
    setattr(app, "_lookout_modern_style_obj", style)
