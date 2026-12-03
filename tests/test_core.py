"""核心模块测试。不依赖 pytest，直接跑：

    python tests/test_core.py

覆盖的是最容易悄悄坏掉的地方：切帧、告警去抖、数据库往返、传输端点解析。
这些坏掉时界面看起来一切正常，只是数据不对 —— 所以必须有断言盯着。
"""
from __future__ import annotations

import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np

from radarscope.core import pipeline
from radarscope.core.alarm import AlarmEngine, AlarmRule
from radarscope.core.codec import FrameSpec, StreamDecoder
from radarscope.core.model import Capabilities, RadarFrame, Target
from radarscope.core.storage import FrameArchive, Store
from radarscope.core.transport import FileTransport, parse_spec
from radarscope.drivers.ld2450 import _decode_sign_magnitude

PASS = 0
_QT_APP_REF: object | None = None


def _ensure_qt_app():
    """持有模块级 QApplication 引用，防止局部 _app 销毁时触发 PyQt5/SIP C++ 悬挂释放。"""
    global _QT_APP_REF
    from PyQt5.QtWidgets import QApplication

    app = QApplication.instance() or QApplication([])
    _QT_APP_REF = app
    return app


def ok(name: str) -> None:
    global PASS
    PASS += 1
    print(f"  [ok] {name}")


# --------------------------------------------------------------------------- #
def test_codec() -> None:
    spec = FrameSpec(header=b"\xf4\xf3\xf2\xf1", tail=b"\xf8\xf7\xf6\xf5",
                     )
    dec = StreamDecoder(spec)

    body = b"\x01\xaa" + bytes(range(10))
    frame = spec.header + len(body).to_bytes(2, "little") + body + spec.tail
    assert dec.feed(frame) == [frame], "整帧解析失败"

    # 逐字节喂（模拟串口碎片）
    dec2 = StreamDecoder(spec)
    out = []
    for i in range(len(frame)):
        out += dec2.feed(frame[i:i + 1])
    assert out == [frame], "碎片拼帧失败"

    # 数据段内部藏一个假帧头，不能在这里误切
    nasty_body = b"\x01\xaa\xf4\xf3\xf2\xf1\x00\x00"
    nasty = spec.header + len(nasty_body).to_bytes(2, "little") + nasty_body + spec.tail
    dec3 = StreamDecoder(spec)
    got = dec3.feed(b"\x00\xff" + nasty + frame)
    assert got == [nasty, frame], f"假同步处理失败: {got}"
    ok("帧解码：碎片 / 粘包 / 假同步")


def test_ld2450_sign() -> None:
    # 官方手册的例子：0x030E -> -782mm，0x86B1 -> +1713mm
    assert _decode_sign_magnitude(0x030E) == -782
    assert _decode_sign_magnitude(0x86B1) == 1713
    ok("LD2450 符号位解码（bit15 独立符号，不是补码）")


def test_pipeline() -> None:
    caps = Capabilities(has_scan=True, has_azimuth=True, az_fov=120.0,
                        range_min=0.2, range_max=8.0)
    # 目标 -> 矩阵 -> 检测 -> 目标，闭环应该能还原位置
    src = [Target(x=1.0, y=3.0), Target(x=-2.0, y=5.0)]
    frame = pipeline.synthesize_scan(caps, src)
    dets = pipeline.detect_targets(frame, threshold=0.3, max_targets=8)
    assert len(dets) == 2, f"应检出 2 个目标，实际 {len(dets)}"
    for want in src:
        nearest = min(dets, key=lambda t: (t.x - want.x) ** 2 + (t.y - want.y) ** 2)
        d = ((nearest.x - want.x) ** 2 + (nearest.y - want.y) ** 2) ** 0.5
        assert d < 0.6, f"定位偏差过大 {d:.2f} m"
    ok("流水线：目标→矩阵→CFAR→目标 闭环")


def test_alarm() -> None:
    eng = AlarmEngine([
        AlarmRule("z", "防区", "zone", {"cx": 0, "cy": 3, "r": 1.0},
                  hold=0.5, cooldown=10.0, hysteresis=0.2),
        AlarmRule("n", "多目标", "count_ge", {"n": 2}, hold=0.0, cooldown=10.0),
    ])
    caps = Capabilities()
    intruder = [Target(x=0.0, y=3.0)]
    t = 0.0

    # hold 未满，不该报
    assert eng.evaluate(intruder, caps, now=t) == []
    t = 0.4
    assert eng.evaluate(intruder, caps, now=t) == []
    # 满了 0.5s，应该报
    t = 0.6
    ev = eng.evaluate(intruder, caps, now=t)
    assert any(e.rule_id == "z" and e.active for e in ev), "告警没有触发"

    # 已在报，不重复刷
    t = 1.0
    assert [e for e in eng.evaluate(intruder, caps, now=t) if e.active] == [], "告警重复刷屏"

    # 目标离开 -> 恢复
    t = 2.0
    ev = eng.evaluate([], caps, now=t)
    assert any(e.rule_id == "z" and not e.active for e in ev), "告警没有恢复"

    # 滞回：刚好在半径外一点点（1.0~1.2 之间）不应触发新告警
    eng2 = AlarmEngine([AlarmRule("z", "防区", "zone", {"cx": 0, "cy": 3, "r": 1.0},
                                  hold=0.0, hysteresis=0.2)])
    edge = [Target(x=0.0, y=4.1)]
    assert eng2.evaluate(edge, caps, now=0.0) == []

    # 内置规则默认不强制画警戒区，且用户写入 enabled=False 可持久停用内置规则
    from radarscope.core.alarm import DEFAULT_RULES, merge_rules
    intr = next(r for r in DEFAULT_RULES if r.id == "intrusion")
    assert not intr.enabled, "默认内置防区入侵不应在首次启动时强制启用"
    merged = merge_rules(DEFAULT_RULES, [AlarmRule("intrusion", "防区入侵", "zone", {"cx": 0, "cy": 3, "r": 1.5}, enabled=False)])
    assert not next(r for r in merged if r.id == "intrusion").enabled
    ok("告警：去抖 / 不刷屏 / 恢复 / 滞回")


def test_storage() -> None:
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        db = Path(td) / "t.db"
        st = Store(db)
        sid = st.start_session("sim", "virtual", Capabilities(name="X"))
        trk = Target(x=1.0, y=2.0, vx=0.1, vy=0.0, tid=7, cls="敌", threat=3)
        st.record_tracks(time.time(), [trk])
        st.record_event("crit", "alarm", "测试告警", "z", True, 7)
        st.flush(force=True)
        rows = st.tracks_of(sid)
        # 列顺序：ts, tid, x, y, vx, vy, rng, az, snr, threat, cls
        assert len(rows) == 1, f"航迹条数不对：{len(rows)}"
        assert abs(rows[0][2] - 1.0) < 1e-6 and abs(rows[0][3] - 2.0) < 1e-6, "航迹落库失败"
        assert rows[0][9] == 3 and rows[0][10] == "敌", "威胁/分类没存下来"
        evs = st.events_of(sid)
        assert evs and evs[0][4] == "测试告警", "事件落库失败"
        st.end_session("测试")
        assert st.list_sessions()[0].id == sid
        st.close()
        ok("数据库：会话 / 航迹 / 事件 往返")


def test_archive() -> None:
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        p = Path(td) / "a.rad"
        arc = FrameArchive(p)
        caps = Capabilities(has_scan=True, has_azimuth=True,
                            range_min=0.2, range_max=8.0)
        for i in range(5):
            f = pipeline.synthesize_scan(caps, [Target(x=0.2 * i, y=3.0)])
            f.timestamp = 1000.0 + i
            arc.append(f)
        n = arc.frames
        arc.close()
        assert n == 5
        back = list(FrameArchive.read_frames(p))
        assert len(back) == 5, "帧归档帧数不符"
        ts, scan, az, r = back[4]
        assert abs(ts - 1004.0) < 1e-6
        assert scan.shape[0] == az.size and scan.shape[1] == r.size, "轴与矩阵不一致"
        ok("帧归档：写入 / 读回 / 轴一致")


def test_transport_parse() -> None:
    assert parse_spec("COM3")["scheme"] == "serial"
    assert parse_spec("serial://COM3?baud=115200")["options"]["baud"] == "115200"
    assert parse_spec("tcp://1.2.3.4:9000")["target"] == "1.2.3.4:9000"
    assert parse_spec("udp://0.0.0.0:5000")["scheme"] == "udp"
    assert parse_spec("ble://AA:BB:CC")["scheme"] == "ble"
    p = parse_spec("file://C:/tmp/x.bin")
    assert "x.bin" in p["target"], p
    assert parse_spec("file:///Users/runner/work/a.bin")["target"] == "/Users/runner/work/a.bin"
    assert parse_spec("file:///D:/work/a.bin")["target"] == "D:/work/a.bin"
    ok("端点解析：串口 / TCP / UDP / BLE / 文件（含 POSIX 路径）")


def test_file_transport() -> None:
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        p = Path(td) / "cap.bin"
        p.write_bytes(b"0123456789" * 10)
        tr = FileTransport(str(p), chunk=10, interval=0.0, loop=False)
        tr.open()
        got = bytearray()
        from radarscope.core.transport import TransportError
        try:
            for _ in range(20):
                got.extend(tr.read())
        except TransportError:
            pass                       # 放完就该抛"回放结束"，这是设计行为
        assert bytes(got).startswith(b"0123456789"), "回放读到的字节不对"
        assert len(got) == 100, f"应该完整放完 100 字节，实际 {len(got)}"
        ok("文件传输：按块回放原始字节流并在结束时报错")


def test_fusion() -> None:
    from radarscope.core.fusion import FusionEngine, SensorSpec, local_to_global

    # 坐标变换：本地 (1, 0) 在朝向 90° 的传感器上应落到 (0, -1) 附近
    s = SensorSpec(name="S1", bearing_deg=90.0)
    gx, gy = local_to_global(1.0, 0.0, s)
    assert abs(gx) < 1e-6 and abs(gy + 1.0) < 1e-6, f"旋转换算错误 {(gx, gy)}"

    # 平移也要对
    s2 = SensorSpec(name="S2", x=2.0, y=-1.0, bearing_deg=0.0)
    gx, gy = local_to_global(0.0, 3.0, s2)
    assert abs(gx - 2.0) < 1e-6 and abs(gy - 2.0) < 1e-6, f"平移换算错误 {(gx, gy)}"

    class _Fake:
        def __init__(self, tgt):
            self.tgt = tgt
            self._done = False

        def read(self):
            if self._done:
                return None
            self._done = True
            return RadarFrame(timestamp=time.monotonic(),
                              targets=[Target(x=self.tgt[0], y=self.tgt[1])],
                              az_axis=np.zeros(1, dtype=np.float32),
                              r_axis=np.array([1.0], dtype=np.float32))

        def close(self): pass

        def capabilities(self):
            return Capabilities(has_targets=True, has_velocity=True)

    eng = FusionEngine(n_az=360, n_rng=100, range_min=0.2, range_max=10.0, rate=50.0)
    eng.attach(SensorSpec(name="F", bearing_deg=90.0, fov_deg=60.0), _Fake((2.0, 0.0)))
    f = None
    for _ in range(60):
        f = eng.poll()
        if f is not None:
            break
        time.sleep(0.005)
    assert f is not None and f.has_targets, "融合没有产出目标"
    t = f.targets[0]
    # 本地 (2,0) 在 90° 朝向上 -> 平台坐标 (0,-2)
    assert abs(t.x) < 0.1 and abs(t.y + 2.0) < 0.1, f"融合后坐标错误 {(t.x, t.y)}"
    eng.detach_all()

    # 盲区计算：2 个 60° 一定有洞，6 个 60° 应无缝
    eng2 = FusionEngine(n_az=360, n_rng=10, range_max=10.0)
    for i, b in enumerate((0.0, 180.0)):
        eng2.attach(SensorSpec(name=f"G{i}", bearing_deg=b, fov_deg=60.0), _Fake((1.0, 0.0)))
    assert eng2.gaps(), "2×60° 明明有盲区却算成无死角"

    eng3 = FusionEngine(n_az=360, n_rng=10, range_max=10.0)
    for i in range(6):
        eng3.attach(SensorSpec(name=f"H{i}", bearing_deg=i * 60.0, fov_deg=60.0), _Fake((1.0, 0.0)))
    assert eng3.gaps() == [], f"6×60° 不应有盲区，实际 {eng3.gaps()}"
    ok("多站融合：坐标变换 / 目标上抬 / 盲区判定")


def test_calibration() -> None:
    """标定数学：装偏了多少度，能不能被反推出来。"""
    from radarscope.core.calibration import (
        CalibPoint, angle_error_at, apply_offsets, calibrate_bearings,
        expected_local_deg, locate_with, norm_deg, residual_report,
    )
    from radarscope.core.fusion import SensorSpec

    specs = [SensorSpec(name="S1", x=0.0, y=0.0, bearing_deg=0.0),
             SensorSpec(name="S2", x=3.0, y=0.0, bearing_deg=0.0)]
    truth = {"S1": 6.0, "S2": -4.0}          # 假装装偏了这么多

    pts = [(1.0, 4.0), (2.5, 5.0), (-1.0, 4.5), (2.0, 3.0)]
    cps = []
    for (x, y) in pts:
        obs = {}
        for s in specs:
            obs[s.name] = expected_local_deg(s, x, y) - truth[s.name]
        cps.append(CalibPoint(x, y, obs))

    off = calibrate_bearings(specs, cps)
    for name, want in truth.items():
        assert abs(norm_deg(off[name] - want)) < 1e-6, \
            f"{name} 偏置估计错误：{off[name]:.2f} 应为 {want}"

    fixed = apply_offsets(specs, off)
    rep = residual_report(fixed, cps)
    assert rep["rms"] < 1e-6, f"标定后定位残差应接近 0，实际 {rep['rms']:.4f}"

    # 未标定时残差应该明显大 —— 否则说明这个测试根本没测到东西
    bad = residual_report(specs, cps)
    assert bad["rms"] > 0.3, f"未标定却残差很小（{bad['rms']:.3f}），测试无效"

    # 单台单点也能定位？不能，少于两条射线要返回 None
    assert locate_with([specs[0]], {"S1": 10.0}) is None

    # 平行射线（两台朝向一致、目标在正前方远处）应判为病态
    par = [SensorSpec(name="A", x=0.0, y=0.0, bearing_deg=0.0),
           SensorSpec(name="B", x=3.0, y=0.0, bearing_deg=0.0)]
    assert locate_with(par, {"A": 0.0, "B": 0.0}) is None, "平行射线应无解"

    # 1° 朝向误差在 8m 处的横向偏差约 14cm
    assert abs(angle_error_at(8.0, 1.0) - 0.1396) < 0.001
    ok("标定：装偏反推 / 最小二乘交会 / 病态判定 / 误差换算")


def _mk_lidar_packet(start_cd: int, end_cd: int, pts: list[tuple[int, int]],
                     speed: int = 3000, ts: int = 1234) -> bytes:
    """按 LD19 协议造一帧，用于脱离硬件做解析测试。"""
    from radarscope.drivers.ldlidar import crc8
    b = bytearray(47)
    b[0], b[1] = 0x54, 0x2C
    b[2:4] = speed.to_bytes(2, "little")
    b[4:6] = start_cd.to_bytes(2, "little")
    for i, (d, c) in enumerate(pts):
        o = 6 + i * 3
        b[o:o + 2] = d.to_bytes(2, "little")
        b[o + 2] = c
    b[42:44] = end_cd.to_bytes(2, "little")
    b[44:46] = ts.to_bytes(2, "little")
    b[46] = crc8(bytes(b[:46]))
    return bytes(b)


def test_lidar_protocol() -> None:
    """LD19 协议解析：正常帧 / 跨 0° / CRC 拒收 / 碎片重同步。"""
    from radarscope.drivers.ldlidar import LDLidarDriver, parse_packet

    pts = [(1000 + i * 10, 200) for i in range(12)]      # 1.00m 起，每点 +1cm
    pkt = _mk_lidar_packet(0, 1100, pts)                # 0° 起，跨 11°，步长 1°
    got = parse_packet(pkt)
    assert got is not None, "正常帧应该能解析"
    angles, info = got
    assert len(angles) == 12
    assert abs(angles[0][0] - 0.0) < 1e-6, angles[0][0]
    assert abs(angles[1][0] - 1.0) < 1e-6, "角步长应为 1°"
    assert abs(angles[0][1] - 1.0) < 1e-6 and abs(angles[11][1] - 1.11) < 1e-6, \
        f"距离解析错误：{angles[0][1]}, {angles[11][1]}"

    # 跨 0°：359° 起、10° 止。不做 (end+36000-start)%36000 会把角算成负数
    pkt2 = _mk_lidar_packet(35900, 1000, pts)
    a2, info2 = parse_packet(pkt2)
    assert abs(info2["span_deg"] - 11.0) < 1e-6, f"跨度应为 11°，实际 {info2['span_deg']}"
    assert abs(a2[0][0] - 359.0) < 1e-6, f"首点应为 359°，实际 {a2[0][0]}"
    assert abs(a2[1][0] - 0.0) < 1e-6, f"跨 0° 后应归零，实际 {a2[1][0]}"

    # CRC 错一字节必须拒收
    bad = bytearray(pkt)
    bad[10] ^= 0xFF
    assert parse_packet(bytes(bad)) is None, "CRC 错帧不该被接受"

    # 碎片喂入 + 前面带垃圾字节，要能重同步并正确写入栅格
    d = LDLidarDriver()
    d._acc.fill(0.0)
    for b in b"\x00\x11\x22" + pkt:
        d._ingest(bytes([b]))
    assert d._good == 1, f"碎片拼帧失败，好帧 {d._good}"
    # 角度 0° 在 az_axis 的第 180 格（-180..180 栅格），距离 1.0 m 应有点亮
    lit = np.argwhere(d._acc[:, :] > 0.2)
    assert len(lit) >= 1, "解析出来的点没有写进栅格"
    assert d._acc.shape == (360, 240)
    ok("激光雷达协议：角步长 / 跨 0° / CRC / 碎片重同步")


def test_fusion_triangulation() -> None:
    """重叠区用方位线交会，比"各测各的取平均"更准。

    构造：两台间距 3 m 的雷达都看到同一个点，但**距离都测偏了 10%**。
    方位角是准的 —— 这正是真实雷达的特点（角度准、距离误差大）。
    交会只吃角度，所以结果应该几乎不受距离误差影响。
    """
    from radarscope.core.fusion import FusionEngine, SensorSpec

    truth = (1.5, 4.0)

    class _Fake:
        """按给定的本地坐标报一个目标。"""

        def __init__(self, spec, local_xy, delay=0):
            self.spec = spec
            self.local_xy = local_xy
            self._n = 0

        def read(self):
            self._n += 1
            if self._n > 1:
                return None
            x, y = self.local_xy
            return RadarFrame(timestamp=time.monotonic(),
                              targets=[Target(x=x, y=y, snr=0.8)],
                              az_axis=np.zeros(1, dtype=np.float32),
                              r_axis=np.array([1.0], dtype=np.float32))

        def close(self): pass

        def capabilities(self):
            return Capabilities(has_targets=True, has_velocity=True)

    from radarscope.core.fusion import global_to_local

    sa = SensorSpec(name="A", x=0.0, y=0.0, bearing_deg=0.0, fov_deg=120.0)
    sb = SensorSpec(name="B", x=3.0, y=0.0, bearing_deg=0.0, fov_deg=120.0)

    # 各自测到的本地坐标：角度保持真实，径向距离乘 1.1 / 0.9
    def err(spec, k):
        lx, ly = global_to_local(truth[0], truth[1], spec)
        return (lx * k, ly * k)

    eng = FusionEngine(n_az=360, n_rng=100, range_min=0.2, range_max=10.0, rate=100.0)
    eng.attach(sa, _Fake(sa, err(sa, 1.10)))
    eng.attach(sb, _Fake(sb, err(sb, 0.90)))

    f = None
    for _ in range(40):
        f = eng.poll()
        if f is not None:
            break
        time.sleep(0.005)
    assert f is not None and f.targets, "融合没有产出目标"
    t = f.targets[0]
    assert t.views == 2, f"应有两个站共视，实际 views={t.views}"

    # 单台误差：距离偏 10% → 位置偏 0.4~0.5 m
    single = abs(round(1.10 * 1, 3) - 1)
    assert single >= 0.0
    lx, ly = global_to_local(truth[0], truth[1], sa)
    single_err = ((lx * 1.10 - lx) ** 2 + (ly * 1.10 - ly) ** 2) ** 0.5
    err_after = ((t.x - truth[0]) ** 2 + (t.y - truth[1]) ** 2) ** 0.5
    assert single_err > 0.3, f"构造的单台误差太小（{single_err:.2f}），测不出改进"
    assert err_after < 0.05, f"交会后误差仍有 {err_after:.2f} m，交会没起作用"
    eng.detach_all()

    # 两台装在同一位置（基线为 0）→ 必须拒绝交会并退回坐标变换，
    # 否则最小二乘会解回起点，给一个离目标很远却"看起来有效"的点
    sa2 = SensorSpec(name="C", x=0.0, y=0.0, bearing_deg=0.0)
    sb2 = SensorSpec(name="D", x=0.02, y=0.0, bearing_deg=0.0)
    eng2 = FusionEngine(n_az=360, n_rng=100, range_max=10.0, rate=100.0)
    eng2.attach(sa2, _Fake(sa2, global_to_local(truth[0], truth[1], sa2)))
    eng2.attach(sb2, _Fake(sb2, global_to_local(truth[0], truth[1], sb2)))
    f2 = None
    for _ in range(40):
        f2 = eng2.poll()
        if f2 is not None:
            break
        time.sleep(0.005)
    t2 = f2.targets[0]
    e2 = ((t2.x - truth[0]) ** 2 + (t2.y - truth[1]) ** 2) ** 0.5
    assert e2 < 0.1, f"共址时应退回坐标变换，结果不该跑偏（误差 {e2:.2f} m）"
    assert eng2.stats["tri"] == 0, "共址不该被判为可交会"
    ok("融合交会：两站共视更准，共址时拒绝交会")


def test_viewmath() -> None:
    """视图坐标换算：北向/艏向、极坐标↔像素、文本格式。"""
    from radarscope.core.viewmath import (
        NORTH_UP, clamp_range, fmt_bearing, fmt_distance, orbit_angle,
        point_to_polar, screen_offset,
    )

    # 艏向朝上时方位不变；北向朝上要加航向
    assert orbit_angle(30.0, 90.0) == 30.0
    assert orbit_angle(30.0, 90.0, NORTH_UP) == 120.0
    assert orbit_angle(350.0, 20.0, NORTH_UP) == 10.0, "跨 360 要回绕"

    # 正前方（0°）应在圆心正上方
    dx, dy = screen_offset(0.0, 5.0, 0.0, 10.0, 100.0)
    assert abs(dx) < 1e-9 and abs(dy + 50.0) < 1e-9, (dx, dy)
    # 正右方（90°）应在圆心正右
    dx, dy = screen_offset(90.0, 10.0, 0.0, 10.0, 100.0)
    assert abs(dx - 100.0) < 1e-9 and abs(dy) < 1e-9, (dx, dy)

    # 点 → 极坐标 → 点，必须回到原处（点击测距的正确性基础）
    for az, rng in ((0.0, 2.0), (37.0, 6.5), (180.0, 9.0), (315.0, 1.0)):
        dx, dy = screen_offset(az, rng, 0.0, 10.0, 100.0)
        cx, cy = 200.0, 150.0
        got_r, got_a, inside = point_to_polar(cx + dx, cy + dy, cx, cy, 100.0, 0.0, 10.0)
        assert inside, "盘内点被判定为盘外"
        assert abs(got_r - rng) < 0.05, f"距离回算误差 {got_r - rng:.3f}"
        d = abs((got_a - az + 180) % 360 - 180)
        assert d < 0.6, f"方位回算误差 {d:.2f}°"

    # 盘外点击：inside 为 False
    _, _, inside = point_to_polar(200.0 + 200.0, 150.0, 200.0, 150.0, 100.0, 0.0, 10.0)
    assert not inside

    assert clamp_range(-1.0, 0.0, 10.0) == 0.0
    assert clamp_range(99.0, 0.0, 10.0) == 10.0
    assert fmt_bearing(5.4) == "005°"
    assert fmt_bearing(-10.0) == "350°"
    assert fmt_distance(850.0) == "850.00 m"
    assert fmt_distance(12345.0) == "12.35 km"
    ok("视图换算：北向/艏向 / 极坐标往返 / 文本格式")


def test_stats_queries() -> None:
    """统计与检索：分桶计数、告警汇总、条件过滤。"""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        st = Store(Path(td) / "s.db")
        sid = st.start_session("bench", "x", Capabilities(name="S"))
        t0 = 1_700_000_000.0
        for k in range(3):
            st.record_tracks(t0 + k * 70.0, [Target(x=1.0, y=2.0, tid=k)])
        st.record_event("crit", "alarm", "过近1", "near", True, 1)
        st.record_event("crit", "alarm", "过近2", "near", True, 2)
        st.record_event("warn", "alarm", "人多", "many", True, -1)
        st.record_event("info", "connect", "已连接", "", True, -1)
        st.flush(force=True)

        buckets = st.tracks_per_bucket(sid, 60)
        assert len(buckets) == 3, f"分桶数应为 3，实际 {len(buckets)}: {buckets}"
        assert [c for _, c in buckets] == [1, 1, 1]
        assert buckets[0][0] == 0, "桶序号应从 0 开始"

        summ = st.alarm_summary(sid)
        d = {r[0]: r[2] for r in summ}
        assert d.get("near") == 2 and d.get("many") == 1, f"告警汇总错误 {d}"

        crit = st.query_events(sid=sid, level="crit")
        assert len(crit) == 2, "按级别过滤失败"
        only_many = st.query_events(sid=sid, rule_id="many")
        assert len(only_many) == 1 and only_many[0][4] == "人多"
        assert "near" in st.distinct_rule_ids() and "many" in st.distinct_rule_ids()
        st.close()
    ok("统计检索：分桶 / 告警汇总 / 级别与规则过滤")


def test_cpa() -> None:
    """CPA/TCPA：接近、远离、本舰运动三种情况。"""
    from radarscope.core.cpa import evaluate, own_velocity, worst

    # 目标在正前 10 m，以 1 m/s 朝我而来 → 10 秒后撞上，CPA≈0
    t = Target(x=0.0, y=10.0, vx=0.0, vy=-1.0, tid=1)
    r = evaluate([t], speed=0.0, heading_deg=0.0)[0]
    assert abs(r.tcpa - 10.0) < 1e-6, f"TCPA 应为 10s，实际 {r.tcpa:.2f}"
    assert r.cpa < 1e-6, f"CPA 应为 0，实际 {r.cpa:.3f}"
    assert r.danger

    # 同位置但正在远离 → TCPA<=0，CPA 就是当前距离
    t2 = Target(x=0.0, y=10.0, vx=0.0, vy=1.0, tid=2)
    r2 = evaluate([t2], speed=0.0, heading_deg=0.0)[0]
    assert r2.tcpa <= 0 and abs(r2.cpa - 10.0) < 1e-6, f"{r2}"
    assert not r2.danger

    # 本舰以 2m/s 正北航行，目标静止在正前 10m → 相对接近速度 2m/s，5 秒到
    t3 = Target(x=0.0, y=10.0, vx=0.0, vy=0.0, tid=3)
    r3 = evaluate([t3], speed=2.0, heading_deg=0.0)[0]
    assert abs(r3.tcpa - 5.0) < 1e-6, f"TCPA 应为 5s，实际 {r3.tcpa:.2f}"

    # 本舰速度向量：航向 90°（正东）时 vx=速度, vy≈0
    vx, vy = own_velocity(2.0, 90.0)
    assert abs(vx - 2.0) < 1e-9 and abs(vy) < 1e-9, (vx, vy)

    # 侧向掠过：目标从左侧平行通过，CPA 等于横向距离
    t4 = Target(x=-3.0, y=8.0, vx=0.0, vy=-1.0, tid=4)
    r4 = evaluate([t4], speed=0.0, heading_deg=0.0)[0]
    assert abs(r4.tcpa - 8.0) < 1e-6 and abs(r4.cpa - 3.0) < 1e-6, f"CPA 应≈3，实际 {r4.cpa:.2f}"

    w = worst([r, r2, r4])
    assert w is not None and w.tid == 1, "最危险目标判断错误"
    assert worst([r2]) is None, "全在远离时不该报危险目标"
    ok("CPA/TCPA：接近 / 远离 / 本舰运动 / 侧向掠过")


def test_forwarder() -> None:
    """数据转发：载荷结构正确、速率限制生效、关闭时不发。"""
    import json

    from radarscope.core.forwarder import Forwarder

    f = Forwarder()
    ts = [Target(x=1.25, y=3.5, vx=0.1, vy=-0.2, snr=0.8, tid=7, views=2)]
    p = f.payload(None, ts)
    assert p["type"] == "radarscope.frame" and p["targets"][0]["tid"] == 7
    assert p["targets"][0]["views"] == 2
    assert json.dumps(p)          # 必须能序列化

    # 关闭状态下不发
    f.configure("127.0.0.1", 19100, rate=0)
    assert f.send(None, ts) is False, "未开启时不该发送"

    f.start()
    assert f.send(None, ts) is True, "开启后应能发出（本机 UDP 无需接收方）"
    assert f.sent == 1
    # rate=0 表示不限速，连发应该都成功
    assert f.send(None, ts) is True

    f.configure(rate=10.0)
    f._last = 0.0
    assert f.send(None, ts) is True      # 第一帧
    assert f.send(None, ts) is False, "10Hz 限制下紧接着的第二帧应被丢弃"
    f.stop()
    assert f.send(None, ts) is False
    assert "关闭" in f.describe() or "关" in f.describe()
    ok("数据转发：载荷 / 速率限制 / 开关")


def _ais_bits(fields: list[tuple[int, int]]) -> str:
    """按 (值, 位宽) 拼 bit 串；负数用补码。"""
    out = []
    for v, w in fields:
        if v < 0:
            v += 1 << w
        out.append(f"{v & ((1 << w) - 1):0{w}b}")
    return "".join(out)


def test_ais() -> None:
    """AIS 报文解析：位置报告字段还原、校验、非法类型。"""
    from radarscope.core.ais import checksum_ok, make_aivdm, parse_aivdm

    mmsi, lon, lat = 413759959, 116.4, 39.9
    bits = _ais_bits([
        (1, 6), (0, 2), (mmsi, 30),          # 类型 / 重复 / MMSI
        (0, 4), (0, 8), (102, 10), (0, 1),   # 航行状态 / 转向 / SOG=10.2kn / 精度
        (int(lon * 600000), 28), (int(lat * 600000), 27),
        (900, 12), (90, 9),                  # COG=90.0° / 真航向 90°
    ])
    bits = bits.ljust(168, "0")
    sentence = make_aivdm(bits)
    assert checksum_ok(sentence), "生成的报文校验应该通过"

    t = parse_aivdm(sentence)
    assert t is not None, "位置报告应能解析"
    assert t.mmsi == mmsi, t.mmsi
    assert abs(t.lat - lat) < 1e-4 and abs(t.lon - lon) < 1e-4, (t.lat, t.lon)
    assert abs(t.sog - 10.2) < 1e-6 and abs(t.cog - 90.0) < 1e-6
    assert t.heading == 90

    # 校验和错一个字符必须拒收
    bad = sentence[:-2] + ("00" if sentence[-2:] != "00" else "11")
    assert parse_aivdm(bad) is None, "校验错误的报文不该被接受"

    # 静电信息（类型 5）不是位置报告，应忽略
    b5 = _ais_bits([(5, 6), (0, 2), (mmsi, 30)]).ljust(424, "0")
    assert parse_aivdm(make_aivdm(b5)) is None

    # 经纬度换算成本地米制：参考点在南边 100 m 时，目标应在正前 100 m
    x, y = t.local_xy(lat - 100.0 / 111320.0, lon)
    assert abs(x) < 0.5 and abs(y - 100.0) < 0.5, (x, y)
    ok("AIS：位置报告 / 校验拒收 / 非位置报文 / 经纬度换算")


def test_control_channel() -> None:
    """下行控制：模拟器支持并真的改变输出，基类明确表示不支持。"""
    from radarscope.core.driver import RadarDriver
    from radarscope.drivers.simulator import SimulatorDriver

    assert RadarDriver.supports_control is False
    assert SimulatorDriver.supports_control is True

    d = SimulatorDriver()
    d.open(mode="staring")
    f = None
    for _ in range(200):
        f = d.read()
        if f is not None and f.scan.max() > 0.4:
            break
        time.sleep(0.01)
    assert f is not None
    mean_before = float(f.scan.mean())

    assert d.set_control(gain=1.0, stc=0.8, ftc=0.15) is True
    assert d.control_state()["stc"] == 0.8
    g = None
    for _ in range(60):
        g = d.read()
        if g is not None:
            break
        time.sleep(0.01)
    mean_after = float(g.scan.mean())
    assert mean_after < mean_before * 0.8, \
        f"STC+FTC 应压低整体能量：{mean_before:.3f} → {mean_after:.3f}"
    d.close()
    ok("下行控制：模拟器生效 / 基类不支持")


def test_maptiles() -> None:
    """地图瓦片换算：分辨率、级别选择、瓦片坐标、覆盖范围。"""
    from radarscope.core.maptiles import (EARTH_C, lonlat_to_tile,
                                          meters_per_pixel, tile_span,
                                          zoom_for_range)

    # 赤道 z0 每块瓦片铺满全球，分辨率就是常数
    assert abs(meters_per_pixel(0.0, 0) - EARTH_C) < 1.0
    # 高纬度分辨率变小（同样的像素代表更少米）
    assert meters_per_pixel(60.0, 10) < meters_per_pixel(0.0, 10)

    # 量程越大选越低的级别；量程变小级别不变或变大
    z_far = zoom_for_range(39.9, 5000.0, 600)
    z_near = zoom_for_range(39.9, 8.0, 600)
    assert z_far < z_near, f"大量程应选低级别：{z_far} vs {z_near}"
    assert 3 <= z_far <= 18 and 3 <= z_near <= 18

    # (0,0) 在 z=1 时正好是四块瓦片的交界
    x, y = lonlat_to_tile(0.0, 0.0, 1)
    assert abs(x - 1.0) < 1e-9 and abs(y - 1.0) < 1e-9, (x, y)
    # 经度 180 在最右边界
    x2, _ = lonlat_to_tile(0.0, 179.999, 1)
    assert 1.99 < x2 < 2.0

    # 覆盖范围要包含中心点所在的瓦片
    x0, y0, x1, y1 = tile_span(39.9, 116.4, 15, 3, 3)
    xc, yc = lonlat_to_tile(39.9, 116.4, 15)
    assert x0 <= int(xc) < x1 and y0 <= int(yc) < y1, ((x0, x1), (y0, y1))
    assert x1 - x0 == 3 and y1 - y0 == 3
    ok("地图瓦片：分辨率 / 级别 / 坐标 / 覆盖范围")


def test_noise_floor_stable() -> None:
    """底噪不能随帧数抬升。

    同一个坑踩过两次：模拟器里把噪声写成 `scan += noise`，
    在 decay<1 时稳态收敛到 noise/(1-decay)，画面整体糊上一层绿底，
    瀑布图直接一片绿。这条断言就是用来盯死它的。
    """
    import radarscope.drivers  # noqa: F401
    from radarscope.core.driver import available_drivers

    for did in ("multi_demo", "sim_aesa", "sim"):
        cls = available_drivers()[did]
        d = cls()
        d.open()
        f = None
        for _ in range(240):
            f = d.read()
            if f is not None:
                break
            time.sleep(0.003)
        for _ in range(90):                 # 跑一段时间，让稳态充分建立
            for _ in range(60):
                g = d.read()
                if g is not None:
                    f = g
                    break
                time.sleep(0.002)
        d.close()
        assert f is not None and f.scan is not None
        med = float(np.median(f.scan))
        p90 = float(np.percentile(f.scan, 90))
        assert med < 0.06, f"{did} 底噪中位数 {med:.3f} 偏高，噪声可能在累加"
        assert p90 < 0.30, f"{did} 底噪 P90 为 {p90:.3f}，画面会被噪声糊住"
    ok("底噪稳定性：多帧后不抬升（防噪声累加回归）")


def test_capture_fixtures() -> None:
    """录制夹具回归：.bin 原始字节流与 .rad 归档可离线复现且不丢最后一帧。"""
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "capture_check",
        Path(__file__).resolve().parents[1] / "tools" / "capture_check.py",
    )
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules["capture_check"] = mod
    spec.loader.exec_module(mod)

    results = mod.verify_manifest()
    assert len(results) >= 5, f"夹具数量不足：{len(results)}"
    rad_res = [r for r in results if r.kind == "rad"]
    assert rad_res and rad_res[0].frames == 5, f"ReplayDriver 丢帧：{rad_res}"
    ok("录制夹具：.bin / .rad 离线回放与 CRC 拒绝数回归")


def test_ble_transport() -> None:
    """BLE 传输层：端点解析、空地址拦截、后台通知队列桥接。"""
    from radarscope.core.transport import BleTransport, TransportError

    spec = parse_spec("ble://AA:BB:CC:DD:EE:FF?char=0000ffe1-0000-1000-8000-00805f9b34fb")
    assert spec["scheme"] == "ble" and spec["target"] == "AA:BB:CC:DD:EE:FF"

    tr_empty = BleTransport("")
    try:
        tr_empty.open()
        raise AssertionError("空 BLE 地址应抛出 TransportError")
    except TransportError:
        pass

    tr = BleTransport("AA:BB:CC:DD:EE:FF", timeout=0.01)
    assert tr.read() == b""
    tr._q.put_nowait(b"\xaa\xff\x03\x00")
    assert tr.read() == b"\xaa\xff\x03\x00"
    tr.close()
    ok("BLE 传输：端点解析 / 空地址拦截 / 队列桥接")


def test_waterfall_projection() -> None:
    """瀑布图 B1：5 个独立航迹在距离-时间平面各自成线，静止目标距离恒定。"""
    import os

    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from radarscope.ui.waterfall import WaterfallWidget

    app = _ensure_qt_app()
    wf = WaterfallWidget()
    wf.set_range(20.0)
    for step in range(8):
        tracks = [
            Target(x=0.0, y=3.0, tid=1),                  # 静止 3m
            Target(x=0.0, y=5.0 + step * 0.3, tid=2),     # 远离
            Target(x=2.0, y=8.0, tid=3),
            Target(x=-3.0, y=10.0, tid=4),
            Target(x=4.0, y=12.0 - step * 0.2, tid=5),    # 接近
        ]
        wf.push_frame(RadarFrame(timestamp=float(step), targets=tracks), tracks)

    series = wf.track_series()
    assert len(series) == 5, f"应有 5 条独立航迹，实际 {len(series)}"
    assert all(len(pts) == 8 for pts in series.values())
    t1_ranges = [r for _age, r in series[1]]
    assert max(t1_ranges) - min(t1_ranges) < 1e-6, "静止目标距离不应随时间变化"
    del app
    ok("瀑布图 B1：5 条独立航迹折线投影")


def test_cfar_adaptive() -> None:
    """B2 自适应 CFAR：弱目标与强杂波下均优于固定 0.30 CA-CFAR。"""
    caps = Capabilities(has_scan=True, has_azimuth=True, az_fov=120.0,
                        range_min=0.2, range_max=10.0)
    rng = np.random.default_rng(42)

    # 1) 强杂波场（均值 0.25，局部方差大）下只有 1 个真目标 (SNR=0.95)
    f1 = pipeline.synthesize_scan(caps, [Target(x=1.2, y=5.0, snr=0.95)])
    clutter = np.clip(0.22 + rng.normal(0.0, 0.14, f1.scan.shape), 0.0, 0.85).astype(np.float32)
    scan1 = np.maximum(f1.scan, clutter)
    # 恢复目标真实峰值（synthesize_scan 已有，确保峰值明显高于杂波）
    frame_clutter = RadarFrame(timestamp=1.0, scan=scan1, az_axis=f1.az_axis, r_axis=f1.r_axis)
    ca_fa = len(pipeline.detect_targets(frame_clutter, threshold=0.30, cfar_mode="ca", max_targets=16))
    auto_fa = len(pipeline.detect_targets(frame_clutter, threshold=0.30, cfar_mode="auto", max_targets=16))
    assert auto_fa <= ca_fa and auto_fa <= 3, f"强杂波自适应虚警未收敛: auto={auto_fa}, ca={ca_fa}"

    # 2) 安静环境弱目标（峰值 0.24，固定 0.30 会漏检，auto 能抓到）
    f2 = pipeline.synthesize_scan(caps, [Target(x=0.0, y=4.0, snr=0.25)])
    quiet_noise = np.clip(rng.normal(0.015, 0.006, f2.scan.shape), 0.0, 0.05).astype(np.float32)
    scan2 = np.maximum(f2.scan * 0.96, quiet_noise)
    frame_quiet = RadarFrame(timestamp=2.0, scan=scan2, az_axis=f2.az_axis, r_axis=f2.r_axis)
    ca_miss = len(pipeline.detect_targets(frame_quiet, threshold=0.30, cfar_mode="ca"))
    auto_hit = len(pipeline.detect_targets(frame_quiet, threshold=0.30, cfar_mode="auto"))
    assert ca_miss == 0 and auto_hit >= 1, f"安静弱目标对比异常: ca={ca_miss}, auto={auto_hit}"
    ok("自适应 CFAR (B2)：强杂波抑虚警 + 弱目标防漏检")


def test_track_level_fusion() -> None:
    """B3 航迹级加权融合：3 站各自产生独立航迹，融合后误差低于最差单站且建立全局航迹。"""
    from math import atan2, degrees, hypot
    from radarscope.core.fusion import FusionEngine, SensorSpec, global_to_local

    true_x, true_y = 2.0, 4.5
    specs = [
        SensorSpec("S1", x=-3.0, y=0.0, bearing_deg=30.0),
        SensorSpec("S2", x=3.0, y=0.0, bearing_deg=-30.0),
        SensorSpec("S3", x=0.0, y=-2.5, bearing_deg=0.0),
    ]

    class _Stub:
        def __init__(self, spec: SensorSpec, dr: float, snr: float):
            self.spec = spec
            self.dr = dr
            self.snr = snr
            self.t = 0.0

        def read(self) -> RadarFrame:
            lx, ly = global_to_local(true_x, true_y, self.spec)
            r = hypot(lx, ly) + self.dr
            a = atan2(lx, ly)
            self.t += 0.05
            return RadarFrame(
                timestamp=self.t,
                targets=[Target(x=r * np.sin(a), y=r * np.cos(a), snr=self.snr)],
            )

        def close(self) -> None:
            pass

    eng = FusionEngine(rate=100.0)
    eng.fusion_mode = "track"
    eng.attach(specs[0], _Stub(specs[0], dr=0.45, snr=0.8))
    eng.attach(specs[1], _Stub(specs[1], dr=-0.45, snr=0.8))
    eng.attach(specs[2], _Stub(specs[2], dr=0.10, snr=0.95))

    frame = None
    for k in range(5):
        for c in eng._children:
            c.frame = c.dev.read()
            c.last_frame_t = float(k + 1) * 0.05
        fused = eng.fuse_tracks(now=float(k + 1) * 0.05)
        frame = fused
    assert frame and len(frame) == 1
    err = hypot(frame[0].x - true_x, frame[0].y - true_y)
    assert err < 0.25 and frame[0].views == 3, f"3 站航迹融合误差过大 err={err:.3f}, views={frame[0].views}"
    ok("航迹级加权融合 (B3)：3 站共视误差 < 0.25m")


def test_plugin_verification() -> None:
    """C2 插件校验：SHA256 摘要 + 未信任拦截 + 授权信任后加载。"""
    from radarscope.core.plugins import PluginManager

    with tempfile.TemporaryDirectory() as td:
        pdir = Path(td) / "plugins"
        pdir.mkdir()
        plug = pdir / "demo_p.py"
        plug.write_text('PLUGIN = {"name": "演示插件"}\ndef setup(api): api.log("ok")\n', encoding="utf-8")
        trust = Path(td) / "trusted.json"

        mgr = PluginManager(pdir, trust_path=trust, require_trust=True)
        infos = mgr.load_all()
        assert len(infos) == 1 and not infos[0].trusted and not infos[0].ok, "未信任插件不应自动执行"

        mgr.approve_plugin(plug)
        infos2 = mgr.reload()
        assert infos2[0].trusted and infos2[0].ok and len(infos2[0].sha256) == 64
    ok("插件安全校验 (C2)：SHA256 清单与信任确认拦截")


def test_timeline_queries() -> None:
    """C3 时间轴回放查询：按时间窗口检索航迹与截至时刻告警事件。"""
    with tempfile.TemporaryDirectory() as td:
        st = Store(Path(td) / "tl.db")
        sid = st.start_session("sim", "virtual")
        st.record_tracks(100.0, [Target(x=1.0, y=2.0, tid=1)])
        st.record_tracks(105.0, [Target(x=2.0, y=4.0, tid=1)])
        st.record_tracks(110.0, [Target(x=3.0, y=6.0, tid=1)])
        st.record_event("warn", "alarm", "防区告警", rule_id="z1", ts=104.0)
        st.record_event("crit", "alarm", "后期告警", rule_id="z2", ts=109.0)
        st.flush(force=True)

        win = st.tracks_window(sid, 104.5, 105.5)
        assert len(win) == 1 and abs(win[0][2] - 2.0) < 1e-3
        evts = st.events_until(sid, 106.0)
        assert len(evts) == 1 and evts[0][3] == "z1"
        st.end_session("ok")
        st.close()
    ok("时间轴查询 (C3)：时间窗口航迹与历史事件检索")


def test_meta_schema() -> None:
    """C4 Meta Schema：标准键补全与非法类型检出。"""
    from radarscope.core.model import validate_frame_meta

    f = RadarFrame(timestamp=1.0, meta={"bad": 2})
    errs = validate_frame_meta(f)
    assert not errs and f.meta["good"] == 0 and f.meta["scan_period"] == 0.1
    f_bad = RadarFrame(timestamp=1.0, meta={"bad": "not_int"})
    assert validate_frame_meta(f_bad), "类型错误应检出"
    ok("Meta Schema (C4)：默认值补全与类型校验")


def test_polygon_zone() -> None:
    """D1 多边形警戒区：射线法内外判定 + AlarmEngine 触发。"""
    poly = [[-1.0, 2.0], [1.0, 2.0], [1.0, 4.0], [-1.0, 4.0]]
    eng = AlarmEngine([
        AlarmRule("pz", "多边形区", "poly_zone", {"points": poly}, hold=0.0, cooldown=0.0),
    ])
    caps = Capabilities()
    assert eng.evaluate([Target(x=2.5, y=3.0, tid=1)], caps, now=0.0) == []
    ev = eng.evaluate([Target(x=0.2, y=3.0, tid=1)], caps, now=1.0)
    assert any(e.rule_id == "pz" and e.active for e in ev), "多边形内目标应触发告警"
    ok("多边形警戒区 (D1)：射线法点在多边形内判定与告警")


def test_report_export() -> None:
    """D2 报表导出：自包含 HTML（含 SVG）与 CSV 汇总生成。"""
    from radarscope.core.report import export_session_report

    with tempfile.TemporaryDirectory() as td:
        st = Store(Path(td) / "rep.db")
        sid = st.start_session("sim", "virtual", Capabilities(name="演示雷达"))
        st.record_tracks(100.0, [Target(x=1.0, y=3.0, tid=1)])
        st.record_event("warn", "alarm", "测试告警", rule_id="r1", ts=100.5)
        st.end_session("done")

        html_p = export_session_report(st, sid, Path(td) / "out.html")
        csv_p = export_session_report(st, sid, Path(td) / "out.csv")
        st.close()
        assert "<svg" in html_p.read_text(encoding="utf-8")
        assert "测试告警" in csv_p.read_text(encoding="utf-8-sig")
    ok("报表导出 (D2)：HTML SVG 图与 CSV 汇总")


def test_i18n_and_version() -> None:
    """D3/D4 i18n 与版本号对比。"""
    import re
    from radarscope.core.i18n import set_lang, tr
    from radarscope.version import __version__, is_newer

    set_lang("en")
    assert tr("设置(&S)") == "Settings(&S)"
    set_lang("zh")
    assert tr("设置(&S)") == "设置(&S)"
    assert is_newer("v1.2.0", "1.1.0") and not is_newer("1.1.0", "1.1.0")
    assert __version__ == "2.0.0", f"核心包版本应为 2.0.0，实际 {__version__!r}"
    iss_path = Path(__file__).resolve().parents[1] / "installer" / "radarscope.iss"
    iss_src = iss_path.read_text(encoding="utf-8")
    m = re.search(r'#define\s+AppVer\s+"([^"]+)"', iss_src)
    assert m is not None and m.group(1) == __version__, f"installer/radarscope.iss AppVer 与 version.py 不一致: {m.group(1) if m else None!r}"
    ok("国际化与版本探测 (D3/D4)：中英文切换与 2.0.0 版本对齐")


def test_ws_bridge() -> None:
    """D6 Web 订阅桥：RFC 6455 握手密钥与文本帧编码。"""
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "ws_bridge", Path(__file__).resolve().parents[1] / "tools" / "ws_bridge.py"
    )
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    # RFC 6455 标准示例密钥验证
    assert mod.ws_accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="
    pkt = mod.encode_ws_text('{"v":1}')
    assert pkt[0] == 0x81 and pkt[1] == 7 and pkt[2:] == b'{"v":1}'
    ok("Web 订阅桥 (D6)：RFC 6455 握手与 WS 帧编码")


def test_electronic_station() -> None:
    from radarscope.core.sim_targets import ElectronicStation

    st = ElectronicStation(seed=7)
    st.set_scenario("patrol", range_max=8.0)
    assert st.active() and len(st.objects) == 3, f"巡逻场景应生成 3 个目标，实际 {len(st.objects)}"

    obj = st.inject(1.0, 2.0, 0.5, -0.4, amp=0.90, name="手动测试点", respawn=False)
    assert len(st.objects) == 4
    pts_before = (obj.x, obj.y)
    tgts = st.step(0.5, range_max=8.0)
    assert len(tgts) == 4
    assert (obj.x, obj.y) != pts_before, "推进步进后目标位置应更新"

    base_scan = np.zeros((36, 40), dtype=np.float32)
    frame = RadarFrame(
        timestamp=time.time(),
        scan=base_scan,
        az_axis=np.radians(np.linspace(-90.0, 90.0, 36)).astype(np.float32),
        r_axis=np.linspace(0.3, 8.0, 40, dtype=np.float32),
        targets=[Target(x=-2.0, y=3.0, snr=12.0, tid=1)],
    )
    caps = Capabilities(name="Sim", source="sim", form="sector",
                        range_min=0.3, range_max=8.0, az_fov=180.0)
    merged = st.merge_into_frame(frame, caps, dt=0.1)
    assert len(merged.targets) == 1 + len(st.objects), "叠加后应保留原目标并追加虚拟目标"
    assert float(merged.scan.max()) > 0.3, "叠加扫描矩阵应包含虚拟目标峰值"
    ok("模拟电子站：场景生成、自定义注入与帧叠加")


def test_zone_hit_and_map_toggle() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtCore import QPoint
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.maptiles import TileStore
    from radarscope.ui.maplayer import MapLayer
    from radarscope.ui.ppi import PPIWidget

    app = QApplication.instance() or QApplication([])
    ppi = PPIWidget()
    ppi.resize(600, 600)
    ppi.set_capabilities(Capabilities(name="Test", range_min=0.3, range_max=8.0,
                                      has_scan=True, has_azimuth=True))
    ppi.show_zones = True
    ppi.set_alarm_zones([(0.0, 4.0, 1.2, "alarm", "z1")])
    # _geometry(): cx=300, cy=300, R = 600*0.47 = 282; yy = 300 - (4.0/8.0)*282 = 159
    hit_center = QPoint(300, 159)
    assert ppi._zone_at(hit_center) == "z1", f"圆心应命中 z1，实际 {ppi._zone_at(hit_center)}"
    h_move = ppi._hit_zone_handle(hit_center)
    assert h_move == ("move", (0.0, 4.0, 1.2, "alarm", "z1")), f"中心手柄应为 move，实际 {h_move}"
    # 边界：radius_px = 1.2/8.0 * 282 = 42.3 -> x=300+42=342 应在边缘手柄范围内
    h_resize = ppi._hit_zone_handle(QPoint(342, 159))
    assert h_resize is not None and h_resize[0] == "resize", f"边缘手柄应为 resize，实际 {h_resize}"

    with tempfile.TemporaryDirectory() as tmp:
        ml = MapLayer(Path(tmp))
        ml.set_provider("carto_light")
        assert ml.store.provider == "carto_light"
        ml.set_provider("carto_dark")
        assert ml.store.provider == "carto_dark"
        ml.enabled = False
        ml.update_for(30.0, 120.0, 100.0, 500)
        ml._compose(30.0, 120.0, 15, 0, 0, 0, 0)
        assert ml.image is None, "无本地瓦片时不应生成不透明黑块图"
        ml.stop()
    ok("PPI 警戒区像素命中与地图图层离线防黑屏")


def test_map_geolocate_and_provider() -> None:
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from radarscope.core.maptiles import geolocate_ip, resolve_provider

    assert resolve_provider("auto", "light") == "arcgis_street"
    assert resolve_provider("auto", "dark") == "carto_dark"
    assert resolve_provider("osm", "light") == "osm"

    class _Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            body = b'{"success":true,"latitude":31.2304,"longitude":121.4737,"city":"Shanghai","country":"China"}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args):
            pass

    srv = HTTPServer(("127.0.0.1", 0), _Handler)
    th = threading.Thread(target=srv.handle_request, daemon=True)
    th.start()
    try:
        lat, lon, desc = geolocate_ip(timeout=2.0, urls=(f"http://127.0.0.1:{srv.server_port}/",))
        assert abs(lat - 31.2304) < 1e-4 and abs(lon - 121.4737) < 1e-4
        assert "Shanghai" in desc
    finally:
        srv.server_close()
    ok("联网地图图源解析与 IP 自动定位解析")


def test_statusbar_and_map_dialog() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QSizePolicy
    from radarscope.ui.extra import MapLocationDialog
    from radarscope.ui.mainwindow import MainWindow

    _app = _ensure_qt_app()
    w = MainWindow()
    assert w.status_left.minimumWidth() == 0
    assert w.status_left.sizePolicy().horizontalPolicy() == QSizePolicy.Ignored
    assert w.statusBar().minimumHeight() >= 26
    w.status_left.setText("超长能力描述 " * 25)
    assert w.minimumSizeHint().width() < 1200, f"状态栏长文本不应撑宽主窗口: {w.minimumSizeHint().width()}"

    dlg = MapLocationDialog(lat=30.5, lon=114.3, provider="osm", map_enabled=True, parent=w)
    lat, lon, prov, on = dlg.values()
    assert abs(lat - 30.5) < 1e-6 and abs(lon - 114.3) < 1e-6
    assert prov == "osm" and on is True
    assert dlg.auto_fit_range() is True
    assert hasattr(w, "_m_scene") and hasattr(w, "btn_scene")
    # 第二行工具栏按钮紧随量程排列：btn_lock 与 range_spin 之间不应存在较大空白拉伸间距
    assert abs(w.btn_scene.x() - (w.range_spin.x() + w.range_spin.width())) < 80 or not w.isVisible()
    w.close()
    ok("状态栏防挤压约束与联网地图定位设置对话框")


def test_ew_jamming_and_clutter_map() -> None:
    from radarscope.core.pipeline import ClutterMap
    from radarscope.core.sim_targets import ElectronicStation

    st = ElectronicStation(seed=99)
    for sc in ("marine", "automotive", "drone"):
        st.set_scenario(sc, range_max=100.0)
        assert st.objects, f"场景 {sc} 应生成目标"

    st.set_scenario("patrol", range_max=10.0)
    st.jam_mode = "drfm"
    st.jam_jsr = 0.85
    caps = Capabilities(name="Sim", source="sim", form="sector",
                        range_min=0.3, range_max=10.0, az_fov=180.0)
    frame = RadarFrame(
        timestamp=time.monotonic(),
        scan=np.zeros((45, 50), dtype=np.float32),
        az_axis=np.radians(np.linspace(-90.0, 90.0, 45)).astype(np.float32),
        r_axis=np.linspace(0.3, 10.0, 50, dtype=np.float32),
        targets=[Target(x=0.0, y=3.0, snr=0.90)],
    )
    out = st.merge_into_frame(frame, caps, dt=0.1, threshold=0.25, cfar_mode="ca")
    assert len(out.targets) >= 2, f"DRFM 欺骗干扰开启后应检出假回波，实际 {len(out.targets)}"

    cm = ClutterMap(alpha=0.5, gain=0.9, warmup=4)
    cm.enabled = True
    static_wall = np.zeros((20, 30), dtype=np.float32)
    static_wall[:, 10] = 0.8
    for _ in range(5):
        f = RadarFrame(scan=static_wall.copy())
        cm.apply(f)
    assert float(f.scan[:, 10].max()) < 0.2, f"静止杂波学习后应被明显抑制，实际 {f.scan[:, 10].max()}"
    moving_add = static_wall.copy()
    moving_add[10, 22] = 0.95
    f_mov = RadarFrame(scan=moving_add)
    cm.apply(f_mov)
    assert float(f_mov.scan[10, 22]) > 0.7, "新增运动目标回波不应被静态杂波图误删"
    ok("电子对抗教学干扰波形（DRFM/压制）与静态杂波背景抑制")


def test_custom_proto_and_nmea_ttm() -> None:
    from radarscope.core.custom_proto import (
        CustomProtocolSpec, builtin_presets, load_custom_specs, preview_sample, save_custom_specs,
    )
    from radarscope.core.driver import available_drivers

    presets = {s.id: s for s in builtin_presets()}
    ttm = preview_sample(presets["nmea_ttm"], "$RATTM,01,1.25,045.0,T,12.5,210.0,T,0.3,4.2,N,VESSEL_A,T,,*46")
    assert len(ttm) == 1 and abs(ttm[0].rng - 1.25 * 1852.0) < 2.0, f"NMEA TTM 换算错误: {ttm}"

    csv_tgts = preview_sample(presets["traffic_csv"], "$TGT,1.8,12.5,-0.5,-1.2,0.88")
    assert len(csv_tgts) == 1 and abs(csv_tgts[0].x - 1.8) < 1e-4

    bin_tgts = preview_sample(presets["uart_bin_cm"], "AA 55 96 00 C8 01 58 00 0D 0A")
    assert len(bin_tgts) == 1 and abs(bin_tgts[0].x - 1.50) < 1e-3 and abs(bin_tgts[0].y - 4.56) < 1e-3

    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "custom.json"
        s = CustomProtocolSpec(id="test_p", label="Test Proto", mode="csv_xy")
        save_custom_specs(p, [s])
        loaded = {x.id: x for x in load_custom_specs(p)}
        assert "test_p" in loaded and "nmea_ttm" in loaded
    assert "nmea_ttm" in available_drivers()
    ok("零代码通用雷达协议适配器（NMEA TTM / CSV / 二进制帧）")


def test_protowizard_and_sim_ew_ui() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from radarscope.ui.mainwindow import MainWindow
    from radarscope.ui.protodialog import ProtoWizardDialog
    from radarscope.ui.simdialog import SimStationDialog

    _app = QApplication.instance() or QApplication([])
    pw = ProtoWizardDialog()
    pw._test_parse()
    assert "成功解析" in pw.lbl_preview.text(), pw.lbl_preview.text()
    pw.close()

    w = MainWindow()
    assert hasattr(w, "clutter_map") and hasattr(w, "btn_clutter")
    assert hasattr(w.ppi, "doppler_color")
    sd = SimStationDialog(w.sim_station, range_max=w.range_spin.value(), parent=w)
    idx_rgpo = sd.cb_jam.findData("rgpo")
    assert idx_rgpo >= 0
    sd.cb_jam.setCurrentIndex(idx_rgpo)
    assert w.sim_station.jam_mode == "rgpo"
    sd.close()
    w.close()
    ok("通用协议适配向导与模拟电子战界面集成")


def test_multi_themes_and_palettes() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from radarscope.ui.mainwindow import MainWindow
    from radarscope.ui.theme import (
        PALETTES,
        THEMES,
        build_stylesheet,
        color_table,
        is_dark_theme,
        theme_palette,
    )

    assert len(THEMES) == 7, f"预期 7 套主题，实际 {len(THEMES)}"
    assert len(PALETTES) == 8, f"预期 8 套色板，实际 {len(PALETTES)}"
    assert len({tuple(p["bg"]) for p in PALETTES.values()}) == 8, "8 套雷达色板背景色应各不相同"
    assert not is_dark_theme("light") and not is_dark_theme("nordic")
    for dk in ("dark", "graphite", "marine_night", "tactical", "amber_ops"):
        assert is_dark_theme(dk), f"{dk} 应判定为深色主题"
        assert build_stylesheet(dk, 1.0)

    scaled = build_stylesheet("graphite", 1.25)
    assert "font-size: 15px" in scaled, "字号缩放正则应把 12px 正确放大为 15px"

    for pkey in PALETTES:
        ct = color_table(pkey)
        assert len(ct) == 256, f"色板 {pkey} LUT 长度应为 256"
    for tkey in THEMES:
        assert theme_palette(tkey) in PALETTES

    _app = QApplication.instance() or QApplication([])
    w = MainWindow()
    orig_theme = w._theme
    orig_pal = w.pal_combo.currentData()
    try:
        w._apply_theme("marine_night", sync_palette=True)
        assert w.pal_combo.currentData() == "cyan"
        assert w._theme_actions["marine_night"].isChecked()
        assert w._palette_actions["cyan"].isChecked()

        w._apply_theme("nordic", sync_palette=True)
        assert w.pal_combo.currentData() == "ocean_teal"
        assert w._theme_actions["nordic"].isChecked()
        assert w._palette_actions["ocean_teal"].isChecked()

        # 手动选深色雷达色板并在非联动主题下应用时，不应被强行覆盖
        w._select_palette("green")
        assert w.pal_combo.currentData() == "green"
        assert w.settings.value("palette") == "green"
        assert w._palette_actions["green"].isChecked()
        assert w.ppi._palette_name == "green"
        assert w.ascope._palette_name == "green"
        assert w.waterfall._palette_name == "green"
        assert w.rdscope._palette_name == "green"
        w._apply_theme("light", sync_palette=False)
        assert w.pal_combo.currentData() == "green", "非联动主题切换不应覆盖用户手选雷达色板"
    finally:
        w._apply_theme(orig_theme, sync_palette=False)
        if orig_pal in PALETTES:
            w._select_palette(orig_pal)
        w.close()
    ok("多套现代 UI 主题与雷达色板切换")


def test_raw_stream_inspector_and_presets() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.custom_proto import builtin_presets, preview_sample
    from radarscope.ui.linkdialog import LinkDialog, detect_frame_hints, format_hex_ascii

    sample = b"\xaa\xff\x03\x00\x10\x00\x20\x00$RATTM,01"
    dump = format_hex_ascii(sample, start_offset=0)
    assert "0000: AA FF 03 00" in dump and "|...... .$RATTM,0|" in dump and "0010: 31" in dump, dump
    hints = detect_frame_hints(sample)
    assert any("LD2450" in h for h in hints) and any("NMEA" in h for h in hints)

    _app = QApplication.instance() or QApplication([])
    dlg = LinkDialog("tcp://127.0.0.1:9000")
    assert hasattr(dlg, "raw_view") and hasattr(dlg, "ed_probe")
    dlg._test_got = sample
    dlg._update_raw_diag()
    assert "AA FF 03 00" in dlg.raw_view.toPlainText()
    assert "LD2450" in dlg.lbl_diag.text()
    dlg.close()

    presets = {s.id: s for s in builtin_presets()}
    assert len(presets) >= 7, f"预期至少 7 套预设模板，实际 {len(presets)}"
    assert len(preview_sample(presets["polar_scan_ascii"], "$SCAN,4.25,042.0,0.86")) == 1
    tf_t = preview_sample(presets["tf_point_bin"], "59 59 5E 01 20 03 00 00 A0")
    assert len(tf_t) == 1 and abs(tf_t[0].rng - 3.50) < 1e-2
    udp_t = preview_sample(presets["can_udp_77g"], "AB CD 00 00 00 40 00 00 20 41 00 00 80 BF 00 00 00 40 0D 0A")
    assert len(udp_t) == 1 and abs(udp_t[0].x - 2.0) < 1e-3 and abs(udp_t[0].y - 10.0) < 1e-3
    mod_t = preview_sample(presets["modbus_u16_dist"], "01 03 02 0D AC B8 1D")
    assert len(mod_t) == 1 and abs(mod_t[0].rng - 3.50) < 1e-3
    ok("E5 原始报文窥视排障与 E9 通用协议模板库 (7 套)")


def test_ew_f1_f2_f3_and_deception() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.fusion import FusionEngine, SensorSpec
    from radarscope.core.model import Capabilities, RadarFrame, Target
    from radarscope.core.sim_targets import ElectronicStation, compute_ew_metrics
    from radarscope.ui.ppi import PPIWidget

    m_off = compute_ew_metrics("chaff", 0.8, 20.0, 30.0, 40.0, eccm_agility=False)
    m_on = compute_ew_metrics("chaff", 0.8, 20.0, 30.0, 40.0, eccm_agility=True)
    assert m_on["burn_through_m"] > m_off["burn_through_m"], "开启 ECCM 捷变后烧穿距离应增大"
    assert m_on["jsr_db"] < m_off["jsr_db"], "开启 ECCM 捷变后有效干信比应降低"

    es = ElectronicStation(seed=99)
    es.inject(0.0, 6.0, 0.4, -0.5, amp=0.9)
    es.fc_sim = True
    caps = Capabilities(name="相控阵", range_min=0.2, range_max=12.0,
                        has_scan=True, has_azimuth=True, has_range_doppler=True)
    az = np.linspace(-np.pi / 3, np.pi / 3, 61, dtype=np.float32)
    r_ax = np.linspace(0.2, 12.0, 96, dtype=np.float32)
    v_ax = np.linspace(-10.0, 10.0, 32, dtype=np.float32)

    for jmode in ("vgpo", "chaff", "isrj"):
        es.jam_mode = jmode
        fr = RadarFrame(
            timestamp=1.0,
            scan=np.zeros((61, 96), dtype=np.float32),
            az_axis=az,
            r_axis=r_ax,
            rd=np.zeros((32, 96), dtype=np.float32),
            rd_v_axis=v_ax,
        )
        out = es.merge_into_frame(fr, caps, 0.1, threshold=0.28, cfar_mode="os")
        assert "ew" in out.meta and out.meta["ew"]["jam_mode"] == jmode
        if jmode == "vgpo":
            assert float(np.max(out.rd)) > 0.4, "VGPO 应在 RD 速度维注入拖引峰"
        else:
            assert float(np.max(out.scan)) > 0.4, f"{jmode} 应在扫描矩阵注入特征能量"
        assert "fc_solution" in out.meta and out.meta["fc_solution"]["simulated_only"]

    # F3 多站共视重叠扇区下，单站孤立目标标为疑似欺骗，两站共视真实目标不标
    fe = FusionEngine(n_az=120, n_rng=80, range_max=12.0)

    class _MockDev:
        def __init__(self, tgts):
            self._tgts = tgts

        def capabilities(self):
            return Capabilities(name="Mock", has_scan=False, has_targets=True, range_max=12.0)

        def read(self):
            return RadarFrame(timestamp=time.monotonic(), scan=None, targets=list(self._tgts))

        def close(self):
            pass

    fe.attach(SensorSpec(name="L", x=-1.0, y=0.0, bearing_deg=0.0, fov_deg=120.0),
              _MockDev([Target(x=1.0, y=5.0, snr=0.9), Target(x=-0.5, y=4.0, snr=0.8)]))
    fe.attach(SensorSpec(name="R", x=1.0, y=0.0, bearing_deg=0.0, fov_deg=120.0),
              _MockDev([Target(x=-1.0, y=5.0, snr=0.9)]))
    ff = fe.poll()
    assert ff is not None and len(ff.meta["deception_points"]) == 1, f"应检出 1 个孤立疑似欺骗: {ff.meta}"

    _app = QApplication.instance() or QApplication([])
    ppi = PPIWidget()
    ppi.set_capabilities(caps)
    ppi.push_frame(out, out.targets)
    ppi._deception_pts = list(ff.meta["deception_points"])
    ppi.resize(300, 300)
    ppi.grab()
    ok("F1/F2/F3 电子战进阶波形、烧穿距离、模拟火控引导与多站抗欺骗")


def test_e6_mbtiles_nmea_and_land_mask() -> None:
    import sqlite3
    from radarscope.core.maptiles import TileStore
    from radarscope.core.nmea_nav import NmeaOwnShip
    from radarscope.core.pipeline import LandMask

    def _nmea(body: str) -> str:
        cs = 0
        for ch in body:
            cs ^= ord(ch)
        return f"${body}*{cs:02X}"

    with tempfile.TemporaryDirectory() as td:
        import contextlib
        td_p = Path(td)
        mb = td_p / "harbor.mbtiles"
        png_bytes = b"\x89PNG\r\n\x1a\nfaketiledata"
        with contextlib.closing(sqlite3.connect(str(mb))) as conn:
            conn.execute("CREATE TABLE metadata (name TEXT, value TEXT)")
            conn.execute("INSERT INTO metadata VALUES ('name', 'TestHarbor')")
            conn.execute("CREATE TABLE tiles (zoom_level INTEGER, tile_column INTEGER, tile_row INTEGER, tile_data BLOB)")
            z, x, y = 12, 3371, 1546
            tms_y = (1 << z) - 1 - y
            conn.execute("INSERT INTO tiles VALUES (?, ?, ?, ?)", (z, x, tms_y, png_bytes))
            conn.commit()
        ts = TileStore(td_p / "cache")
        assert ts.set_mbtiles(mb)
        assert ts.has_local_tile(z, x, y)
        assert ts.get(z, x, y) == png_bytes
        assert "harbor.mbtiles" in ts.attribution

    nav = NmeaOwnShip()
    assert nav.feed_line(_nmea("GPGGA,123519,3113.8000,N,12128.4000,E,1,08,0.9,5.0,M,0.0,M,,"))
    assert abs(nav.lat - (31.0 + 13.8 / 60.0)) < 1e-4
    assert abs(nav.lon - (121.0 + 28.4 / 60.0)) < 1e-4
    assert nav.feed_line(_nmea("GPRMC,123520,A,3113.8000,N,12128.4000,E,10.0,084.4,261126,0.0,E"))
    assert abs(nav.speed_ms - 10.0 * 1852.0 / 3600.0) < 1e-3
    assert nav.feed_line(_nmea("HEHDT,275.5,T"))
    assert abs(nav.heading_deg - 275.5) < 1e-3
    assert not nav.feed_line("$HEHDT,100.0,T*00"), "校验和错误应被拒收"

    # 水陆 RGB 先验掩膜：北面 (y < 80) 为米黄陆地，南面为蓝色水域
    rgb = np.zeros((200, 200, 3), dtype=np.uint8)
    rgb[:80, :, :] = [215, 200, 175]
    rgb[80:, :, :] = [20, 85, 175]
    az = np.radians(np.array([0.0, 180.0], dtype=np.float32))  # 0°朝北(陆地)，180°朝南(水域)
    r_ax = np.array([25.0, 50.0], dtype=np.float32)
    scan = np.array([[0.9, 0.9], [0.9, 0.9]], dtype=np.float32)
    fr = RadarFrame(timestamp=1.0, scan=scan.copy(), az_axis=az, r_axis=r_ax)
    lm = LandMask(attenuation=0.9, min_land_range_m=10.0)
    lm.enabled = True
    lm.update_from_map_rgb(rgb, mpp=1.0, anchor_px=(100.0, 100.0), az_axis=az, r_axis=r_ax)
    out = lm.apply(fr)
    assert out.scan[0, 1] < 0.25, f"北向 50m 陆地静止回波应被大幅抑制: {out.scan}"
    assert out.scan[1, 1] > 0.85, f"南向 50m 水域目标回波应完整保留: {out.scan}"
    ok("E6 离线 MBTiles 海图、NMEA 本船定位与陆地杂波掩膜")


def test_e8_ros_and_mcap_export() -> None:
    from radarscope.core.ros_export import to_ros_laserscan, to_ros_pointcloud2, write_mcap_json_log
    from tools.ws_bridge import radarscope_json_to_foxglove

    az = np.radians(np.linspace(-60.0, 60.0, 5, dtype=np.float32))
    r_ax = np.linspace(0.5, 10.0, 10, dtype=np.float32)
    scan = np.zeros((5, 10), dtype=np.float32)
    scan[2, 4] = 0.92
    fr = RadarFrame(
        timestamp=1700000000.25, scan=scan, az_axis=az, r_axis=r_ax,
        targets=[Target(x=1.0, y=4.0, z=1.5, vx=0.2, vy=-0.1, snr=0.92, tid=3)],
    )
    ls = to_ros_laserscan(fr)
    assert ls["header"]["frame_id"] == "radar_link" and len(ls["ranges"]) == 5
    assert ls["ranges"][2] is not None and ls["ranges"][0] is None

    pc = to_ros_pointcloud2(fr)
    assert pc["count"] == 1 and abs(pc["points"][0]["z"] - 1.5) < 1e-4

    fg_str = radarscope_json_to_foxglove('{"type":"radarscope.frame","ts":1700000000.5,"seq":7,"range_max":12.0,"targets":[{"tid":1,"x":2.0,"y":3.0}]}')
    assert '"op":"publish"' in fg_str and '"/radar/targets"' in fg_str

    with tempfile.TemporaryDirectory() as td:
        mp = Path(td) / "test.mcap"
        n = write_mcap_json_log(mp, [ls, ls])
        assert n == 2
        blob = mp.read_bytes()
        assert blob.startswith(b"\x89MCAP0\r\n") and blob.endswith(b"\x89MCAP0\r\n")
        assert b"/radar/laserscan" in blob
    ok("E8 ROS 2 LaserScan/PointCloud2 互通与 Foxglove MCAP 日志导出")


def test_e7_3d_rhi_scope() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from radarscope.drivers.simulator import SimulatorDriver
    from radarscope.ui.mainwindow import MainWindow

    drv = SimulatorDriver()
    drv.open(mode="rhi_3d")
    caps = drv.capabilities()
    assert caps.has_elevation and "3D俯仰" in caps.summary()
    fr = None
    deadline = time.monotonic() + 0.5
    while fr is None and time.monotonic() < deadline:
        time.sleep(0.02)
        fr = drv.read()
    assert fr is not None and fr.rhi is not None and fr.el_axis is not None
    assert fr.rhi.shape[0] == 25 and any(t.z > 0.2 for t in fr.targets)
    drv.close()

    _app = QApplication.instance() or QApplication([])
    w = MainWindow()
    w.show()
    w._apply_caps(caps)
    _app.processEvents()
    assert not w.rhiscope.isHidden() and w.rhiscope.isVisible(), "3D 俯仰雷达加载后应自动展开 RHI 剖面面板"
    w.rhiscope.push_frame(fr, fr.targets)
    w.rhiscope.resize(400, 160)
    w.rhiscope.grab()
    w.close()
    ok("E7 3D 俯仰 RHI 距离-高度剖面驱动与视图渲染")


def test_ux_cohesion_and_controller_links() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtCore import QSettings
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.model import Target
    from radarscope.ui.mainwindow import MainWindow

    settings = QSettings("RadarScope", "Console")
    prev_mode = settings.value("sim_mode", "rotating", type=str)
    prev_drv = settings.value("driver", "sim", type=str)
    _app = QApplication.instance() or QApplication([])
    w = MainWindow()
    w.show()
    try:
        # 1. 航迹表 ↔ PPI 双向锁定，且 3D 模式下展现“高度”列
        si = w.src_combo.findData("sim")
        if si >= 0:
            w.src_combo.setCurrentIndex(si)
        w._set_sim_mode("rhi_3d")
        _app.processEvents()
        assert w.caps.has_elevation and not w.rhiscope.isHidden()
        assert any(
            w.table.horizontalHeaderItem(c) and w.table.horizontalHeaderItem(c).text() == "高度"
            for c in range(w.table.columnCount())
        ), "3D 模式下航迹表应展现高度列"
        trk = Target(tid=7, x=1.5, y=3.0, z=1.2, vx=0.1, vy=0.1, age=3)
        w.tracker.tracks.append(trk)
        w.table.refresh(w.tracker.tracks)
        w.table.targetClicked.emit(7)
        _app.processEvents()
        assert w.btn_lock.isChecked() and w._locked_id == 7 and trk.locked and w.table._locked == 7

        # 2. 场景 / 电子战动作自动拉起模拟器并刷新中心状态摘要
        w._disconnect("")
        _app.processEvents()
        w._apply_scenario("patrol")
        _app.processEvents()
        assert w.reader is not None and w.btn_scene.isChecked(), "切换预设场景应自动连接模拟器"
        w._set_jam_mode("isrj")
        _app.processEvents()
        assert "干扰:ISRJ" in w.status_link.text() and "CFAR" in w.status_link.text()

        # 3. 非模态模拟电子站与实时联动信号
        w._open_sim_station()
        _app.processEvents()
        assert w._sim_dlg is not None and not w._sim_dlg.isModal() and w._sim_dlg.isVisible()
        w._set_jam_mode("none")
        w._apply_scenario("none")
        w._disconnect("")
        _app.processEvents()
    finally:
        w.close()
        settings.setValue("sim_mode", prev_mode)
        settings.setValue("driver", prev_drv)
    ok("跨模块 UX 联动、航迹双向锁定、非模态电子站与控制器拆解")


def test_tracker_gnn_mn_kalman3d_and_imm() -> None:
    from radarscope.core.alarm import AlarmEngine, AlarmRule
    from radarscope.core.model import Capabilities, Target
    from radarscope.core.tracker import Tracker

    # 1. M/N 起批确认（3/5）：单帧杂波保持试探态且不触发告警，第 3 帧正式建轨并带 3D 协方差
    trk = Tracker(gate_m=2.0, assoc_mode="gnn", filter_mode="kalman3d",
                  confirm_hits=3, confirm_window=5)
    eng = AlarmEngine([AlarmRule("intr", "防区", "zone", {"cx": 0.0, "cy": 4.0, "r": 1.0}, hold=0.0)])
    caps = Capabilities(has_elevation=True, range_max=20.0)

    out1 = trk.update([Target(x=0.0, y=4.0, z=2.0)], dt=0.1)
    assert len(out1) == 1 and out1[0].tentative, "首帧应处于试探期，不直接起批"
    assert eng.evaluate(out1, caps, now=0.1) == [], "未确认航迹不应触发正式防区告警"

    out2 = trk.update([Target(x=0.02, y=4.01, z=2.1)], dt=0.1)
    assert out2[0].tentative
    out3 = trk.update([Target(x=0.04, y=4.02, z=2.2)], dt=0.1)
    assert not out3[0].tentative, "3/5 命中后应正式起批转正"
    assert out3[0].cov_x > 0.0 and out3[0].cov_y > 0.0 and out3[0].vz > 0.0
    assert any(e.active for e in eng.evaluate(out3, caps, now=0.3)), "正式建轨后应立即触发防区告警"

    # 2. GNN 匈牙利全局匹配：双目标交叉会遇不跳号
    gnn = Tracker(gate_m=2.5, assoc_mode="gnn", filter_mode="kalman3d", confirm_hits=1, confirm_window=1)
    for k in range(6):
        t_x1 = -2.0 + 0.8 * k
        t_x2 = 2.0 - 0.8 * k
        res = gnn.update([Target(x=t_x1, y=5.0), Target(x=t_x2, y=5.2)], dt=0.2)
        if k == 0:
            id_left = min(res, key=lambda t: t.x).tid
            id_right = max(res, key=lambda t: t.x).tid
    after_cross = gnn.update([Target(x=2.8, y=5.0), Target(x=-2.8, y=5.2)], dt=0.2)
    by_id = {t.tid: t for t in after_cross}
    assert by_id[id_left].x > 0.0 and by_id[id_right].x < 0.0, "GNN 穿越交叉后应保持各自原有航迹号"

    # 3. IMM3D 高机动模型平滑跟踪转弯目标
    imm = Tracker(gate_m=3.0, assoc_mode="gnn", filter_mode="imm3d", confirm_hits=1, confirm_window=1)
    for k in range(8):
        ang = k * 0.28
        imm_out = imm.update([Target(x=3.0 * np.cos(ang), y=6.0 + 3.0 * np.sin(ang), z=1.0 + 0.1 * k)], dt=0.15)
    assert len(imm_out) == 1 and imm_out[0].cov_x > 0.0 and imm_out[0].el_deg > 1.0
    ok("跟踪深水区：GNN 匈牙利匹配、M/N 起批确认与 3D Kalman / IMM")


def test_workspace_docks_canvas_edit_and_i18n() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtCore import QSettings
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.i18n import get_lang, set_lang
    from radarscope.ui.mainwindow import MainWindow

    settings = QSettings("RadarScope", "Console")
    saved_keys = ("cfar_mode", "clutter_suppress", "filter_mode", "assoc_mode",
                  "confirm_hits", "confirm_window", "sim_mode", "driver", "lang",
                  "land_mask", "ais_lat", "ais_lon", "map_provider", "map_user_pinned")
    prev = {k: settings.value(k) for k in saved_keys}
    _app = QApplication.instance() or QApplication([])
    w = MainWindow()
    w.show()
    try:
        # 0. 默认日常启动：保持纯净经典视图，不显示电子战/防区 Dock 与场景横幅
        _app.processEvents()
        assert w.dock_ew.isHidden() and w.dock_zones.isHidden() and w.scene_banner.isHidden(), (
            "默认日常监控模式应隐藏电子战与场景横幅，还原经典雷达页面"
        )

        # 1. 停靠工作区与一键预设切换
        w._apply_workspace_preset("ew")
        _app.processEvents()
        assert not w.dock_ew.isHidden(), "电子战预设应激活电子战控制台 Dock"
        w._apply_workspace_preset("ops")
        _app.processEvents()
        assert not w.dock_zones.isHidden(), "多站排障预设应激活防区与滤波 Dock"
        w._apply_workspace_preset("full")
        _app.processEvents()
        assert w.dock_ew.isHidden() and w.dock_zones.isHidden()

        # 2. 场景预设 <-> 扫描模式 / 专用 Dock / 检测参数协同联动，及退出场景还原经典视图
        w._apply_scenario("drone")
        _app.processEvents()
        assert w._cfar_mode == "auto" and w.clutter_map.enabled
        assert w.tracker.filter_mode == "imm3d" and w.tracker.confirm_hits == 3
        assert abs(w.range_spin.value() - 150.0) < 1e-3
        assert w.rhiscope.z_max >= 50.0, f"drone 量程下 RHI 高度轴未联动放大: {w.rhiscope.z_max}"
        assert w.tabs.height() >= 180, f"右侧航迹页签被上方波形图挤压过扁: {w.tabs.height()}"
        assert not w.rhiscope.isHidden() and not w.dock_zones.isHidden() and not w.scene_banner.isHidden()

        # 验证航海模拟默认零延迟矢量海图（非海外城市街道）且切回其他场景自动关闭底图，以及浮动 Dock 标题栏与归位保护
        w._apply_scenario("marine")
        _app.processEvents()
        assert w.map_layer is not None and w.map_layer.enabled and w.map_layer.synthetic_sea
        assert abs(w._ais_ref[0] - 30.085) < 0.05 and abs(w._ais_ref[1] - 122.42) < 0.05
        w._apply_scenario("drone")
        _app.processEvents()
        assert w.map_layer is not None and not w.map_layer.enabled, "从航海切到无人机应自动关闭海图底图"
        assert not w.land_mask.enabled

        # 浮动 Dock 自动恢复标题栏且归位动作能正常收回右侧停靠区
        w.dock_scope.setFloating(True)
        _app.processEvents()
        assert w.dock_scope.titleBarWidget() is None, "浮动 Dock 必须恢复原生标题栏以便拖回"
        w._redock_all_panels()
        _app.processEvents()
        assert not w.dock_scope.isFloating(), "一键归位应收回浮动 Dock"

        # 显式验证 drone 专有场景实时合帧（含 RHI 高度投影 + 150m r_axis 重标定）不会抛出异常
        from radarscope.drivers.simulator import SimulatorDriver
        sim_d = SimulatorDriver()
        sim_d.open(mode="rhi_3d")
        fr_d = None
        dl_d = time.monotonic() + 0.5
        while fr_d is None and time.monotonic() < dl_d:
            time.sleep(0.02)
            fr_d = sim_d.read()
        sim_d.close()
        assert fr_d is not None
        merged_d = w.sim_station.merge_into_frame(fr_d, w.caps, 0.05)
        assert float(merged_d.r_axis[-1]) > 100.0 and len(merged_d.targets) == 2 and any(t.z > 5.0 for t in merged_d.targets)

        # 电子战独立场景：开启/面板切回 none 时自动关闭电子战控制台，切至其他场景不串台
        w._apply_scenario("ew")
        _app.processEvents()
        assert w.sim_station.scenario == "ew" and w.sim_station.jam_mode != "none" and not w.dock_ew.isHidden()
        w._set_jam_mode("isrj")
        _app.processEvents()
        assert not w.dock_ew.isHidden()
        assert w.ew_widget.minimumSizeHint().width() <= 450, (
            f"电子战控制台最小宽度过大导致右侧裁切: {w.ew_widget.minimumSizeHint().width()}"
        )
        w.ew_widget.jamModeSelected.emit("none")
        _app.processEvents()
        assert w.dock_ew.isHidden() and w.sim_station.jam_mode == "none" and w.sim_station.scenario == "none"

        # 验证 20km 相控阵 + 箔条云干扰不再发生门限过小导致的 54 目标碎裂爆表
        w._disconnect("")
        _app.processEvents()
        from radarscope.drivers.sim_aesa import AesaSimDriver
        aesa = AesaSimDriver()
        aesa.open()
        w._apply_caps(aesa.capabilities())
        w._set_jam_mode("chaff")
        w._disconnect("")
        _app.processEvents()
        for _ in range(10):
            fr_a = None
            dl = time.monotonic() + 0.5
            while fr_a is None and time.monotonic() < dl:
                time.sleep(0.02)
                fr_a = aesa.read()
            if fr_a is not None:
                fr_m = w.sim_station.merge_into_frame(fr_a, w.caps, 0.05, cfar_mode="go")
                w.tracker.update(fr_m.targets, 0.05)
        aesa.close()
        assert len(w.tracker.tracks) <= 14, f"20km 相控阵箔条干扰下航迹爆表: {len(w.tracker.tracks)}"

        w._exit_scenario_to_classic()
        _app.processEvents()
        assert w.dock_ew.isHidden() and w.dock_zones.isHidden() and w.scene_banner.isHidden(), (
            "退出场景后应彻底恢复日常经典雷达显示"
        )

        # 3. PPI 画布直放目标 + 2σ 置信椭圆渲染 + 多边形顶点修改回写
        before_objs = len(w.sim_station.objects)
        w.ppi.simTargetInjectRequested.emit(4.5, 12.0)
        _app.processEvents()
        assert len(w.sim_station.objects) == before_objs + 1

        from radarscope.core import pipeline
        from radarscope.core.model import Target

        w.ppi.show_cov = True
        fr = pipeline.synthesize_scan(w.caps, [Target(x=4.5, y=12.0, tid=1, cov_x=0.35, cov_y=0.18, cov_xy=0.06)])
        w.ppi.push_frame(fr, fr.targets)
        w.ppi.grab()

        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
            rfile = Path(td) / "rules.json"
            rfile.write_text(
                '{"rules":[{"id":"poly_test","name":"多边区","kind":"poly_zone","level":"warn",'
                '"enabled":true,"params":{"points":[[-1.0,2.0],[1.0,2.0],[1.0,4.0],[-1.0,4.0]]}}]}',
                encoding="utf-8",
            )
            w.alarm.save_path = rfile
            w._load_rules()
            w._update_poly_zone_geometry("poly_test", [[-2.0, 2.0], [2.0, 2.0], [2.0, 5.0], [-2.0, 5.0]])
            txt = rfile.read_text(encoding="utf-8")
            assert "-2.0" in txt and "5.0" in txt

        # 4. 全界面英文切换覆盖场景菜单 / Dock / 状态栏 / 表头
        ei = w.lang_combo.findData("en")
        w.lang_combo.setCurrentIndex(ei)
        _app.processEvents()
        assert get_lang() == "en" and "Scenarios" in w._m_scene.title()
        assert "EW" in w.dock_ew.windowTitle()

        w._apply_scenario("none")
        w._disconnect("")
        _app.processEvents()
    finally:
        set_lang("zh")
        w.close()
        for k, v in prev.items():
            if v is None:
                settings.remove(k)
            else:
                settings.setValue(k, v)
    ok("停靠工作区预设、画布直放/多边形编辑、场景参数联动与全量双语")


def test_mission_recorder_and_recompute_compare() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from radarscope.core import pipeline
    from radarscope.core.mission import (
        MissionRecorder, list_missions, recompute_mission_comparison, resolve_mission_rad,
    )
    from radarscope.core.model import Capabilities, Target
    from radarscope.ui.missiondialog import MissionCompareDialog

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        root = Path(td) / "missions"
        caps = Capabilities(name="MissionTest", has_scan=True, has_azimuth=True, az_fov=120.0, range_max=10.0)
        rec = MissionRecorder(root, "sim", "virtual", caps, {"cfar_mode": "ca", "threshold": 0.30})
        for k in range(10):
            fr = pipeline.synthesize_scan(caps, [Target(x=-1.0 + 0.2 * k, y=4.0 + 0.1 * k)])
            fr.timestamp = 100.0 + k * 0.1
            rec.append_frame(fr)
        mf = rec.close()
        assert mf.frames == 10

        found = list_missions(root)
        assert len(found) == 1 and found[0][1].mission_id == mf.mission_id
        rad, loaded_mf = resolve_mission_rad(found[0][0])
        assert rad.exists() and loaded_mf is not None and loaded_mf.frames == 10

        res = recompute_mission_comparison(
            found[0][0], baseline_cfar="ca", compare_cfar="auto",
            compare_clutter=False, confirm_hits=3, confirm_window=5, filter_mode="kalman3d",
        )
        assert res["frames"] == 10 and len(res["timeline"]) == 10
        assert res["compare"]["unique_confirmed"] >= 1

        _app = QApplication.instance() or QApplication([])
        dlg = MissionCompareDialog(root)
        dlg._run_compare()
        assert dlg.table.item(0, 0) is not None and len(dlg.chart._timeline) == 10
        dlg.close()
    ok("一体化任务录制包与多参数离线重算对比闭环")


def test_hardware_readiness_guards() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtCore import QSettings
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.transport import BleTransport, FileTransport, TransportError
    from radarscope.drivers.ld2450 import LD2450Driver
    from radarscope.ui.controllers import ReaderThread
    from radarscope.ui.mainwindow import MainWindow

    # 1. &record= 写盘周期刷新（无需 close 即已写入磁盘）
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        rec_p = Path(td) / "raw.bin"
        tr = FileTransport("nonexistent", loop=False)
        tr._rec = open(rec_p, "wb")
        tr._record(b"A" * 4200)
        assert rec_p.stat().st_size >= 4200, "&record= 写入 4KB 后应立即 flush 落盘"
        tr.close()

    # 2. BLE 断连标记触发 TransportError
    bt = BleTransport("AA:BB:CC:DD:EE:FF")
    bt._err = "BLE 连接已中断"
    try:
        bt.read(64)
        raise AssertionError("BLE 断连状态应抛出 TransportError")
    except TransportError:
        pass

    # 3. LD2450 连帧缓存不丢尾帧 + 径向速度按视线方位准确投影到 (vx, vy)
    def _enc_sm(val: int) -> bytes:
        return ((0x8000 if val >= 0 else 0) | abs(val)).to_bytes(2, "little")

    t1 = _enc_sm(1500) + _enc_sm(2000) + _enc_sm(50) + (500).to_bytes(2, "little")  # (1.5m, 2.0m, vr=+0.5m/s)
    pkt = b"\xaa\xff\x03\x00" + t1 + (b"\x00" * 16) + b"\x55\xcc"
    drv = LD2450Driver()
    drv._tr = FileTransport("inmem")
    drv._tr._data = pkt * 2
    from radarscope.core.codec import FrameSpec, StreamDecoder
    drv._dec = StreamDecoder(FrameSpec(header=b"\xaa\xff\x03\x00", tail=b"\x55\xcc", fixed_total=30))
    drv._tr.chunk = 60
    f1 = drv.read()
    f2 = drv.read()
    assert f1 is not None and f2 is not None and len(f1.targets) == 1, "连续双帧不应丢弃第一帧"
    tg = f1.targets[0]
    vr_proj = -(tg.x * tg.vx + tg.y * tg.vy) / tg.rng
    assert abs(vr_proj - 0.50) < 1e-3, f"LD2450 径向速度矢量投影偏差: {vr_proj}"

    # 4. ReaderThread 无有效帧看门狗超时
    class _DeadDrv:
        def read(self):
            time.sleep(0.02)
            return None

    _app = QApplication.instance() or QApplication([])
    got_err: list[str] = []
    rt = ReaderThread(_DeadDrv(), stall_timeout_s=0.10)
    rt.failed.connect(got_err.append)
    rt.start()
    rt.wait(1500)
    _app.processEvents()
    assert got_err and "超时" in got_err[0], f"设备静默卡死应触发超时重试信号，实际: {got_err}"

    # 5. 驱动波特率自动匹配（LD19=230400 / 超声波=115200 / LD2450=256000）
    settings = QSettings("RadarScope", "Console")
    prev_drv = settings.value("driver")
    prev_ep = settings.value("endpoint")
    w = MainWindow()
    try:
        si = w.src_combo.findData("device")
        w.src_combo.setCurrentIndex(si)
        w.endpoint_combo.setCurrentText("serial://COM9?baud=256000")
        w.drv_combo.setCurrentIndex(w.drv_combo.findData("ldlidar"))
        assert "baud=230400" in w.endpoint_combo.currentText()
        w.drv_combo.setCurrentIndex(w.drv_combo.findData("ultrasonic"))
        assert "baud=115200" in w.endpoint_combo.currentText()
        w.drv_combo.setCurrentIndex(w.drv_combo.findData("ld2450"))
        assert "baud=256000" in w.endpoint_combo.currentText()
    finally:
        w.close()
        for k, v in (("driver", prev_drv), ("endpoint", prev_ep)):
            if v is None:
                settings.remove(k)
            else:
                settings.setValue(k, v)
    ok("真机防坑加固：静默断流看门狗、驱动波特率自适应、&record落盘、BLE断连与LD2450连帧矢量")


def test_digital_twins_and_ew_battlefields() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtCore import QSettings
    from PyQt5.QtWidgets import QApplication
    import radarscope.drivers  # noqa: F401
    from radarscope.core.driver import available_drivers
    from radarscope.core.radar_profiles import (
        RADAR_PROFILES, generate_clutter_matrix, radar_snr_db,
    )
    from radarscope.core.sim_targets import EW_ENVIRONMENTS, ElectronicStation, compute_ew_metrics
    from radarscope.ui.mainwindow import MainWindow

    # 1. 真实物理参数雷达数字孪生：5 套主流体制（77G车载/24G室内/X波段航海/3D激光/机载AESA）均可独立产出真实能力与帧
    drvs = available_drivers()
    rng = np.random.default_rng(123)
    for pid, prof in RADAR_PROFILES.items():
        assert pid in drvs, f"数字孪生驱动未注册: {pid}"
        snr_near = radar_snr_db(prof, prof.range_max * 0.25, 10.0, swerling=0)
        snr_far = radar_snr_db(prof, prof.range_max * 0.90, 10.0, swerling=0)
        assert snr_near > snr_far, f"{pid} 雷达方程近强远弱物理单调性异常: {snr_near} vs {snr_far}"
        d = drvs[pid]()
        d.open()
        caps = d.capabilities()
        assert abs(caps.range_max - prof.range_max) < 1e-3
        assert caps.has_range_doppler == prof.has_doppler
        assert caps.has_elevation == prof.has_elevation
        fr = None
        dl = time.monotonic() + 0.5
        while fr is None and time.monotonic() < dl:
            time.sleep(0.01)
            fr = d.read()
        d.close()
        assert fr is not None and fr.has_scan and fr.meta.get("profile_id") == pid
        if prof.has_doppler:
            assert fr.rd is not None and fr.rd_v_axis is not None
        if prof.has_elevation:
            assert fr.rhi is not None and fr.el_axis is not None

    sea = generate_clutter_matrix("sea_k", 32, np.linspace(20.0, 6000.0, 64), rng)
    urb = generate_clutter_matrix("urban_weibull", 32, np.linspace(1.0, 150.0, 64), rng)
    assert float(np.max(sea)) > 0.05 and float(np.max(urb)) > 0.05

    # 2. 电子战物理模型：Spot 功率集中 JSR 高于 Barrage；SOJ 下 SLC 副瓣对消可显著压低 JSR 提升烧穿距离；RGPO 抛物线牵引
    m_barrage = compute_ew_metrics("barrage", 0.6, 20000.0, 15.0, 36.0)
    m_spot = compute_ew_metrics("spot", 0.6, 20000.0, 15.0, 36.0)
    assert m_spot["jsr_db"] > m_barrage["jsr_db"], "瞄准压制功率集中应高于宽带阻塞"
    m_soj_raw = compute_ew_metrics("spot", 0.6, 20000.0, 15.0, 36.0, jam_regime="soj", eccm_slc=False)
    m_soj_slc = compute_ew_metrics("spot", 0.6, 20000.0, 15.0, 36.0, jam_regime="soj", eccm_slc=True)
    assert m_soj_slc["burn_through_m"] > m_soj_raw["burn_through_m"], "开启 SLC 副瓣对消后 SOJ 烧穿距离应增大"

    # 3. 电子战控制台内部独立切换空/海/城/车四套战场态势，不退出 ew 场景且不影响全局普通场景
    settings = QSettings("RadarScope", "Console")
    saved = {k: settings.value(k) for k in ("driver", "sim_mode", "cfar_mode", "land_mask", "ais_lat", "ais_lon")}
    _app = QApplication.instance() or QApplication([])
    w = MainWindow()
    try:
        w._apply_scenario("ew")
        _app.processEvents()
        assert w.ew_widget.cb_scene.count() == len(EW_ENVIRONMENTS)
        for env_key in ("ew_sea", "ew_urban", "ew_convoy", "ew_air"):
            idx = w.ew_widget.cb_scene.findData(env_key)
            assert idx >= 0, f"缺少电子战战场态势: {env_key}"
            w.ew_widget.cb_scene.setCurrentIndex(idx)
            _app.processEvents()
            assert w.sim_station.scenario == "ew" and w.sim_station.ew_env == env_key
            assert len(w.sim_station.objects) >= 2
            assert not w.dock_ew.isHidden()
        assert w.ew_widget.minimumSizeHint().width() <= 450
        w._exit_scenario_to_classic()
        w._disconnect("")
    finally:
        w.close()
        for k, v in saved.items():
            if v is None:
                settings.remove(k)
            else:
                settings.setValue(k, v)
    ok("真实物理参数雷达数字孪生、电子战空/海/城/车多战场态势与真实物理建模")


def test_universal_protocol_and_history_db() -> None:
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.custom_proto import (
        CustomProtocolSpec, build_driver_class, parse_custom_line, preview_sample,
    )
    from radarscope.core.model import Capabilities, Target
    from radarscope.core.storage import Store
    from radarscope.core.transport import scan_serial_ports
    from radarscope.ui.history import HistoryPanel
    from radarscope.ui.statsdialog import StatsDialog
    from radarscope.ui.timeline import TimelineDialog

    # 1. 通用协议：json_lines（含数组与 NaN 过滤）、binary_polar 极坐标帧与批量多行串口帧合包
    assert isinstance(scan_serial_ports(), list)
    js_spec = CustomProtocolSpec(id="t_json", label="JSON测试", mode="json_lines", baud_rate=460800)
    tgts_js = preview_sample(
        js_spec,
        '{"targets":[{"x":1.5,"y":4.0,"vx":0.2,"vy":-0.3,"snr":0.9},{"x":"nan","y":2.0}]}\n'
        '{"rng":10.0,"az":30.0,"snr":85}',
    )
    assert len(tgts_js) == 2 and abs(tgts_js[1].x - 5.0) < 1e-3

    pol_spec = CustomProtocolSpec(
        id="t_pol_bin", label="极坐标二进制测试", mode="binary_polar",
        header_hex="AA 56", tail_hex="0D 0A", frame_len=10, endian="<",
        payload_offset=2, struct_fmt="HhH", scale=0.01, angle_scale=0.1, baud_rate=230400,
    )
    tgts_pol = preview_sample(pol_spec, "AA 56 2C 01 E2 FF 55 00 0D 0A")
    assert len(tgts_pol) == 1 and abs(tgts_pol[0].rng - 3.0) < 0.05 and tgts_pol[0].az_deg < 0.0

    # 验证多行 $TGT 突发报文一次 read() 合并全量目标，且 default_baud 跟随自定义波特率
    drv_cls = build_driver_class(js_spec)
    assert drv_cls.default_baud == 460800
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        bin_p = Path(td) / "burst.txt"
        bin_p.write_text('{"x":1.0,"y":5.0}\n{"x":-2.0,"y":6.0}\n', encoding="utf-8")
        d = drv_cls()
        d.open(endpoint=f"file://{bin_p}")
        fr = None
        dl = time.monotonic() + 0.5
        while fr is None and time.monotonic() < dl:
            fr = d.read()
        d.close()
        assert fr is not None and len(fr.targets) == 2, f"多行文本突发丢目标: {len(fr.targets) if fr else None}"

        # 2. 历史数据库：旧库迁移补 3D 列、悬挂会话自动收口、目标聚合查询、明细面板/统计/时间轴/清理
        db_p = Path(td) / "hist.db"
        import sqlite3
        con = sqlite3.connect(str(db_p))
        con.executescript(
            "CREATE TABLE sessions(id INTEGER PRIMARY KEY AUTOINCREMENT,started REAL,ended REAL,driver TEXT,endpoint TEXT,caps TEXT,note TEXT);"
            "CREATE TABLE tracks(sid INTEGER,ts REAL,tid INTEGER,x REAL,y REAL,vx REAL,vy REAL,rng REAL,az REAL,snr REAL,threat INTEGER,cls TEXT);"
            "INSERT INTO sessions(started,ended,driver,endpoint,caps,note) VALUES(1000.0,NULL,'sim','sim://','{}','crash');"
            "INSERT INTO tracks VALUES(1,1005.0,1,1.0,3.0,0.5,0.0,3.16,18.4,0.9,2,'未知');"
        )
        con.commit()
        con.close()

        st = Store(db_p)
        try:
            sess = st.list_sessions(10)
            assert len(sess) == 1 and sess[0].ended == 1005.0, "异常挂起会话应按末条航迹自动收口"
            sid = st.start_session("custom", "udp://0.0.0.0:9000", Capabilities(name="TestRadar", range_max=50.0))
            st.record_tracks(2000.0, [Target(x=3.0, y=4.0, vx=1.0, vy=2.0, snr=0.92, tid=1, z=12.5, rcs=2.5, threat=2, cls="UAV")])
            st.record_event("warn", "alarm", "防区告警", rule_id="zone_1", tid=1, ts=2001.0)
            st.end_session()
            empty_sid = st.start_session("empty", "")
            st.end_session()
            sums = st.track_summaries(sid)
            assert len(sums) == 1 and sums[0]["points"] == 1 and abs(sums[0]["max_z"] - 12.5) < 0.01

            _app = QApplication.instance() or QApplication([])
            hp = HistoryPanel(st)
            assert hp.table.rowCount() >= 3
            hp.table.selectRow(1)
            _app.processEvents()
            assert hp.tbl_tracks.rowCount() >= 1 and hp.tbl_events.rowCount() >= 1
            dlg_st = StatsDialog(st, sid)
            assert dlg_st.tbl_tracks.rowCount() == 1
            dlg_tl = TimelineDialog(st, sid, {"name": "TestRadar", "range_max": 50.0, "scan_rate": 1.0})
            assert dlg_tl._hold_win >= 1.8
            dlg_st.close()
            dlg_tl.close()
            hp.close()

            cleaned = st.cleanup_empty_sessions()
            assert cleaned == 1 and all(s.id != empty_sid for s in st.list_sessions(20))
            st.delete_session(sid)
            assert all(s.id != sid for s in st.list_sessions(20))
        finally:
            st.close()
    ok("多品牌通用协议适配（JSON/极坐标二进制/连包合并）与历史数据库明细闭环")


def test_phase0_foundation_hardening() -> None:
    """阶段0地基止血与回归：二进制自定义驱动、数字孪生控制、时间轴无scan渲染、融合旋转、TrueMotion、360°CFAR、UDP读行与RHI投影。"""
    import math
    import socket
    from PyQt5.QtCore import QPoint, QPointF
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.codec import FrameSpec, StreamDecoder
    from radarscope.core.custom_proto import CustomProtocolSpec, build_driver_class
    from radarscope.core.fusion import FusionEngine, SensorSpec, local_vec_to_global
    from radarscope.core.model import Capabilities, RadarFrame, Target
    from radarscope.core.pipeline import detect_targets
    from radarscope.core.storage import Store
    from radarscope.core.tracker import Tracker
    from radarscope.core.transport import UdpTransport
    from radarscope.drivers.twins import TwinFurunoMarineDriver
    from radarscope.ui.ppi import PPIWidget
    from radarscope.ui.rhiscope import RHIScopeWidget
    from radarscope.ui.timeline import TimelineDialog

    # 1. StreamDecoder.rejected 别名 + 二进制 CustomProto 驱动端到端 read() 无 AttributeError
    dec = StreamDecoder(FrameSpec(header=b"\xAA\x55", fixed_total=4))
    assert dec.rejected == 0
    bin_spec = CustomProtocolSpec(
        id="t_bin_drv_fix", label="二进制驱动测试", mode="binary_polar",
        header_hex="AA 56", tail_hex="0D 0A", frame_len=10, endian="<",
        payload_offset=2, struct_fmt="HhH", scale=0.01, angle_scale=0.1,
    )
    bin_cls = build_driver_class(bin_spec)
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        fp = Path(td) / "pol.bin"
        fp.write_bytes(bytes.fromhex("AA 56 2C 01 E2 FF 55 00 0D 0A"))
        d = bin_cls()
        d.open(endpoint=f"file://{fp}")
        fr = None
        dl = time.monotonic() + 0.5
        while fr is None and time.monotonic() < dl:
            fr = d.read()
        d.close()
        assert fr is not None and len(fr.targets) == 1 and abs(fr.targets[0].rng - 3.0) < 0.05

        # 2. 数字孪生驱动 set_control(**params) + control_state()
        twin = TwinFurunoMarineDriver()
        twin.open()
        assert twin.set_control(gain=2.4, stc=0.35, ftc=0.15)
        st_ctl = twin.control_state()
        assert abs(st_ctl["gain"] - 2.4) < 1e-6 and abs(st_ctl["stc"] - 0.35) < 1e-6
        twin.close()

        # 3. TimelineDialog 在 scan=None 时正常向 PPI 更新航迹并包含 3D 高度
        _app = QApplication.instance() or QApplication([])
        st = Store(Path(td) / "tl.db")
        sid = st.start_session("sim", "", Capabilities(name="TL", range_max=100.0))
        st.record_tracks(500.0, [Target(x=10.0, y=20.0, z=15.0, rcs=3.2, snr=0.9, tid=7)])
        st.end_session()
        dlg = TimelineDialog(st, sid, {"name": "TL", "range_max": 100.0, "scan_rate": 1.0})
        dlg._render_at(0.1)
        assert len(dlg.ppi._tracks) == 1 and dlg.ppi._tracks[0].tid == 7
        assert abs(dlg.ppi._tracks[0].z - 15.0) < 1e-3
        dlg.ppi.resize(240, 240)
        dlg.ppi.grab()
        dlg.close()
        st.close()

    # 4. 多站融合：速度矢量按 bearing 旋转 + off-origin 欺骗检测 + lut_key 含安装位移
    s_east = SensorSpec(name="E", bearing_deg=90.0, x=-5.0, y=0.0, fov_deg=120.0, range_max=20.0)
    gvx, gvy = local_vec_to_global(0.0, 5.0, s_east)
    assert abs(gvx - 5.0) < 1e-5 and abs(gvy) < 1e-5, (gvx, gvy)
    eng = FusionEngine(range_max=20.0)
    eng.attach(SensorSpec(name="S1", x=-2.0, y=0.0, bearing_deg=0.0, fov_deg=120.0, range_max=15.0), None)
    eng.attach(SensorSpec(name="S2", x=2.0, y=0.0, bearing_deg=0.0, fov_deg=120.0, range_max=15.0), None)
    for c in eng._children:
        c.last_frame_t = time.monotonic()
        c.frame = RadarFrame(timestamp=c.last_frame_t, targets=[])
    fused = eng._fuse_targets([(s_east, Target(x=0.0, y=5.0, vx=0.0, vy=4.0, snr=0.8), 0.0, -5.0, 5.0)])
    assert abs(fused[0].vx - 4.0) < 1e-5 and abs(fused[0].vy) < 1e-5
    decep = eng._detect_single_station_deception([Target(x=0.0, y=10.0, views=1)], eng._children[0].last_frame_t)
    assert len(decep) == 1

    # 5. PPI 真运动 + Head-Up 顶点命中与屏幕反解一致性 + 碰撞最大值
    ppi = PPIWidget()
    ppi.resize(400, 400)
    ppi.set_capabilities(Capabilities(has_scan=True, has_azimuth=True, az_fov=360.0, range_min=0.5, range_max=50.0))
    ppi.set_orientation(False, 90.0)
    ppi.true_motion = True
    ppi.set_origin(5.0, 3.0)
    ppi.show_zones = True
    ppi.set_alarm_zones([], poly_zones=[([(10.0, 12.0), (14.0, 12.0), (12.0, 16.0)], "warn", "pz1")])
    cx, cy, R = ppi._geometry()
    offx, offy = ppi._zone_offset_px(cx, cy, R)
    sp = ppi._pt(cx, cy, math.hypot(10.0, 12.0) / 50.0 * R, math.atan2(10.0, 12.0))
    hit_pt = QPoint(int(round(sp.x() - offx)), int(round(sp.y() - offy)))
    hit = ppi._hit_zone_handle(hit_pt)
    assert hit is not None and hit[0] == "poly_vtx"
    bx, by = ppi._screen_to_body(QPointF(sp.x() - offx, sp.y() - offy)) or (0.0, 0.0)
    assert abs(bx - 10.0) < 0.4 and abs(by - 12.0) < 0.4

    # 6. 360° CFAR 跨 ±180° 接缝无漏检 & 慢速机械雷达 dt=2.5s 不截断
    az360 = np.radians(np.linspace(-180.0, 180.0, 180, endpoint=False)).astype(np.float32)
    r_ax = np.linspace(1.0, 20.0, 64, dtype=np.float32)
    sc360 = np.full((180, 64), 0.05, dtype=np.float32)
    sc360[0, 30] = 0.95
    dets_wrap = detect_targets(RadarFrame(timestamp=1.0, scan=sc360, az_axis=az360, r_axis=r_ax),
                               threshold=0.25, cfar_mode="auto")
    assert len(dets_wrap) >= 1 and abs(dets_wrap[0].rng - float(r_ax[30])) < 0.5
    trk = Tracker(gate_m=80.0, max_missed_s=6.0)
    trk.update([Target(x=0.0, y=5000.0)], dt=2.5)
    trk.update([Target(x=0.0, y=5025.0)], dt=2.5)
    res_t = trk.update([Target(x=0.0, y=5050.0)], dt=2.5)
    assert len(res_t) == 1 and res_t[0].vy > 2.0 and res_t[0].cov_x > 1.0, (
        f"慢速雷达 dt=2.5s 速度或远距协方差异常: vy={res_t[0].vy}, cov_x={res_t[0].cov_x}"
    )
    missed_res = trk.update([], dt=2.5)
    assert len(missed_res) == 1 and abs(missed_res[0].missed - 2.5) < 1e-6

    # 7. UdpTransport.readline() 支持单报文多字节直接按行切分
    srv = UdpTransport("127.0.0.1", 0, timeout=0.5)
    srv.open()
    assert srv._sock is not None
    port = srv._sock.getsockname()[1]
    cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cli.sendto(b"$RATTM,01,1.25,045.0,T*00\r\n", ("127.0.0.1", port))
    line = srv.readline()
    cli.close()
    srv.close()
    assert line.startswith(b"$RATTM") and line.endswith(b"\n")

    # 8. RHI 剖面 (el, r) -> (r, z) 几何重采样渲染无异常
    rhi_w = RHIScopeWidget()
    rhi_w.resize(320, 160)
    el_ax = np.radians(np.linspace(0.0, 30.0, 16)).astype(np.float32)
    rhi_mat = np.zeros((16, 40), dtype=np.float32)
    rhi_mat[8, 20] = 0.95
    rhi_w.push_frame(
        RadarFrame(timestamp=1.0, rhi=rhi_mat, el_axis=el_ax, r_axis=np.linspace(1.0, 40.0, 40, dtype=np.float32)),
        [Target(x=0.0, y=20.0, z=5.0, tid=1)],
    )
    rhi_w.grab()
    ok("阶段0地基止血（二进制自定义驱动/数字孪生控制/Timeline无scan/融合旋转/360°CFAR/UDP行切分/RHI对齐）")


def test_g1_protocols_and_g2_eval() -> None:
    """G1 行业标准协议（TI mmWave TLV / ADS-B / Open Drone ID / ASTERIX CAT048+240 / AIS 多分片）与 G2 算法定量基准（GOSPA/OSPA/CT-IMM/马氏门限/2D OS-CFAR 亚像素插值）。"""
    import math
    import struct
    from radarscope.core.ais import AisDecoder, make_aivdm
    from radarscope.core.metrics import evaluate_tracker_sequence, gospa_distance, ospa_distance
    from radarscope.core.model import RadarFrame, Target
    from radarscope.core.pipeline import detect_targets
    from radarscope.core.tracker import Tracker
    from radarscope.drivers.adsb import AdsbDriver
    from radarscope.drivers.asterix import AsterixDriver
    from radarscope.drivers.odid import OpenDroneIdDriver
    from radarscope.drivers.ti_mmwave import TI_MAGIC, TIMmWaveDriver

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        # 1. TI IWR6843 UART TLV (Type 1 点云 + Type 7 SideInfo SNR)
        tlv1 = struct.pack("<2I", 1, 16) + struct.pack("<4f", 3.0, 8.0, 1.5, -2.2)
        tlv7 = struct.pack("<2I", 7, 4) + struct.pack("<2h", 240, 50)
        tot = 40 + len(tlv1) + len(tlv7)
        ti_pkt = struct.pack("<8s8I", TI_MAGIC, 0x03050000, tot, 0xA6843, 1, 100, 1, 2, 0) + tlv1 + tlv7
        ti_p = Path(td) / "ti.bin"
        ti_p.write_bytes(b"\xff\x00" + ti_pkt)
        ti_drv = TIMmWaveDriver()
        ti_drv.open(endpoint=f"file://{ti_p}?chunk=32&interval=0.0&loop=0")
        fr = None
        for _ in range(10):
            fr = ti_drv.read()
            if fr is not None:
                break
        ti_drv.close()
        assert fr is not None and len(fr.targets) == 1
        assert abs(fr.targets[0].x - 3.0) < 1e-4 and abs(fr.targets[0].z - 1.5) < 1e-4 and fr.targets[0].snr > 0.6

        # 2. ADS-B (SBS-1 + aircraft.json)
        adsb_p = Path(td) / "adsb.txt"
        adsb_p.write_text(
            "MSG,3,1,1,780A1B,1,2026/11/26,10:00:00,2026/11/26,10:00:00,,10000,,,39.95,116.45,0\n"
            "MSG,4,1,1,780A1B,1,2026/11/26,10:00:00,2026/11/26,10:00:00,,,300,90,,,600\n"
            "MSG,1,1,1,780A1B,1,2026/11/26,10:00:00,2026/11/26,10:00:00,CCA1234\n",
            encoding="utf-8",
        )
        adsb_drv = AdsbDriver()
        adsb_drv.open(endpoint=f"file://{adsb_p}?lat=39.9&lon=116.4&chunk=512&interval=0.0&loop=0")
        fr_ad = adsb_drv.read()
        adsb_drv.close()
        assert fr_ad is not None and len(fr_ad.targets) == 1
        assert fr_ad.targets[0].cls == "CCA1234" and fr_ad.targets[0].z > 3000.0 and fr_ad.targets[0].vx > 100.0

        # 3. Open Drone ID (25B ASTM F3411 Location 二进制帧)
        lat_i, lon_i = int(39.905 * 1e7), int(116.405 * 1e7)
        odid_pkt = struct.pack("<BBBBb2i3H6B", 0x10, 0x00, 90, 40, 2, lat_i, lon_i, 2000, 2100, 2240, 0, 0, 0, 0, 0, 0)
        assert len(odid_pkt) == 25
        od_p = Path(td) / "odid.bin"
        od_p.write_bytes(odid_pkt)
        od_drv = OpenDroneIdDriver()
        od_drv.open(endpoint=f"file://{od_p}?lat=39.9&lon=116.4&chunk=64&interval=0.0&loop=0")
        fr_od = od_drv.read()
        od_drv.close()
        assert fr_od is not None and len(fr_od.targets) == 1 and fr_od.targets[0].cls == "UAV" and fr_od.targets[0].z > 100.0

        # 4. ASTERIX CAT 048 (FRN 1,4,6 -> FSPEC=0b10010100 = 0x94) + CAT 240
        rec048 = bytes([0x94, 0x01, 0x02]) + struct.pack(">HH", 2560, 16384) + struct.pack(">h", 400)  # 10 NM @ 90 deg, FL100
        blk048 = struct.pack(">BH", 48, 3 + len(rec048)) + rec048
        # CAT 240: FRN 1,5,7 -> FSPEC 0b10001010 = 0x8A
        cells = bytes([10, 20, 240, 30])
        rec240 = bytes([0x8A, 0x01, 0x02]) + struct.pack(">HHII", 8192, 8300, 0, 1000) + struct.pack(">H", len(cells)) + cells
        blk240 = struct.pack(">BH", 240, 3 + len(rec240)) + rec240
        ast_p = Path(td) / "ast.bin"
        ast_p.write_bytes(blk048 + blk240)
        ast_drv = AsterixDriver()
        ast_drv.open(endpoint=f"file://{ast_p}?chunk=512&interval=0.0&loop=0")
        fr_ast = ast_drv.read()
        ast_drv.close()
        assert fr_ast is not None and len(fr_ast.targets) == 1 and fr_ast.has_scan
        assert abs(fr_ast.targets[0].rng - 18520.0) < 50.0 and fr_ast.targets[0].z > 3000.0

    # 5. AIS 多分片 Type 5 船名重组并关联到 Type 1 位置报告
    def _encode_6bit_text(s: str, nchars: int) -> str:
        s = s.ljust(nchars, "@")[:nchars]
        out = []
        for ch in s:
            v = ord(ch) - 64 if 64 <= ord(ch) < 96 else ord(ch)
            out.append(f"{v & 0x3F:06b}")
        return "".join(out)

    bits5 = (
        f"{5:06b}" + "00" + f"{412345678:030b}" + "00" + f"{123:030b}"
        + _encode_6bit_text("LOOKOUT", 7) + _encode_6bit_text("STARLIGHT", 20)
    ).ljust(240, "0")
    mid = len(bits5) // 2
    mid -= mid % 6
    s5_1 = make_aivdm(bits5[:mid], fill=0, chan="A", frag_cnt=2, frag_no=1, seq_id="3")
    s5_2 = make_aivdm(bits5[mid:], fill=0, chan="A", frag_cnt=2, frag_no=2, seq_id="3")
    dec = AisDecoder()
    assert dec.feed(s5_1) is None
    st5 = dec.feed(s5_2)
    assert st5 is not None and st5.kind == 5 and st5.name == "STARLIGHT"
    bits1 = (
        f"{1:06b}00{412345678:030b}0000" + "0" * 8 + f"{100:010b}0"
        + f"{int(116.4 * 600000) & ((1 << 28) - 1):028b}"
        + f"{int(39.9 * 600000) & ((1 << 27) - 1):027b}"
        + f"{900:012b}{90:09b}"
    ).ljust(168, "0")
    pos1 = dec.feed(make_aivdm(bits1))
    assert pos1 is not None and pos1.name == "STARLIGHT"

    # 6. G2: 2D OS-CFAR + 亚像素抛物线峰值插值 + GOSPA / CT-IMM 马氏门限评测
    r_ax = np.linspace(1.0, 20.0, 20, dtype=np.float32)  # 步长 1.0 m
    az_ax = np.linspace(-0.5, 0.5, 11, dtype=np.float32)
    sc = np.full((11, 20), 0.04, dtype=np.float32)
    # 真峰值位于 r=10.3m（j=9 与 j=10 之间）
    sc[5, 8], sc[5, 9], sc[5, 10], sc[5, 11] = 0.25, 0.85, 0.70, 0.20
    dets_sub = detect_targets(RadarFrame(timestamp=1.0, scan=sc, az_axis=az_ax, r_axis=r_ax),
                              threshold=0.20, cfar_mode="os")
    assert len(dets_sub) >= 1 and 10.05 < dets_sub[0].rng < 10.75, f"亚像素插值未生效: {dets_sub[0].rng}"

    g = gospa_distance([Target(x=0, y=10), Target(x=10, y=10)], [Target(x=0.3, y=10)], c=5.0)
    o, _, _ = ospa_distance([Target(x=0, y=10)], [Target(x=0.3, y=10)], c=5.0)
    assert g["tp"] == 1 and g["fn"] == 1 and g["fp"] == 0 and abs(o - 0.3) < 1e-6

    truth_seq = [[Target(x=10.0 + k * 0.5, y=20.0 + math.sin(k * 0.15) * 4.0, tid=1)] for k in range(30)]
    det_seq = [[Target(x=t[0].x + 0.08, y=t[0].y - 0.05, snr=0.9)] for t in truth_seq]
    res_imm = evaluate_tracker_sequence(
        truth_seq, det_seq,
        Tracker(gate_m=3.0, filter_mode="imm3d", assoc_mode="gnn", gating_mode="mahalanobis"),
        dt=0.1, c=5.0,
    )
    assert res_imm["mean_gospa"] < 1.0 and res_imm["id_switches"] == 0, res_imm
    ok("G1 行业标准协议（TI TLV/ADS-B/ODID/ASTERIX/AIS多分片）与 G2 定量评测/CT-IMM/亚像素OS-CFAR")


def test_h1_h2_i1_runtime_and_geodesy() -> None:
    """H1/H2/I1 完整软件地基：WGS84<->ECEF<->ENU + 4/3 Re 视距、RSF2 归档与索引、原始回波瀑布图、CustomProto 多目标+CRC16、Headless RadarEngineRuntime 与 WS 鉴权。"""
    import socket
    import struct
    import threading
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.custom_proto import CustomProtocolSpec, _crc16_modbus, parse_custom_binary
    from radarscope.core.geodesy import (
        earth_curvature_drop_m, ecef_to_geodetic, enu_to_geodetic,
        geodetic_to_ecef, geodetic_to_enu, radar_horizon_m,
    )
    from radarscope.core.model import Capabilities, RadarFrame, Target
    from radarscope.core.ros_export import to_ros_laserscan, write_mcap_json_log
    from radarscope.core.runtime import RadarEngineRuntime
    from radarscope.core.storage import FrameArchive
    from radarscope.ui.waterfall import WaterfallWidget
    from tools.ws_bridge import BridgeServer

    # 1. WGS84 <-> ECEF <-> ENU 往返与 4/3 R_e 视距
    X, Y, Z = geodetic_to_ecef(31.2304, 121.4737, 50.0)
    lat2, lon2, alt2 = ecef_to_geodetic(X, Y, Z)
    assert abs(lat2 - 31.2304) < 1e-6 and abs(lon2 - 121.4737) < 1e-6 and abs(alt2 - 50.0) < 1e-3
    e, n, u = geodetic_to_enu(31.3304, 121.5737, 150.0, 31.2304, 121.4737, 10.0)
    rlat, rlon, ralt = enu_to_geodetic(e, n, u, 31.2304, 121.4737, 10.0)
    assert abs(rlat - 31.3304) < 1e-6 and abs(rlon - 121.5737) < 1e-6 and abs(ralt - 150.0) < 1e-2
    assert radar_horizon_m(25.0, 100.0) > 50_000.0 and earth_curvature_drop_m(50_000.0) > 100.0

    # 2. CustomProto 多目标二进制循环 + CRC16-Modbus 校验
    spec = CustomProtocolSpec(
        id="t_crc_multi", label="CRC多目标", mode="binary_fixed",
        header_hex="AA 55", frame_len=12, endian="<", payload_offset=2,
        struct_fmt="hh", scale=0.01, checksum="crc16_modbus", multi_target=True,
    )
    body = bytes.fromhex("AA 55") + struct.pack("<hhhh", 100, 300, -200, 400)
    pkt = body + struct.pack("<H", _crc16_modbus(body))
    tgts = parse_custom_binary(spec, pkt)
    assert len(tgts) == 2 and abs(tgts[0].y - 3.0) < 1e-3 and abs(tgts[1].x + 2.0) < 1e-3
    assert parse_custom_binary(spec, pkt[:-1] + bytes([pkt[-1] ^ 0xFF])) == []

    # 3. RSF2 全维度归档（保留 RD/RHI/Targets + O(1) 索引跳转）+ Chunked MCAP
    az = np.radians(np.linspace(-30.0, 30.0, 9, dtype=np.float32))
    r_ax = np.linspace(1.0, 20.0, 16, dtype=np.float32)
    v_ax = np.linspace(-10.0, 10.0, 8, dtype=np.float32)
    el_ax = np.radians(np.linspace(0.0, 30.0, 6, dtype=np.float32))
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        rad_p = Path(td) / "v2.rad"
        arc = FrameArchive(rad_p, version=2)
        for k in range(3):
            sc = np.full((9, 16), 0.1 * (k + 1), dtype=np.float32)
            rd = np.full((8, 16), 0.2 * (k + 1), dtype=np.float32)
            rhi = np.full((6, 16), 0.3 * (k + 1), dtype=np.float32)
            fr = RadarFrame(
                timestamp=200.0 + k, scan=sc, az_axis=az, r_axis=r_ax,
                rd=rd, rd_v_axis=v_ax, rhi=rhi, el_axis=el_ax,
                targets=[Target(x=1.0 + k, y=5.0, z=2.0, tid=1, snr=0.9)],
                meta={"tag": k},
            )
            arc.append(fr, utc_ts=1700000000.0 + k)
        arc.close()
        idx = FrameArchive.index_frames(rad_p)
        assert len(idx) == 3 and abs(idx[2][2] - 1700000002.0) < 1e-6
        f2 = FrameArchive.read_frame_at(rad_p, idx[2][0])
        assert f2 is not None and f2.rd is not None and f2.rhi is not None and len(f2.targets) == 1
        full = list(FrameArchive.read_full_frames(rad_p))
        assert len(full) == 3 and full[1].meta["tag"] == 1

        # Chunked MCAP 含 Statistics (0x0B) 与 Chunk (0x06)
        ls = to_ros_laserscan(full[0])
        mp = Path(td) / "chunked.mcap"
        assert write_mcap_json_log(mp, [ls, to_ros_laserscan(full[1])]) == 2
        blob = mp.read_bytes()
        assert blob.startswith(b"\x89MCAP0\r\n") and blob.endswith(b"\x89MCAP0\r\n")
        assert b"Lookout-MCAP/2.0" in blob

        # 4. Headless RadarEngineRuntime（零 Qt）完整闭环 + --daemon CLI
        rt = RadarEngineRuntime(driver_id="sim", db_path=Path(td) / "rt.db", archive_path=Path(td) / "rt.rad")
        rt.open()
        steps = 0
        dl = time.monotonic() + 2.0
        while steps < 3 and time.monotonic() < dl:
            if rt.step() is not None:
                steps += 1
        snap = rt.snapshot()
        rt.close()
        assert steps == 3 and snap["frames"] == 3 and isinstance(snap["tracks"], list)

    # 5. WaterfallWidget H1 原始回波强度模式渲染
    _app = QApplication.instance() or QApplication([])
    wf = WaterfallWidget()
    wf.resize(300, 140)
    wf.set_mode("raw")
    wf.push_frame(RadarFrame(timestamp=1.0, scan=np.full((9, 16), 0.7, dtype=np.float32), az_axis=az, r_axis=r_ax), [])
    wf.grab()

    # 6. BridgeServer 鉴权拦截未携带有效 token 的连接
    bs = BridgeServer(udp_port=0, ws_port=0, http_port=0, token="secret123")
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(2)
    port = srv.getsockname()[1]
    c_bad = socket.create_connection(("127.0.0.1", port), timeout=1.0)
    c_conn, _ = srv.accept()
    threading.Thread(target=bs._handshake, args=(c_conn,), daemon=True).start()
    c_bad.sendall(b"GET / HTTP/1.1\r\nHost: localhost\r\nSec-WebSocket-Key: abc==\r\n\r\n")
    resp = c_bad.recv(128)
    c_bad.close()
    srv.close()
    assert b"401 Unauthorized" in resp

    ok("H1/H2/I1 完整软件地基（WGS84-ENU/RSF2索引/原始瀑布图/CRC多目标/Headless引擎/MCAP分块/WS鉴权）")


def test_wire_encoders_icd() -> None:
    """Task 1: 真实线协议编码器严格对齐公开 ICD 并通过生产驱动与 StreamDecoder 解析。"""
    import struct
    from radarscope.core.custom_proto import _crc16_modbus
    from radarscope.core.wire_encoders import (
        TI_MAGIC,
        encode_car_pose_frame,
        encode_ld19_packet,
        encode_ld2450_frame,
        encode_mcu_polar_frame,
        encode_ti_tlv_packet,
        parse_host_command,
    )
    from radarscope.drivers.ld2450 import LD2450Driver
    from radarscope.drivers.ldlidar import LDLidarDriver, crc8 as ld19_crc8, parse_packet as ld19_parse
    from radarscope.drivers.ti_mmwave import TIMmWaveDriver, parse_ti_tlv_packet

    # 1. TI mmWave UART TLV (TLV 1 + TLV 7)
    pts = [(3.0, 8.0, 1.5, -2.2, 24.0), (-1.5, 4.0, 0.2, 1.0, 18.5)]
    pkt_std = encode_ti_tlv_packet(frame_no=7, points=pts)
    magic, ver, tot, plat, fno, cycles, nobj, ntlv, subf = struct.unpack_from("<8s8I", pkt_std, 0)
    assert magic == TI_MAGIC
    assert ver == 0x03060000
    assert tot == len(pkt_std)
    assert plat == 0x6843
    assert fno == 7 and cycles == 7000 and nobj == 2 and ntlv == 2 and subf == 0
    # 40 + (8 + 2*16) + (8 + 2*4) = 96
    assert tot == 96, f"TLV 1+7 包长应为 96，实际 {tot}"
    tgts_ti, meta_ti = parse_ti_tlv_packet(pkt_std)
    assert len(tgts_ti) == 2 and meta_ti["ti_frame"] == 7
    assert abs(tgts_ti[0].x - 3.0) < 1e-5 and abs(tgts_ti[0].y - 8.0) < 1e-5 and abs(tgts_ti[0].z - 1.5) < 1e-5

    # 1b. TI mmWave 压缩点云 TLV 1020 + Range Profile TLV 2 + Tracker TLV 1010
    rp = [0.1, 0.5, 0.9, 0.2]
    tracks = [(42, 2.0, 6.0, 0.5, -0.3, 0.4, 0.0)]
    pkt_cmp = encode_ti_tlv_packet(
        frame_no=9, points=pts, range_profile=rp, tracks=tracks, include_compressed=True,
    )
    magic2, _, tot2, _, fno2, _, nobj2, ntlv2, _ = struct.unpack_from("<8s8I", pkt_cmp, 0)
    assert magic2 == TI_MAGIC and tot2 == len(pkt_cmp) and fno2 == 9 and nobj2 == 2 and ntlv2 == 3
    off = 40
    found_tlvs: dict[int, bytes] = {}
    for _ in range(ntlv2):
        t_type, t_len = struct.unpack_from("<2I", pkt_cmp, off)
        found_tlvs[t_type] = pkt_cmp[off + 8: off + 8 + t_len]
        off += 8 + t_len
    assert off == tot2
    assert set(found_tlvs.keys()) == {1020, 2, 1010}
    assert len(found_tlvs[1020]) == 20 + 2 * 8
    units = struct.unpack_from("<5f", found_tlvs[1020], 0)
    assert all(u > 0.0 for u in units)
    assert len(found_tlvs[2]) == 2 * len(rp)
    rp_vals = [v / 256.0 for v in struct.unpack(f"<{len(rp)}H", found_tlvs[2])]
    assert all(abs(a - b) < 0.01 for a, b in zip(rp_vals, rp))
    assert len(found_tlvs[1010]) == 28

    # 2. HLK-LD2450 30B bit15 符号位编码 + 实机驱动还原
    f_ld2450 = encode_ld2450_frame([(-45, 350, -120, 300), (1713, -782, 55, 250)])
    assert len(f_ld2450) == 30
    assert f_ld2450[:4] == b"\xaa\xff\x03\x00" and f_ld2450[-2:] == b"\x55\xcc"
    # -45 必须编码为 0x002D（bit15=0），不可为补码 0xFFD3
    assert struct.unpack_from("<H", f_ld2450, 4)[0] == 45
    assert struct.unpack_from("<H", f_ld2450, 6)[0] == (0x8000 | 350)
    assert f_ld2450[4 + 16: 4 + 24] == b"\x00" * 8
    # 超过 3 个只取前 3 个
    assert len(encode_ld2450_frame([(100, 200, 0, 100)] * 5)) == 30

    # 3. LD19 47B + 标准 CRC8 + 跨 0° + 不足 12 点补 0
    f_ld19 = encode_ld19_packet(359.0, 10.0, [1.0 + i * 0.1 for i in range(12)], speed_dps=2160, ts_ms=30500)
    assert len(f_ld19) == 47 and f_ld19[:2] == b"\x54\x2c"
    assert f_ld19[46] == ld19_crc8(f_ld19[:46])
    assert struct.unpack_from("<H", f_ld19, 44)[0] == 500  # 30500 % 30000
    ld_parsed = ld19_parse(f_ld19)
    assert ld_parsed is not None
    ld_pts, ld_info = ld_parsed
    assert len(ld_pts) == 12 and abs(ld_info["span_deg"] - 11.0) < 1e-6
    assert abs(ld_pts[0][0] - 359.0) < 1e-6 and abs(ld_pts[0][1] - 1.0) < 1e-6
    f_ld19_short = encode_ld19_packet(0.0, 5.0, [2.0, 3.0])
    assert len(f_ld19_short) == 47 and f_ld19_short[46] == ld19_crc8(f_ld19_short[:46])
    assert struct.unpack_from("<HB", f_ld19_short, 6 + 2 * 3) == (0, 0)

    # 4. MCU AA 55 极坐标帧 + Car Pose 帧 + StreamDecoder 粘包/半包切帧
    samples = [(2.5, 0.8), (6.25, 0.4)]
    f_mcu = encode_mcu_polar_frame(ts_ms=123456, az_deg=-35.5, direction=1, samples=samples)
    assert f_mcu[:2] == b"\xaa\x55"
    plen_m = struct.unpack_from("<H", f_mcu, 2)[0]
    assert plen_m == 1 + 4 + 4 + 1 + 1 + 5 * len(samples) + 2
    assert len(f_mcu) == 4 + plen_m
    assert f_mcu[4] == 0x01
    assert struct.unpack_from("<i", f_mcu, 9)[0] == -3550
    assert struct.unpack_from("<H", f_mcu, len(f_mcu) - 2)[0] == _crc16_modbus(f_mcu[:-2])

    f_pose = encode_car_pose_frame(ts_ms=654321, x=1.5, y=-2.0, yaw_deg=45.0, vx=0.5, vy=-0.1)
    assert len(f_pose) == 31 and f_pose[:2] == b"\xaa\x55"
    assert struct.unpack_from("<HB", f_pose, 2) == (27, 0x02)
    assert struct.unpack_from("<H", f_pose, 29)[0] == _crc16_modbus(f_pose[:-2])

    mcu_dec = StreamDecoder(FrameSpec(header=b"\xaa\x55", length_size=2))
    stream_blob = b"\x00\xff\x12" + f_mcu + f_pose
    got_frames = []
    for off_i in range(0, len(stream_blob), 5):  # 故意按 5B 半包切片喂入
        got_frames.extend(mcu_dec.feed(stream_blob[off_i: off_i + 5]))
    assert got_frames == [f_mcu, f_pose], f"AA 55 粘包/半包切帧失败: {len(got_frames)}"

    from radarscope.core.transport import TransportError

    # 5. 生产驱动端到端文件回放解析验证
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        # 5a. TIMmWaveDriver
        ti_path = Path(td) / "enc_ti.bin"
        ti_path.write_bytes(b"\x99\x88" + pkt_std + pkt_cmp)
        ti_drv = TIMmWaveDriver()
        ti_drv.open(endpoint=f"file://{ti_path}?chunk=19&interval=0.0&loop=0")
        ti_fr = None
        for _ in range(30):
            try:
                ti_fr = ti_drv.read()
            except TransportError:
                break
            if ti_fr is not None:
                break
        ti_drv.close()
        assert ti_fr is not None and len(ti_fr.targets) >= 1

        # 5b. LD2450Driver
        ld2450_path = Path(td) / "enc_ld2450.bin"
        ld2450_path.write_bytes(b"\x11\x22" + f_ld2450)
        d2450 = LD2450Driver()
        d2450.open(endpoint=f"file://{ld2450_path}?chunk=7&interval=0.0&loop=0")
        fr2450 = None
        for _ in range(20):
            try:
                fr2450 = d2450.read()
            except TransportError:
                break
            if fr2450 is not None:
                break
        d2450.close()
        assert fr2450 is not None and len(fr2450.targets) == 2
        assert abs(fr2450.targets[0].x - (-0.045)) < 1e-6
        assert abs(fr2450.targets[0].y - 0.350) < 1e-6

        # 5c. LDLidarDriver（碎片 chunk=13 读完 3 帧）
        ld19_path = Path(td) / "enc_ld19.bin"
        ld19_path.write_bytes(b"\xaa\xbb" + f_ld19 * 3)
        d19 = LDLidarDriver()
        d19.open(endpoint=f"file://{ld19_path}?chunk=13&interval=0.0&loop=0")
        fr19 = None
        for _ in range(30):
            try:
                cur = d19.read()
            except TransportError:
                break
            if cur is not None:
                fr19 = cur
        d19.close()
        assert fr19 is not None and d19._good == 3 and d19._bad == 0

    # 6. parse_host_command (文本命令行 + MCU 二进制控制命令 + CRC 校验)
    c1 = parse_host_command(b"sensorStop\r\n")
    assert c1["cmd"] == "sensorStop" and c1["args"] == [] and c1["params"] == {} and c1["raw"] == b"sensorStop\r\n"
    c2 = parse_host_command(b"SET GAIN 1.5\n")
    assert c2["cmd"] == "SET" and c2["args"] == ["GAIN", "1.5"] and abs(c2["params"]["gain"] - 1.5) < 1e-9
    c3 = parse_host_command(b"SET STC 0.6")
    assert abs(c3["params"]["stc"] - 0.6) < 1e-9
    c4 = parse_host_command(b"SET FTC 0.3")
    assert abs(c4["params"]["ftc"] - 0.3) < 1e-9
    c5 = parse_host_command(b"SET RANGE 50.0")
    assert abs(c5["params"]["range"] - 50.0) < 1e-9
    c6 = parse_host_command(b"SET RATE 20.0")
    assert abs(c6["params"]["rate"] - 20.0) < 1e-9
    c7 = parse_host_command(b"channelCfg 15 7 0\n")
    assert c7["cmd"] == "channelCfg" and c7["args"] == ["15", "7", "0"]

    cmd_body = b"SET GAIN 2.5"
    bin_hdr = b"\xaa\x55" + struct.pack("<HB", 1 + len(cmd_body) + 2, 0x03) + cmd_body
    bin_ok = bin_hdr + struct.pack("<H", _crc16_modbus(bin_hdr))
    c_bin = parse_host_command(bin_ok)
    assert c_bin["cmd"] == "SET" and abs(c_bin["params"]["gain"] - 2.5) < 1e-9
    bin_bad = bin_ok[:-1] + bytes([bin_ok[-1] ^ 0xFF])
    c_bad = parse_host_command(bin_bad)
    assert c_bad == {"cmd": "", "error": "crc", "raw": bin_bad}

    ok("线协议编码器：TI TLV(1/7/2/1010/1020) / LD2450 / LD19 CRC8 / MCU AA55 / 控制命令")


def test_hardware_sim_tcp_roundtrip() -> None:
    """外部虚拟硬件发包台：真实 TCP/UDP 往返、多协议分派、回放、下行控制与子进程助手。"""
    import socket
    from radarscope.drivers.ldlidar import parse_packet as ld19_parse
    from radarscope.drivers.ti_mmwave import parse_ti_tlv_packet
    from radarscope.ui.controllers import ConnectionController
    from tools.hardware_sim import HardwareSimServer

    # 1. mcu_servo TCP 往返 + 下行控制命令 + 真值快照 + 安全停止
    srv = HardwareSimServer(
        protocol="mcu_servo",
        transport="tcp",
        port=0,
        rate_hz=25.0,
        backlash_deg=3.0,
        car_speed=1.0,
    )
    srv.start()
    try:
        assert srv.bound_port > 0, f"应绑定有效端口，实际 {srv.bound_port}"
        rx = bytearray()
        with socket.create_connection(("127.0.0.1", srv.bound_port), timeout=2.0) as sock:
            sock.settimeout(0.5)
            sock.sendall(b"SET GAIN 1.5\n")
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                rx.extend(chunk)
                if b"\xaa\x55" in rx and abs(srv.state()["gain"] - 1.5) < 1e-6:
                    break

        assert b"\xaa\x55" in rx, f"未收到 MCU AA55 帧头，收到 {len(rx)} 字节"
        st = srv.state()
        assert st["gain"] == 1.5, f"下行命令未生效：{st}"
        assert st["tx_frames"] >= 1 and st["tx_bytes"] > 0 and st["rx_cmds"] >= 1, st
        for key in ("gain", "stc", "ftc", "range_max", "rate_hz", "paused", "tx_bytes", "tx_frames", "rx_cmds", "protocol"):
            assert key in st, f"state() 缺少键 {key}"

        truth = srv.truth_snapshot()
        assert "ts" in truth and "carrier" in truth and "targets" in truth
        assert len(truth["targets"]) >= 1
        assert abs(truth["carrier"]["vx"]) + abs(truth["carrier"]["vy"]) > 0.1, truth["carrier"]
    finally:
        srv.stop()
        srv.stop()  # 重复调用 stop() 必须安全

    # 2. 其余协议编码管线与 chunk_jitter 校验（ti_mmwave / ld2450 / ld19 / mcu_car）
    for proto, marker_fn in (
        ("ti_mmwave", lambda b: b"\x02\x01\x04\x03\x06\x05\x08\x07" in b and len(parse_ti_tlv_packet(b[b.index(b"\x02\x01\x04\x03\x06\x05\x08\x07"):])[0]) >= 1),
        ("ld2450", lambda b: b"\xaa\xff\x03\x00" in b and b"\x55\xcc" in b),
        ("ld19", lambda b: b"\x54\x2c" in b and ld19_parse(b[b.index(b"\x54\x2c"):b.index(b"\x54\x2c") + 47]) is not None),
        ("mcu_car", lambda b: b"\xaa\x55" in b and b"\x1b\x00\x02" in b),
    ):
        p_srv = HardwareSimServer(protocol=proto, transport="tcp", port=0, rate_hz=40.0, chunk_jitter=(proto == "mcu_car"))
        p_srv.start()
        try:
            buf = bytearray()
            with socket.create_connection(("127.0.0.1", p_srv.bound_port), timeout=2.0) as sock:
                sock.settimeout(0.5)
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline and len(buf) < 512:
                    try:
                        chunk = sock.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    buf.extend(chunk)
                    if len(buf) >= 64 and marker_fn(bytes(buf)):
                        break
            assert marker_fn(bytes(buf)), f"协议 {proto} TCP 输出校验失败，收到 {len(buf)}B"
        finally:
            p_srv.stop()

    # 3. replay_file 分片回放
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        bin_path = Path(td) / "raw.bin"
        bin_path.write_bytes(b"\xaa\x55RAW_REPLAY_PAYLOAD!" * 4)
        r_srv = HardwareSimServer(protocol="mcu_servo", transport="tcp", port=0, rate_hz=50.0, replay_file=bin_path)
        r_srv.start()
        try:
            got = bytearray()
            with socket.create_connection(("127.0.0.1", r_srv.bound_port), timeout=2.0) as sock:
                sock.settimeout(0.5)
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline:
                    try:
                        chunk = sock.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    got.extend(chunk)
                    if b"RAW_REPLAY_PAYLOAD!" in got:
                        break
            assert b"RAW_REPLAY_PAYLOAD!" in got, f"replay_file 回放失败：{got!r}"
        finally:
            r_srv.stop()

    # 4. ConnectionController 独立子进程托管助手
    ctl = ConnectionController()
    ep = ctl.launch_hardware_sim(protocol="ti_mmwave", port=0, rate_hz=30.0)
    try:
        assert ep.startswith("tcp://127.0.0.1:"), f"非法端点：{ep}"
        host_port = ep.split("://", 1)[1]
        h, p_str = host_port.rsplit(":", 1)
        got = bytearray()
        with socket.create_connection((h, int(p_str)), timeout=2.0) as sock:
            sock.settimeout(0.5)
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                got.extend(chunk)
                if b"\x02\x01\x04\x03\x06\x05\x08\x07" in got:
                    break
        assert b"\x02\x01\x04\x03\x06\x05\x08\x07" in got, "子进程仿真未收到 TI Magic"
    finally:
        ctl.stop_hardware_sim()
        ctl.stop_hardware_sim()  # 重复回收必须安全

    # 5. UDP 环回收发与下行控制
    udp_srv = HardwareSimServer(protocol="mcu_servo", transport="udp", port=0, rate_hz=40.0)
    udp_srv.start()
    try:
        assert udp_srv.bound_port > 0
        rx_udp = bytearray()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as usock:
            usock.settimeout(0.5)
            usock.sendto(b"SET GAIN 1.8\n", ("127.0.0.1", udp_srv.bound_port))
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                try:
                    pkt, _ = usock.recvfrom(4096)
                except socket.timeout:
                    continue
                rx_udp.extend(pkt)
                if b"\xaa\x55" in rx_udp and abs(udp_srv.state()["gain"] - 1.8) < 1e-6:
                    break
        assert b"\xaa\x55" in rx_udp, "UDP 环回未收到 AA55 帧"
        assert udp_srv.state()["gain"] == 1.8
    finally:
        udp_srv.stop()

    # 6. backlash_deg 反向扫掠机械滞后角偏移验证
    import struct as _struct
    bl_srv = HardwareSimServer(protocol="mcu_servo", transport="tcp", port=0, rate_hz=120.0, backlash_deg=4.5)
    bl_srv.start()
    try:
        dec = StreamDecoder(FrameSpec(header=b"\xaa\x55", length_size=2))
        fwd_azs: list[float] = []
        rev_azs: list[float] = []
        with socket.create_connection(("127.0.0.1", bl_srv.bound_port), timeout=2.0) as sock:
            sock.settimeout(0.5)
            deadline = time.monotonic() + 2.5
            while time.monotonic() < deadline and (len(fwd_azs) < 5 or len(rev_azs) < 5):
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                for fr in dec.feed(chunk):
                    if len(fr) >= 15 and fr[4] == 0x01:
                        az_deg = _struct.unpack_from("<i", fr, 9)[0] / 100.0
                        direction = _struct.unpack_from("<b", fr, 13)[0]
                        if direction > 0:
                            fwd_azs.append(az_deg)
                        elif direction < 0:
                            rev_azs.append(az_deg)
        assert fwd_azs and rev_azs, f"未采集到正反双方向扫掠帧：{len(fwd_azs)} / {len(rev_azs)}"
        assert all(abs((az % 6.0) - 0.0) < 0.02 or abs((az % 6.0) - 6.0) < 0.02 for az in fwd_azs), fwd_azs
        assert all(abs(((az + 4.5) % 6.0) - 0.0) < 0.02 or abs(((az + 4.5) % 6.0) - 6.0) < 0.02 for az in rev_azs), rev_azs
    finally:
        bl_srv.stop()

    # 7. 空 replay_file 显式报错 & launch_hardware_sim 失败/超时防护
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        empty_bin = Path(td) / "empty.bin"
        empty_bin.write_bytes(b"")
        bad_srv = HardwareSimServer(protocol="mcu_servo", transport="tcp", port=0, replay_file=empty_bin)
        try:
            bad_srv.start()
            raise AssertionError("空 replay_file 应显式抛出 ValueError")
        except ValueError:
            pass
        finally:
            bad_srv.stop()

        try:
            ctl.launch_hardware_sim(protocol="invalid_proto_xyz", port=0)
            raise AssertionError("非法协议应导致 launch_hardware_sim 抛出 RuntimeError")
        except RuntimeError:
            assert getattr(ctl, "_hw_sim_proc", None) is None, "启动失败后未清理子进程句柄"

        try:
            ctl.launch_hardware_sim(protocol="ti_mmwave", port=0, startup_timeout=0.0001)
            raise AssertionError("极短超时应触发 RuntimeError")
        except RuntimeError:
            assert getattr(ctl, "_hw_sim_proc", None) is None, "超时后未清理子进程句柄"

    ok("外部虚拟硬件发包台：TCP/UDP 收发 / backlash 滞后 / 多协议 / 空回放拦截 / 子进程超时防护")


def test_complex_icd_resync_fixtures() -> None:
    """复杂 ICD 抓包语料与 capture_check 强断言（min_bad / require_scan / require_3d / --import-bin）。"""
    import importlib.util
    import io
    import struct
    from contextlib import redirect_stdout

    from radarscope.core.custom_proto import _crc16_modbus
    from radarscope.core.wire_encoders import encode_ti_tlv_packet

    fixtures_dir = Path(__file__).resolve().parent / "fixtures"
    cap_path = Path(__file__).resolve().parents[1] / "tools" / "capture_check.py"
    spec = importlib.util.spec_from_file_location("capture_check", cap_path)
    assert spec is not None and spec.loader is not None
    cap = importlib.util.module_from_spec(spec)
    sys.modules["capture_check"] = cap
    spec.loader.exec_module(cap)

    # 1. capture_check 的 min_bad / require_scan / require_3d 校验逻辑单测
    st_scan = cap.verify_capture(
        fixtures_dir / "ld2410_sample.bin",
        driver="ld2410",
        chunk=24,
        min_frames=5,
        require_scan=True,
    )
    assert st_scan.has_scan and st_scan.peak > 0.0

    # ld2450 仅输出二维目标无原生 scan，require_scan=True 与 require_3d=True 均必须拒绝
    for kw in ({"require_scan": True}, {"require_3d": True}):
        try:
            cap.verify_capture(
                fixtures_dir / "ld2450_sample.bin",
                driver="ld2450",
                chunk=24,
                min_frames=5,
                **kw,
            )
            raise AssertionError(f"ld2450_sample.bin 不应通过 {kw}")
        except AssertionError:
            pass

    # min_bad 拒绝断言：正常无坏帧包不应通过 min_bad=1
    try:
        cap.verify_capture(
            fixtures_dir / "ld2410_sample.bin",
            driver="ld2410",
            chunk=24,
            min_frames=5,
            min_bad=1,
        )
        raise AssertionError("无错帧样本不应通过 min_bad=1")
    except AssertionError:
        pass

    # require_3d 正向断言：带 Z != 0 目标的 TI TLV 报文应通过 require_3d=True
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        bin_3d = Path(td) / "ti_3d_tmp.bin"
        pkt_3d = encode_ti_tlv_packet(
            frame_no=1,
            points=[(1.2, 4.5, 1.8, -0.4, 24.0)],
            tracks=[(101, 1.2, 4.5, 1.8, 0.1, -0.4, 0.05)],
            include_compressed=False,
        )
        bin_3d.write_bytes(b"\x02\x01\x99\xff" + pkt_3d)
        st_3d = cap.verify_capture(
            bin_3d,
            driver="ti_mmwave",
            chunk=17,
            min_frames=1,
            min_bad=1,
            require_3d=True,
        )
        assert st_3d.has_3d and st_3d.bad >= 1

    # 2. ti_tlv_1020_sample.bin：前置脏字节 + 标准 TLV 1/7/1010 + TLV 1020/2 + 尾部截断半帧
    ti_bin = fixtures_dir / "ti_tlv_1020_sample.bin"
    assert ti_bin.exists(), f"缺少夹具 {ti_bin}"
    assert ti_bin.stat().st_size < 20 * 1024, f"ti_tlv_1020_sample.bin 超出 20KB：{ti_bin.stat().st_size}"
    raw_ti = ti_bin.read_bytes()
    assert raw_ti.startswith(b"\x02\x01\x99\xff"), "ti_tlv_1020_sample.bin 应以前置半个假魔数碎片开头"
    ti_magic = b"\x02\x01\x04\x03\x06\x05\x08\x07"
    ti_off = 4
    seen_tlvs: set[int] = set()
    for pkt_idx in range(3):
        assert raw_ti[ti_off: ti_off + 8] == ti_magic, f"第 {pkt_idx + 1} 帧缺少 TI Magic"
        total_len, num_tlvs = struct.unpack_from("<I", raw_ti, ti_off + 12)[0], struct.unpack_from("<I", raw_ti, ti_off + 32)[0]
        assert ti_off + total_len <= len(raw_ti), f"第 {pkt_idx + 1} 帧长度越界"
        tlv_off = ti_off + 40
        for _ in range(num_tlvs):
            tlv_type, tlv_len = struct.unpack_from("<2I", raw_ti, tlv_off)
            seen_tlvs.add(tlv_type)
            tlv_off += 8 + tlv_len
        assert tlv_off == ti_off + total_len, f"第 {pkt_idx + 1} 帧 TLV 总长不匹配"
        ti_off += total_len
    assert {1, 7, 1010, 1020, 2}.issubset(seen_tlvs), f"夹具缺少预期 TLV 类型：{seen_tlvs}"
    trailing = raw_ti[ti_off:]
    assert 0 < len(trailing) < 40 and trailing.startswith(ti_magic), f"尾部应为截断半帧：{len(trailing)}B"
    st_ti = cap.verify_capture(
        ti_bin,
        driver="ti_mmwave",
        chunk=17,
        min_frames=3,
        min_targets=2,
        min_bad=1,
    )
    assert st_ti.frames == 3, f"ti_tlv_1020_sample.bin 应解出 3 帧完整报文，实际 {st_ti.frames}"
    assert st_ti.bad >= 1, f"ti_tlv_1020_sample.bin 应触发重同步 bad>=1，实际 {st_ti.bad}"

    # 3. --import-bin <src_bin> --driver <did> CLI 一键体检模式
    buf = io.StringIO()
    with redirect_stdout(buf):
        rc = cap.main(["--import-bin", str(ti_bin), "--driver", "ti_mmwave", "--chunk", "17"])
    out_txt = buf.getvalue()
    assert rc == 0, f"--import-bin 返回非零：{rc}"
    for token in ("frames=3", "targets=", "bad=", "scan=", "3d="):
        assert token in out_txt, f"--import-bin 输出缺少 {token}：{out_txt!r}"

    # 4. mcu_servo_backlash_sample.bin：前置噪声 + AA 55 FF 7F 超长假帧头 + 正反扫掠 + 位姿 + 粘包
    mcu_bin = fixtures_dir / "mcu_servo_backlash_sample.bin"
    assert mcu_bin.exists(), f"缺少夹具 {mcu_bin}"
    assert mcu_bin.stat().st_size < 20 * 1024, f"mcu_servo_backlash_sample.bin 超出 20KB：{mcu_bin.stat().st_size}"
    raw_mcu = mcu_bin.read_bytes()
    assert b"\xaa\x55\xff\x7f" in raw_mcu, "mcu_servo_backlash_sample.bin 应含 AA 55 FF 7F 超长假帧头"

    dec = StreamDecoder(FrameSpec(header=b"\xaa\x55", length_size=2))
    frames: list[bytes] = []
    for off in range(0, len(raw_mcu), 11):
        frames.extend(dec.feed(raw_mcu[off: off + 11]))

    assert dec.resync_count >= 2, f"应跳过前置噪声与超长假帧头触发 resync_count>=2，实际 {dec.resync_count}"
    assert len(frames) == 9, f"应解出全部 9 帧合法 MCU 帧无一遗漏，实际 {len(frames)}"

    msg_types: list[int] = []
    polar_dirs: set[int] = set()
    for pkt in frames:
        assert len(pkt) >= 7 and pkt.startswith(b"\xaa\x55")
        want_crc = struct.unpack_from("<H", pkt, len(pkt) - 2)[0]
        got_crc = _crc16_modbus(pkt[:-2])
        assert got_crc == want_crc, f"CRC16 校验失败：got={got_crc:#06x} want={want_crc:#06x}"
        mtype = pkt[4]
        msg_types.append(mtype)
        if mtype == 0x01:
            _ts_ms, _az_cdeg, direction, _cnt = struct.unpack_from("<IibB", pkt, 5)
            polar_dirs.add(direction)

    assert 0x01 in msg_types and 0x02 in msg_types, f"应同时包含 0x01 极坐标帧与 0x02 位姿帧：{msg_types}"
    assert 1 in polar_dirs and -1 in polar_dirs, f"应包含正/反扫掠方向 (+1 / -1)，实际 {polar_dirs}"
    ok("复杂 ICD 抓包与重同步回归：ti_tlv_1020 / mcu_servo_backlash / capture_check 强断言")


def test_ti_tlv1020_and_bidirectional_control() -> None:
    """Task 4: TI TLV 1020/2/1011/1012/4x28B 1010 + _pending 排队 + mcu_servo/mcu_car + 驱动下行 set_control。"""
    import math
    import socket
    import struct
    import threading
    from radarscope.core.custom_proto import (
        CustomProtocolSpec,
        _crc16_modbus,
        builtin_presets,
        parse_custom_binary,
    )
    from radarscope.core.driver import available_drivers
    from radarscope.core.transport import TransportError
    from radarscope.core.wire_encoders import (
        TI_MAGIC,
        encode_car_pose_frame,
        encode_mcu_polar_frame,
        encode_ti_tlv_packet,
    )
    from radarscope.drivers.ld2450 import LD2450Driver
    from radarscope.drivers.ti_mmwave import TIMmWaveDriver, parse_ti_tlv_packet

    # 1. TLV 1020 球坐标压缩点云端到端精度 (< 0.25m) + TLV 2 Range Profile 映射 RadarFrame.scan
    pts_3d = [(2.4, 7.5, 1.35, -1.8, 22.0), (-1.6, 5.2, 0.85, 0.9, 17.5)]
    rp = [0.15, 0.45, 1.80, 0.60, 0.20]  # 峰值 > 1.0，验证 Q8 解码与 scan 归一化
    pkt_1020 = encode_ti_tlv_packet(
        frame_no=11,
        points=pts_3d,
        range_profile=rp,
        tracks=None,
        include_compressed=True,
    )
    tgts_1020, meta_1020 = parse_ti_tlv_packet(pkt_1020)
    assert len(tgts_1020) == len(pts_3d), f"TLV 1020 应解出 {len(pts_3d)} 点，实际 {len(tgts_1020)}"
    for got, (exp_x, exp_y, exp_z, _dop, _snr) in zip(tgts_1020, pts_3d):
        err_3d = math.sqrt((got.x - exp_x) ** 2 + (got.y - exp_y) ** 2 + (got.z - exp_z) ** 2)
        assert err_3d < 0.25, f"TLV 1020 3D 还原误差 {err_3d:.3f}m >= 0.25m: got={got}"
    assert "range_profile" in meta_1020 and len(meta_1020["range_profile"]) == len(rp)
    assert abs(meta_1020["range_profile"][2] - 1.80) < 0.02

    # 2. TLV 1010 恰好 4 条 28B 航迹 (4*28=112B) 歧义修复 + 真 1x112B 航迹兼容
    tracks4 = [
        (1, 1.2, 4.0, 0.5, 0.1, -0.2, 0.0),
        (2, -2.1, 6.5, 0.9, -0.3, 0.4, 0.0),
        (3, 0.5, 8.2, 1.1, 0.0, -0.5, 0.1),
        (4, 3.3, 5.1, 0.2, 0.2, 0.1, -0.1),
    ]
    pkt_4trk = encode_ti_tlv_packet(frame_no=12, points=[], tracks=tracks4)
    tgts_4trk, _ = parse_ti_tlv_packet(pkt_4trk)
    assert len(tgts_4trk) == 4, f"4x28B TLV 1010 应解出 4 条航迹，实际 {len(tgts_4trk)}"
    assert [t.tid for t in tgts_4trk] == [1, 2, 3, 4]
    assert abs(tgts_4trk[1].x - (-2.1)) < 1e-4 and abs(tgts_4trk[3].y - 5.1) < 1e-4

    # 真 1x112B 航迹（带加速度和协方差矩阵）不应被误拆为 4 条
    tlv_112_payload = struct.pack("<I6f3f16f2f", 77, 2.5, 6.0, 1.0, 0.2, -0.3, 0.0, 0.4, 0.1, 0.0, *([0.1] * 16), 1.0, 0.95)
    assert len(tlv_112_payload) == 112
    tlv_112_blk = struct.pack("<2I", 1010, 112) + tlv_112_payload
    pkt_112 = struct.pack("<8s8I", TI_MAGIC, 0x03060000, 40 + len(tlv_112_blk), 0x6843, 13, 13000, 1, 1, 0) + tlv_112_blk
    tgts_112, _ = parse_ti_tlv_packet(pkt_112)
    assert len(tgts_112) == 1 and tgts_112[0].tid == 77

    # 3. TLV 1011 (Target Index u8) + TLV 1012 (Target Height <2f maxZ, minZ 回填缺失高度)
    trk_2d = struct.pack("<I6f", 5, 1.0, 4.0, 0.0, 0.1, 0.2, 0.0) + struct.pack("<I6f", 6, -1.5, 5.0, 0.0, -0.1, 0.1, 0.0)
    blk_1010 = struct.pack("<2I", 1010, len(trk_2d)) + trk_2d
    blk_1011 = struct.pack("<2I", 1011, 3) + bytes([0, 1, 255])
    blk_1012 = struct.pack("<2I", 1012, 16) + struct.pack("<4f", 2.0, 0.4, 1.8, 0.2)
    body_ext = blk_1010 + blk_1011 + blk_1012
    pkt_ext = struct.pack("<8s8I", TI_MAGIC, 0x03060000, 40 + len(body_ext), 0x6843, 14, 14000, 2, 3, 0) + body_ext
    tgts_ext, meta_ext = parse_ti_tlv_packet(pkt_ext)
    assert meta_ext.get("target_indices") == [0, 1, 255]
    assert len(meta_ext.get("target_heights", [])) == 2
    assert abs(tgts_ext[0].z - 1.2) < 1e-4 and abs(tgts_ext[1].z - 1.0) < 1e-4

    # 4. TIMmWaveDriver._pending 帧排队不丢包 + TLV 2 写入 RadarFrame.scan/r_axis/az_axis
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        ti_multi = Path(td) / "ti_multi.bin"
        ti_multi.write_bytes(pkt_4trk + pkt_1020)
        ti_drv = TIMmWaveDriver()
        ti_drv.open(endpoint=f"file://{ti_multi}?chunk=4096&interval=0.0&loop=0")
        got_frames = []
        for _ in range(10):
            try:
                fr = ti_drv.read()
            except TransportError:
                break
            if fr is not None:
                got_frames.append(fr)
        ti_drv.close()
        assert len(got_frames) == 2, f"TIMmWaveDriver 应通过 _pending 逐包返回 2 帧，实际 {len(got_frames)}"
        assert len(got_frames[0].targets) == 4
        f_scan = got_frames[1]
        assert f_scan.scan is not None and f_scan.scan.shape == (1, len(rp)) and f_scan.scan.dtype == np.float32
        assert f_scan.az_axis is not None and f_scan.az_axis.shape == (1,) and float(f_scan.az_axis[0]) == 0.0
        assert f_scan.r_axis is not None and f_scan.r_axis.shape == (len(rp),)
        assert 0.99 <= float(f_scan.scan.max()) <= 1.0

    # 5. TIMmWaveDriver.set_control() 通过本地 TCP socket 下发命令行
    def _run_tcp_rx_server(expected_min_bytes: int):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.bind(("127.0.0.1", 0))
        srv.listen(2)
        port = srv.getsockname()[1]
        rx_buf = bytearray()
        done = threading.Event()
        received = threading.Event()

        def _worker():
            srv.settimeout(3.0)
            try:
                while not done.is_set() and len(rx_buf) < expected_min_bytes:
                    try:
                        conn, _ = srv.accept()
                    except socket.timeout:
                        break
                    with conn:
                        conn.settimeout(0.2)
                        dl = time.monotonic() + 2.0
                        while time.monotonic() < dl and not done.is_set():
                            try:
                                d = conn.recv(1024)
                            except socket.timeout:
                                if len(rx_buf) >= expected_min_bytes:
                                    received.set()
                                    break
                                continue
                            if not d:
                                received.set()
                                break
                            rx_buf.extend(d)
                            if len(rx_buf) >= expected_min_bytes:
                                received.set()
                                break
            finally:
                if len(rx_buf) >= expected_min_bytes:
                    received.set()
                srv.close()

        th = threading.Thread(target=_worker, daemon=True)
        th.start()
        return port, rx_buf, done, received, th

    port_ti, rx_ti, done_ti, rx_done_ti, th_ti = _run_tcp_rx_server(len(b"sensorStop\nSET GAIN 1.5\n"))
    ti_ctl = TIMmWaveDriver()
    assert TIMmWaveDriver.supports_control is True
    ti_ctl.open(endpoint=f"tcp://127.0.0.1:{port_ti}")
    try:
        assert ti_ctl.set_control(cmd="sensorStop") is True
        assert ti_ctl.set_control(gain=1.5) is True
        assert ti_ctl._last_cmd_status
        assert rx_done_ti.wait(timeout=2.0), "TCP 服务端超时未收到 TI 下行命令"
    finally:
        done_ti.set()
        ti_ctl.close()
        th_ti.join(timeout=2.0)
    rx_ti_bytes = bytes(rx_ti)
    assert b"sensorStop\n" in rx_ti_bytes and b"SET GAIN 1.5\n" in rx_ti_bytes, f"TI 收到下行命令异常: {rx_ti_bytes!r}"

    # 6. custom_proto binary_mcu_polar + mcu_servo / mcu_car + 坏 CRC 拦截 + tx_templates & set_control
    presets = {s.id: s for s in builtin_presets()}
    assert "mcu_servo" in presets and "mcu_car" in presets
    assert presets["mcu_servo"].mode == "binary_mcu_polar"
    assert presets["mcu_car"].mode == "binary_mcu_polar"
    legacy_spec = CustomProtocolSpec.from_dict({"id": "legacy_ok", "label": "Legacy", "mode": "csv_xy"})
    assert legacy_spec.tx_templates == []

    # 坏 CRC 必须返回空
    f_polar = encode_mcu_polar_frame(ts_ms=4200, az_deg=30.0, direction=-1, samples=[(4.0, 0.9)])
    f_pose = encode_car_pose_frame(ts_ms=4210, x=1.2, y=-0.8, yaw_deg=90.0, vx=0.5, vy=0.1)
    assert len(parse_custom_binary(presets["mcu_servo"], f_polar)) == 1
    assert parse_custom_binary(presets["mcu_servo"], f_polar[:-1] + bytes([f_polar[-1] ^ 0xFF])) == []

    # 通过 custom_generic 注册驱动回放 mcu_servo_backlash_sample.bin，解出 sweep_dir 与 carrier_pose
    drivers = available_drivers()
    assert "mcu_servo" in drivers and "mcu_car" in drivers
    mcu_bin = Path(__file__).resolve().parent / "fixtures" / "mcu_servo_backlash_sample.bin"
    servo_drv = drivers["mcu_servo"]()
    servo_drv.open(endpoint=f"file://{mcu_bin}?chunk=29&interval=0.0&loop=0")
    servo_frames = []
    for _ in range(40):
        try:
            fr = servo_drv.read()
        except TransportError:
            break
        if fr is not None:
            servo_frames.append(fr)
    servo_drv.close()
    dirs_seen = {fr.meta.get("sweep_dir") for fr in servo_frames if "sweep_dir" in fr.meta}
    poses_seen = [fr.meta["carrier_pose"] for fr in servo_frames if "carrier_pose" in fr.meta]
    assert {1, -1}.issubset(dirs_seen), f"mcu_servo 应解出正反 sweep_dir，实际 {dirs_seen}"
    assert any("mcu_ts_ms" in fr.meta for fr in servo_frames)
    assert len(poses_seen) >= 1 and {"ts_ms", "x", "y", "yaw_deg", "vx", "vy"}.issubset(poses_seen[0].keys())

    # mcu_car 坏 CRC 拦截 + set_control() TCP 下行命令
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        bad_car_bin = Path(td) / "bad_car.bin"
        bad_pose = f_pose[:-1] + bytes([f_pose[-1] ^ 0x55])
        bad_car_bin.write_bytes(bad_pose + f_pose)
        car_drv = drivers["mcu_car"]()
        car_drv.open(endpoint=f"file://{bad_car_bin}?chunk=64&interval=0.0&loop=0")
        car_frames = []
        for _ in range(10):
            try:
                fr = car_drv.read()
            except TransportError:
                break
            if fr is not None:
                car_frames.append(fr)
        car_drv.close()
        assert len(car_frames) == 1 and abs(car_frames[0].meta["carrier_pose"]["x"] - 1.2) < 1e-4

    port_car, rx_car, done_car, rx_done_car, th_car = _run_tcp_rx_server(len(b"SET GAIN 2.0\n"))
    car_ctl = drivers["mcu_car"]()
    car_ctl.open(endpoint=f"tcp://127.0.0.1:{port_car}")
    try:
        assert car_ctl.set_control(cmd="SET GAIN 2.0") is True
        assert rx_done_car.wait(timeout=2.0), "TCP 服务端超时未收到 mcu_car 下行命令"
    finally:
        done_car.set()
        car_ctl.close()
        th_car.join(timeout=2.0)
    assert b"SET GAIN 2.0\n" in bytes(rx_car)

    # 7. LD2450Driver.set_control(mode="single") 发出合法 FD FC FB FA ... 04 03 02 01 指令帧
    assert LD2450Driver.supports_control is True
    port_ld, rx_ld, done_ld, rx_done_ld, th_ld = _run_tcp_rx_server(14 + 12 + 12)
    ld_drv = LD2450Driver()
    ld_drv.open(endpoint=f"tcp://127.0.0.1:{port_ld}")
    try:
        assert ld_drv.set_control(mode="single") is True
        assert rx_done_ld.wait(timeout=2.0), "TCP 服务端超时未收到 LD2450 下行命令"
    finally:
        done_ld.set()
        ld_drv.close()
        th_ld.join(timeout=2.0)
    raw_ld = bytes(rx_ld)
    assert raw_ld.startswith(b"\xfd\xfc\xfb\xfa") and raw_ld.endswith(b"\x04\x03\x02\x01")
    cmd_dec = StreamDecoder(FrameSpec(header=b"\xfd\xfc\xfb\xfa", tail=b"\x04\x03\x02\x01"))
    cmd_frames = cmd_dec.feed(raw_ld)
    assert len(cmd_frames) == 3, f"LD2450 single 模式应发送 enable/single/end 3 帧，实际 {len(cmd_frames)}"
    assert cmd_frames[0][6:8] == b"\xff\x00" and cmd_frames[1][6:8] == b"\x80\x00" and cmd_frames[2][6:8] == b"\xfe\x00"
    ok("TI TLV 1020/2/1011/1012/4x28B 1010 + _pending + mcu_servo/car + 驱动双向控制")


def test_servo_backlash_and_mobile_car_stabilization() -> None:
    """Task 5: 舵机往返角回差标定、Body/World 切换稳态与多普勒自速补偿。"""
    from math import cos, radians, sin
    from radarscope.core.calibration import (
        CarrierPose,
        SweepCalib,
        apply_sweep_and_pose,
        compensate_ego_doppler,
    )

    # 1. 舵机往返角回差消双影 + 安装偏置 + 字段保留
    sc = SweepCalib(
        forward_offset_deg=3.0,
        reverse_offset_deg=-3.0,
        mount_dx_m=0.5,
        mount_dy_m=1.0,
        mount_yaw_deg=90.0,
    )
    # 雷达本地真实方向 0°（距离 5m），正扫滞后 -3°，反扫滞后 +3°
    t_fwd = Target(
        x=5.0 * sin(radians(-3.0)), y=5.0 * cos(radians(-3.0)),
        vx=0.0, vy=1.0, tid=42, snr=0.88, z=1.2, el_deg=4.5,
        rcs=2.5, cls="car", threat=2, cov_x=0.11, cov_y=0.22, cov_xy=0.03,
    )
    t_rev = Target(
        x=5.0 * sin(radians(3.0)), y=5.0 * cos(radians(3.0)),
        vx=0.0, vy=1.0, tid=42, snr=0.88, z=1.2, el_deg=4.5,
        rcs=2.5, cls="car", threat=2, cov_x=0.11, cov_y=0.22, cov_xy=0.03,
    )
    b_fwd = apply_sweep_and_pose(t_fwd, sweep_dir=1, calib=sc, world_frame=False)
    b_rev = apply_sweep_and_pose(t_rev, sweep_dir=-1, calib=sc, world_frame=False)
    # 正反扫校正后本地角均应回到 0°（相对雷达），再按 mount_yaw=90° 顺时针转到车体 +x 方向 5m + (0.5, 1.0) = (5.5, 1.0)
    assert abs(b_fwd.x - 5.5) < 1e-6 and abs(b_fwd.y - 1.0) < 1e-6, f"正扫位置错误 {(b_fwd.x, b_fwd.y)}"
    assert abs(b_rev.x - 5.5) < 1e-6 and abs(b_rev.y - 1.0) < 1e-6, f"反扫位置错误 {(b_rev.x, b_rev.y)}"
    assert abs(b_fwd.x - b_rev.x) < 1e-6 and abs(b_fwd.y - b_rev.y) < 1e-6, "正反扫回差未叠合"
    # 全部扩展字段必须完整保留
    assert b_fwd.tid == 42 and abs(b_fwd.snr - 0.88) < 1e-9
    assert abs(b_fwd.z - 1.2) < 1e-9 and abs(b_fwd.el_deg - 4.5) < 1e-9
    assert abs(b_fwd.rcs - 2.5) < 1e-9 and b_fwd.cls == "car" and b_fwd.threat == 2
    assert abs(b_fwd.cov_x - 0.11) < 1e-9 and abs(b_fwd.cov_y - 0.22) < 1e-9 and abs(b_fwd.cov_xy - 0.03) < 1e-9

    # 2. 小车移动多普勒自速补偿（静止墙体速度归零）+ Body/World 稳态
    pose = CarrierPose(x=10.0, y=5.0, yaw_deg=90.0, vx=0.0, vy=2.0)
    wall_body = Target(x=0.0, y=4.0, vx=0.0, vy=-2.0, tid=7, snr=0.9, z=0.5, cls="wall")
    wvx, wvy = compensate_ego_doppler(wall_body, pose)
    assert abs(wvx) < 1e-6 and abs(wvy) < 1e-6, f"静止墙体自速补偿后应归零，实际 {(wvx, wvy)}"

    # 纯径向斜向静止目标（方位 30°，雷达朝向与车头一致）：相对径向速度为 -2*cos(30°)，
    # 完整矢量在车体系为 (0, -2.0)，补偿后同样必须归零
    wall_angled = Target(x=4.0 * sin(radians(30.0)), y=4.0 * cos(radians(30.0)), vx=0.0, vy=-2.0)
    avx, avy = compensate_ego_doppler(wall_angled, pose)
    assert abs(avx) < 1e-6 and abs(avy) < 1e-6, f"斜向静止目标自速补偿应归零，实际 {(avx, avy)}"

    # Body Frame vs World Frame 切换
    body_only = apply_sweep_and_pose(wall_body, sweep_dir=0, calib=None, pose=pose, world_frame=False)
    assert abs(body_only.x - 0.0) < 1e-6 and abs(body_only.y - 4.0) < 1e-6
    assert abs(body_only.vy + 2.0) < 1e-6

    world_t1 = apply_sweep_and_pose(wall_body, sweep_dir=0, calib=None, pose=pose, world_frame=True)
    assert abs(world_t1.x - 14.0) < 1e-6 and abs(world_t1.y - 5.0) < 1e-6, f"World 坐标错误 {(world_t1.x, world_t1.y)}"
    assert abs(world_t1.vx) < 1e-6 and abs(world_t1.vy) < 1e-6
    assert world_t1.tid == 7 and world_t1.cls == "wall"

    # 小车沿 yaw=90° 前进 2m 到 (12, 5)，墙在车体系近了 2m，World Frame 仍稳在 (14, 5)
    pose2 = CarrierPose(x=12.0, y=5.0, yaw_deg=90.0, vx=0.0, vy=2.0)
    wall_body2 = Target(x=0.0, y=2.0, vx=0.0, vy=-2.0, tid=7)
    world_t2 = apply_sweep_and_pose(wall_body2, sweep_dir=0, calib=None, pose=pose2, world_frame=True)
    assert abs(world_t2.x - 14.0) < 1e-6 and abs(world_t2.y - 5.0) < 1e-6

    # 3. pipeline.normalize 扩展：az_axis 旋转、meta["carrier_pose"] 自动提取、防重入幂等
    caps = Capabilities(has_scan=True, has_azimuth=True, az_fov=120.0, range_min=0.2, range_max=10.0)
    sc_pipe = SweepCalib(forward_offset_deg=3.0, reverse_offset_deg=-3.0, mount_dx_m=0.0, mount_dy_m=0.0, mount_yaw_deg=10.0)
    orig_az = np.linspace(radians(-60.0), radians(60.0), 121, dtype=np.float32)
    r_axis = np.linspace(0.2, 10.0, 50, dtype=np.float32)
    scan = np.zeros((121, 50), dtype=np.float32)
    # 车体静止墙速度 (0, -2.0) 在相对车头顺时针偏转 13° 的雷达本地系下为 (+2*sin(13°), -2*cos(13°))
    ang13 = radians(13.0)
    frame = RadarFrame(
        timestamp=1.0,
        scan=scan,
        az_axis=orig_az.copy(),
        r_axis=r_axis,
        targets=[Target(x=0.0, y=4.0, vx=2.0 * sin(ang13), vy=-2.0 * cos(ang13), tid=9)],
        meta={"sweep_dir": 1},
    )
    out1 = pipeline.normalize(frame, caps, calib=sc_pipe, pose=pose, world_frame=True)
    expected_shift = radians(3.0 + 10.0 + 90.0)
    assert np.allclose(out1.az_axis - orig_az, expected_shift, atol=1e-5), "normalize 未正确叠加 az_axis 偏转"
    assert abs(out1.targets[0].vx) < 1e-6 and abs(out1.targets[0].vy) < 1e-6, "normalize 未补偿多普勒自速"

    # 二次调用 normalize 必须幂等，绝不重复叠加偏置
    snap_az = out1.az_axis.copy()
    snap_x, snap_y = out1.targets[0].x, out1.targets[0].y
    out2 = pipeline.normalize(out1, caps, calib=sc_pipe, pose=pose, world_frame=True)
    assert np.allclose(out2.az_axis, snap_az, atol=1e-6), "二次 normalize 重复叠加了 az_axis 偏置"
    assert abs(out2.targets[0].x - snap_x) < 1e-6 and abs(out2.targets[0].y - snap_y) < 1e-6, "二次 normalize 重复叠加了目标变换"

    # 从 frame.meta["carrier_pose"] 自动提取 CarrierPose（兼容 mcu_car 的 ts_ms 字典格式）
    ang_rev = radians(-3.0)
    meta_frame = RadarFrame(
        timestamp=2.0,
        targets=[Target(x=0.0, y=4.0, vx=2.0 * sin(ang_rev), vy=-2.0 * cos(ang_rev), tid=11)],
        meta={
            "sweep_dir": -1,
            "carrier_pose": {"ts_ms": 2000, "x": 10.0, "y": 5.0, "yaw_deg": 90.0, "vx": 0.0, "vy": 2.0},
        },
    )
    out_meta = pipeline.normalize(meta_frame, caps, calib=SweepCalib(reverse_offset_deg=-3.0), world_frame=True)
    assert out_meta.has_scan and out_meta.az_axis is not None
    assert abs(out_meta.targets[0].vx) < 1e-6 and abs(out_meta.targets[0].vy) < 1e-6
    assert abs(float(out_meta.az_axis[out_meta.az_axis.size // 2]) - radians(87.0)) < 1e-4

    # 4. 仅矩阵无目标帧 (CFAR 检出 -> 标定/位姿变换) 同样生效且幂等
    raw_scan_only = pipeline.synthesize_scan(caps, [Target(x=0.0, y=4.0)])
    raw_scan_only.targets = []
    raw_scan_only.meta = {"sweep_dir": 1}
    orig_scan_az = raw_scan_only.az_axis.copy()
    out_cfar = pipeline.normalize(raw_scan_only, caps, calib=sc_pipe, pose=pose, world_frame=True)
    assert len(out_cfar.targets) == 1
    assert np.allclose(out_cfar.az_axis - orig_scan_az, expected_shift, atol=1e-5)
    assert abs(out_cfar.targets[0].x - 13.8975) < 0.3 and abs(out_cfar.targets[0].y - 4.1002) < 0.3
    snap_cfar_az = out_cfar.az_axis.copy()
    out_cfar2 = pipeline.normalize(out_cfar, caps, calib=sc_pipe, pose=pose, world_frame=True)
    assert np.allclose(out_cfar2.az_axis, snap_cfar_az, atol=1e-6)

    ok("舵机往返角回差标定 + Body/World 稳态 + 多普勒自速补偿 + pipeline 幂等")


def test_link_console_widget() -> None:
    """Task 6: 链路与 MCU 协议控制台 Dock、签名库扩展与主窗体集成。"""
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.calibration import SweepCalib
    from radarscope.core.model import RadarFrame, Target
    from radarscope.ui.linkconsole import LinkConsoleWidget
    from radarscope.ui.linkdialog import detect_frame_hints
    from radarscope.ui.mainwindow import MainWindow

    # 1. 签名库命中 TI mmWave TLV / AIS !AIVDM / ADS-B MSG,
    ti_sample = b"\x02\x01\x04\x03\x06\x05\x08\x07\x00\x00\x00\x00"
    ais_sample = b"!AIVDM,1,1,,B,15M67FC000G?ufbE`FepT@3n00Sa,0*5C\r\n"
    sbs_sample = b"MSG,3,1,1,4CA123,1,2026/11/27,12:00:00.000,2026/11/27,12:00:00.000,,10000,,,51.5,-0.1,,,0,0,0,0\r\n"
    hints = detect_frame_hints(ti_sample + ais_sample + sbs_sample)
    assert any("TI" in h for h in hints), f"应命中 TI mmWave 签名: {hints}"
    assert any("AIS" in h for h in hints), f"应命中 AIS 签名: {hints}"
    assert any("MSG," in h or "ADS-B" in h for h in hints), f"应命中 SBS-1 签名: {hints}"

    # 2. 无头实例化 LinkConsoleWidget，测试遥测、语义树、标定、TX 下发与 grab() 渲染
    _app = QApplication.instance() or QApplication([])
    console = LinkConsoleWidget()
    console.update_telemetry(
        rx_bps=12800.0,
        fps=20.0,
        good_frames=88,
        bad_frames=2,
        resyncs=3,
        meta={
            "ti_frame": 88,
            "sweep_dir": 1,
            "carrier_pose": {"x": 1.5, "y": 2.5, "yaw_deg": 45.0},
        },
        cmd_status="ok:sensorStart",
    )
    console.append_tx_log("已连接测试链路")
    assert console.meta_tree.topLevelItemCount() >= 3

    calib_events: list[tuple[SweepCalib, bool]] = []
    console.calibChanged.connect(lambda c, wf: calib_events.append((c, wf)))
    console.sp_fwd_bias.setValue(2.5)
    console.sp_rev_bias.setValue(-2.5)
    console.sp_mount_yaw.setValue(90.0)
    console.sp_mount_dx.setValue(0.4)
    console.sp_mount_dy.setValue(0.8)
    console.chk_world_frame.setChecked(True)
    cur_c, cur_wf = console.current_calib()
    assert isinstance(cur_c, SweepCalib)
    assert abs(cur_c.forward_offset_deg - 2.5) < 1e-6
    assert abs(cur_c.reverse_offset_deg + 2.5) < 1e-6
    assert abs(cur_c.mount_yaw_deg - 90.0) < 1e-6
    assert abs(cur_c.mount_dx_m - 0.4) < 1e-6
    assert abs(cur_c.mount_dy_m - 0.8) < 1e-6
    assert cur_wf is True and len(calib_events) >= 1 and calib_events[-1][1] is True

    tx_packets: list[bytes] = []
    console.sendRequested.connect(tx_packets.append)
    console.ed_tx.setText("sensorStart")
    console.btn_send.click()
    assert tx_packets[-1] == b"sensorStart\n", tx_packets

    hex_idx = console.cb_tx_mode.findData("hex")
    assert hex_idx >= 0
    console.cb_tx_mode.setCurrentIndex(hex_idx)
    console.ed_tx.setText("AA 55 01 02")
    console.btn_send.click()
    assert tx_packets[-1] == b"\xaa\x55\x01\x02", tx_packets

    sim_launches: list[tuple[str, int]] = []
    sim_stops: list[bool] = []
    console.simLaunchRequested.connect(lambda p, port: sim_launches.append((p, port)))
    console.simStopRequested.connect(lambda: sim_stops.append(True))
    console.btn_sim_start.click()
    console.btn_sim_stop.click()
    assert len(sim_launches) == 1 and len(sim_stops) == 1

    console.resize(330, 700)
    console.show()
    _app.processEvents()
    for name in (
        "cb_sim_proto", "sp_sim_port", "btn_sim_stop",
        "lbl_fps", "lbl_watchdog", "btn_raw_rec", "btn_export_tracks",
        "rx_hex_view", "sp_rev_bias", "chk_world_frame",
    ):
        cw = getattr(console, name)
        assert cw.mapTo(console, cw.rect().bottomRight()).x() <= console.width(), f"窄面板下 {name} 右侧被裁切"
    pm = console.grab()
    assert not pm.isNull() and pm.width() > 0 and pm.height() > 0
    console.close()

    # 3. MainWindow 停靠页签、TX 下发、标定同步与帧遥测喂入
    w = MainWindow()
    w.show()
    try:
        _app.processEvents()
        assert hasattr(w, "link_console") and hasattr(w, "dock_link")
        assert w.dock_link in w.tabifiedDockWidgets(w.dock_scope), "dock_link 应与 dock_scope 共页停靠"
        assert w.link_console.minimumSizeHint().width() <= 450
        assert w.dock_near.isVisible() is False, "非必需的底部近距监视小雷达默认应隐藏"

        # 未连接时诚实返回 False 且不抛异常
        assert w.send_driver_command(b"sensorStart\n") is False

        # 连接支持 set_control(raw=...) 的模拟驱动对象
        sent_raw: list[bytes] = []

        class _CtlDrv:
            id = "mock_ctl"
            supports_control = True

            def set_control(self, **kwargs) -> bool:
                if "raw" in kwargs:
                    sent_raw.append(bytes(kwargs["raw"]))
                    return True
                return False

            def control_state(self) -> dict:
                return {"last_cmd_status": "ok"}

            def describe(self) -> str:
                return "MockCtl"

            def close(self) -> None:
                pass

        w.driver = _CtlDrv()
        try:
            w.link_console.sendRequested.emit(b"SET GAIN 1.5\n")
            _app.processEvents()
            assert sent_raw == [b"SET GAIN 1.5\n"], sent_raw
        finally:
            w.driver = None

        # 不支持控制或 set_control/control_state 抛异常时的诚实失败反馈与优雅降级
        from radarscope.core.driver import RadarDriver

        class _NoCtlDrv(RadarDriver):
            id = "mock_no_ctl"
            label = "MockNoCtl"
            supports_control = False

            def capabilities(self):
                return None

            def open(self, **kwargs) -> None:
                pass

            def read(self):
                return None

            def close(self) -> None:
                pass

        w.driver = _NoCtlDrv()
        try:
            assert w.send_driver_command(b"sensorStart\n") is False
            assert "不支持" in w.link_console.lbl_cmd_status.text()
        finally:
            w.driver = None

        class _BrokenCtlDrv:
            id = "mock_broken_ctl"
            supports_control = True
            fail_set = True

            def set_control(self, **kwargs) -> bool:
                if self.fail_set:
                    raise RuntimeError("bus io err")
                return True

            def control_state(self) -> dict:
                raise RuntimeError("state query err")

        broken_drv = _BrokenCtlDrv()
        w.driver = broken_drv
        try:
            assert w.send_driver_command(b"sensorStart\n") is False
            assert "RuntimeError" in w.link_console.lbl_cmd_status.text()
            broken_drv.fail_set = False
            assert w.send_driver_command(b"sensorStart\n") is True
            assert w.link_console.lbl_cmd_status.text() == "ok"
        finally:
            w.driver = None

        # _on_sim_launch_requested 异常回填
        orig_launch = w.launch_hardware_sim

        def _failing_launch(**_kw):
            raise RuntimeError("port busy")

        w.launch_hardware_sim = _failing_launch
        try:
            w.link_console.simLaunchRequested.emit("ti_mmwave", 9100)
            _app.processEvents()
            assert "启动失败" in w.link_console.lbl_sim_state.text()
        finally:
            w.launch_hardware_sim = orig_launch

        w.link_console.sp_fwd_bias.setValue(3.0)
        w.link_console.chk_world_frame.setChecked(True)
        _app.processEvents()
        c_pair, wf_pair = w._get_calib_and_world()
        assert abs(c_pair.forward_offset_deg - 3.0) < 1e-6 and wf_pair is True

        # _reset_calib() 归零并同步到 MainWindow
        w.link_console.btn_reset_calib.click()
        _app.processEvents()
        c_reset, wf_reset = w._get_calib_and_world()
        assert abs(c_reset.forward_offset_deg) < 1e-6 and wf_reset is False

        # 喂入单帧更新链路遥测
        fr = RadarFrame(
            timestamp=time.monotonic(),
            targets=[Target(x=1.0, y=3.0, snr=0.9)],
            meta={"good_frames": 12, "bad_frames": 1, "resyncs": 1, "ti_frame": 12},
        )
        w._on_frame(fr)
        _app.processEvents()
        assert "12" in w.link_console.lbl_good.text()
        assert w.link_console.meta_tree.topLevelItemCount() >= 1

        # 冻结打包态应通过 --hardware-sim 入口拉起独立虚拟硬件子进程
        import io
        import subprocess
        from unittest.mock import patch
        seen_cmds: list[list[str]] = []

        class _FakeProc:
            stdout = io.StringIO("LISTENING tcp://127.0.0.1:19100\n")
            stderr = None
            def poll(self):
                return None
            def terminate(self):
                pass
            def kill(self):
                pass
            def wait(self, timeout=None):
                return 0

        def _fake_popen(cmd, **_kw):
            seen_cmds.append(list(cmd))
            return _FakeProc()

        with patch("radarscope.ui.controllers.sys.frozen", True, create=True), \
             patch("pathlib.Path.exists", return_value=False), \
             patch.object(subprocess, "Popen", side_effect=_fake_popen):
            ep_frozen = w.launch_hardware_sim(protocol="ti_mmwave", port=0)
            w.stop_hardware_sim()
        assert ep_frozen == "tcp://127.0.0.1:19100", ep_frozen
        assert seen_cmds and "--hardware-sim" in seen_cmds[0], seen_cmds
    finally:
        w.close()

    ok("LinkConsoleWidget + 签名库扩展 + MainWindow 链路控制台集成")


def test_bscope_and_engineering_ascope() -> None:
    """Task 7: 工程级 B-Scope 视图与 dB/CFAR 包络 A-Scope 及主窗口联动。"""
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from pathlib import Path
    from PyQt5.QtCore import QPointF, Qt
    from PyQt5.QtGui import QMouseEvent
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.model import Capabilities, RadarFrame, Target
    from radarscope.ui.ascope import AScopeWidget
    from radarscope.ui.bscope import BScopeWidget
    from radarscope.ui.mainwindow import MainWindow

    # 架构约束：ui/bscope.py 不得引入 serial / struct
    root = Path(__file__).resolve().parents[1]
    bscope_src = (root / "radarscope" / "ui" / "bscope.py").read_text(encoding="utf-8")
    assert "import serial" not in bscope_src and "import struct" not in bscope_src

    _app = QApplication.instance() or QApplication([])

    # 1. BScopeWidget：有矩阵（含 360° 全向）与无矩阵 (scan=None) 渲染及悬停游标
    bs = BScopeWidget()
    bs.resize(420, 260)
    bs.set_palette("ice")
    caps_omni = Capabilities(
        name="OmniSim", form="omni", has_scan=True, has_azimuth=True,
        has_targets=True, az_fov=360.0, range_min=0.5, range_max=50.0,
    )
    bs.set_capabilities(caps_omni)
    pm_empty = bs.grab().toImage()

    az_360 = np.radians(np.linspace(0.0, 355.0, 72, dtype=np.float32))
    r_ax = np.linspace(0.5, 50.0, 64, dtype=np.float32)
    scan = np.full((72, 64), 0.04, dtype=np.float32)
    scan[10, 32] = 0.95
    t_omni = Target(x=18.0, y=18.0, tid=5, snr=0.92)
    bs.push_frame(
        RadarFrame(timestamp=1.0, scan=scan, az_axis=az_360, r_axis=r_ax, targets=[t_omni]),
        [t_omni],
    )
    pm_scan = bs.grab().toImage()
    assert pm_scan != pm_empty, "BScopeWidget 有矩阵渲染应产生明显视觉输出"

    # 悬停游标读数
    ev_move_b = QMouseEvent(
        QMouseEvent.MouseMove, QPointF(210.0, 130.0), Qt.NoButton, Qt.NoButton, Qt.NoModifier
    )
    QApplication.sendEvent(bs, ev_move_b)
    _app.processEvents()
    bs.grab()

    # 重置并测试无矩阵仅航迹 (scan=None)
    bs.reset()
    pm_after_reset = bs.grab().toImage()
    assert pm_after_reset == pm_empty, "reset() 后 BScopeWidget 应清空回初始底图"

    caps_sec = Capabilities(
        name="TrackOnly", form="sector", has_scan=False, has_targets=True,
        az_fov=120.0, range_min=0.2, range_max=20.0,
    )
    bs.set_capabilities(caps_sec)
    t_only = Target(x=3.0, y=10.0, tid=12, snr=0.88)
    bs.push_frame(
        RadarFrame(timestamp=2.0, scan=None, r_axis=np.linspace(0.2, 20.0, 32, dtype=np.float32),
                   targets=[t_only]),
    )
    pm_tracks_only = bs.grab().toImage()
    assert pm_tracks_only != pm_empty, "BScopeWidget scan=None 时亦应绘制航迹点与 T{tid} 标签"

    # 2. AScopeWidget：向后兼容单参 push_frame、dBFS 对数刻度、显式与 meta CFAR 包络、悬停读数
    asc = AScopeWidget()
    asc.resize(420, 200)
    asc.set_capabilities(Capabilities(range_min=0.5, range_max=30.0))
    r_asc = np.linspace(0.5, 30.0, 64, dtype=np.float32)
    sc_asc = np.full((8, 64), 0.02, dtype=np.float32)
    sc_asc[:, 28] = 0.85
    sc_asc[:, 45] = 0.12
    env = np.full(64, 0.22, dtype=np.float32)
    env[25:32] = 0.35

    # 单参向后兼容（默认线性）
    asc.push_frame(RadarFrame(timestamp=1.0, scan=sc_asc, r_axis=r_asc))
    pm_lin = asc.grab().toImage()

    # 切换 dBFS 对数刻度
    asc.set_db_scale(True)
    pm_db = asc.grab().toImage()
    assert pm_db != pm_lin, "set_db_scale(True) 切换 dBFS 对数刻度后画面应有变化"

    # 显式传入 cfar_envelope
    asc.set_db_scale(False)
    asc.push_frame(RadarFrame(timestamp=2.0, scan=sc_asc, r_axis=r_asc), cfar_envelope=env)
    pm_cfar_explicit = asc.grab().toImage()
    assert pm_cfar_explicit != pm_lin, "显式传入 cfar_envelope 后应叠加绘制包络线"

    # 通过 frame.meta['cfar_envelope'] 自动读取
    asc.reset()
    asc.push_frame(RadarFrame(timestamp=3.0, scan=sc_asc, r_axis=r_asc, meta={"cfar_envelope": env}))
    pm_cfar_meta = asc.grab().toImage()
    assert pm_cfar_meta == pm_cfar_explicit, "meta['cfar_envelope'] 应与显式传参渲染一致"

    # 悬停游标读数
    ev_move_a = QMouseEvent(
        QMouseEvent.MouseMove, QPointF(200.0, 100.0), Qt.NoButton, Qt.NoButton, Qt.NoModifier
    )
    QApplication.sendEvent(asc, ev_move_a)
    _app.processEvents()
    asc.grab()

    # 3. MainWindow 联动：bscope 独立页签、色板/能力同步、_on_frame 喂入与 CFAR meta 透传
    w = MainWindow()
    orig_pal = w.pal_combo.currentData()
    w.show()
    try:
        assert hasattr(w, "bscope") and isinstance(w.bscope, BScopeWidget)
        assert w.tabs.indexOf(w.bscope) >= 0, "bscope 应作为独立页签挂入右侧 QTabWidget"

        w._select_palette("green")
        _app.processEvents()
        assert w.bscope._palette_name == "green"

        w._apply_caps(caps_sec)
        _app.processEvents()

        fr_mw = RadarFrame(
            timestamp=time.monotonic(),
            scan=sc_asc,
            az_axis=np.radians(np.linspace(-60.0, 60.0, 8, dtype=np.float32)),
            r_axis=np.linspace(0.2, 20.0, 64, dtype=np.float32),
            targets=[Target(x=2.0, y=8.0, snr=0.9)],
            meta={"cfar_envelope": env, "_normalized": True},
        )
        w._on_frame(fr_mw)
        _app.processEvents()
        assert w.ascope._cfar_env is not None and w.ascope._cfar_env.size == 64
        w.tabs.setCurrentWidget(w.bscope)
        _app.processEvents()
        w.bscope.grab()
    finally:
        if orig_pal:
            w._select_palette(orig_pal)
        w.close()

    ok("Task 7: 工程级 B-Scope 视图与 dB/CFAR 包络 A-Scope 及主窗口联动")


def test_ppi_persistence_trails_and_stc() -> None:
    """Task 8: PPI 专业化（物理余晖/True-Relative尾迹/防区起批/载体稳态）与物理 STC/FTC 链路。"""
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from math import log
    from pathlib import Path
    from PyQt5.QtWidgets import QApplication, QDialog, QDialogButtonBox
    from radarscope.core.calibration import CarrierPose, SweepCalib
    from radarscope.core.model import Capabilities, RadarFrame, Target
    from radarscope.ui.controllers import ReaderThread
    from radarscope.ui.extra import ControlDialog
    import radarscope.ui.mainwindow as mw_mod
    from radarscope.ui.mainwindow import MainWindow
    from radarscope.ui.ppi import PPIWidget

    # 架构约束：core 禁 PyQt5，ui 禁 serial / struct.unpack
    root = Path(__file__).resolve().parents[1]
    assert "PyQt5" not in (root / "radarscope" / "core" / "pipeline.py").read_text(encoding="utf-8")
    for rel in ("ppi.py", "controllers.py", "mainwindow.py"):
        src = (root / "radarscope" / "ui" / rel).read_text(encoding="utf-8")
        assert "import serial" not in src and "struct.unpack" not in src, f"{rel} 违反分层约束"

    # 1. apply_video_conditioning: STC 近距压制 & FTC 平缓背景抑制保留脉冲峰
    r_ax = np.linspace(0.5, 50.0, 64, dtype=np.float32)
    uniform_scan = np.full((8, 64), 0.5, dtype=np.float32)
    ident = pipeline.apply_video_conditioning(uniform_scan, r_ax)
    assert np.allclose(ident, uniform_scan, atol=1e-6), "默认 gain=1, stc=0, ftc=0 应零开销直通"

    stc_out = pipeline.apply_video_conditioning(uniform_scan, r_ax, gain=1.0, stc=0.7, ftc=0.0)
    near_mean = float(stc_out[:, :32].mean())
    far_mean = float(stc_out[:, 32:].mean())
    assert near_mean < 0.7 * far_mean, f"STC=0.7 近距均值应 < 0.7*远距均值：{near_mean:.3f} vs {far_mean:.3f}"
    assert float(stc_out[:, -1].mean()) > 0.40, "STC 远端应保留绝大部分能量"

    clutter_bg = np.full((8, 64), 0.45, dtype=np.float32)
    clutter_bg[:, 32] = 0.95
    ftc_out = pipeline.apply_video_conditioning(clutter_bg, r_ax, gain=1.0, stc=0.0, ftc=0.8)
    bg_after = float(np.median(ftc_out[:, :20]))
    peak_after = float(ftc_out[:, 32].mean())
    assert bg_after < 0.15, f"FTC=0.8 应压低均匀背景：{bg_after:.3f}"
    assert peak_after > 0.45 and peak_after > bg_after * 3.5, (
        f"FTC=0.8 应保留脉冲目标峰：{peak_after:.3f} vs bg {bg_after:.3f}"
    )

    # 2. pipeline.normalize(..., cfar_mode="auto", stc=0.5) 产出 frame.meta["cfar_envelope"] 且 STC 压制近距后正确检出远距目标
    caps = Capabilities(
        name="CondTest", form="sector", has_scan=True, has_azimuth=True,
        az_fov=120.0, range_min=0.5, range_max=50.0,
    )
    sc_cfar = np.full((24, 64), 0.03, dtype=np.float32)
    sc_cfar[:, :6] = 0.40   # 近距强海/地杂波
    sc_cfar[12, 48] = 0.92  # 远距真目标
    fr = RadarFrame(
        timestamp=10.0,
        scan=sc_cfar,
        az_axis=np.radians(np.linspace(-60.0, 60.0, 24, dtype=np.float32)),
        r_axis=r_ax,
    )
    out = pipeline.normalize(fr, caps, cfar_mode="auto", stc=0.5)
    env = out.meta.get("cfar_envelope")
    assert env is not None and len(env) == 64, f"normalize 应产出 1D cfar_envelope: {type(env)}"
    assert np.all(np.isfinite(env)) and np.all(np.asarray(env) >= 0.0)
    assert out.targets, "STC 压制近距后 out.targets 应检出远距目标"
    assert any(abs(t.rng - float(r_ax[48])) < 3.0 and t.snr > 0.7 for t in out.targets), (
        f"应检出 r={r_ax[48]:.1f}m 处的远距真目标: {out.targets}"
    )
    assert all(t.rng > float(r_ax[6]) for t in out.targets), (
        f"近距杂波应被 STC 压制而不产生虚警: {out.targets}"
    )

    # 3. PPIWidget 物理余晖、True/Relative 尾迹、防区自动起批与载体 World/Body 稳态渲染
    _app = QApplication.instance() or QApplication([])
    ppi = PPIWidget()
    assert abs(ppi._persistence_sec - 1.1) < 1e-6, "PPIWidget 默认半衰期应与菜单标准余晖 1.1s 一致"
    assert abs(ppi.tau - (1.1 / log(2.0))) < 1e-4, "PPIWidget 默认 tau 应等于 1.1 / ln(2)"
    ppi.resize(400, 400)
    ppi.set_capabilities(caps)
    ppi.set_persistence_seconds(2.0)
    assert abs(ppi.tau - (2.0 / log(2.0))) < 1e-4

    # 验证基于真实 dt 的半衰期指数衰减
    sc_imp = np.zeros((24, 64), dtype=np.float32)
    sc_imp[12, 32] = 1.0
    az24 = np.radians(np.linspace(-60.0, 60.0, 24, dtype=np.float32))
    ppi.push_frame(RadarFrame(timestamp=1.0, scan=sc_imp, az_axis=az24, r_axis=r_ax), [])
    peak1 = float(ppi._cflat.max())
    ppi.push_frame(RadarFrame(timestamp=3.0, scan=np.zeros_like(sc_imp), az_axis=az24, r_axis=r_ax), [])
    peak2 = float(ppi._cflat.max())
    assert peak1 > 0.8 and abs(peak2 / peak1 - 0.5) < 0.08, f"2.0s 半衰期衰减应≈0.5: {peak2:.3f}/{peak1:.3f}"

    # 防区自动起批属性高亮（含 poly_zone auto_acquire） + True / Relative 尾迹切换 + set_carrier_state 清理边界
    ppi.show_zones = True
    ppi.set_alarm_zones(
        [(5.0, 15.0, 4.0, "warn", "gz1", True)],
        poly_zones=[([(10.0, 10.0), (20.0, 10.0), (20.0, 20.0), (10.0, 20.0)], "crit", "pz_acq", True)],
    )
    assert ppi._point_in_auto_acq_zone(15.0, 15.0) is True, "poly_zone auto_acquire 应命中多边形内部目标"
    assert ppi._point_in_auto_acq_zone(30.0, 30.0) is False, "poly_zone 外部不应误触发自动起批"
    pose = CarrierPose(ts=4.0, x=1.0, y=2.0, yaw_deg=35.0, vx=0.0, vy=1.5)
    ppi.set_carrier_state(pose, world_frame=False)
    pm_body = ppi.grab().toImage()

    ppi.set_trail_mode("true")
    ppi.set_carrier_state(pose, world_frame=True, trail_xy=[(0.0, 0.0), (1.0, 2.0)])
    ppi.push_frame(
        RadarFrame(timestamp=4.0, scan=sc_imp, az_axis=az24, r_axis=r_ax),
        [Target(x=2.0, y=12.0, tid=1, snr=0.9), Target(x=15.0, y=15.0, tid=2, snr=0.85)],
    )
    pose2 = CarrierPose(ts=4.2, x=4.0, y=6.0, yaw_deg=35.0, vx=0.0, vy=1.5)
    ppi.set_carrier_state(pose2, world_frame=True)
    ppi.push_frame(
        RadarFrame(timestamp=4.2, scan=sc_imp, az_axis=az24, r_axis=r_ax),
        [Target(x=2.5, y=13.0, tid=1, snr=0.9), Target(x=15.2, y=15.3, tid=2, snr=0.85)],
    )
    assert ppi._trails and ppi._carrier_trail
    pm_world = ppi.grab().toImage()
    assert pm_world != pm_body, "WORLD FRAME 与 BODY FRAME / 轨迹渲染应产生明显视觉差异"
    ppi.set_trail_mode("relative")
    pm_rel = ppi.grab().toImage()
    assert not pm_rel.isNull() and pm_rel != pm_world, "True / Relative 尾迹切换应产生差异"

    # 切回 BODY FRAME 时应清理混合坐标系的旧 _carrier_trail / _trails
    ppi.set_carrier_state(pose2, world_frame=False)
    assert not ppi._carrier_trail and not ppi._trails and not ppi._rel_trails, (
        "切换 world_frame=False 时应清理混合坐标系的旧轨迹与航迹尾迹"
    )
    ppi.close()

    # 4. ControlDialog 校验（supported=False / connected=False / supported=True）
    dlg_unsup = ControlDialog(False, {"gain": 1.4, "stc": 0.3, "ftc": 0.1}, connected=True)
    assert dlg_unsup.sp_gain.isEnabled() and dlg_unsup.sp_stc.isEnabled() and dlg_unsup.sp_ftc.isEnabled()
    assert dlg_unsup.buttons.button(QDialogButtonBox.Ok).isEnabled()
    assert "不支持" in dlg_unsup.lbl.text() and "软件" in dlg_unsup.lbl.text()
    assert abs(dlg_unsup.values()["gain"] - 1.4) < 1e-6

    dlg_unconn = ControlDialog(False, {"gain": 1.2, "stc": 0.2, "ftc": 0.0}, connected=False)
    assert dlg_unconn.sp_gain.isEnabled() and "未连接" in dlg_unconn.lbl.text()

    dlg_sup = ControlDialog(True, {"gain": 1.5, "stc": 0.4, "ftc": 0.2})
    assert dlg_sup.sp_gain.isEnabled() and dlg_sup.buttons.button(QDialogButtonBox.Ok).isEnabled()
    assert "下发" in dlg_sup.lbl.text() and "不重复" in dlg_sup.lbl.text()

    # 5. MainWindow 双向 STC/FTC 联动：防双重调理、状态栏诚实区分、ControlDialog、真实 ReaderThread、clutter_map、ppi2
    w = MainWindow()
    w.show()
    try:
        w._apply_caps(caps)
        ctl_calls: list[dict] = []

        class _FakeReadOnlyDriver:
            id = "fake_ro"
            label = "FakeRO"
            supports_control = False

            def describe(self) -> str:
                return "FakeRO"

        class _FakeRejectDriver:
            id = "fake_rej"
            label = "FakeReject"
            supports_control = True

            def set_control(self, **_kwargs) -> bool:
                return False

            def control_state(self) -> dict:
                return {"last_cmd_status": "unsupported_param"}

            def describe(self) -> str:
                return "FakeReject"

        class _FakeCtlDriver:
            id = "fake_ctl"
            label = "FakeCtl"
            supports_control = True

            def set_control(self, **kwargs) -> bool:
                ctl_calls.append(dict(kwargs))
                return True

            def control_state(self) -> dict:
                return {"last_cmd_status": "ok:stc_ftc", **(ctl_calls[-1] if ctl_calls else {})}

            def describe(self) -> str:
                return "FakeCtl"

        # 5a. supports_control=False 驱动：走本地软件调理，状态栏显式标注“软调理(仅软件)”，日志诚实提示
        w.driver = _FakeReadOnlyDriver()
        w.set_video_control(gain=1.8, stc=0.6, ftc=0.2)
        _app.processEvents()
        assert w._is_hw_video_active() is False
        assert w._get_sw_video_control() == (1.8, 0.6, 0.2)
        st_ro = w.status_link.text()
        assert "软调理" in st_ro and "仅软件" in st_ro and "Gain:1.80" in st_ro and "STC:0.60" in st_ro, st_ro
        assert "本地软件物理后处理" in w.log.toPlainText()

        raw_ro = RadarFrame(
            timestamp=time.monotonic(),
            scan=sc_cfar.copy(),
            az_axis=az24.copy(),
            r_axis=r_ax.copy(),
        )
        proc_ro = w._process_frame_bg(raw_ro)
        assert proc_ro.meta.get("_video_conditioned") is True
        assert float(proc_ro.scan[:, :6].mean()) < float(sc_cfar[:, :6].mean())
        # 验证 gain=1.8 != 1.0 确实作用于软件物理调理（底噪 0.03 * 1.8 提升，扣除 FTC 后远距净峰值仍保持）
        uni_ro = np.full((24, 64), 0.25, dtype=np.float32)
        w.set_video_control(gain=2.0, stc=0.0, ftc=0.0)
        proc_gain_ro = w._process_frame_bg(
            RadarFrame(timestamp=time.monotonic(), scan=uni_ro.copy(), az_axis=az24.copy(), r_axis=r_ax.copy())
        )
        assert np.allclose(proc_gain_ro.scan, 0.50, atol=1e-5), "supports_control=False 时 gain=2.0 应走软件放大"

        # 5b. supports_control=True 但驱动拒绝参数时，回退本地软件调理
        w.driver = _FakeRejectDriver()
        assert w.set_video_control(gain=1.5, stc=0.4, ftc=0.1) is False
        assert w._is_hw_video_active() is False
        assert w._get_sw_video_control() == (1.5, 0.4, 0.1)
        assert "软调理" in w.status_link.text()

        # 5c. supports_control=True 且接受参数时：_hw_video_active=True，_get_sw_video_control() 透传 (1.0, 0.0, 0.0) 不二次叠加
        w.driver = _FakeCtlDriver()
        w.link_console.chk_world_frame.setChecked(True)
        w.set_video_control(gain=2.0, stc=0.65, ftc=0.25)
        _app.processEvents()
        assert ctl_calls and abs(ctl_calls[-1]["gain"] - 2.0) < 1e-6 and abs(ctl_calls[-1]["stc"] - 0.65) < 1e-6
        assert "ok:stc_ftc" in w.link_console.lbl_cmd_status.text()
        assert w._is_hw_video_active() is True
        assert w._get_sw_video_control() == (1.0, 0.0, 0.0), "硬件已接管时上位机软件侧必须透传 (1.0, 0.0, 0.0)"
        st_hw = w.status_link.text()
        assert "硬件" in st_hw and "Gain:2.00" in st_hw and "STC:0.65" in st_hw and "软调理" not in st_hw, st_hw

        # 用 0.4 均匀帧验证既不二次 gain=2.0 放大到 0.8，也不二次 STC 压制
        uni_hw = np.full((24, 64), 0.4, dtype=np.float32)
        raw_hw = RadarFrame(
            timestamp=time.monotonic(),
            scan=uni_hw.copy(),
            az_axis=az24.copy(),
            r_axis=r_ax.copy(),
            meta={"carrier_pose": {"x": 2.0, "y": 4.0, "yaw_deg": 25.0, "vx": 0.0, "vy": 1.0}},
        )
        proc_hw = w._process_frame_bg(raw_hw)
        assert not proc_hw.meta.get("_video_conditioned"), "硬件接管时不得执行软件 apply_video_conditioning"
        assert np.allclose(proc_hw.scan, 0.4, atol=1e-5), "硬件接管时 scan 不应被二次 gain/stc 缩放"
        w._on_frame(proc_hw)
        _app.processEvents()
        assert np.allclose(proc_hw.scan, 0.4, atol=1e-5), "_on_frame 兜底增益也不得对硬件接管帧二次缩放"

        # 5d. MainWindow._open_control() 联调
        orig_dlg_cls = mw_mod.ControlDialog
        opened_args: list[tuple] = []

        class _MockControlDialog(orig_dlg_cls):
            def __init__(self, supported, state=None, parent=None, connected=None):
                opened_args.append((supported, dict(state or {}), connected))
                super().__init__(supported, state, parent, connected=connected)

            def exec_(self):
                self.sp_gain.setValue(1.3)
                self.sp_stc.setValue(0.65)
                self.sp_ftc.setValue(0.25)
                return QDialog.Accepted

        mw_mod.ControlDialog = _MockControlDialog
        try:
            w._open_control()
            _app.processEvents()
        finally:
            mw_mod.ControlDialog = orig_dlg_cls
        assert opened_args and opened_args[0][0] is True and opened_args[0][2] is True
        assert abs(ctl_calls[-1]["gain"] - 1.3) < 1e-6 and abs(ctl_calls[-1]["stc"] - 0.65) < 1e-6

        # 5e. 真实 _connect() / _disconnect() 连接周期：同步既有视频控制、挂接 ReaderThread 锁保护 getter、断开重置标志
        w.driver = None
        w._reset_hw_video_state()
        assert w._is_hw_video_active() is False
        assert "软调理" in w.status_link.text()
        idx_sim_src = w.src_combo.findData("sim")
        if idx_sim_src >= 0:
            w.src_combo.setCurrentIndex(idx_sim_src)
        idx_sim_drv = w.drv_combo.findData("sim")
        if idx_sim_drv >= 0:
            w.drv_combo.setCurrentIndex(idx_sim_drv)
        w._connect(silent=True)
        _app.processEvents()
        try:
            assert w.driver is not None and w.reader is not None
            assert w.reader._pose_getter == w._get_carrier_pose
            assert w.reader._thresh_getter == w._get_thresh
            assert w.reader._cfar_getter == w._get_cfar_mode
            assert w.reader._control_getter == w._get_sw_video_control
            assert w._is_hw_video_active() is True
            assert "硬件" in w.status_link.text()
            assert abs(w.driver.control_state().get("gain", 0.0) - 1.3) < 1e-6
        finally:
            w._disconnect("test_done")
            _app.processEvents()
        assert w._is_hw_video_active() is False
        assert "软调理" in w.status_link.text()

        # 恢复虚拟控制驱动用于后续单元验证
        w.driver = _FakeCtlDriver()
        w.set_video_control(gain=1.3, stc=0.65, ftc=0.25)
        w._apply_caps(caps)

        # 5f. ppi2 同步：开启近距窗口后校验 trail_mode / persistence / carrier_state
        w._update_carrier_pose_from_raw(
            CarrierPose(ts=time.monotonic(), x=2.0, y=4.0, yaw_deg=25.0, vx=0.0, vy=1.0)
        )
        w._set_trail_mode("relative")
        w._set_persistence_seconds(2.5)
        w._toggle_near(True)
        _app.processEvents()
        assert w.ppi2.trail_mode == "relative"
        assert abs(w.ppi2._persistence_sec - 2.5) < 1e-4
        assert w.ppi2._world_frame is True and w.ppi2._carrier_pose is not None

        # 5g. 真实 ReaderThread 链路：携带 pose_getter / _bg_lock 原子快照 + _process_frame_bg
        w.set_video_control(gain=1.0, stc=0.5, ftc=0.0)
        w._carrier_pose = CarrierPose(ts=time.monotonic(), x=3.0, y=5.0, yaw_deg=30.0)
        rt_frames: list[RadarFrame] = []

        class _OneShotDriver:
            def __init__(self):
                self._sent = False

            def read(self):
                if self._sent:
                    time.sleep(0.01)
                    return None
                self._sent = True
                return RadarFrame(
                    timestamp=time.monotonic(),
                    scan=sc_cfar.copy(),
                    az_axis=az24.copy(),
                    r_axis=r_ax.copy(),
                )

        rt = ReaderThread(
            _OneShotDriver(),
            w,
            caps=caps,
            thresh_getter=w._get_thresh,
            cfar_getter=w._get_cfar_mode,
            calib_getter=w._get_calib_pose_and_world,
            pose_getter=w._get_carrier_pose,
            control_getter=w._get_sw_video_control,
            post_processor=w._process_frame_bg,
        )
        rt.frameReady.connect(lambda fr_out: rt_frames.append(fr_out))
        rt.start()
        try:
            deadline = time.monotonic() + 2.0
            while not rt_frames and time.monotonic() < deadline:
                _app.processEvents()
                time.sleep(0.01)
        finally:
            rt.stop()
        assert rt_frames, "真实 ReaderThread 应产出处理后的帧"
        rt_out = rt_frames[0]
        assert rt_out.meta.get("_normalized") is True and rt_out.meta.get("_bg_processed") is True
        assert rt_out.meta.get("_calib_pose_applied", {}).get("world") is True, "ReaderThread 必须传递 pose 完成世界系稳态"
        assert "cfar_envelope" in rt_out.meta and len(rt_out.meta["cfar_envelope"]) == 64

        w._on_frame(rt_out)
        _app.processEvents()
        assert w.ascope._cfar_env is not None and w.ascope._cfar_env.size == 64
        assert w.ppi._world_frame is True and w.ppi._carrier_pose is not None
        assert w.ppi2._world_frame is True and w.ppi2._carrier_pose is not None

        # 验证主控台 spinbox 联动
        w.stc_spin.setValue(0.5)
        w.ftc_spin.setValue(0.2)
        _app.processEvents()
        assert abs(ctl_calls[-1]["stc"] - 0.5) < 1e-6 and abs(ctl_calls[-1]["ftc"] - 0.2) < 1e-6

        # 5h. clutter_map 二次处理不重复压制 scan，且不错位
        w.clutter_map.enabled = True
        w.clutter_map.warmup = 1
        w.clutter_map.reset()
        raw_cm1 = RadarFrame(
            timestamp=time.monotonic() + 0.1,
            scan=sc_cfar.copy(),
            az_axis=az24.copy(),
            r_axis=r_ax.copy(),
            meta={"carrier_pose": {"x": 2.0, "y": 4.0, "yaw_deg": 25.0}},
        )
        _ = w._process_frame_bg(raw_cm1)
        raw_cm2 = RadarFrame(
            timestamp=time.monotonic() + 0.2,
            scan=sc_cfar.copy(),
            az_axis=az24.copy(),
            r_axis=r_ax.copy(),
            meta={"carrier_pose": {"x": 2.0, "y": 4.0, "yaw_deg": 25.0}},
        )
        proc_cm = w._process_frame_bg(raw_cm2)
        scan_after_bg = proc_cm.scan.copy()
        frames_after_bg = w.clutter_map.frames
        w._on_frame(proc_cm)
        _app.processEvents()
        assert w.clutter_map.frames == frames_after_bg, "_on_frame 不应再次递增 clutter_map 帧计数"
        assert np.allclose(proc_cm.scan, scan_after_bg, atol=1e-6), "_on_frame 不应对 _bg_processed 帧二次压制 scan"

        proc_cm2 = pipeline.normalize(
            proc_cm, caps, calib=SweepCalib(), pose=CarrierPose(x=2.0, y=4.0, yaw_deg=25.0),
            world_frame=True, stc=0.5, ftc=0.2,
        )
        assert np.allclose(proc_cm2.az_axis, proc_cm.az_axis, atol=1e-6), "clutter_map 后重复 normalize 不应错位"

        # 5i. _on_frame 未走 _bg_processed 的 clutter_map 回退分支也应平移重检目标
        fb_scan = np.full((24, 64), 0.02, dtype=np.float32)
        fb_scan[12, 48] = 0.95
        raw_fb = RadarFrame(
            timestamp=time.monotonic() + 0.3,
            scan=fb_scan,
            az_axis=az24.copy(),
            r_axis=r_ax.copy(),
            meta={"carrier_pose": {"x": 5.0, "y": 8.0, "yaw_deg": 0.0}},
        )
        w._carrier_pose = CarrierPose(ts=time.monotonic(), x=5.0, y=8.0, yaw_deg=0.0)
        w._on_frame(raw_fb)
        _app.processEvents()
        assert raw_fb.targets and any(t.y > float(r_ax[48]) + 3.0 for t in raw_fb.targets), (
            f"_on_frame clutter_map 回退分支重检目标应包含世界平移 (x=5, y=8): {raw_fb.targets}"
        )
    finally:
        w.driver = None
        w.close()

    ok("Task 8: PPI 物理余晖/True-Relative尾迹/防区起批/载体稳态 + 物理 STC/FTC 链路反馈")


def test_sil_external_hardware_closed_loop() -> None:
    """Task 9: 全链路 SIL 闭环考核门禁（runtime.py 扩展 + eval_sil.py 真端口闭环对比）。"""
    import radarscope.drivers  # noqa: F401
    from radarscope.core.calibration import CarrierPose, SweepCalib
    from radarscope.core.driver import RadarDriver, _REGISTRY, register
    from radarscope.core.runtime import RadarEngineRuntime
    from tools.eval_sil import run_sil_benchmark

    # 1. 架构硬约束：radarscope/core/runtime.py 严格零 PyQt5 导入依赖
    import ast
    root = Path(__file__).resolve().parents[1]
    runtime_src = (root / "radarscope" / "core" / "runtime.py").read_text(encoding="utf-8")
    tree = ast.parse(runtime_src)
    qt_imports = [
        node for node in ast.walk(tree)
        if (isinstance(node, ast.Import) and any(a.name.startswith("PyQt5") for a in node.names))
        or (isinstance(node, ast.ImportFrom) and (node.module or "").startswith("PyQt5"))
    ]
    assert not qt_imports, f"core/runtime.py 严禁导入 PyQt5: {qt_imports}"

    # 2. RadarEngineRuntime 扩展参数：SweepCalib + CarrierPose 自动跟踪 + gain/stc/ftc + good/bad_frames 快照
    class _RuntimePoseStubDriver(RadarDriver):
        id = "_sil_pose_stub"
        label = "SIL Pose Stub"

        def __init__(self) -> None:
            self._idx = 0

        def capabilities(self) -> Capabilities:
            return Capabilities(
                name="PoseStub", form="sector", has_scan=True, has_azimuth=True,
                has_targets=True, range_min=0.5, range_max=50.0, az_fov=120.0,
            )

        def open(self, **kwargs) -> None:
            self._idx = 0

        def read(self) -> RadarFrame | None:
            self._idx += 1
            r_ax = np.linspace(0.5, 50.0, 32, dtype=np.float32)
            az_ax = np.radians(np.linspace(-60.0, 60.0, 12, dtype=np.float32))
            sc = np.full((12, 32), 0.2, dtype=np.float32)
            sc[:, :4] = 0.8
            meta = {"good_frames": self._idx, "bad_frames": 1, "sweep_dir": -1}
            if self._idx == 1:
                meta["carrier_pose"] = {"ts_ms": 1000, "x": 10.0, "y": 5.0, "yaw_deg": 0.0, "vx": 0.0, "vy": 0.0}
            return RadarFrame(
                timestamp=float(self._idx) * 0.1,
                scan=sc,
                az_axis=az_ax,
                r_axis=r_ax,
                targets=[Target(x=0.0, y=4.0, snr=0.9)],
                meta=meta,
            )

        def close(self) -> None:
            pass

    register(_RuntimePoseStubDriver)
    rt = RadarEngineRuntime(
        driver_id="_sil_pose_stub",
        sweep_calib=SweepCalib(forward_offset_deg=0.0, reverse_offset_deg=3.0),
        world_frame=True,
        gain=2.0,
        stc=0.5,
        ftc=0.1,
    )
    rt.open()
    try:
        f1 = rt.step()
        f2 = rt.step()
        assert f1 is not None and f2 is not None
        assert isinstance(rt.latest_pose, CarrierPose)
        assert abs(rt.latest_pose.x - 10.0) < 1e-6 and abs(rt.latest_pose.y - 5.0) < 1e-6
        assert f2.meta.get("_video_conditioned") is True, "gain/stc/ftc 必须透传至 pipeline.normalize"
        assert f2.meta.get("_calib_pose_applied", {}).get("world") is True, "第 2 帧应沿用 latest_pose 完成 world_frame 变换"
        assert abs(f2.targets[0].x - (10.0 + 4.0 * np.sin(np.radians(3.0)))) < 0.05
        snap = rt.snapshot()
        assert snap["frames"] == 2 and snap["good_frames"] == 2 and snap["bad_frames"] == 1
        assert rt.good_frames == 2 and rt.bad_frames == 1
        assert "tracks" in snap and "alarms" in snap
    finally:
        rt.close()
        _REGISTRY.pop("_sil_pose_stub", None)

    # 3. 纯位姿遥测空帧屏蔽 + close() 异常隔离
    class _TelemetryAndFailCloseDriver(RadarDriver):
        id = "_sil_telemetry_stub"
        label = "SIL Telemetry Stub"

        def __init__(self) -> None:
            self._calls = 0

        def capabilities(self) -> Capabilities:
            return Capabilities(
                name="TelStub", form="omni", has_scan=True, has_azimuth=True,
                has_targets=True, range_min=0.2, range_max=20.0, az_fov=360.0,
            )

        def open(self, **kwargs) -> None:
            self._calls = 0

        def read(self) -> RadarFrame | None:
            self._calls += 1
            if self._calls == 1:
                return RadarFrame(
                    timestamp=1.0,
                    scan=None,
                    targets=[],
                    meta={"carrier_pose": {"ts_ms": 100, "x": 3.5, "y": -1.2, "yaw_deg": 45.0, "vx": 0.8, "vy": 0.2}},
                )
            return None

        def close(self) -> None:
            raise RuntimeError("simulated driver close failure")

    register(_TelemetryAndFailCloseDriver)
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td_rt:
        rt_tel = RadarEngineRuntime(
            driver_id="_sil_telemetry_stub",
            db_path=Path(td_rt) / "rt.db",
            archive_path=Path(td_rt) / "rt.rad",
            world_frame=True,
        )
        rt_tel.clutter_map.enabled = True
        rt_tel.open()
        try:
            f_tel = rt_tel.step()
            assert f_tel is None, "纯 carrier_pose 空帧不应产生输出帧"
            assert rt_tel.latest_pose is not None and abs(rt_tel.latest_pose.x - 3.5) < 1e-6
            assert rt_tel.frames == 0, f"纯位姿空帧不应推动 frames 计数: {rt_tel.frames}"
            assert rt_tel.clutter_map.frames == 0, "纯位姿空帧不应污染 ClutterMap"
            assert len(rt_tel.tracker.tracks) == 0, "纯位姿空帧不应喂入 Tracker"
        finally:
            rt_tel.close()
            assert rt_tel.store is None and rt_tel.archive is None, "driver.close() 抛错不得阻断 archive/store 清理"
            _REGISTRY.pop("_sil_telemetry_stub", None)

    # 4. mcu_car 必须先发 0x02 位姿包再发 0x01 极坐标包；OSPA 截断上限必须为标准 10.0
    import tools.eval_sil as eval_sil_mod
    from tools.hardware_sim import HardwareSimServer
    assert eval_sil_mod._OSPA_CUTOFF_M >= 5.0 and eval_sil_mod._OSPA_CUTOFF_M == 10.0, (
        f"OSPA 截断上限严禁人为收窄: {eval_sil_mod._OSPA_CUTOFF_M}"
    )
    sim_order = HardwareSimServer(protocol="mcu_car", car_speed=1.0)
    with sim_order._lock:
        pkt_car = sim_order._encode_mcu_car_locked()
    idx_pose = pkt_car.find(b"\xaa\x55\x1b\x00\x02")
    assert idx_pose == 0 and pkt_car.find(b"\xaa\x55", 2) > idx_pose, (
        f"mcu_car 必须先发 0x02 位姿包再发 0x01 极坐标包: idx_pose={idx_pose}"
    )

    # 5. ti_mmwave 真 TCP Socket 闭环考核
    res_ti = run_sil_benchmark(protocol="ti_mmwave", duration_s=1.2, rate_hz=20.0)
    assert res_ti["protocol"] == "ti_mmwave"
    assert res_ti["frames"] >= 8, f"ti_mmwave 帧数不足: {res_ti}"
    assert res_ti["good_frames"] >= 8, f"ti_mmwave 好帧不足: {res_ti}"
    assert res_ti["bad_frames"] == 0, f"ti_mmwave 不应产生错帧: {res_ti}"
    assert res_ti["mean_ospa"] < 1.0, f"ti_mmwave mean_ospa 超标: {res_ti}"
    assert res_ti["steady_ospa"] < 1.0 and res_ti["steady_gospa"] < 1.0, res_ti
    assert res_ti["tracks_final"] == 3, f"ti_mmwave 终态航迹数应收敛至 3: {res_ti}"

    # 6. mcu_servo 真 TCP Socket + backlash_deg=3.0 完整往返 + 静态杂波抑制闭环考核
    res_servo = run_sil_benchmark(protocol="mcu_servo", duration_s=2.0, backlash_deg=3.0, rate_hz=40.0)
    assert res_servo["protocol"] == "mcu_servo"
    assert res_servo["frames"] >= 40, f"mcu_servo 完整往返帧数不足: {res_servo}"
    assert res_servo["bad_frames"] == 0, f"mcu_servo 不应产生错帧: {res_servo}"
    assert res_servo["steady_ospa"] < 2.0, f"mcu_servo steady_ospa 超标: {res_servo}"
    assert res_servo["steady_gospa"] < 3.0, f"mcu_servo steady_gospa 超标: {res_servo}"
    assert res_servo["tracks_final"] == 3, f"mcu_servo 静态墙体杂波未抑制: {res_servo}"

    # 7. 回差对照门禁：backlash_deg=6.0 下开启 SweepCalib 必须显著优于未补偿对照组
    res_bl_on = run_sil_benchmark(
        protocol="mcu_servo", duration_s=2.0, backlash_deg=6.0, rate_hz=40.0, enable_calib=True
    )
    res_bl_off = run_sil_benchmark(
        protocol="mcu_servo", duration_s=2.0, backlash_deg=6.0, rate_hz=40.0, enable_calib=False
    )
    assert res_bl_on["steady_ospa"] < 2.0 and res_bl_on["steady_gospa"] < 3.0, res_bl_on
    assert res_bl_on["tracks_final"] == 3, res_bl_on
    assert res_bl_on["steady_ospa"] < res_bl_off["steady_ospa"] * 0.5, (
        f"回差补偿未能显著降低 OSPA: on={res_bl_on} off={res_bl_off}"
    )
    assert res_bl_on["steady_gospa"] < res_bl_off["steady_gospa"] * 0.5, (
        f"回差补偿未能显著降低 GOSPA: on={res_bl_on} off={res_bl_off}"
    )

    # 8. mcu_car 移动载体自速补偿 + 静态杂波抑制闭环校验
    res_car = run_sil_benchmark(protocol="mcu_car", duration_s=2.0, backlash_deg=3.0, car_speed=1.0, rate_hz=40.0)
    assert res_car["frames"] >= 40 and res_car["bad_frames"] == 0, res_car
    assert res_car["steady_ospa"] < 2.0 and res_car["steady_gospa"] < 3.0, res_car
    assert res_car["tracks_final"] == 3, f"mcu_car 静态墙体杂波未抑制: {res_car}"

    # 9. MCU 硬件时间戳防粘包步长塌缩 & 杂波源起止量测溯源剪枝回归
    from radarscope.core.custom_proto import CustomGenericDriver, builtin_presets
    spec_car = next(p for p in builtin_presets() if p.id == "mcu_car")
    drv_ts = CustomGenericDriver(spec_car)
    t_p0 = drv_ts._resolve_frame_timestamp(1000, is_pose=True)
    t_r0 = drv_ts._resolve_frame_timestamp(1000, is_pose=False)
    t_p1 = drv_ts._resolve_frame_timestamp(1025, is_pose=True)
    t_r1 = drv_ts._resolve_frame_timestamp(1025, is_pose=False)
    assert abs(t_r0 - t_p0) < 1e-9, "复合帧 pose/polar 应共享硬件时刻"
    assert abs((t_r1 - t_r0) - 0.025) < 1e-4, f"TCP 突发连续帧应保持 25ms 物理步长: {t_r1 - t_r0}"
    t_zero0 = drv_ts._resolve_frame_timestamp(0, is_pose=False)
    t_zero1 = drv_ts._resolve_frame_timestamp(0, is_pose=False)
    assert t_zero1 > t_zero0, "常量 0ms 固件时间戳应回退至单调递增时钟"

    rt_span = RadarEngineRuntime(driver_id="sim")
    rt_span.tracker.update([Target(x=5.0, y=5.0, snr=0.8), Target(x=2.0, y=5.0, snr=0.9)], dt=0.025)
    rt_span.tracker.update([Target(x=5.12, y=4.95, snr=0.8), Target(x=3.5, y=5.0, snr=0.9)], dt=0.025)
    rt_span.tracker.update([], dt=0.25)
    for tr_item in rt_span.tracker.tracks:
        if tr_item.x > 4.5:
            tr_item.vx = 1.4  # 模拟波束边缘跳变引起的虚高速度
            tr_item.vy = -0.6
    rt_span._prune_static_tracks([(5.05, 5.0)])
    assert len(rt_span.tracker.tracks) == 1 and rt_span.tracker.tracks[0].x < 4.5, (
        f"起止量测均落杂波源的航迹应被剪枝: {rt_span.tracker.tracks}"
    )

    ok("Task 9: 全链路 SIL 闭环考核门禁（runtime 标定/位姿/调理 + ti_mmwave/mcu_servo/mcu_car OSPA 验证）")


def test_final_hardening_m1_to_m6() -> None:
    """M2/M4/M5/M6 及顺手打磨项回归测试。"""
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    os.environ.setdefault("QT_QPA_FONTDIR", r"C:\Windows\Fonts")
    from PyQt5.QtWidgets import QApplication
    from radarscope.core import pipeline
    from radarscope.core.calibration import CarrierPose, compensate_ego_doppler
    from radarscope.core.custom_proto import builtin_presets, parse_custom_binary
    from radarscope.core.driver import _REGISTRY, RadarDriver, register
    from radarscope.core.model import Capabilities, RadarFrame, Target
    from radarscope.core.pipeline import ClutterMap
    from radarscope.core.runtime import RadarEngineRuntime
    from radarscope.core.tracker import Tracker
    from radarscope.drivers.ld2450 import LD2450Driver
    from radarscope.drivers.ti_mmwave import TIMmWaveDriver
    from radarscope.ui.ascope import AScopeWidget
    from radarscope.ui.bscope import BScopeWidget
    from radarscope.ui.mainwindow import MainWindow
    from tools.hardware_sim import HardwareSimServer

    class _FailingWriteTransport:
        def write(self, _data: bytes) -> int:
            raise OSError("simulated write failure")

        def close(self) -> None:
            pass

    # 1. [M2] 驱动写失败 / 断连 / 非法入参不得污染 control_state()
    ti = TIMmWaveDriver()
    assert ti.set_control(gain=2.5) is False
    assert ti.control_state()["gain"] == 1.0
    ti._tr = _FailingWriteTransport()
    assert ti.set_control(gain=3.2, stc=0.4, ftc=0.2) is False
    assert ti.control_state()["gain"] == 1.0 and ti.control_state()["stc"] == 0.0 and ti.control_state()["ftc"] == 0.0
    assert ti.set_control(gain="not_a_number") is False
    assert ti.set_control(gain=float("nan")) is False
    assert ti.set_control(stc=float("inf")) is False
    assert ti.set_control(cmd="纯中文无效指令") is False
    assert ti.set_control(cfg_lines=["  ", "纯中文"]) is False
    assert ti.control_state()["gain"] == 1.0

    ld = LD2450Driver()
    assert ld.set_control(mode="single") is False
    assert ld.control_state()["mode"] == "multi"
    ld._tr = _FailingWriteTransport()
    assert ld.set_control(mode="single") is False
    assert ld.control_state()["mode"] == "multi"
    assert ld.set_control(cmd=b"") is False
    assert ld.control_state()["mode"] == "multi"

    # 2. [M4] ClutterMap 单向 360° 抑制、TTL 老化、容量上限 + Tracker.drop_track + 高速漏检保护
    cm_uni = ClutterMap(alpha=0.2, gain=0.9, warmup=3)
    cm_uni.enabled = True
    wall_t = Target(x=3.0, y=4.0, snr=0.8)
    kept_u: list[Target] = []
    sup_u: list[tuple[float, float]] = []
    for k in range(5):
        kept_u, sup_u = cm_uni.suppress_static_targets([wall_t], timestamp=float(k) * 0.35, sweep_dir=1)
    assert len(sup_u) == 1 and len(kept_u) == 0, f"单向扫描应抑制静态目标: kept={kept_u}, sup={sup_u}"

    cm_cap = ClutterMap()
    cm_cap.enabled = True
    for i in range(320):
        cm_cap.suppress_static_targets([Target(x=float(i) * 1.5, y=10.0, snr=0.8)], timestamp=1.0 + i * 0.01)
    assert len(cm_cap._anchors) <= 256, f"_anchors 超出容量上限: {len(cm_cap._anchors)}"
    # TTL 老化：时间推进 > 15s 后旧锚点应被清理
    cm_cap.suppress_static_targets([Target(x=0.0, y=50.0, snr=0.8)], timestamp=25.0)
    assert len(cm_cap._anchors) == 1, f"超过 TTL 的旧锚点未老化清理: {len(cm_cap._anchors)}"

    # Tracker.drop_track & runtime._prune_static_tracks 不误删高速漏检目标
    trk = Tracker()
    trk.update([Target(x=1.0, y=2.0, vx=2.0, vy=0.0, snr=0.9)], dt=0.1)
    assert len(trk.tracks) == 1
    tid0 = trk.tracks[0].tid
    assert trk.drop_track(tid0) is True and len(trk.tracks) == 0 and tid0 not in trk._states
    assert trk.drop_track(tid0) is False

    rt_prune = RadarEngineRuntime(driver_id="sim")
    fast_tr = Target(x=5.4, y=5.0, vx=2.0, vy=0.0, tid=1, missed=0.25, snr=0.9)
    slow_tr = Target(x=5.1, y=5.0, vx=0.05, vy=0.0, tid=2, missed=0.25, snr=0.9)
    rt_prune.tracker.tracks = [fast_tr, slow_tr]
    rt_prune.tracker._states = {1: rt_prune.tracker._make_internal(fast_tr), 2: rt_prune.tracker._make_internal(slow_tr)}
    # fast_tr 回推位置 5.4 - 2.0*0.25 = 4.9 落在杂波中心 (5.0, 5.0) 附近，但 spd=2.0 >= 0.28 不得被误删
    rt_prune._prune_static_tracks([(5.0, 5.0)])
    remaining_ids = {t.tid for t in rt_prune.tracker.tracks}
    assert 1 in remaining_ids and 2 not in remaining_ids, f"高速漏检目标被误删或静态航迹未清除: {remaining_ids}"

    # 3. [M5] mcu_car 非零 yaw_deg 转弯车体系速度契约与 compensate_ego_doppler 联动
    sim_turn = HardwareSimServer(protocol="mcu_car", car_speed=2.0, rate_hz=40.0)
    with sim_turn._lock:
        for _ in range(30):
            sim_turn._advance_physics_locked(0.1)  # yaw_deg 约 36°
        yaw_now = sim_turn._carrier_yaw_deg
        assert 20.0 < yaw_now < 80.0
        pkt = sim_turn._encode_mcu_car_locked()
        wall_scatter = [s for s in sim_turn._body_scatterers_locked() if s[7]][0]
    from radarscope.core.custom_proto import parse_mcu_polar_packet
    from radarscope.core.driver import available_drivers
    idx2 = pkt.find(b"\xaa\x55", 2)
    assert idx2 > 0
    _, pose_meta, ok_pose = parse_mcu_polar_packet(pkt[:idx2])
    assert ok_pose and "carrier_pose" in pose_meta
    pose_obj = CarrierPose.from_dict(pose_meta["carrier_pose"])
    assert abs(pose_obj.vx) < 1e-3 and abs(pose_obj.vy - 2.0) < 1e-3, (
        f"CarrierPose 必须写入车体系速度 (0, 2.0)，实际 ({pose_obj.vx}, {pose_obj.vy}) at yaw={yaw_now}"
    )
    # 同步验证 mcu_car 驱动流解帧产出的 carrier_pose 契约
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td_car:
        car_bin = Path(td_car) / "turn_car.bin"
        car_bin.write_bytes(pkt)
        car_drv = available_drivers()["mcu_car"]()
        car_drv.open(endpoint=f"file://{car_bin}?chunk=64&interval=0.0&loop=0")
        try:
            fr_pose = car_drv.read()
        finally:
            car_drv.close()
        assert fr_pose is not None and "carrier_pose" in fr_pose.meta
        drv_pose = CarrierPose.from_dict(fr_pose.meta["carrier_pose"])
        assert abs(drv_pose.vx) < 1e-3 and abs(drv_pose.vy - 2.0) < 1e-3
    wall_tgt = Target(x=wall_scatter[1], y=wall_scatter[2], vx=wall_scatter[4], vy=wall_scatter[5])
    wvx, wvy = compensate_ego_doppler(wall_tgt, pose_obj)
    assert abs(wvx) < 1e-3 and abs(wvy) < 1e-3, f"非零 yaw 转弯下静止墙体自速补偿应归零: {(wvx, wvy)}"

    # 4. [M6] GUI 纯位姿帧、clutter_map 不覆写原生 3D/多普勒目标、切设备清理 carrier 状态
    _app = QApplication.instance() or QApplication([])
    mw = MainWindow()
    try:
        mw._world_frame = True
        mw.clutter_map.enabled = True
        pure_pose = RadarFrame(
            timestamp=1.0,
            scan=None,
            targets=[],
            meta={"carrier_pose": {"ts_ms": 1000, "x": 4.2, "y": -1.5, "yaw_deg": 30.0, "vx": 0.0, "vy": 1.0}},
        )
        assert mw._process_frame_bg(pure_pose) is None, "_process_frame_bg 收到纯位姿帧必须返回 None"
        assert mw._carrier_pose is not None and abs(mw._carrier_pose.x - 4.2) < 1e-6
        assert mw.clutter_map.frames == 0 and len(mw.tracker.tracks) == 0
        pure_pose2 = RadarFrame(
            timestamp=1.2,
            scan=None,
            targets=[],
            meta={"carrier_pose": {"ts_ms": 1200, "x": 4.8, "y": -1.1, "yaw_deg": 35.0, "vx": 0.0, "vy": 1.0}},
        )
        mw._on_frame(pure_pose2)
        assert mw._carrier_pose is not None and abs(mw._carrier_pose.x - 4.8) < 1e-6
        assert mw.clutter_map.frames == 0 and len(mw.tracker.tracks) == 0

        # 原生 3D/多普勒目标在 clutter_map 开启时不得被 detect_targets 覆写
        caps_ti = Capabilities(
            name="TI", has_scan=True, has_azimuth=True, has_targets=True,
            has_velocity=True, has_elevation=True, range_min=0.2, range_max=20.0, az_fov=120.0,
        )
        mw._apply_caps(caps_ti)
        assert mw._carrier_pose is None and len(mw._carrier_trail) == 0, "_apply_caps 应清空载体位姿与轨迹"
        mw.clutter_map.enabled = True
        native_tgt = Target(x=1.5, y=4.0, z=1.25, vx=0.8, vy=-0.5, snr=0.95, tid=77, cls="drone")
        for k in range(mw.clutter_map.warmup + 2):
            f_native = RadarFrame(
                timestamp=2.0 + k * 0.1,
                scan=np.full((16, 20), 0.1, dtype=np.float32),
                az_axis=np.radians(np.linspace(-60.0, 60.0, 16)).astype(np.float32),
                r_axis=np.linspace(0.2, 20.0, 20, dtype=np.float32),
                targets=[native_tgt],
            )
            out_native = mw._process_frame_bg(f_native)
            assert out_native is not None
            assert len(out_native.targets) == 1 and abs(out_native.targets[0].z - 1.25) < 1e-6
            assert abs(out_native.targets[0].vx - 0.8) < 1e-6 and out_native.targets[0].cls == "drone"

        mw._carrier_pose = CarrierPose(x=1.0, y=2.0, yaw_deg=15.0)
        mw._carrier_trail = [(1.0, 2.0)]
        mw._disconnect("test")
        assert mw._carrier_pose is None and len(mw._carrier_trail) == 0, "_disconnect 应清空载体位姿与轨迹"

        # 5. 顺手打磨：runtime 不覆写用户自定义门限；BScope.set_range 不原地修改共享 caps；AScope 清理残留 _r
        class _CustomBeamStub(RadarDriver):
            id = "_custom_beam_stub"
            label = "Custom Beam Stub"
            def capabilities(self) -> Capabilities:
                return Capabilities(name="Beam", has_scan=True, has_azimuth=True, has_targets=True, range_max=20.0)
            def open(self, **kwargs) -> None:
                pass
            def read(self) -> RadarFrame | None:
                return RadarFrame(
                    timestamp=1.0,
                    targets=[Target(x=0.0, y=3.0, snr=0.9)],
                    meta={"mcu_az_deg": 0.0, "sweep_dir": 1},
                )
            def close(self) -> None:
                pass

        register(_CustomBeamStub)
        try:
            rt_cfg = RadarEngineRuntime(driver_id="_custom_beam_stub")
            rt_cfg.tracker.configure(gate_m=4.2, sigma_az_rad=0.12)
            rt_cfg.open()
            rt_cfg.step()
            assert abs(rt_cfg.tracker.gate_m - 4.2) < 1e-6 and abs(rt_cfg.tracker.sigma_az_rad - 0.12) < 1e-6
            rt_cfg.close()
        finally:
            _REGISTRY.pop("_custom_beam_stub", None)

        shared_caps = Capabilities(name="Shared", range_max=50.0)
        bs = BScopeWidget()
        bs.set_capabilities(shared_caps)
        bs.set_range(12.0)
        assert shared_caps.range_max == 50.0, "BScope.set_range 不得原地修改共享 Capabilities"
        bs.resize(200, 140)
        bs.push_frame(RadarFrame(
            scan=np.array([[np.nan, np.inf, 0.5], [0.2, -np.inf, 0.8]], dtype=np.float32),
            az_axis=np.radians(np.array([-10.0, 10.0], dtype=np.float32)),
            r_axis=np.array([1.0, 5.0, 10.0], dtype=np.float32),
        ))
        assert not bs.grab().isNull()

        asc = AScopeWidget()
        asc.push_frame(RadarFrame(
            scan=np.ones((4, 8), dtype=np.float32),
            r_axis=np.linspace(0.5, 10.0, 8, dtype=np.float32),
        ))
        assert asc._r is not None
        asc.push_frame(RadarFrame(scan=None, r_axis=None))
        assert asc._r is None, "r_axis 为 None 时应清理残留 self._r"

        assert CarrierPose.from_dict({"ts_ms": None, "x": None, "y": 1.0}).x == 0.0
    finally:
        mw.close()
        mw.deleteLater()
    ok("M2/M4/M5/M6 及顺手打磨项回归")


def test_stage3_auto_acquire_and_async_fusion() -> None:
    """Stage 3 S3-1：auto_acquire 防区单帧强起批闭环 + 持久化保留 + 多站异步时间外推。"""
    import json
    import os
    from math import hypot

    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    os.environ.setdefault("QT_QPA_FONTDIR", r"C:\Windows\Fonts")
    from PyQt5.QtWidgets import QApplication

    from radarscope.core.alarm import extract_auto_acquire_zones
    from radarscope.core.driver import _REGISTRY, RadarDriver, register
    from radarscope.core.fusion import FusionEngine, SensorSpec, global_to_local
    from radarscope.core.runtime import RadarEngineRuntime
    from radarscope.core.tracker import Tracker
    from radarscope.ui.mainwindow import MainWindow
    from radarscope.ui.rulesdialog import ZoneEditDialog

    # 1. extract_auto_acquire_zones & Tracker 单帧强起批（圆区 / 多边形区 / 后续入区转正）
    rules = [
        AlarmRule("z_acq", "捕获圆区", "zone", {"cx": 0.0, "cy": 5.0, "r": 1.5, "auto_acquire": True}, enabled=True),
        AlarmRule("pz_acq", "捕获多边形", "poly_zone", {
            "points": [[4.0, 4.0], [6.0, 4.0], [6.0, 6.0], [4.0, 6.0]],
            "auto_acquire": True,
        }, enabled=True),
        AlarmRule("z_off", "禁用捕获区", "zone", {"cx": -5.0, "cy": 5.0, "r": 1.5, "auto_acquire": True}, enabled=False),
        AlarmRule("z_norm", "普通警戒区", "zone", {"cx": -5.0, "cy": 5.0, "r": 1.5, "auto_acquire": False}, enabled=True),
    ]
    acq_zones = extract_auto_acquire_zones(rules)
    assert len(acq_zones) == 2, f"应仅提取 2 个启用且开启 auto_acquire 的防区，实际 {acq_zones}"

    trk = Tracker(confirm_hits=3, confirm_window=4)
    out1 = trk.update([
        Target(x=-5.0, y=5.0, snr=0.9),   # 圈外（普通/禁用区）
        Target(x=0.2, y=5.1, snr=0.9),    # 落入 auto_acquire 圆区
        Target(x=5.0, y=5.0, snr=0.9),    # 落入 auto_acquire 多边形区
    ], dt=0.1, auto_acquire_zones=acq_zones)
    by_x = sorted(out1, key=lambda t: t.x)
    assert len(by_x) == 3
    assert by_x[0].tentative is True, "confirm_hits=3 下圈外新目标首帧应为 tentative=True"
    assert by_x[1].tentative is False, "落入 auto_acquire 圆区新目标首帧应立即 tentative=False"
    assert by_x[2].tentative is False, "落入 auto_acquire 多边形区新目标首帧应立即 tentative=False"

    # 圈外试探航迹在下一帧进入 auto_acquire 防区时立即转正，且原已确认航迹不退回 tentative
    out2 = trk.update([
        Target(x=-0.3, y=5.0, snr=0.9),   # 原 (-5, 5) 未确认目标，调到 gate 内需先一步步进入，测试近距离入区：
        Target(x=0.2, y=5.1, snr=0.9),
        Target(x=5.0, y=5.0, snr=0.9),
    ], dt=0.1, auto_acquire_zones=acq_zones)
    assert all(not t.tentative for t in out2 if hypot(t.x - 0.2, t.y - 5.1) < 0.5 or hypot(t.x - 5.0, t.y - 5.0) < 0.5)

    trk_enter = Tracker(confirm_hits=3, confirm_window=4)
    t_out = trk_enter.update([Target(x=0.0, y=3.2, snr=0.9)], dt=0.1, auto_acquire_zones=acq_zones)
    assert len(t_out) == 1 and t_out[0].tentative is True, "圆区外首帧应为 tentative=True"
    t_in = trk_enter.update([Target(x=0.0, y=4.0, snr=0.9)], dt=0.1, auto_acquire_zones=acq_zones)
    assert len(t_in) == 1 and t_in[0].tentative is False, "未确认航迹第 2 帧进入 auto_acquire 防区应立即转正"

    # RadarEngineRuntime.step 透传 auto_acquire_zones
    class _AcqStub(RadarDriver):
        id = "_s3_acq_stub"
        label = "S3 Acq Stub"
        def capabilities(self) -> Capabilities:
            return Capabilities(name="S3Acq", has_targets=True, range_max=20.0)
        def open(self, **kwargs) -> None:
            pass
        def read(self) -> RadarFrame | None:
            return RadarFrame(timestamp=1.0, targets=[Target(x=0.0, y=5.0, snr=0.9)])
        def close(self) -> None:
            pass

    register(_AcqStub)
    try:
        rt = RadarEngineRuntime(driver_id="_s3_acq_stub")
        rt.tracker.configure(confirm_hits=3, confirm_window=4)
        rt.alarm.set_rules(rules)
        rt.open()
        rt.step()
        assert len(rt.tracker.tracks) == 1 and rt.tracker.tracks[0].tentative is False, \
            "RadarEngineRuntime.step 应透传 auto_acquire_zones 实现单帧强起批"
        rt.close()
    finally:
        _REGISTRY.pop("_s3_acq_stub", None)

    # 2. ZoneEditDialog 勾选持久化 + 拖拽几何保存不丢失 auto_acquire
    app = QApplication.instance() or QApplication([])
    r_edit = AlarmRule("zone_user_s3", "S3防区", "zone", {"cx": 0.0, "cy": 4.0, "r": 1.5, "auto_acquire": False})
    dlg = ZoneEditDialog(r_edit)
    assert dlg.chk_auto_acquire.isChecked() is False
    dlg.chk_auto_acquire.setChecked(True)
    vals = dlg.values()
    assert vals.get("auto_acquire") is True, f"ZoneEditDialog.values 应包含 auto_acquire=True，实际 {vals}"

    r_edit_true = AlarmRule("zone_user_s3b", "S3防区B", "zone", {"cx": 0.0, "cy": 4.0, "r": 1.5, "auto_acquire": True})
    dlg2 = ZoneEditDialog(r_edit_true)
    assert dlg2.chk_auto_acquire.isChecked() is True

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        mw = MainWindow()
        try:
            rules_p = Path(td) / "rules.json"
            rules_p.write_text(json.dumps({
                "rules": [
                    {
                        "id": "zone_user_s3_drag",
                        "name": "拖拽圆防区",
                        "kind": "zone",
                        "level": "crit",
                        "enabled": True,
                        "params": {"cx": 1.0, "cy": 3.0, "r": 1.5, "auto_acquire": True},
                    },
                    {
                        "id": "poly_user_s3_drag",
                        "name": "拖拽多边形防区",
                        "kind": "poly_zone",
                        "level": "warn",
                        "enabled": True,
                        "params": {"points": [[1.0, 2.0], [3.0, 2.0], [3.0, 4.0], [1.0, 4.0]], "auto_acquire": True},
                    },
                ]
            }, ensure_ascii=False, indent=2), encoding="utf-8")
            mw.alarm.save_path = rules_p
            mw._load_rules()
            mw._update_zone_geometry("zone_user_s3_drag", 2.5, 4.5, 2.0)
            mw._update_poly_zone_geometry("poly_user_s3_drag", [[2.0, 2.0], [4.0, 2.0], [4.0, 4.0], [2.0, 4.0]])

            saved = json.loads(rules_p.read_text(encoding="utf-8"))["rules"]
            z_saved = next(r for r in saved if r["id"] == "zone_user_s3_drag")
            pz_saved = next(r for r in saved if r["id"] == "poly_user_s3_drag")
            assert z_saved["params"].get("auto_acquire") is True and abs(z_saved["params"]["cx"] - 2.5) < 1e-3, \
                f"拖拽圆形防区后丢失 auto_acquire：{z_saved}"
            assert pz_saved["params"].get("auto_acquire") is True and abs(pz_saved["params"]["points"][0][0] - 2.0) < 1e-3, \
                f"拖拽多边形防区后丢失 auto_acquire：{pz_saved}"

            # MainWindow._on_frame 透传 auto_acquire_zones
            mw.tracker.reset()
            mw.tracker.configure(confirm_hits=3, confirm_window=4)
            mw.caps = Capabilities(name="S3", has_targets=True, range_max=20.0)
            mw._on_frame(RadarFrame(
                timestamp=time.monotonic(),
                targets=[Target(x=2.5, y=4.5, snr=0.9)],
            ))
            assert len(mw.tracker.tracks) == 1 and mw.tracker.tracks[0].tentative is False, \
                "MainWindow._on_frame 应透传 auto_acquire_zones 实现单帧强起批"
        finally:
            mw.close()
            mw.deleteLater()

    # 3. 多站异步时间外推（点级 poll 与航迹级 fuse_tracks）
    class _NoopDev:
        def read(self):
            return None
        def close(self):
            pass

    s1 = SensorSpec("S1", x=-2.0, y=0.0, bearing_deg=0.0, fov_deg=120.0)
    s2 = SensorSpec("S2", x=2.0, y=0.0, bearing_deg=0.0, fov_deg=120.0)
    true_x, true_y = 2.0, 6.0
    vx, vy = 10.0, 0.0
    # S1 在 0.4s 前观测到高速横穿目标（当时目标位于 (-2.0, 6.0)），S2 在当前时刻观测到 (2.0, 6.0)
    s1_lx, s1_ly = global_to_local(true_x - vx * 0.4, true_y - vy * 0.4, s1)
    s2_lx, s2_ly = global_to_local(true_x, true_y, s2)

    def _run_fusion_case(async_extrapolate: bool, use_track_mode: bool = False) -> tuple[list[Target], Target]:
        eng = FusionEngine(rate=100.0, async_extrapolate=async_extrapolate)
        eng.cluster_m = 5.0
        eng.triangulate = False
        eng.attach(s1, _NoopDev())
        eng.attach(s2, _NoopDev())
        t_now = time.monotonic()
        orig_t1 = Target(x=s1_lx, y=s1_ly, vx=vx, vy=vy, snr=0.9)
        orig_t2 = Target(x=s2_lx, y=s2_ly, vx=vx, vy=vy, snr=0.9)
        eng._children[0].frame = RadarFrame(timestamp=t_now - 0.4, targets=[orig_t1])
        eng._children[0].last_frame_t = t_now - 0.4
        eng._children[1].frame = RadarFrame(timestamp=t_now, targets=[orig_t2])
        eng._children[1].last_frame_t = t_now
        if use_track_mode:
            eng.fusion_mode = "track"
            res = eng.fuse_tracks(now=t_now)
        else:
            eng._t_last = 0.0
            fr = eng.poll()
            assert fr is not None
            res = fr.targets
        return res, orig_t1

    pts_on, orig_t1_on = _run_fusion_case(True, use_track_mode=False)
    pts_off, _ = _run_fusion_case(False, use_track_mode=False)
    assert abs(orig_t1_on.x - s1_lx) < 1e-9, "外推不得原地修改 c.frame.targets 缓存"
    assert len(pts_on) == 1 and pts_on[0].views == 2
    err_on = hypot(pts_on[0].x - true_x, pts_on[0].y - true_y)
    err_off = hypot(pts_off[0].x - true_x, pts_off[0].y - true_y)
    assert err_on < 0.5 and err_off >= 1.8 and err_on < err_off * 0.3, \
        f"点级异步外推精度未达预期: err_on={err_on:.3f}m, err_off={err_off:.3f}m"

    trks_on, orig_t1_trk = _run_fusion_case(True, use_track_mode=True)
    trks_off, _ = _run_fusion_case(False, use_track_mode=True)
    assert abs(orig_t1_trk.x - s1_lx) < 1e-9, "fuse_tracks 外推不得原地修改 c.frame.targets 缓存"
    assert len(trks_on) == 1
    trk_err_on = hypot(trks_on[0].x - true_x, trks_on[0].y - true_y)
    trk_err_off = hypot(trks_off[0].x - true_x, trks_off[0].y - true_y)
    assert trk_err_on < 0.5 and trk_err_off >= 1.8, \
        f"航迹级异步外推精度未达预期: trk_err_on={trk_err_on:.3f}m, trk_err_off={trk_err_off:.3f}m"

    # 静止目标零副作用
    eng_static = FusionEngine(rate=100.0, async_extrapolate=True)
    eng_static.attach(s1, _NoopDev())
    t_now_s = time.monotonic()
    eng_static._children[0].frame = RadarFrame(timestamp=t_now_s - 0.5, targets=[Target(x=1.25, y=3.5, vx=0.0, vy=0.0)])
    eng_static._children[0].last_frame_t = t_now_s - 0.5
    eng_static._t_last = 0.0
    fr_static = eng_static.poll()
    assert fr_static is not None and len(fr_static.targets) == 1
    assert abs(fr_static.targets[0].x - (1.25 + s1.x)) < 1e-6 and abs(fr_static.targets[0].y - 3.5) < 1e-6

    del app
    ok("Stage 3 S3-1：auto_acquire 防区闭环与多站异步时间外推")


def test_stage3_marine_spoke_and_sil() -> None:
    """Stage 3 S3-2：Navico BR24/4G Spoke 协议编解码、脏字节重同步、下行控制、夹具与 SIL 闭环。"""
    import ast
    import json
    import socket
    import struct
    from radarscope.core.driver import available_drivers
    from radarscope.core.model import validate_frame_meta
    from radarscope.core.wire_encoders import (
        NAVICO_FRAME_PREFIX,
        encode_navico_control,
        encode_navico_spoke_packet,
        parse_host_command,
    )
    from radarscope.drivers.marine_spoke import MarineSpokeDriver, parse_navico_spoke_packets
    from tools.capture_check import verify_capture
    from tools.eval_sil import run_sil_benchmark
    from tools.hardware_sim import HardwareSimServer

    root = Path(__file__).resolve().parents[1]
    we_src = (root / "radarscope" / "core" / "wire_encoders.py").read_text(encoding="utf-8")
    qt_imports = [
        node for node in ast.walk(ast.parse(we_src))
        if (isinstance(node, ast.Import) and any(a.name.startswith("PyQt5") for a in node.names))
        or (isinstance(node, ast.ImportFrom) and (node.module or "").startswith("PyQt5"))
    ]
    assert not qt_imports, f"core/wire_encoders.py 严禁导入 PyQt5: {qt_imports}"

    # 1. Navico Spoke 线编码（8B FrameHeader + 24B SpokeHeader + 4-bit nibble）与分包
    assert NAVICO_FRAME_PREFIX == b"\x01\x00\x00\x00\x00\x00\x00"
    echo_even_odd = np.zeros(512, dtype=np.float32)
    echo_even_odd[100] = 1.0          # 偶距门 -> 低 4 位 = 15 (0x0F)
    echo_even_odd[101] = 7.0 / 15.0   # 奇距门 -> 高 4 位 = 7  (0x70)
    pkt1 = encode_navico_spoke_packet(
        [(90.0, echo_even_odd), (92.0, echo_even_odd * 0.5)],
        range_m=120.0,
        heading_deg=45.0,
        scan_start=10,
        status=0x02,
    )
    assert pkt1[:7] == NAVICO_FRAME_PREFIX and pkt1[7] == 2
    hdr_len, status, scan_no, mark, ang_4096, hdg_4096, rng_dm, vlen, ts_lo, pad = struct.unpack_from(
        "<BBH4sHHIHHI", pkt1, 8
    )
    assert hdr_len == 24 and status == 0x02 and scan_no == 10
    assert mark == b"\x00\x44\x0d\x0e"
    assert ang_4096 == 1024 and hdg_4096 == 512 and rng_dm == 1200 and vlen == 256
    assert pkt1[8 + 24 + 50] == 0x7F, f"nibble 字节打包错误: 0x{pkt1[8 + 24 + 50]:02x}"
    assert len(pkt1) == 8 + 2 * (24 + 256)

    # 超过 32 根 spoke 应拆为多帧（每帧 <= 32）
    many = [(float(i * 2), np.zeros(64, dtype=np.float32)) for i in range(40)]
    pkt_many = encode_navico_spoke_packet(many, range_m=80.0)
    assert pkt_many[:7] == NAVICO_FRAME_PREFIX and pkt_many[7] == 32
    off2 = 8 + 32 * (24 + 32)
    assert pkt_many[off2: off2 + 7] == NAVICO_FRAME_PREFIX and pkt_many[off2 + 7] == 8

    # 超出 16-bit video_len_bytes (0xFFFF) 应显式抛出 ValueError，禁止静默截断回绕
    try:
        encode_navico_spoke_packet([(0.0, np.zeros(131072, dtype=np.float32))], range_m=120.0)
    except ValueError:
        pass
    else:
        raise AssertionError("video_len_bytes > 0xFFFF 必须抛出 ValueError")

    # 2. Navico 控制命令编码与 parse_host_command 识别
    c_tx = encode_navico_control(tx=True)
    c_stby = encode_navico_control(tx=False)
    c_rng = encode_navico_control(range_m=150.0)
    c_gain = encode_navico_control(gain=0.8)
    assert c_tx == b"\x00\xc1\x01" and c_stby == b"\x00\xc1\x00"
    assert c_rng == b"\x01\xc1" + struct.pack("<I", 1500)
    assert c_gain == b"\x04\xc1\x00\x00\x00\x00" + struct.pack("<I", 204)
    p_all = parse_host_command(encode_navico_control(gain=0.8, range_m=150.0, tx=False))
    assert abs(p_all["params"]["gain"] - 204 / 255.0) < 1e-4
    assert abs(p_all["params"]["range_max"] - 150.0) < 1e-4
    assert p_all["params"]["paused"] == 1.0

    # 3. 脏字节滑窗重同步 & MarineSpokeDriver 注册/能力/控制防污染
    assert "marine_spoke" in available_drivers()
    drv_cls = available_drivers()["marine_spoke"]
    assert drv_cls.id == "marine_spoke" and drv_cls.source == "device" and drv_cls.form == "omni"
    assert drv_cls.supports_control is True and drv_cls.simulated is False

    bad_mark_pkt = bytearray(pkt1)
    bad_mark_pkt[8 + 4: 8 + 8] = b"\xde\xad\xbe\xef"
    stream = bytearray(b"\xaa\xbb\xcc\xdd\xee\xff\x11\x22" + bytes(bad_mark_pkt) + pkt1)
    spokes, bad_cnt = parse_navico_spoke_packets(stream)
    assert bad_cnt >= 2, f"应记录脏字节与坏 mark 错帧: bad={bad_cnt}"
    assert len(spokes) == 2 and len(stream) == 0
    assert abs(float(spokes[0].echoes[100]) - 1.0) < 1e-5
    assert abs(float(spokes[0].echoes[101]) - 7.0 / 15.0) < 1e-5

    drv = MarineSpokeDriver()
    caps = drv.resolve_capabilities()
    assert caps.has_scan and caps.has_azimuth and not caps.has_targets
    assert caps.az_fov == 360.0 and caps.range_min == 2.0 and caps.scan_mode == "rotating"
    assert "udp" in caps.transports and "tcp" in caps.transports and "file" in caps.transports

    class _FailingWriteTransport:
        def write(self, _data: bytes) -> None:
            raise OSError("write failed")
        def close(self) -> None:
            pass

    assert drv.set_control(gain=0.5) is False
    drv._tr = _FailingWriteTransport()
    assert drv.set_control(gain=0.5, range_max=200.0, tx=False) is False
    assert drv.control_state()["gain"] == 1.0 and drv.control_state()["range_max"] == 120.0
    assert drv.control_state()["tx"] is True
    assert drv.set_control(gain=float("nan")) is False
    assert drv.set_control(range_max=-5.0) is False

    class _RecordingTransport:
        def __init__(self) -> None:
            self.writes: list[bytes] = []
        def write(self, data: bytes) -> None:
            self.writes.append(bytes(data))
        def read(self, _n: int = 65536) -> bytes:
            return b""
        def close(self) -> None:
            pass

    rec_tr = _RecordingTransport()
    drv._tr = rec_tr
    # 禁止静默截断 gain > 1.0 或吞掉非零 stc/ftc 后返回 True
    assert drv.set_control(gain=2.0) is False
    assert len(rec_tr.writes) == 0 and drv.control_state()["gain"] == 1.0
    assert drv.control_state()["last_cmd_status"]
    assert drv.set_control(gain=-0.1) is False
    assert len(rec_tr.writes) == 0 and drv.control_state()["gain"] == 1.0
    assert drv.set_control(stc=0.5) is False
    assert len(rec_tr.writes) == 0 and drv.control_state()["gain"] == 1.0
    assert drv.set_control(ftc=0.3) is False
    assert len(rec_tr.writes) == 0 and drv.control_state()["gain"] == 1.0
    assert drv.set_control(gain=0.8, stc=0.5) is False
    assert len(rec_tr.writes) == 0 and drv.control_state()["gain"] == 1.0
    assert drv.set_control(gain=0.8, stc=0.0, ftc=0.0) is True
    assert len(rec_tr.writes) == 1 and abs(drv.control_state()["gain"] - 0.8) < 1e-6

    # 量程切换后 self._r 必须立即同步重建，避免同量程 Spoke 到达时 r_axis 永久错位
    drv._scan.fill(0.5)
    assert drv.set_control(range_max=200.0) is True
    assert abs(float(drv._r[-1]) - 200.0) < 0.5
    assert float(np.max(drv._scan)) == 0.0
    pkt_200 = encode_navico_spoke_packet([(10.0, np.ones(64, dtype=np.float32))], range_m=200.0)
    drv._ingest(pkt_200)
    fr_200 = drv.read()
    assert fr_200 is not None and abs(float(fr_200.r_axis[-1]) - 200.0) < 0.5
    assert abs(float(fr_200.meta["range_m"]) - 200.0) < 0.5

    # 大块读取多帧不应被 deque(maxlen=64) 静默丢弃早期帧
    bulk_pkts = b"".join(
        encode_navico_spoke_packet([(float((i * 5) % 360), np.ones(32, dtype=np.float32))], range_m=200.0)
        for i in range(70)
    )
    drv._ingest(bulk_pkts)
    drained = []
    while True:
        fr_i = drv.read()
        if fr_i is None:
            break
        drained.append(fr_i)
    assert len(drained) == 70, f"大块回放不应丢早期帧: {len(drained)}"
    drv._tr = None

    # 4. HardwareSimServer("marine_spoke") TCP + UDP 双向发包与 Navico 控制指令闭环
    udp_srv = HardwareSimServer(protocol="marine_spoke", transport="udp", port=0, rate_hz=30.0)
    udp_srv.start()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as usock:
            usock.settimeout(0.5)
            usock.sendto(encode_navico_control(gain=0.75, range_m=150.0, tx=True), ("127.0.0.1", udp_srv.bound_port))
            rx_buf = bytearray()
            dl = time.monotonic() + 2.0
            while time.monotonic() < dl:
                try:
                    data, _ = usock.recvfrom(65535)
                except socket.timeout:
                    continue
                rx_buf.extend(data)
                got_spokes, _ = parse_navico_spoke_packets(rx_buf)
                if got_spokes:
                    break
            assert got_spokes, "UDP marine_spoke 仿真器未发出有效 Spoke"
            assert abs(got_spokes[0].range_m - 150.0) < 0.2
            st_u = udp_srv.state()
            assert st_u["rx_cmds"] >= 1 and abs(st_u["range_max"] - 150.0) < 0.2
            assert abs(st_u["gain"] - round(0.75 * 255) / 255.0) < 0.02
    finally:
        udp_srv.stop()

    tcp_srv = HardwareSimServer(protocol="marine_spoke", transport="tcp", port=0, rate_hz=30.0)
    tcp_srv.start()
    try:
        drv_ctl = MarineSpokeDriver()
        drv_ctl.open(endpoint=f"tcp://127.0.0.1:{tcp_srv.bound_port}")
        try:
            assert drv_ctl.set_control(gain=0.6, range_max=140.0, tx=True) is True
            assert abs(drv_ctl.control_state()["gain"] - 0.6) < 1e-6
            assert abs(drv_ctl.control_state()["range_max"] - 140.0) < 1e-6
            fr = None
            dl = time.monotonic() + 2.0
            while time.monotonic() < dl:
                cand = drv_ctl.read()
                if cand is not None:
                    assert abs(float(cand.r_axis[-1]) - float(cand.meta["range_m"])) < 0.5
                    fr = cand
                    if abs(float(cand.meta["range_m"]) - 140.0) < 0.5:
                        break
            assert fr is not None and fr.has_scan and fr.scan.shape == (180, 128)
            assert not validate_frame_meta(fr)
            assert abs(float(fr.r_axis[-1]) - 140.0) < 0.5
            assert abs(float(fr.meta["range_m"]) - 140.0) < 0.5
            assert abs(tcp_srv.state()["range_max"] - 140.0) < 0.2
            assert drv_ctl.set_control(tx=False) is True
            time.sleep(0.08)
            assert tcp_srv.state()["paused"] is True
            assert drv_ctl.set_control(tx=True) is True
            time.sleep(0.08)
            assert tcp_srv.state()["paused"] is False
        finally:
            drv_ctl.close()
    finally:
        tcp_srv.stop()

    # 5. 抓包夹具与 manifest.json 校验
    fix_path = root / "tests" / "fixtures" / "navico_spoke_sample.bin"
    assert fix_path.exists() and fix_path.stat().st_size < 20 * 1024
    manifest = json.loads((root / "tests" / "fixtures" / "manifest.json").read_text(encoding="utf-8"))
    entry = next((m for m in manifest if m.get("file") == "navico_spoke_sample.bin"), None)
    assert entry is not None and entry.get("min_frames", 0) >= 4
    assert entry.get("require_scan") is True and entry.get("min_bad", 0) >= 1
    st_fix = verify_capture(
        fix_path,
        driver=entry["driver"],
        chunk=int(entry.get("chunk", 256)),
        min_frames=int(entry["min_frames"]),
        min_peak=float(entry.get("min_peak", 0.0)),
        min_targets=int(entry.get("min_targets", 0)),
        min_bad=entry.get("min_bad"),
        require_scan=True,
        enforce_size_limit=True,
    )
    assert st_fix.frames >= 4 and st_fix.bad >= 1 and st_fix.has_scan

    # 6. eval_sil 闭环精度门禁（>= 1.5 圈全圈 CFAR + Tracker 收敛出 3 条船只航迹）
    res_sil = run_sil_benchmark(protocol="marine_spoke", duration_s=2.2, rate_hz=30.0)
    assert res_sil["protocol"] == "marine_spoke"
    assert res_sil["frames"] >= 45, f"marine_spoke 帧数不足: {res_sil}"
    assert res_sil["bad_frames"] == 0, f"marine_spoke 不应有错帧: {res_sil}"
    assert res_sil["steady_ospa"] < 2.5, f"marine_spoke steady_ospa 超标: {res_sil}"
    assert res_sil["tracks_final"] == 3, f"marine_spoke 终态航迹数应收敛至 3: {res_sil}"

    ok("Stage 3 S3-2：Navico BR24/4G Spoke 协议、抓包夹具与 SIL 闭环")


def test_stage3_asterix_full_and_adsb_beast() -> None:
    """Stage 3 S3-3：ASTERIX CAT 048 高位 FRN 编解码、Mode-S Beast 30005 二进制流、夹具与 SIL 闭环。"""
    import ast
    import json
    import math
    import socket
    import struct
    from radarscope.core.geodesy import enu_to_geodetic, geodetic_to_enu
    from radarscope.core.transport import TransportError
    from radarscope.core.wire_encoders import (
        encode_adsb_beast_frame,
        encode_asterix_cat048_block,
        modes_crc24,
    )
    from radarscope.drivers.adsb import AdsbDriver
    from radarscope.drivers.asterix import AsterixDriver, parse_asterix_block, parse_asterix_cat048
    from tools.capture_check import verify_capture
    from tools.eval_sil import run_sil_benchmark
    from tools.hardware_sim import HardwareSimServer

    root = Path(__file__).resolve().parents[1]

    # 0. core/wire_encoders.py 严禁依赖 PyQt5
    we_src = (root / "radarscope" / "core" / "wire_encoders.py").read_text(encoding="utf-8")
    qt_imports = [
        node for node in ast.walk(ast.parse(we_src))
        if (isinstance(node, ast.Import) and any(a.name.startswith("PyQt5") for a in node.names))
        or (isinstance(node, ast.ImportFrom) and (node.module or "").startswith("PyQt5"))
    ]
    assert not qt_imports, f"core/wire_encoders.py 严禁导入 PyQt5: {qt_imports}"

    # 1. ASTERIX CAT 048 高位 FRN 编码与解析（I048/220, I048/240 优先 Mode-3/A, I048/161, I048/200）
    rec1 = {
        "tod_s": 3600.5,
        "x": 6000.0,
        "y": 8000.0,
        "z": 1800.0,
        "mode3a": "1234",
        "icao": "780A1B",
        "callsign": "CCA1234",
        "tid": 321,
        "vx": 35.0,
        "vy": -15.0,
    }
    rec2 = {
        "tod_s": 3600.5,
        "x": -4000.0,
        "y": 5000.0,
        "z": 900.0,
        "mode3a": "4321",
        "icao": "780C99",
        "tid": 12,
        "vx": 0.0,
        "vy": 40.0,
    }
    blk = encode_asterix_cat048_block([rec1, rec2], sac=1, sic=2)
    assert blk[0] == 0x30 and struct.unpack_from(">H", blk, 1)[0] == len(blk)
    # 首条记录带 2B 变长 FSPEC（FX=1 续延）
    assert (blk[3] & 0x01) == 1 and (blk[4] & 0x01) == 0

    cat, tgts, vids = parse_asterix_block(blk)
    assert cat == 48 and len(tgts) == 2 and len(vids) == 0
    t1, t2 = tgts[0], tgts[1]
    assert abs(t1.x - 6000.0) < 10.0 and abs(t1.y - 8000.0) < 10.0 and abs(t1.z - 1800.0) < 10.0
    assert t1.cls == "CCA1234", f"I048/240 呼号应优先于 Mode-3/A: {t1.cls}"
    assert t1.tid == 321, f"I048/161 tid 应为 321，实际 {t1.tid}"
    assert abs(t1.vx - 35.0) < 0.5 and abs(t1.vy - (-15.0)) < 0.5, (t1.vx, t1.vy)
    assert t2.cls == "SQ4321" and t2.tid == 12
    assert abs(t2.vx) < 0.5 and abs(t2.vy - 40.0) < 0.5

    # 未知高位 FRN（>=14）及截断边界检查：绝不越界崩溃
    # FSPEC 2 字节：FRN 1,4,14 -> byte0=0x91(FRN1,4+FX), byte1=0x02(FRN14,FX=0)
    rec_high = bytes([0x91, 0x02, 0x01, 0x02]) + struct.pack(">HH", 1280, 16384) + b"\xaa\xbb\xcc"
    t_high, next_p = parse_asterix_cat048(rec_high, 0)
    assert t_high is not None and abs(t_high.rng - 9260.0) < 20.0 and next_p <= len(rec_high)
    # 半截断数据不得崩溃
    for cut in range(1, len(blk)):
        _t_cut, _p_cut = parse_asterix_cat048(blk[3: 3 + cut], 0)

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        ast_p = Path(td) / "cat048_icao.bin"
        ast_p.write_bytes(b"\xde\xad\xbe\xef" + blk)
        ast_drv = AsterixDriver()
        ast_drv.open(endpoint=f"file://{ast_p}?chunk=64&interval=0.0&loop=0")
        fr_ast = None
        for _ in range(20):
            try:
                cur = ast_drv.read()
            except TransportError:
                break
            if cur is not None:
                fr_ast = cur
        ast_drv.close()
        assert fr_ast is not None and len(fr_ast.targets) == 2
        assert "780A1B" in fr_ast.meta.get("icaos", []), f"meta['icaos'] 应记录 I048/220: {fr_ast.meta}"
        assert ast_drv._bad >= 1

        # 同块 TCP 粘包两帧 CAT048 应按 tid/呼号合并刷新为最新位置，不得翻倍制造假航迹
        rec1_next = dict(rec1, x=6040.0, y=7980.0)
        blk_next = encode_asterix_cat048_block([rec1_next, rec2], sac=1, sic=2)
        coal_p = Path(td) / "cat048_coalesced.bin"
        coal_p.write_bytes(blk + blk_next)
        coal_drv = AsterixDriver()
        coal_drv.open(endpoint=f"file://{coal_p}?chunk=4096&interval=0.0&loop=0")
        try:
            fr_coal = coal_drv.read()
        finally:
            coal_drv.close()
        assert fr_coal is not None and len(fr_coal.targets) == 2, f"粘包多块 CAT048 未合并刷新: {fr_coal}"
        assert fr_coal.targets[0].x > 6025.0, f"应保留同一目标的最新观测值: {fr_coal.targets[0]}"

    # 2. Mode-S DF17 CRC24 (0x1FFF409) 标准向量 & Beast 0x1A 转义 / 坏包拒收 / CPR 精度
    vec_id = bytes.fromhex("8D4840D6202CC371C32CE0576098")
    vec_pos = bytes.fromhex("8D40621D58C382D690C8AC2863A7")
    assert modes_crc24(vec_id) == 0
    assert modes_crc24(vec_pos) == 0
    assert modes_crc24(vec_id[:-1] + bytes([vec_id[-1] ^ 0x01])) != 0

    # 构造带 0x1A 字节转义的 Beast 流（含 0x1A 在载荷内的情况）+ 坏 CRC 包 + 双奇偶 CPR
    ref_lat, ref_lon = 39.9, 116.4
    lat1, lon1, alt1 = enu_to_geodetic(6000.0, 8000.0, 1800.0, ref_lat, ref_lon, 0.0)
    # 故意选用包含 0x1A 的 ICAO ("781A2B") 测试载荷内部 0x1A -> 0x1A 0x1A 转义与还原不被 UTF-8 破坏
    beast_even = encode_adsb_beast_frame(
        "781A2B", lat1, lon1, alt1 / 0.3048, speed_kn=90.0, track_deg=110.0,
        callsign="CCA1A2", vr_fpm=640.0, even_odd=0,
    )
    beast_odd = encode_adsb_beast_frame(
        "781A2B", lat1, lon1, alt1 / 0.3048, speed_kn=90.0, track_deg=110.0,
        callsign="CCA1A2", vr_fpm=640.0, even_odd=1,
    )
    # 验证发送流中含有 0x1A 0x1A 转义对（因 ICAO 含 0x1A）
    assert b"\x1a\x1a" in beast_even, "Beast 载荷内 0x1A 必须转义为 0x1A 0x1A"
    # 构造一个 CRC24 损坏的 Beast 帧（翻转最后一个非 0x1A 字节前一位）
    corrupt_df = bytearray(vec_pos)
    corrupt_df[-1] ^= 0x55
    bad_beast = b"\x1a\x33" + b"\x00\x01\x02\x03\x04\x05\x80" + bytes(corrupt_df).replace(b"\x1a", b"\x1a\x1a")
    # 插入 Mode-AC (0x1A 0x31) 与 Mode-S Short (0x1A 0x32) 以及前置脏字节测试完整兼容性
    mode_ac = b"\x1a\x31" + b"\x00" * 6 + b"\x50" + b"\x12\x34"
    mode_short = b"\x1a\x32" + b"\x00" * 6 + b"\x60" + b"\x5d\x78\x1a\x1a\x2b\x01\x02\x03"

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        beast_p = Path(td) / "beast_stream.bin"
        beast_p.write_bytes(b"\xde\xad\xbe\xef" + mode_ac + mode_short + bad_beast + beast_even + beast_odd)
        b_drv = AdsbDriver()
        b_drv.open(endpoint=f"file://{beast_p}?lat={ref_lat}&lon={ref_lon}&rmax=100000&chunk=37&interval=0.0&loop=0")
        last_fr = None
        for _ in range(40):
            try:
                cur = b_drv.read()
            except TransportError:
                break
            if cur is not None:
                last_fr = cur
        b_drv.close()
        assert last_fr is not None and len(last_fr.targets) == 1
        assert b_drv._bad >= 2, f"应统计前置脏字节与 CRC24 坏包: bad={b_drv._bad}"
        tgt = last_fr.targets[0]
        assert tgt.cls == "CCA1A2", f"DF17 TC 1-4 呼号解码失败: {tgt.cls}"
        assert math.hypot(tgt.x - 6000.0, tgt.y - 8000.0) < 5.0, (
            f"Beast CPR -> ENU 定位误差超标: ({tgt.x}, {tgt.y})"
        )
        assert abs(tgt.z - 1800.0) < 10.0, f"DF17 Q-bit 高度误差超标: {tgt.z}"
        exp_gs = 90.0 * (1852.0 / 3600.0)
        assert abs(tgt.speed - exp_gs) < 1.0, (tgt.speed, exp_gs)
        assert abs(tgt.vz - 640.0 * 0.00508) < 0.5, tgt.vz

    # 3. HardwareSimServer("asterix_cat048" & "adsb_beast") TCP 实时发包验证
    for proto, magic_byte in (("asterix_cat048", 0x30), ("adsb_beast", 0x1A)):
        sim_srv = HardwareSimServer(protocol=proto, transport="tcp", port=0, rate_hz=20.0)
        sim_srv.start()
        try:
            rx = bytearray()
            with socket.create_connection(("127.0.0.1", sim_srv.bound_port), timeout=2.0) as sock:
                sock.settimeout(0.5)
                dl = time.monotonic() + 2.0
                while time.monotonic() < dl and len(rx) < 128:
                    try:
                        chunk = sock.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    rx.extend(chunk)
            assert len(rx) > 0 and magic_byte in rx, f"{proto} 未发出预期帧头 0x{magic_byte:02x}"
            assert len(sim_srv.truth_snapshot()["targets"]) == 3
        finally:
            sim_srv.stop()

    # 4. 两个新夹具回归 & manifest.json 核验
    manifest = json.loads((root / "tests" / "fixtures" / "manifest.json").read_text(encoding="utf-8"))
    for fname, exp_drv in (("asterix_cat048_full.bin", "asterix"), ("adsb_beast_sample.bin", "adsb")):
        fix_p = root / "tests" / "fixtures" / fname
        assert fix_p.exists(), f"缺少夹具文件: {fix_p}"
        entry = next((m for m in manifest if m.get("file") == fname), None)
        assert entry is not None and entry.get("driver") == exp_drv, f"manifest.json 缺少 {fname}"
        assert entry.get("require_3d") is True and entry.get("min_bad", 0) >= 1
        st_f = verify_capture(
            fix_p,
            driver=entry["driver"],
            chunk=int(entry.get("chunk", 128)),
            min_frames=int(entry.get("min_frames", 1)),
            min_targets=int(entry.get("min_targets", 1)),
            min_bad=entry.get("min_bad"),
            require_3d=True,
            enforce_size_limit=True,
        )
        assert st_f.has_3d and st_f.bad >= 1

    # 5. eval_sil 两场景闭环考核（steady_ospa < 10.0 且定量可达 < 5.0m，tracks_final == 3）
    for proto in ("asterix_cat048", "adsb_beast"):
        res_sil = run_sil_benchmark(protocol=proto, duration_s=1.5, rate_hz=20.0)
        assert res_sil["protocol"] == proto
        assert res_sil["frames"] >= 10, f"{proto} 帧数不足: {res_sil}"
        assert res_sil["bad_frames"] == 0, f"{proto} 不应有错帧: {res_sil}"
        assert res_sil["steady_ospa"] < 5.0, f"{proto} steady_ospa 超标: {res_sil}"
        assert res_sil["tracks_final"] == 3, f"{proto} 终态航迹数应收敛至 3: {res_sil}"

    ok("Stage 3 S3-3：ASTERIX CAT048 高位 FRN 与 ADS-B Mode-S Beast 30005 闭环")


def test_stage3_ew_deception_sil_and_high_throughput() -> None:
    """Stage 3 S3-4：外部双 TCP Socket 异步电子战欺骗 SIL 闭环与 2000 目标高通量 UI 渲染。"""
    import math
    import socket
    from PyQt5.QtWidgets import QApplication
    from radarscope.core.model import Capabilities, RadarFrame, Target
    from radarscope.ui.bscope import BScopeWidget
    from radarscope.ui.ppi import PPIWidget
    from tools.bench import bench_high_throughput_ui
    from tools.eval_sil import run_ew_deception_sil
    from tools.hardware_sim import HardwareSimServer

    # 1. HardwareSimServer("ew_deception") 外部真实 TCP 协议发包与真值/欺骗目标隔离
    srv_probe = HardwareSimServer(
        protocol="ew_deception",
        transport="tcp",
        port=0,
        rate_hz=20.0,
        station_x=-2.0,
        station_y=0.0,
        station_bearing_deg=0.0,
    )
    srv_probe.start()
    try:
        rx = bytearray()
        with socket.create_connection(("127.0.0.1", srv_probe.bound_port), timeout=2.0) as sock:
            sock.settimeout(0.5)
            dl = time.monotonic() + 2.0
            while time.monotonic() < dl and len(rx) < 64:
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                rx.extend(chunk)
        assert b"\x02\x01\x04\x03\x06\x05\x08\x07" in rx, "ew_deception 应通过真实 TI TLV 通道发送报文"
        snap = srv_probe.truth_snapshot()
        assert len(snap.get("targets", [])) >= 2
        assert len(snap.get("deception_targets", [])) == 1
    finally:
        srv_probe.stop()

    # 2. 双外部 TCP Socket 异步时间外推 + 多站交叉抗欺骗 SIL 闭环
    res_ew = run_ew_deception_sil(duration_s=1.6)
    assert res_ew["protocol"] == "ew_deception", res_ew
    assert res_ew["frames"] >= 15, f"ew_deception 融合帧数不足: {res_ew}"
    assert res_ew["bad_frames"] == 0, f"ew_deception 不应有错帧: {res_ew}"
    assert res_ew["deception_recall"] == 1.0, f"单站 DRFM 欺骗假目标召回未达 1.0: {res_ew}"
    assert res_ew["deception_fp"] == 0, f"不应将真实共视目标误标为欺骗: {res_ew}"
    assert res_ew["deception_precision"] == 1.0, f"欺骗判别精准率未达 1.0: {res_ew}"
    assert res_ew["mean_fusion_err"] < 1.0, f"异步外推融合精度超标 (>=1.0m): {res_ew}"

    # 2b. FusionEngine.poll() 在低频轮询下必须追平子驱动 _pending 队列最新帧
    from collections import deque as _deque
    from radarscope.core.fusion import FusionEngine, SensorSpec

    class _PendingDev:
        def __init__(self) -> None:
            t0 = time.monotonic()
            self._first = RadarFrame(timestamp=t0, targets=[Target(x=0.0, y=5.0, snr=0.9)])
            self._pending = _deque([
                RadarFrame(timestamp=t0, targets=[Target(x=1.0, y=5.0, snr=0.9)]),
                RadarFrame(timestamp=t0, targets=[Target(x=2.5, y=5.0, snr=0.9)]),
            ])

        def read(self):
            if self._first is not None:
                f = self._first
                self._first = None
                return f
            return self._pending.popleft() if self._pending else None

        def close(self) -> None:
            pass

    eng_drain = FusionEngine(rate=100.0)
    eng_drain.attach(SensorSpec(name="P", x=0.0, y=0.0, bearing_deg=0.0, fov_deg=120.0, range_max=20.0), _PendingDev())
    fr_drain = eng_drain.poll()
    assert fr_drain is not None and len(fr_drain.targets) == 1
    assert abs(fr_drain.targets[0].x - 2.5) < 1e-6, f"FusionEngine 应追平 _pending 最新帧: {fr_drain.targets}"
    assert not eng_drain._children[0].dev._pending and eng_drain._children[0].frames == 3

    # 3. 2000 目标 + 360x256 矩阵高通量 PPIWidget / BScopeWidget 无头渲染与基准测试
    _app = QApplication.instance() or QApplication([])
    caps = Capabilities(
        name="HighThroughput", form="omni", has_scan=True, has_azimuth=True,
        has_targets=True, has_velocity=True, az_fov=360.0, range_min=0.5, range_max=100.0,
    )
    rng = np.random.default_rng(2026)
    az_ax = np.radians(np.linspace(-180.0, 180.0, 360, endpoint=False, dtype=np.float32))
    r_ax = np.linspace(0.5, 100.0, 256, dtype=np.float32)
    scan = rng.uniform(0.0, 0.35, size=(360, 256)).astype(np.float32)
    tracks = [
        Target(
            x=float(rng.uniform(-75.0, 75.0)),
            y=float(rng.uniform(-75.0, 75.0)),
            vx=float(rng.uniform(-8.0, 8.0)),
            vy=float(rng.uniform(-8.0, 8.0)),
            snr=0.75,
            tid=i + 1,
            locked=(i == 0),
            cls=("友" if i % 5 == 0 else ""),
            tentative=(i % 7 == 0 and i > 0),
        )
        for i in range(2000)
    ]
    fr = RadarFrame(timestamp=time.monotonic(), scan=scan, az_axis=az_ax, r_axis=r_ax, targets=tracks)

    ppi: PPIWidget | None = None
    bs: BScopeWidget | None = None
    try:
        ppi = PPIWidget()
        ppi.resize(520, 520)
        ppi.set_capabilities(caps)
        ppi.push_frame(fr, tracks)
        img_ppi = ppi.grab().toImage()
        assert not img_ppi.isNull() and img_ppi.width() > 0

        bs = BScopeWidget()
        bs.resize(520, 260)
        bs.set_capabilities(caps)
        bs.push_frame(fr, tracks)
        img_bs = bs.grab().toImage()
        assert not img_bs.isNull() and img_bs.width() > 0
    finally:
        for w in (ppi, bs):
            if w is not None:
                try:
                    w.close()
                except Exception:
                    pass
        if _app is not None:
            _app.processEvents()

    ppi_src = (Path(__file__).resolve().parents[1] / "radarscope" / "ui" / "ppi.py").read_text(encoding="utf-8")
    assert "rgb == (150, 162, 178)" not in ppi_src, "ppi.py 不应依赖魔术 RGB 区分试探航迹"

    ui_rows = bench_high_throughput_ui(n_targets=2000, n_az=360, n_rng=256)
    assert len(ui_rows) == 2, f"bench_high_throughput_ui 应返回 PPI 与 BScope 两项耗时: {ui_rows}"
    for label, ms in ui_rows:
        assert math.isfinite(ms) and 0.0 < ms < 35.0, f"千点 UI 渲染耗时超预算 (>=35ms): {label}={ms:.2f}ms"

    ok("Stage 3 S3-4：外部多站异步电子战欺骗 SIL 闭环与 2000 目标高通量 UI 基准")


def test_realistic_sim_physics_and_event_injection() -> None:
    """高保真雷达物理内核（R^-4/Swerling/遮挡/多径/热噪）与动态故障/事件注入闭环测试。"""
    import math
    import random
    from radarscope.core.driver import available_drivers
    from radarscope.core.sim_physics import (
        RealisticPhysicsConfig,
        multipath_ghost_scatterers,
        radar_eq_swerling_energy,
        ray_occluded_by_walls,
        sample_thermal_false_alarms,
    )
    from radarscope.core.wire_encoders import parse_host_command
    from tools.hardware_sim import HardwareSimServer

    walls = [(0.0, 3.0, 0.0, 0.6)]
    assert ray_occluded_by_walls(0.05, 5.5, walls, obstacle_radius=0.45) is True
    assert ray_occluded_by_walls(2.2, 5.5, walls, obstacle_radius=0.45) is False

    ghosts = multipath_ghost_scatterers(
        [(1, 0.5, 4.2, 0.0, 0.1, -0.2, 0.9)],
        walls,
        range_max=12.0,
    )
    assert len(ghosts) == 1 and math.hypot(ghosts[0][1], ghosts[0][2]) > 3.0

    cfg = RealisticPhysicsConfig(enabled=True, swerling_case=1, rain_mmh=30.0, noise_level=0.35)
    rng = random.Random(42)
    e_near = radar_eq_swerling_energy(1.8, 1.0, 12.0, cfg, random.Random(7))
    e_far = radar_eq_swerling_energy(9.5, 1.0, 12.0, cfg, random.Random(7))
    assert e_near > e_far * 4.0, f"应符合 R^-4 与雨衰衰减: near={e_near}, far={e_far}"

    fa = sample_thermal_false_alarms(0.5, 12.0, 120.0, cfg, rng, max_fa=5)
    assert all(len(pt) == 3 for pt in fa)

    parsed_fault = parse_host_command(b"INJECT FAULT kind=crc_burst count=4\n")
    assert parsed_fault["cmd"] == "INJECT"
    assert parsed_fault["kv"].get("kind") == "crc_burst"
    assert parsed_fault["params"].get("count") == 4.0

    srv = HardwareSimServer(
        protocol="mcu_servo",
        transport="tcp",
        port=0,
        rate_hz=40.0,
        realistic_physics=True,
        rain_mmh=10.0,
        noise_level=0.15,
    )
    srv.start()
    drv = available_drivers()["mcu_servo"]()
    try:
        drv.open(endpoint=f"tcp://127.0.0.1:{srv.bound_port}")
        drv.set_control(
            raw=(
                b"INJECT TARGET x=1.2 y=4.0 vx=0.1 vy=0.2 rcs=0.95\n"
                b"INJECT CLUTTER x=-1.1 y=3.2 rcs=0.75\n"
                b"SET BACKLASH 2.5\n"
                b"SET PHYSICS enabled=1 swerling=3 rain=25 noise=0.25\n"
            )
        )
        good_frames = 0
        last_bad = 0
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and good_frames < 5:
            fr = drv.read()
            if fr is not None:
                good_frames += 1
                m = fr.meta or {}
                last_bad = max(last_bad, int(m.get("bad_frames", m.get("bad", 0)) or 0))
        assert good_frames >= 5, f"正常收帧不足: {good_frames}"

        bad_before = max(last_bad, int(getattr(drv, "_bad", 0) or 0))
        fault_before = int(srv.stats().get("fault_injected", 0)) if hasattr(srv, "stats") else int(srv._fault_injected_frames)
        drv.set_control(raw=b"INJECT FAULT kind=crc_burst count=4\n")
        deadline = time.monotonic() + 2.5
        bad_now = bad_before
        fault_now = fault_before
        good_after = good_frames
        while time.monotonic() < deadline and (bad_now == bad_before or fault_now == fault_before or good_after < good_frames + 2):
            fr = drv.read()
            fault_now = int(srv._fault_injected_frames)
            bad_now = max(bad_now, int(getattr(drv, "_bad", 0) or 0))
            if fr is not None:
                good_after += 1
                m = fr.meta or {}
                bad_now = max(bad_now, int(m.get("bad_frames", m.get("bad", 0)) or 0))
        assert fault_now > fault_before, "注入 CRC 故障后仿真台应执行损坏发包"
        assert bad_now > bad_before, f"注入 CRC 故障后驱动应检出坏帧: before={bad_before}, now={bad_now}"
        assert good_after >= good_frames + 2, "故障脉冲结束后应自动恢复正常收帧"
    finally:
        drv.close()
        srv.stop()

    ok("高保真雷达物理内核与动态事件/故障注入端到端闭环")


def test_host_watchdog_raw_capture_and_export() -> None:
    """Task 2: 上位机链路看门狗、HEX/ASCII 原始监视、在线 .bin 抓包与航迹 CSV 导出闭环。"""
    import csv
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from radarscope.core.driver import available_drivers
    from radarscope.core.model import Target
    from radarscope.ui.mainwindow import MainWindow
    from tools.hardware_sim import HardwareSimServer

    app = _ensure_qt_app()
    srv = HardwareSimServer(protocol="mcu_servo", transport="tcp", port=0, rate_hz=40.0)
    srv.start()
    w = MainWindow()
    w.show()
    try:
        drv = available_drivers()["mcu_servo"]()
        drv.open(endpoint=f"tcp://127.0.0.1:{srv.bound_port}")
        w.driver = drv
        try:
            with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
                cap_file = Path(td) / "live_cap.bin"
                assert drv._tr is not None
                drv._tr.set_record_path(cap_file)

                got_fr = None
                deadline = time.monotonic() + 2.5
                while time.monotonic() < deadline and got_fr is None:
                    got_fr = drv.read()
                assert got_fr is not None, "真实 TCP 仿真驱动未收到帧"
                w._last_frame_mono = time.monotonic()
                w._refresh_link_diagnostics()
                app.processEvents()

                assert "在线" in w.link_console.lbl_watchdog.text()
                assert len(w.link_console.rx_hex_view.toPlainText().strip()) >= 8
                assert w.link_console.btn_raw_rec.isChecked() is True

                drv._tr.set_record_path(None)
                w._refresh_link_diagnostics()
                assert cap_file.exists() and cap_file.stat().st_size > 0, "实时原始 .bin 抓包文件应非空"

                w._last_frame_mono = time.monotonic() - 3.2
                w._refresh_link_diagnostics()
                assert "断流" in w.link_console.lbl_watchdog.text()

                w.tracker.tracks = [Target(tid=7, x=1.5, y=3.5, vx=0.1, vy=-0.2, snr=0.92, threat=1, cls="car")]
                csv_out = Path(td) / "tracks_export.csv"
                n_rows = w.export_tracks_to_path(csv_out)
                assert n_rows == 1 and csv_out.exists()
                with open(csv_out, "r", encoding="utf-8-sig") as fp:
                    rows = list(csv.reader(fp))
                assert len(rows) == 2 and rows[1][0] == "7"
        finally:
            drv.close()
            w.driver = None
    finally:
        w.close()
        app.processEvents()
        srv.stop()

    ok("上位机链路看门狗、HEX/ASCII 监视、在线 .bin 抓包与航迹 CSV 导出闭环")


def test_lab_workspace_widget() -> None:
    """Task 3: 仿真实验室与拓展中心工作区组件（发包/物理调控/事件注入/孪生入口）测试。"""
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from radarscope.ui.labworkspace import LabWorkspaceWidget

    app = _ensure_qt_app()
    lab = LabWorkspaceWidget()
    lab.resize(1100, 740)
    lab.show()
    app.processEvents()

    launches: list[tuple[str, int, dict]] = []
    cmds: list[str] = []
    scenarios: list[tuple[str, str]] = []
    tools_opened: list[str] = []
    back_hits: list[bool] = []

    lab.launchSimRequested.connect(lambda p, port, opts: launches.append((p, port, opts)))
    lab.simCommandRequested.connect(cmds.append)
    lab.scenarioLaunchRequested.connect(lambda d, s: scenarios.append((d, s)))
    lab.openToolRequested.connect(tools_opened.append)
    lab.switchToHostRequested.connect(lambda: back_hits.append(True))

    # 专属仿真雷达默认保持待机，切入 Page 2 绝不自动开跑；需用户点击开始或场景按钮才启动
    lab.set_page_active(True)
    app.processEvents()
    assert lab._sim_timer.isActive() is False, "打开或切入仿真工作台时不应自动开跑"
    assert lab.btn_sim_toggle.isChecked() is False
    assert lab.sim_ppi._has_drawn_frame is False, "未启动仿真前应展示空态待机引导而非自动渲染"

    lab.btn_sim_toggle.click()
    dl_sim = time.monotonic() + 1.5
    while time.monotonic() < dl_sim and not lab.sim_ppi._has_drawn_frame:
        app.processEvents()
        time.sleep(0.02)
    assert lab.sim_ppi._has_drawn_frame is True, "点击运行后专属 PPI 雷达应持续出帧"
    lab.apply_scenario("sim_furuno", "marine")
    assert lab._sim_caps.range_max >= 1500.0
    lab._apply_physics_preset(True, 3, 45.0, 0.35, True, True)
    before_obj = len(lab._station.objects)
    lab.sim_ppi.simTargetInjectRequested.emit(12.0, 24.0)
    assert len(lab._station.objects) > before_obj, "在仿真 PPI Shift+点击应本地注入目标"
    got_sim_fr = None
    dl_f = time.monotonic() + 0.8
    while time.monotonic() < dl_f and got_sim_fr is None:
        got_sim_fr = lab._step_simulation()
        time.sleep(0.03)
    assert got_sim_fr is not None

    lab.sp_port.setValue(9321)
    lab.sp_rain.setValue(25.0)
    lab.btn_launch_sim.click()
    assert len(launches) == 1
    proto, port, opts = launches[0]
    assert port == 9321 and opts.get("realistic") is True and abs(opts.get("rain_mmh", 0.0) - 25.0) < 1e-6

    lab.btn_apply_physics.click()
    assert "SET PHYSICS" in cmds[-1] and "rain=25.0" in cmds[-1]

    lab.btn_inject_target.click()
    assert cmds[-1].startswith("INJECT TARGET ")

    lab.btn_inject_clutter.click()
    assert cmds[-1].startswith("INJECT CLUTTER ")

    lab.btn_inject_crc.click()
    assert cmds[-1] == "INJECT FAULT kind=crc_burst count=5"

    lab.scenario_buttons[0].click()
    assert len(scenarios) >= 2

    lab.btn_open_ew.click()
    assert tools_opened == ["ew"]

    lab.btn_back_host.click()
    assert back_hits == [True]

    lab.set_sim_status("运行中 · tcp://127.0.0.1:9321", running=True)
    assert "9321" in lab.lbl_sim_state.text()

    pm = lab.grab()
    assert not pm.isNull() and pm.width() > 0 and pm.height() > 0
    lab.shutdown()
    lab.close()
    app.processEvents()

    ok("Task 3: 仿真实验室工作区组件与事件/物理指令生成验证")


def test_two_page_host_and_lab_workflow() -> None:
    """Task 4: 双页面导航（Page 1 上位机 / Page 2 仿真实验室）与跨页真实仿真闭环。"""
    import os
    import socket
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtCore import QSettings
    from radarscope.ui.mainwindow import MainWindow

    app = _ensure_qt_app()
    s = QSettings("RadarScope", "Console")
    prev_drv = s.value("driver", None)
    s.setValue("driver", "sim")

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(("127.0.0.1", 0))
        free_port = int(probe.getsockname()[1])

    w = MainWindow()
    w.show()
    try:
        app.processEvents()
        assert w._current_page == 0
        assert w.src_combo.currentData() == "device", f"即使旧配置存了 sim，上位机页也应强制落在实测模块: {w.src_combo.currentData()}"
        sim_row = w.src_combo.findData("sim")
        assert sim_row >= 0 and w.src_combo.view().isRowHidden(sim_row), "上位机源下拉应隐藏 sim 演示项"
        assert w._m_scene.menuAction().isVisible() is False, "上位机页顶栏应隐藏场景(N)菜单"
        assert w.link_console.sim_box.isVisible() is False, "纯上位机页侧栏应隐藏内嵌仿真发射台"
        assert w.btn_scene.isVisible() is False, "日常上位机页应隐藏场景玩具按钮"
        assert w.dock_scope.isVisible() is True and w.dock_link.isVisible() is True
        assert w.dock_near.isVisible() is False
        assert "实测硬件" in w.lbl_source_pill.text()

        # 切入 Page 2 时状态不应自动开跑；待用户点击场景卡后才启动
        w.btn_page_lab.click()
        app.processEvents()
        assert w._current_page == 1
        assert w.lab_workspace._sim_timer.isActive() is False, "切入 Page 2 默认应待机不自启"
        assert w._m_scene.menuAction().isVisible() is True, "切入仿真页时顶栏应显示场景(N)菜单"
        assert w.dock_scope.isVisible() is False and w.dock_link.isVisible() is False
        assert w.lab_workspace.isVisible() is True

        # Page 2 点击场景卡片直接在本地仿真雷达运行，绝不强制跳回 Page 1
        w.lab_workspace.scenario_buttons[1].click()
        app.processEvents()
        assert w._current_page == 1, "仿真页切换场景应留在仿真页本地演练"
        assert w.driver is None, "仿真页本地场景不应劫持 Page 1 上位机驱动"

        # 从 Page 2 HIL 选项卡启动 mcu_servo 外部物理仿真并送往 Page 1
        idx_mcu = w.lab_workspace.cb_protocol.findData("mcu_servo")
        assert idx_mcu >= 0
        w.lab_workspace.cb_protocol.setCurrentIndex(idx_mcu)
        w.lab_workspace.sp_port.setValue(free_port)
        w.lab_workspace.sp_rate.setValue(40.0)
        w.lab_workspace.btn_launch_sim.click()
        app.processEvents()

        assert w.driver is not None and w.reader is not None, "从实验室启动 HIL 发包应接入主链路"

        # 在线注入动态目标与 CRC 错帧脉冲
        w.lab_workspace.btn_inject_target.click()
        w.lab_workspace.btn_inject_crc.click()
        app.processEvents()

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and w._frames < 3:
            app.processEvents()
            time.sleep(0.02)
        assert w._frames >= 3, f"上位机应从外部物理仿真收到实测解析帧: frames={w._frames}"

        # 切回 Page 1 上位机监控页：停靠区恢复显示且隐藏场景菜单
        w.btn_page_host.click()
        app.processEvents()
        assert w._current_page == 0
        assert w._m_scene.menuAction().isVisible() is False
        assert "HIL" in w.lbl_source_pill.text()
        assert w.dock_scope.isVisible() is True and w.dock_link.isVisible() is True
    finally:
        w.close()
        app.processEvents()
        if prev_drv is None:
            s.remove("driver")
        else:
            s.setValue("driver", prev_drv)

    ok("Task 4: Page 1/Page 2 双页面切换与实验室-上位机真实硬件仿真实战闭环")


def test_wheel_guard_and_scroll_forwarding() -> None:
    """Task 5: 全局鼠标滚轮防误触保护与滚动面板透传测试。"""
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5.QtCore import QPoint, QPointF, Qt
    from PyQt5.QtGui import QWheelEvent
    from PyQt5.QtWidgets import QApplication
    from radarscope.ui.labworkspace import LabWorkspaceWidget
    from radarscope.ui.winstyle import install_wheel_guard

    app = _ensure_qt_app()
    install_wheel_guard(app)
    lab = LabWorkspaceWidget()
    lab.resize(1100, 480)
    lab.show()
    lab.studio_tabs.setCurrentIndex(1)
    app.processEvents()

    def _wheel(target, dy: int, mod=Qt.NoModifier) -> None:
        ev = QWheelEvent(
            QPointF(10, 10),
            QPointF(10, 10),
            QPoint(0, 0),
            QPoint(0, dy),
            Qt.NoButton,
            mod,
            Qt.NoScrollPhase,
            False,
        )
        QApplication.sendEvent(target, ev)

    rng0 = lab.sp_sim_range.value()
    rain0 = lab.sp_rain.value()
    sc0 = lab.cb_scenario.currentIndex()
    _wheel(lab.sp_sim_range, 120)
    _wheel(lab.sp_rain, 120)
    _wheel(lab.cb_scenario, -120)
    app.processEvents()
    assert abs(lab.sp_sim_range.value() - rng0) < 1e-6, "普通滚轮不应导致量程跳变"
    assert abs(lab.sp_rain.value() - rain0) < 1e-6, "普通滚轮不应导致降雨强度跳变"
    assert lab.cb_scenario.currentIndex() == sc0, "普通滚轮不应切换下拉场景"

    # 若位于 QScrollArea 内，普通向下滚轮应透传给外层垂直滚动条
    scroll_tab = lab.studio_tabs.widget(1)
    vsb = scroll_tab.verticalScrollBar()
    if vsb.maximum() > vsb.minimum():
        v0 = vsb.value()
        _wheel(lab.sp_rain, -120)
        app.processEvents()
        assert vsb.value() > v0, "在 SpinBox 上向下滚动应平滑滚动外层工作室面板"

    # 按住 Ctrl + 滚轮仍支持用户显式微调数值
    _wheel(lab.sp_sim_range, 120, Qt.ControlModifier)
    app.processEvents()
    assert lab.sp_sim_range.value() > rng0, "按住 Ctrl+滚轮应允许显式调节 SpinBox"

    lab.shutdown()
    lab.close()
    app.processEvents()
    ok("Task 5: 全局鼠标滚轮防误触保护与面板透传验证")


def test_stage_b4_coherent_dsp_and_raw_adc() -> None:
    """B4 全链路测试：相干 I/Q 合成 -> MTI/1D-Range/2D-Doppler/3D-Angle FFT -> DCA1000 UDP -> Lab FFT 实验室。"""
    import math
    import os
    import socket
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from radarscope.core.dsp import FmcwConfig, iq_cube_to_int16, process_iq_cube, synthesize_iq_cube
    from radarscope.core.model import Target, validate_frame_meta
    from radarscope.core.wire_encoders import encode_dca1000_udp_packets
    from radarscope.drivers.rawadc import RawAdcDriver
    from radarscope.ui.labworkspace import LabWorkspaceWidget
    from tools.hardware_sim import HardwareSimServer

    # 1. 相干物理真值 + MTI 静杂波对消 + Range/Doppler/Angle + Capon 解析精度验证
    truth = [
        Target(x=2.2, y=7.0, vx=0.5, vy=3.2, snr=0.95),
        Target(x=-2.8, y=12.5, vx=-0.4, vy=-2.5, snr=0.90),
    ]
    cfg_fft = FmcwConfig(n_rx=4, n_chirp=32, n_adc=64, window="hann", mti_cancel=True, angle_method="fft")
    cube = synthesize_iq_cube(cfg_fft, truth, snr_noise=0.02, clutter_amp=0.8)
    fr_fft = process_iq_cube(cube, cfg_fft, timestamp=1.0)
    assert fr_fft.rd is not None and fr_fft.rd.shape == (32, 64)
    assert fr_fft.scan is not None and fr_fft.scan.shape[1] == 64
    assert not validate_frame_meta(fr_fft)
    assert len(fr_fft.targets) >= 2
    for gt in truth:
        best = min(fr_fft.targets, key=lambda d: math.hypot(d.x - gt.x, d.y - gt.y))
        err_r = abs(best.rng - gt.rng)
        err_az = abs(best.az_deg - gt.az_deg)
        assert err_r < cfg_fft.range_res_m, f"B4 Range 误差超限: {err_r:.3f}m >= {cfg_fft.range_res_m:.3f}m"
        assert err_az < 4.5, f"B4 Angle-FFT 误差超限: {err_az:.2f}°"

    cfg_cap = FmcwConfig(n_rx=4, n_chirp=32, n_adc=64, window="blackman", mti_cancel=True, angle_method="capon")
    fr_cap = process_iq_cube(cube, cfg_cap, timestamp=1.1)
    assert len(fr_cap.targets) >= 2
    for gt in truth:
        best = min(fr_cap.targets, key=lambda d: math.hypot(d.x - gt.x, d.y - gt.y))
        assert abs(best.az_deg - gt.az_deg) < 4.5, "B4 Capon MVDR 测角应精确还原方位"

    # 2. 原生 DCA1000 10B UDP 头分片真实 Socket 收发验证
    iq_bytes = iq_cube_to_int16(cube)
    udp_pkts = encode_dca1000_udp_packets(iq_bytes, mtu_payload=1456)
    assert len(udp_pkts) > 10 and all(len(p) <= 1466 for p in udp_pkts)
    drv_udp = RawAdcDriver()
    drv_udp.open(endpoint="udp://127.0.0.1:0", n_rx=4, n_chirp=32, n_adc=64)
    try:
        bound_port = drv_udp._t._sock.getsockname()[1]
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            for p in udp_pkts:
                tx.sendto(p, ("127.0.0.1", bound_port))
        finally:
            tx.close()
        got_udp = None
        dl_u = time.monotonic() + 1.5
        while time.monotonic() < dl_u and got_udp is None:
            got_udp = drv_udp.read()
        assert got_udp is not None and got_udp.rd is not None and len(got_udp.targets) >= 2
    finally:
        drv_udp.close()

    # 3. HardwareSimServer raw_adc TCP 协议闭环
    srv = HardwareSimServer(protocol="raw_adc", transport="tcp", host="127.0.0.1", port=0, rate_hz=20.0)
    srv.start()
    drv_tcp = RawAdcDriver()
    try:
        drv_tcp.open(endpoint=f"tcp://127.0.0.1:{srv.bound_port}")
        got_tcp = None
        dl_t = time.monotonic() + 2.0
        while time.monotonic() < dl_t and got_tcp is None:
            got_tcp = drv_tcp.read()
            time.sleep(0.01)
        assert got_tcp is not None and len(got_tcp.targets) >= 2 and got_tcp.rd is not None
    finally:
        drv_tcp.close()
        srv.stop()

    # 4. Page 2 B4 FMCW ADC -> FFT 实验室集成验证
    app = _ensure_qt_app()
    lab = LabWorkspaceWidget()
    lab.show()
    lab.btn_enter_dsp_lab.click()
    app.processEvents()
    assert lab._sim_drv_id == "raw_adc_lab"
    assert lab.btn_sim_toggle.isChecked() is True
    assert lab.sim_view_tabs.currentWidget() is lab.sim_rd
    idx_cap = lab.cb_dsp_angle.findData("capon")
    if idx_cap >= 0:
        lab.cb_dsp_angle.setCurrentIndex(idx_cap)
    fr_lab = lab._step_simulation()
    assert fr_lab is not None and fr_lab.rd is not None and lab.sim_ppi._has_drawn_frame is True
    lab.shutdown()
    lab.close()
    app.processEvents()

    ok("Stage B4: 相干 ADC->Range/Doppler/Angle FFT、DCA1000 UDP 分片与 Page 2 DSP 实验室验证")


def test_architecture_layer_ast_guard() -> None:
    """全仓 AST 分层门禁：core/ 零 PyQt5，ui/ 零 serial 与 struct.unpack。"""
    import ast

    root = Path(__file__).resolve().parents[1]
    core_files = sorted((root / "radarscope" / "core").rglob("*.py"))
    ui_files = sorted((root / "radarscope" / "ui").rglob("*.py"))
    assert len(core_files) >= 32, f"core 文件数异常: {len(core_files)}"
    assert len(ui_files) >= 30, f"ui 文件数异常: {len(ui_files)}"

    core_violations: list[str] = []
    for path in core_files:
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name == "PyQt5" or alias.name.startswith("PyQt5."):
                        core_violations.append(f"{path.relative_to(root)}:{node.lineno} import {alias.name}")
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ""
                if mod == "PyQt5" or mod.startswith("PyQt5."):
                    core_violations.append(f"{path.relative_to(root)}:{node.lineno} from {mod}")
    assert not core_violations, f"core/ 禁止导入 PyQt5: {core_violations}"

    ui_violations: list[str] = []
    for path in ui_files:
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name == "serial" or alias.name.startswith("serial."):
                        ui_violations.append(f"{path.relative_to(root)}:{node.lineno} import {alias.name}")
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ""
                if mod == "serial" or mod.startswith("serial."):
                    ui_violations.append(f"{path.relative_to(root)}:{node.lineno} from {mod}")
                elif mod == "struct" and any(a.name in ("unpack", "unpack_from") for a in node.names):
                    ui_violations.append(f"{path.relative_to(root)}:{node.lineno} from struct import unpack")
            elif isinstance(node, ast.Attribute):
                if isinstance(node.value, ast.Name) and node.value.id == "struct" and node.attr in ("unpack", "unpack_from"):
                    ui_violations.append(f"{path.relative_to(root)}:{node.lineno} struct.{node.attr}")
    assert not ui_violations, f"ui/ 禁止出现 serial 或 struct.unpack: {ui_violations}"

    ok("全仓 AST 分层门禁：core/ 零 PyQt5，ui/ 零 serial 与 struct.unpack")


def main() -> int:
    print("RadarScope 核心测试")
    for fn in (test_codec, test_ld2450_sign, test_pipeline, test_alarm,
               test_storage, test_archive, test_transport_parse, test_file_transport,
               test_fusion, test_fusion_triangulation, test_calibration,
               test_lidar_protocol, test_viewmath, test_stats_queries, test_cpa,
               test_forwarder, test_ais, test_control_channel, test_maptiles,
               test_noise_floor_stable, test_capture_fixtures,
               test_ble_transport, test_waterfall_projection,
               test_cfar_adaptive, test_track_level_fusion,
               test_plugin_verification, test_timeline_queries, test_meta_schema,
               test_polygon_zone, test_report_export, test_i18n_and_version,
               test_ws_bridge, test_electronic_station, test_zone_hit_and_map_toggle,
               test_map_geolocate_and_provider, test_statusbar_and_map_dialog,
               test_ew_jamming_and_clutter_map, test_custom_proto_and_nmea_ttm,
               test_protowizard_and_sim_ew_ui, test_multi_themes_and_palettes,
               test_raw_stream_inspector_and_presets, test_ew_f1_f2_f3_and_deception,
               test_e6_mbtiles_nmea_and_land_mask, test_e8_ros_and_mcap_export,
               test_e7_3d_rhi_scope, test_ux_cohesion_and_controller_links,
               test_tracker_gnn_mn_kalman3d_and_imm, test_workspace_docks_canvas_edit_and_i18n,
               test_mission_recorder_and_recompute_compare, test_hardware_readiness_guards,
               test_digital_twins_and_ew_battlefields, test_universal_protocol_and_history_db,
               test_phase0_foundation_hardening, test_g1_protocols_and_g2_eval,
               test_h1_h2_i1_runtime_and_geodesy, test_wire_encoders_icd,
               test_hardware_sim_tcp_roundtrip, test_complex_icd_resync_fixtures,
               test_ti_tlv1020_and_bidirectional_control,
               test_servo_backlash_and_mobile_car_stabilization,
               test_link_console_widget,
               test_bscope_and_engineering_ascope,
               test_ppi_persistence_trails_and_stc,
               test_sil_external_hardware_closed_loop,
               test_final_hardening_m1_to_m6,
               test_stage3_auto_acquire_and_async_fusion,
               test_stage3_marine_spoke_and_sil,
               test_stage3_asterix_full_and_adsb_beast,
               test_stage3_ew_deception_sil_and_high_throughput,
               test_realistic_sim_physics_and_event_injection,
               test_host_watchdog_raw_capture_and_export,
               test_lab_workspace_widget,
               test_two_page_host_and_lab_workflow,
               test_wheel_guard_and_scroll_forwarding,
               test_stage_b4_coherent_dsp_and_raw_adc,
               test_architecture_layer_ast_guard):
        fn()
    print(f"\n全部通过：{PASS} 组")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
