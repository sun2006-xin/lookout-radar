"""性能基准：量一下这台软件的瓶颈到底在哪。

存在的理由很实际 —— "要不要用 Rust 重构"这种问题，凭感觉讨论没有意义。
把每帧的时间拆开看清楚，才知道值不值得换语言：
  · 如果 80% 时间在 numpy 的散射/FFT 里，那已经是 C 的速度，换语言没收益
  · 如果 80% 时间在 Python 循环里，那 Rust（或 Cython/PyO3）就有意义

用法：
    .venv\\Scripts\\python.exe tools\\bench.py

输出是 Markdown 表格，可以直接贴进 docs/ADR。
"""
from __future__ import annotations

import platform
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

for _s in (sys.stdout, sys.stderr):
    if _s is not None and hasattr(_s, "reconfigure"):
        try:
            _s.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass

import numpy as np

import radarscope.drivers  # noqa: F401  注册驱动
from radarscope.core import pipeline
from radarscope.core.driver import available_drivers
from radarscope.core.model import Capabilities, Target
from radarscope.core.tracker import Tracker


def timeit(fn, n: int = 60, warmup: int = 5) -> float:
    """返回单次耗时的中位数（毫秒）。中位数比均值更抗偶发卡顿。"""
    for _ in range(warmup):
        fn()
    samples = []
    for _ in range(n):
        t0 = time.perf_counter()
        fn()
        samples.append((time.perf_counter() - t0) * 1000.0)
    return statistics.median(samples)


# --------------------------------------------------------------------------- #
def bench_drivers() -> list[tuple[str, str, float, int]]:
    """各驱动的单帧耗时与产出帧率。"""
    rows = []
    for did, cls in sorted(available_drivers().items()):
        if getattr(cls, "source", "") not in ("sim",):
            continue                       # 真实设备没接，跳过
        try:
            d = cls()
            d.open()
        except Exception as exc:
            rows.append((did, cls.label, -1.0, 0))
            print(f"  [skip] {did}: {exc}")
            continue
        frames = 0
        t_emit = []
        t_last = time.perf_counter()
        t0 = time.perf_counter()
        while frames < 30 and time.perf_counter() - t0 < 3.0:
            f = d.read()
            now = time.perf_counter()
            if f is not None:
                frames += 1
                t_emit.append((now - t_last) * 1000.0)
                t_last = now
        d.close()
        ms = statistics.median(t_emit) if t_emit else -1.0
        rows.append((did, cls.label, ms, frames))
    return rows


def bench_pipeline() -> list[tuple[str, float]]:
    """补全流水线各环节耗时（这是每帧都要跑的）。"""
    caps = Capabilities(has_scan=True, has_azimuth=True, az_fov=120.0,
                        range_min=0.2, range_max=8.0)
    # 造一帧有内容的矩阵
    from radarscope.core.model import RadarFrame
    f_src = pipeline.synthesize_scan(
        caps, [Target(x=1.0, y=3.0), Target(x=-2.0, y=5.0), Target(x=0.5, y=6.0)])

    rng = np.random.default_rng(7)
    scan = np.clip(f_src.scan + rng.normal(0.02, 0.01, f_src.scan.shape), 0, 1).astype(np.float32)
    frame = RadarFrame(timestamp=time.monotonic(), scan=scan,
                       az_axis=f_src.az_axis, r_axis=f_src.r_axis)

    out = [
        ("CFAR 检测（CA, 121×144）", timeit(lambda: pipeline.detect_targets(frame, 0.30, cfar_mode="ca"), 40)),
        ("CFAR 检测（GO 自适应）", timeit(lambda: pipeline.detect_targets(frame, 0.30, cfar_mode="auto"), 40)),
        ("CFAR 检测（OS 有序统计）", timeit(lambda: pipeline.detect_targets(frame, 0.30, cfar_mode="os"), 40)),
        ("矩阵反投影（目标→矩阵）", timeit(lambda: pipeline.synthesize_scan(
            caps, [Target(x=1.0, y=3.0), Target(x=-2.0, y=5.0)]), 40)),
        ("距离剖面", timeit(lambda: pipeline.range_profile(frame), 40)),
    ]
    return out


def bench_tracker() -> list[tuple[str, float]]:
    trk = Tracker()
    dets = [Target(x=0.2 * i, y=3.0 + 0.1 * i, snr=0.6) for i in range(8)]

    def step() -> None:
        trk.update(dets, 0.05, -1)

    return [("航迹关联+滤波（8 目标）", timeit(step, 200))]


def bench_dsp() -> list[tuple[str, float]]:
    """阶段 B4：相干 FMCW ADC -> 2D-FFT + Angle-FFT / Capon 单帧耗时（<20ms 门禁）。"""
    from radarscope.core.dsp import FmcwConfig, process_iq_cube, synthesize_iq_cube

    targets = [
        Target(x=2.1, y=6.2, vx=0.35, vy=1.4, snr=0.92),
        Target(x=-3.0, y=10.4, vx=-0.25, vy=-2.1, snr=0.88),
        Target(x=1.6, y=14.5, vx=0.15, vy=2.6, snr=0.86),
    ]
    cfg_s = FmcwConfig(n_rx=4, n_chirp=32, n_adc=64, angle_method="fft")
    cube_s = synthesize_iq_cube(cfg_s, targets)
    cfg_cap = FmcwConfig(n_rx=4, n_chirp=64, n_adc=128, angle_method="capon")
    cube_cap = synthesize_iq_cube(cfg_cap, targets)
    return [
        ("相干 DSP 1D/2D/Angle FFT (4×32×64)", timeit(lambda: process_iq_cube(cube_s, cfg_s), 50)),
        ("相干 DSP FFT+Capon MVDR (4×64×128)", timeit(lambda: process_iq_cube(cube_cap, cfg_cap), 30)),
    ]


def bench_ppi_math() -> list[tuple[str, float]]:
    """PPI 渲染里纯 numpy 的部分（不含 Qt 绘制）。

    LUT 散射 + 两趟 3×3 膨胀是最耗时的两块，单独测它们就能判断
    "换语言有没有用"。
    """
    res = 512
    rng = np.random.default_rng(3)
    # 模拟 360×200 的融合栅格映射到 512² 画布
    n_az, n_rng = 360, 200
    idx = rng.integers(0, res * res, n_az * n_rng)
    vals = rng.random(n_az * n_rng).astype(np.float32)
    buf = np.zeros(res * res, dtype=np.float32)

    def scatter() -> None:
        buf[:] = 0.0
        buf[idx] = np.maximum(buf[idx], vals)

    a = (rng.random((res, res)) * 255).astype(np.uint8)

    def dilate() -> None:
        b = a.copy()
        np.maximum(b[1:, :], a[:-1, :], out=b[1:, :])
        np.maximum(b[:-1, :], a[1:, :], out=b[:-1, :])
        c = b.copy()
        np.maximum(c[:, 1:], b[:, :-1], out=c[:, 1:])
        np.maximum(c[:, :-1], b[:, 1:], out=c[:, :-1])

    return [
        ("PPI LUT 散射（7.2 万格）", timeit(scatter, 60)),
        ("PPI 两趟 3×3 膨胀（512²）", timeit(dilate, 60)),
    ]


def bench_storage() -> list[tuple[str, float]]:
    import tempfile
    from radarscope.core.storage import Store
    td = tempfile.mkdtemp()
    st = Store(Path(td) / "b.db")
    st.start_session("bench", "x", Capabilities(name="bench"))
    dets = [Target(x=0.1 * i, y=2.0, tid=i) for i in range(8)]

    def one() -> None:
        st.record_tracks(time.time(), dets)
        st.flush(force=True)

    ms = timeit(one, 40)
    st.end_session("done")
    st.close()
    return [("SQLite 写一帧航迹（8 目标，强制提交）", ms)]


def bench_high_throughput_ui(
    n_targets: int = 2000,
    n_az: int = 360,
    n_rng: int = 256,
) -> list[tuple[str, float]]:
    """可选：在 PyQt5 无头模式可用时压测千点级 PPIWidget / BScopeWidget 单帧渲染耗时。"""
    import os
    try:
        from PyQt5.QtWidgets import QApplication
        from radarscope.core.model import RadarFrame
        from radarscope.ui.bscope import BScopeWidget
        from radarscope.ui.ppi import PPIWidget
    except Exception:
        return []

    if not os.environ.get("QT_QPA_PLATFORM") and sys.platform != "win32":
        os.environ["QT_QPA_PLATFORM"] = "offscreen"

    try:
        _app = QApplication.instance() or QApplication([])
    except Exception:
        return []

    caps = Capabilities(
        name="HighThroughputBench",
        form="omni",
        has_scan=True,
        has_azimuth=True,
        has_targets=True,
        has_velocity=True,
        az_fov=360.0,
        range_min=0.5,
        range_max=100.0,
    )
    rng = np.random.default_rng(42)
    az_ax = np.radians(np.linspace(-180.0, 180.0, n_az, endpoint=False, dtype=np.float32))
    r_ax = np.linspace(0.5, 100.0, n_rng, dtype=np.float32)
    scan = rng.uniform(0.0, 0.35, size=(n_az, n_rng)).astype(np.float32)
    tracks = [
        Target(
            x=float(rng.uniform(-75.0, 75.0)),
            y=float(rng.uniform(-75.0, 75.0)),
            vx=float(rng.uniform(-8.0, 8.0)),
            vy=float(rng.uniform(-8.0, 8.0)),
            snr=0.75,
            tid=i + 1,
            locked=(i == 0),
        )
        for i in range(n_targets)
    ]

    ppi: PPIWidget | None = None
    bs: BScopeWidget | None = None
    ts_box = [1.0]
    try:
        ppi = PPIWidget()
        ppi.resize(520, 520)
        ppi.set_capabilities(caps)

        bs = BScopeWidget()
        bs.resize(520, 260)
        bs.set_capabilities(caps)

        def step_ppi() -> None:
            ts_box[0] += 0.05
            fr = RadarFrame(timestamp=ts_box[0], scan=scan, az_axis=az_ax, r_axis=r_ax, targets=tracks)
            ppi.push_frame(fr, tracks)
            ppi.grab()

        def step_bscope() -> None:
            ts_box[0] += 0.05
            fr = RadarFrame(timestamp=ts_box[0], scan=scan, az_axis=az_ax, r_axis=r_ax, targets=tracks)
            bs.push_frame(fr, tracks)
            bs.grab()

        ppi_ms = timeit(step_ppi, n=25, warmup=3)
        bs_ms = timeit(step_bscope, n=25, warmup=3)
    finally:
        for w in (ppi, bs):
            if w is not None:
                try:
                    w.close()
                except Exception:
                    pass

    return [
        (f"PPI 千点渲染（{n_targets}目标 + {n_az}×{n_rng}）", ppi_ms),
        (f"BScope 千点渲染（{n_targets}目标 + {n_az}×{n_rng}）", bs_ms),
    ]


# --------------------------------------------------------------------------- #
def main() -> int:
    print(f"机器：{platform.processor() or platform.machine()} · "
          f"{platform.system()} {platform.release()}")
    print(f"Python {sys.version.split()[0]} · numpy {np.__version__}")
    print()

    print("## 驱动单帧耗时\n")
    print("| 驱动 | 名称 | 单帧(ms) | 采样帧数 |")
    print("|---|---|---:|---:|")
    for did, label, ms, n in bench_drivers():
        print(f"| `{did}` | {label} | {ms:.1f} | {n} |")
    print()

    rows = bench_pipeline() + bench_tracker() + bench_dsp() + bench_ppi_math() + bench_storage()
    print("## 每帧固定开销\n")
    print("| 环节 | 中位耗时(ms) |")
    print("|---|---:|")
    total = 0.0
    for name, ms in rows:
        print(f"| {name} | {ms:.2f} |")
        total += ms
    print(f"| **合计** | **{total:.2f}** |")
    print()
    print(f"→ 单帧预算 50 ms（20 fps）时，占用 {total / 50 * 100:.0f}%。")

    ui_rows = bench_high_throughput_ui()
    if ui_rows:
        print()
        print("## 高通量千点 UI 渲染（PyQt5）\n")
        print("| 控件场景 | 中位耗时(ms) |")
        print("|---|---:|")
        for name, ms in ui_rows:
            print(f"| {name} | {ms:.2f} |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
