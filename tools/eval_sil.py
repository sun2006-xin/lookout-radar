"""全链路 SIL 闭环考核门禁（HardwareSimServer <-> TCP Socket <-> RadarEngineRuntime）。

验证仿真端物理真值与上位机无头引擎通过真实 Socket 收包、解帧、标定/位姿补偿、
CFAR/跟踪后产出的航迹之间的 OSPA / GOSPA 闭环精度，并输出 Markdown 指标汇总表。

用法：
    .venv\\Scripts\\python.exe tools\\eval_sil.py
"""
from __future__ import annotations

import argparse
import logging
import math
import sys
import time
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

for _s in (sys.stdout, sys.stderr):
    if _s is not None and hasattr(_s, "reconfigure"):
        try:
            _s.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass

import radarscope.drivers  # noqa: E402, F401
from radarscope.core.calibration import SweepCalib  # noqa: E402
from radarscope.core.driver import get_driver  # noqa: E402
from radarscope.core.fusion import FusionEngine, SensorSpec  # noqa: E402
from radarscope.core.metrics import gospa_distance, ospa_distance  # noqa: E402
from radarscope.core.model import Target  # noqa: E402
from radarscope.core.runtime import RadarEngineRuntime  # noqa: E402
from tools.hardware_sim import HardwareSimServer  # noqa: E402

_PROTOCOL_TO_DRIVER: dict[str, str] = {
    "ti_mmwave": "ti_mmwave",
    "ld2450": "ld2450",
    "ld19": "ldlidar",
    "mcu_servo": "mcu_servo",
    "mcu_car": "mcu_car",
    "marine_spoke": "marine_spoke",
    "asterix_cat048": "asterix",
    "adsb_beast": "adsb",
    "raw_adc": "raw_adc",
}
_OSPA_CUTOFF_M = 10.0
LOG = logging.getLogger("radarscope.eval_sil")


def _targets_from_truth(raw_targets: list[dict]) -> list[Target]:
    return [
        Target(
            x=float(t.get("x", 0.0)),
            y=float(t.get("y", 0.0)),
            z=float(t.get("z", 0.0)),
            vx=float(t.get("vx", 0.0)),
            vy=float(t.get("vy", 0.0)),
        )
        for t in raw_targets
    ]


def _targets_from_tracks(raw_tracks: list[dict]) -> list[Target]:
    return [
        Target(
            x=float(t.get("x", 0.0)),
            y=float(t.get("y", 0.0)),
            z=float(t.get("z", 0.0)),
            vx=float(t.get("vx", 0.0)),
            vy=float(t.get("vy", 0.0)),
            tid=int(t.get("tid", -1)),
        )
        for t in raw_tracks
    ]


def run_sil_benchmark(
    protocol: str = "ti_mmwave",
    duration_s: float | None = None,
    backlash_deg: float = 0.0,
    car_speed: float = 0.0,
    rate_hz: float | None = None,
    enable_calib: bool = True,
) -> dict:
    """运行单协议全链路 TCP SIL 闭环考核，返回总指标与稳态 OSPA/GOSPA 统计字典。"""
    if protocol not in _PROTOCOL_TO_DRIVER:
        raise ValueError(
            f"Unsupported protocol {protocol!r}; expected one of {sorted(_PROTOCOL_TO_DRIVER)}"
        )
    mapped_driver = _PROTOCOL_TO_DRIVER[protocol]
    is_servo = protocol in ("mcu_servo", "mcu_car")
    is_rotating = protocol == "marine_spoke"
    is_airborne = protocol in ("asterix_cat048", "adsb_beast")
    eff_duration = (
        2.2 if is_rotating else (2.0 if is_servo else (1.5 if is_airborne else 1.2))
    ) if duration_s is None else float(duration_s)
    min_target_frames = (
        82 if (is_servo and eff_duration >= 1.8)
        else (45 if (is_rotating and eff_duration >= 1.8) else 0)
    )
    eff_rate = (30.0 if is_rotating else (40.0 if is_servo else 20.0)) if rate_hz is None else float(rate_hz)

    # hardware_sim.py 在反向扫掠 (_servo_dir < 0) 时输出 reported_az = true_az - backlash_deg；
    # SweepCalib 对方位角叠加 reverse_offset_deg，故正值 +backlash_deg 可精确抵消回差双影。
    calib: SweepCalib | None = None
    if enable_calib and is_servo and abs(float(backlash_deg)) > 1e-9:
        calib = SweepCalib(forward_offset_deg=0.0, reverse_offset_deg=float(backlash_deg))

    srv = HardwareSimServer(
        protocol=protocol,
        transport="tcp",
        host="127.0.0.1",
        port=0,
        rate_hz=eff_rate,
        backlash_deg=backlash_deg,
        car_speed=car_speed,
    )
    srv.start()
    rt: RadarEngineRuntime | None = None
    ospas: list[float] = []
    gospas: list[float] = []
    locs: list[float] = []
    fps: list[int] = []
    fns: list[int] = []
    snap: dict = {"frames": 0, "good_frames": 0, "bad_frames": 0, "tracks": []}

    try:
        rt = RadarEngineRuntime(
            driver_id=mapped_driver,
            endpoint=f"tcp://127.0.0.1:{srv.bound_port}",
            sweep_calib=calib,
            world_frame=(float(car_speed) > 0.0),
        )
        if is_airborne:
            rt.tracker.configure(gate_m=30.0, sigma_az_rad=0.002)
        rt.clutter_map.enabled = True
        rt.open()
        deadline = time.monotonic() + max(0.1, eff_duration)
        hard_deadline = (
            time.monotonic() + max(eff_duration * 2.5, 5.0)
            if min_target_frames > 0
            else deadline
        )
        while time.monotonic() < hard_deadline:
            if len(ospas) >= min_target_frames and time.monotonic() >= deadline:
                break
            frame = rt.step()
            if frame is None:
                time.sleep(0.002)
                continue
            snap = rt.snapshot()
            truth_tgts = _targets_from_truth(srv.truth_snapshot()["targets"])
            track_tgts = _targets_from_tracks(snap.get("tracks", []))
            ospa_val, _, _ = ospa_distance(truth_tgts, track_tgts, c=_OSPA_CUTOFF_M)
            gospa_res = gospa_distance(truth_tgts, track_tgts, c=_OSPA_CUTOFF_M)
            ospas.append(float(ospa_val))
            gospas.append(float(gospa_res["gospa"]))
            locs.append(float(gospa_res["loc"]))
            fps.append(int(gospa_res["fp"]))
            fns.append(int(gospa_res["fn"]))
        snap = rt.snapshot()
    finally:
        if rt is not None:
            try:
                rt.close()
            except Exception as exc:
                LOG.warning("SIL runtime close failed: %s", exc)
        try:
            srv.stop()
        except Exception as exc:
            LOG.warning("SIL hardware sim stop failed: %s", exc)

    if ospas:
        steady_start = int(len(ospas) * 0.75) if (is_servo or is_rotating) and len(ospas) >= 8 else min(2, len(ospas) // 2)
        s_ospas = ospas[steady_start:]
        s_gospas = gospas[steady_start:]
        s_locs = locs[steady_start:]
        s_fps = fps[steady_start:]
        s_fns = fns[steady_start:]
    else:
        s_ospas, s_gospas, s_locs, s_fps, s_fns = [float(_OSPA_CUTOFF_M)], [float(_OSPA_CUTOFF_M)], [0.0], [0], [0]

    return {
        "protocol": str(protocol),
        "frames": int(snap.get("frames", 0)),
        "good_frames": int(snap.get("good_frames", 0)),
        "bad_frames": int(snap.get("bad_frames", 0)),
        "mean_ospa": float(sum(ospas) / len(ospas)) if ospas else float(_OSPA_CUTOFF_M),
        "mean_gospa": float(sum(gospas) / len(gospas)) if gospas else float(_OSPA_CUTOFF_M),
        "steady_ospa": float(sum(s_ospas) / len(s_ospas)),
        "steady_gospa": float(sum(s_gospas) / len(s_gospas)),
        "loc_error": float(sum(s_locs) / len(s_locs)),
        "fp": int(sum(s_fps)),
        "fn": int(sum(s_fns)),
        "tracks_final": len(snap.get("tracks", [])),
    }


def run_ew_deception_sil(
    duration_s: float = 1.6,
    rate_a_hz: float = 4.0,
    rate_b_hz: float = 18.0,
) -> dict:
    """双外部 TCP Socket 多站异步时间外推 + 单站 DRFM 欺骗交叉识别 SIL 闭环考核。"""
    t0 = time.monotonic()
    srv_a = HardwareSimServer(
        protocol="ew_deception",
        transport="tcp",
        host="127.0.0.1",
        port=0,
        rate_hz=float(rate_a_hz),
        station_x=-2.0,
        station_y=0.0,
        station_bearing_deg=0.0,
        world_t0=t0,
    )
    srv_b = HardwareSimServer(
        protocol="ew_deception",
        transport="tcp",
        host="127.0.0.1",
        port=0,
        rate_hz=float(rate_b_hz),
        station_x=2.0,
        station_y=0.0,
        station_bearing_deg=10.0,
        deception_targets=[],
        world_t0=t0,
    )
    eng = FusionEngine(
        n_az=360,
        n_rng=200,
        range_min=0.2,
        range_max=30.0,
        rate=35.0,
        stale_s=1.0,
        async_extrapolate=True,
    )
    eng.cluster_m = 1.8

    fusion_errs: list[float] = []
    gospas: list[float] = []
    fps: list[int] = []
    fns: list[int] = []
    dec_hits = 0
    dec_total = 0
    dec_tp = 0
    dec_fp = 0
    last_real_count = 0
    bad_frames = 0
    opened_drivers: list[object] = []

    try:
        srv_a.start()
        srv_b.start()
        ep_a = f"tcp://127.0.0.1:{srv_a.bound_port}"
        ep_b = f"tcp://127.0.0.1:{srv_b.bound_port}"
        drv_a = get_driver("ti_mmwave")()
        opened_drivers.append(drv_a)
        drv_b = get_driver("ti_mmwave")()
        opened_drivers.append(drv_b)
        drv_a.open(endpoint=ep_a)
        drv_b.open(endpoint=ep_b)
        eng.attach(
            SensorSpec(
                name="Station-A",
                driver="ti_mmwave",
                endpoint=ep_a,
                x=-2.0,
                y=0.0,
                bearing_deg=0.0,
                fov_deg=120.0,
                range_max=30.0,
            ),
            drv_a,
        )
        eng.attach(
            SensorSpec(
                name="Station-B",
                driver="ti_mmwave",
                endpoint=ep_b,
                x=2.0,
                y=0.0,
                bearing_deg=10.0,
                fov_deg=120.0,
                range_max=30.0,
            ),
            drv_b,
        )

        # 等待双站均收到首帧真实 TCP 报文，确保进入共视重叠区
        warmup_dl = time.monotonic() + 2.5
        while time.monotonic() < warmup_dl:
            eng.poll()
            if all(c.frame is not None for c in eng._children):
                break
            time.sleep(0.005)

        eval_dl = time.monotonic() + max(0.2, float(duration_s))
        hard_dl = eval_dl + 2.0
        while time.monotonic() < hard_dl:
            if len(fusion_errs) >= 16 and time.monotonic() >= eval_dl:
                break
            frame = eng.poll()
            if frame is None:
                time.sleep(0.004)
                continue
            truth_snap = srv_a.truth_snapshot()
            real_truth = _targets_from_truth(truth_snap.get("targets", []))
            dec_truth = truth_snap.get("deception_targets", [])
            dec_pts = frame.meta.get("deception_points", [])

            for dtgt in dec_truth:
                dec_total += 1
                if any(
                    math.hypot(float(dx) - float(dtgt["x"]), float(dy) - float(dtgt["y"])) <= 1.5
                    for dx, dy in dec_pts
                ):
                    dec_hits += 1
            for dx, dy in dec_pts:
                if any(
                    math.hypot(float(dx) - float(dtgt["x"]), float(dy) - float(dtgt["y"])) <= 1.5
                    for dtgt in dec_truth
                ):
                    dec_tp += 1
                else:
                    dec_fp += 1

            real_fused = [t for t in frame.targets if getattr(t, "views", 1) >= 2]
            last_real_count = len(real_fused)
            ospa_val, _, _ = ospa_distance(real_truth, real_fused, c=_OSPA_CUTOFF_M)
            gospa_res = gospa_distance(real_truth, real_fused, c=_OSPA_CUTOFF_M)
            fusion_errs.append(float(ospa_val))
            gospas.append(float(gospa_res["gospa"]))
            fps.append(int(gospa_res["fp"]))
            fns.append(int(gospa_res["fn"]))

        bad_frames = sum(int(getattr(c.dev, "_bad", 0)) for c in eng._children)
    finally:
        try:
            eng.detach_all()
        except Exception as exc:
            LOG.warning("EW deception engine detach failed: %s", exc)
        for drv in opened_drivers:
            try:
                drv.close()
            except Exception as exc:
                LOG.warning("EW deception driver close failed: %s", exc)
        for srv in (srv_a, srv_b):
            try:
                srv.stop()
            except Exception as exc:
                LOG.warning("EW deception hardware sim stop failed: %s", exc)

    mean_err = float(sum(fusion_errs) / len(fusion_errs)) if fusion_errs else float(_OSPA_CUTOFF_M)
    mean_gospa = float(sum(gospas) / len(gospas)) if gospas else float(_OSPA_CUTOFF_M)
    dec_recall = float(dec_hits / dec_total) if dec_total > 0 else 0.0
    dec_precision = (
        float(dec_tp / (dec_tp + dec_fp))
        if (dec_tp + dec_fp) > 0
        else (1.0 if dec_total == 0 else 0.0)
    )
    return {
        "protocol": "ew_deception",
        "frames": len(fusion_errs),
        "bad_frames": int(bad_frames),
        "mean_fusion_err": mean_err,
        "mean_gospa": mean_gospa,
        "deception_recall": dec_recall,
        "deception_precision": dec_precision,
        "deception_fp": int(dec_fp),
        "dec_hits": int(dec_hits),
        "dec_total": int(dec_total),
        "fp": int(sum(fps)),
        "fn": int(sum(fns)),
        "tracks_final": int(last_real_count),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Lookout 全链路 SIL 闭环精度考核")
    parser.add_argument("--duration", type=float, default=None, help="单协议运行时长（秒）")
    parser.add_argument("--rate", type=float, default=None, help="仿真发包频率（Hz）")
    args = parser.parse_args(argv)

    cases = [
        ("ti_mmwave", "ti_mmwave", 0.0, 0.0, True),
        ("ld2450", "ld2450", 0.0, 0.0, True),
        ("mcu_servo (backlash=3°, calib)", "mcu_servo", 3.0, 0.0, True),
        ("mcu_servo (backlash=6°, calib)", "mcu_servo", 6.0, 0.0, True),
        ("mcu_servo (backlash=6°, no-calib)", "mcu_servo", 6.0, 0.0, False),
        ("mcu_car (backlash=3°, speed=1m/s)", "mcu_car", 3.0, 1.0, True),
        ("marine_spoke (360° Navico)", "marine_spoke", 0.0, 0.0, True),
        ("asterix_cat048 (空管全量 FRN)", "asterix_cat048", 0.0, 0.0, True),
        ("adsb_beast (Mode-S 30005)", "adsb_beast", 0.0, 0.0, True),
        ("raw_adc (FMCW ADC→2D-FFT)", "raw_adc", 0.0, 0.0, True),
    ]

    print(
        "| 协议场景 | 帧数 | 好帧 | 错帧 | 总 OSPA | 稳态 OSPA | 稳态 GOSPA | "
        "定位误差 | FP | FN | 终态航迹数 |"
    )
    print("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for label, proto, bl, spd, cal in cases:
        res = run_sil_benchmark(
            protocol=proto,
            duration_s=args.duration,
            backlash_deg=bl,
            car_speed=spd,
            rate_hz=args.rate,
            enable_calib=cal,
        )
        print(
            f"| {label} | {res['frames']} | {res['good_frames']} | {res['bad_frames']} | "
            f"{res['mean_ospa']:.3f} | {res['steady_ospa']:.3f} | {res['steady_gospa']:.3f} | "
            f"{res['loc_error']:.3f} | {res['fp']} | {res['fn']} | {res['tracks_final']} |"
        )

    ew_res = run_ew_deception_sil(duration_s=args.duration if args.duration is not None else 1.6)
    print()
    print("| 多站异步抗欺骗场景 | 融合帧数 | 错帧 | 异步融合误差(m) | GOSPA | 欺骗召回率 | 欺骗精准率 | 欺骗误报 | 实目标数 |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|---:|")
    print(
        f"| ew_deception (双TCP异步+DRFM) | {ew_res['frames']} | {ew_res['bad_frames']} | "
        f"{ew_res['mean_fusion_err']:.3f} | {ew_res['mean_gospa']:.3f} | "
        f"{ew_res['deception_recall']:.3f} | {ew_res['deception_precision']:.3f} | "
        f"{ew_res['deception_fp']} | {ew_res['tracks_final']} |"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
