"""全链路 SIL 闭环考核门禁（HardwareSimServer <-> TCP Socket <-> RadarEngineRuntime）。

验证仿真端物理真值与上位机无头引擎通过真实 Socket 收包、解帧、标定/位姿补偿、
CFAR/跟踪后产出的航迹之间的 OSPA / GOSPA 闭环精度，并输出 Markdown 指标汇总表。

用法：
    .venv\\Scripts\\python.exe tools\\eval_sil.py
"""
from __future__ import annotations

import argparse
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
}
_OSPA_CUTOFF_M = 2.0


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
    duration_s: float = 1.2,
    backlash_deg: float = 0.0,
    car_speed: float = 0.0,
    rate_hz: float = 20.0,
) -> dict:
    """运行单协议全链路 TCP SIL 闭环考核，返回帧数、错帧与 OSPA/GOSPA 统计字典。"""
    if protocol not in _PROTOCOL_TO_DRIVER:
        raise ValueError(
            f"Unsupported protocol {protocol!r}; expected one of {sorted(_PROTOCOL_TO_DRIVER)}"
        )
    mapped_driver = _PROTOCOL_TO_DRIVER[protocol]

    # hardware_sim.py 在反向扫掠 (_servo_dir < 0) 时输出 reported_az = true_az - backlash_deg；
    # SweepCalib 对方位角叠加 reverse_offset_deg，故正值 +backlash_deg 可精确抵消回差双影。
    calib: SweepCalib | None = None
    if protocol in ("mcu_servo", "mcu_car") and abs(float(backlash_deg)) > 1e-9:
        calib = SweepCalib(forward_offset_deg=0.0, reverse_offset_deg=float(backlash_deg))

    srv = HardwareSimServer(
        protocol=protocol,
        transport="tcp",
        host="127.0.0.1",
        port=0,
        rate_hz=rate_hz,
        backlash_deg=backlash_deg,
        car_speed=car_speed,
    )
    srv.start()
    rt: RadarEngineRuntime | None = None
    ospas: list[float] = []
    gospas: list[float] = []
    snap: dict = {"frames": 0, "good_frames": 0, "bad_frames": 0, "tracks": []}

    try:
        rt = RadarEngineRuntime(
            driver_id=mapped_driver,
            endpoint=f"tcp://127.0.0.1:{srv.bound_port}",
            sweep_calib=calib,
            world_frame=(float(car_speed) > 0.0),
        )
        rt.open()
        deadline = time.monotonic() + max(0.1, float(duration_s))
        while time.monotonic() < deadline:
            frame = rt.step()
            if frame is None:
                time.sleep(0.005)
                continue
            snap = rt.snapshot()
            truth_tgts = _targets_from_truth(srv.truth_snapshot()["targets"])
            track_tgts = _targets_from_tracks(snap.get("tracks", []))
            ospa_val, _, _ = ospa_distance(truth_tgts, track_tgts, c=_OSPA_CUTOFF_M)
            gospa_res = gospa_distance(truth_tgts, track_tgts, c=_OSPA_CUTOFF_M)
            ospas.append(float(ospa_val))
            gospas.append(float(gospa_res["gospa"]))
        snap = rt.snapshot()
    finally:
        if rt is not None:
            rt.close()
        srv.stop()

    return {
        "protocol": str(protocol),
        "frames": int(snap.get("frames", 0)),
        "good_frames": int(snap.get("good_frames", 0)),
        "bad_frames": int(snap.get("bad_frames", 0)),
        "mean_ospa": float(sum(ospas) / len(ospas)) if ospas else float(_OSPA_CUTOFF_M),
        "mean_gospa": float(sum(gospas) / len(gospas)) if gospas else float(_OSPA_CUTOFF_M),
        "tracks_final": len(snap.get("tracks", [])),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Lookout 全链路 SIL 闭环精度考核")
    parser.add_argument("--duration", type=float, default=1.2, help="单协议运行时长（秒）")
    parser.add_argument("--rate", type=float, default=20.0, help="仿真发包频率（Hz）")
    args = parser.parse_args(argv)

    cases = [
        ("ti_mmwave", 0.0, 0.0),
        ("ld2450", 0.0, 0.0),
        ("mcu_servo (backlash=3°)", 3.0, 0.0),
        ("mcu_car (speed=1m/s)", 3.0, 1.0),
    ]
    proto_keys = ["ti_mmwave", "ld2450", "mcu_servo", "mcu_car"]

    print("| 协议场景 | 帧数 | 好帧 | 错帧 | 平均 OSPA | 平均 GOSPA | 终态航迹数 |")
    print("|---|---:|---:|---:|---:|---:|---:|")
    for (label, bl, spd), proto in zip(cases, proto_keys):
        res = run_sil_benchmark(
            protocol=proto,
            duration_s=args.duration,
            backlash_deg=bl,
            car_speed=spd,
            rate_hz=args.rate,
        )
        print(
            f"| {label} | {res['frames']} | {res['good_frames']} | {res['bad_frames']} | "
            f"{res['mean_ospa']:.3f} | {res['mean_gospa']:.3f} | {res['tracks_final']} |"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
