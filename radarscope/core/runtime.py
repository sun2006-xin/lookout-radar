"""无界面雷达核心运行时引擎（Headless RadarEngineRuntime，ROADMAP I1）。

硬约束：零 PyQt5 依赖。同时服务于：
  1. `main.py --daemon` 无头守护服务（Linux/Windows 工控机或容器 7x24 运行 + UDP 转发 + 落库）
  2. 自动化端到端长稳压测与核心链路回归（无需创建 QApplication/QMainWindow）
"""
from __future__ import annotations

import logging
import threading
import time
from math import hypot
from pathlib import Path
from typing import Callable

from . import cpa, pipeline
from .alarm import AlarmEngine, DEFAULT_RULES, extract_auto_acquire_zones
from .calibration import CarrierPose, SweepCalib
from .driver import RadarDriver, get_driver
from .forwarder import Forwarder
from .model import Capabilities, RadarFrame, Target
from .storage import FrameArchive, Store
from .tracker import Tracker

LOG = logging.getLogger("radarscope.runtime")


class RadarEngineRuntime:
    """无 UI 雷达实时处理流水线：驱动采集 -> normalize -> 杂波抑制 -> 跟踪 -> 告警 -> 转发/存储。"""

    def __init__(
        self,
        driver_id: str = "sim",
        endpoint: str = "",
        db_path: str | Path | None = None,
        archive_path: str | Path | None = None,
        forward_target: str | None = None,
        cfar_mode: str = "auto",
        thresh: float = 0.30,
        filter_mode: str = "kalman3d",
        assoc_mode: str = "gnn",
        sweep_calib: SweepCalib | None = None,
        world_frame: bool = False,
        gain: float = 1.0,
        stc: float = 0.0,
        ftc: float = 0.0,
    ) -> None:
        self.driver_id = driver_id
        self.endpoint = endpoint
        self.cfar_mode = cfar_mode
        self.thresh = float(thresh)
        self.sweep_calib = sweep_calib
        self.world_frame = bool(world_frame)
        self.gain = float(gain)
        self.stc = float(stc)
        self.ftc = float(ftc)
        self.latest_pose: CarrierPose | None = None
        self.driver: RadarDriver = get_driver(driver_id)()
        self.caps: Capabilities = Capabilities()
        self.tracker = Tracker(filter_mode=filter_mode, assoc_mode=assoc_mode)
        self.alarm = AlarmEngine(list(DEFAULT_RULES))
        self.clutter_map = pipeline.ClutterMap()
        self.store = Store(db_path) if db_path else None
        self.archive = FrameArchive(archive_path, version=2) if archive_path else None
        self.forwarder = Forwarder()
        if forward_target:
            self.forwarder.configure(enabled=True, target=forward_target, rate_hz=10.0)

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._beam_tracker_tuned = False
        self._last_ts = 0.0
        self.frames = 0
        self.good_frames = 0
        self.bad_frames = 0
        self.errors = 0
        self.last_error = ""
        self._latest_snapshot: dict = {
            "frames": 0,
            "good_frames": 0,
            "bad_frames": 0,
            "tracks": [],
            "alarms": [],
        }

    def open(self) -> Capabilities:
        kw = {"endpoint": self.endpoint} if self.endpoint else {}
        self.driver.open(**kw)
        self.caps = self.driver.resolve_capabilities()
        if self.store is not None:
            self.store.start_session(self.driver_id, self.endpoint, self.caps, note="headless")
        return self.caps

    def _prune_static_tracks(self, suppressed_centers: list[tuple[float, float]]) -> None:
        to_drop: list[int] = []
        for tr in self.tracker.tracks:
            spd = hypot(tr.vx, tr.vy)
            span = self.tracker.track_meas_span(tr.tid)
            for sx, sy in suppressed_centers:
                if hypot(tr.x - sx, tr.y - sy) < 0.70 and spd < 0.28:
                    to_drop.append(tr.tid)
                    break
                if (
                    tr.missed > 0.1
                    and (spd < 0.28 or (tr.missed > 0.55 and spd < 0.80))
                    and hypot(
                        tr.x - tr.vx * min(tr.missed, 2.0) - sx,
                        tr.y - tr.vy * min(tr.missed, 2.0) - sy,
                    ) < 0.70
                ):
                    to_drop.append(tr.tid)
                    break
                if span is not None and tr.missed > 0.1:
                    (ix, iy), (lx, ly), meas_count = span
                    if (
                        meas_count >= 2
                        and hypot(ix - sx, iy - sy) < 0.75
                        and hypot(lx - sx, ly - sy) < 0.75
                        and hypot(lx - ix, ly - iy) < 0.75
                    ):
                        to_drop.append(tr.tid)
                        break
        for tid in to_drop:
            self.tracker.drop_track(tid)

    def step(self) -> RadarFrame | None:
        """执行单步同步采集与处理；返回处理后的帧，无数据时返回 None。"""
        raw = self.driver.read()
        if raw is None:
            return None
        meta = raw.meta if isinstance(raw.meta, dict) else {}
        raw_pose = meta.get("carrier_pose")
        if isinstance(raw_pose, CarrierPose):
            self.latest_pose = raw_pose
        elif isinstance(raw_pose, dict):
            self.latest_pose = CarrierPose.from_dict(raw_pose)

        if raw_pose is not None and not raw.has_scan and not raw.has_targets:
            return None

        f = pipeline.normalize(
            raw,
            self.caps,
            threshold=self.thresh,
            cfar_mode=self.cfar_mode,
            calib=self.sweep_calib,
            pose=self.latest_pose,
            world_frame=self.world_frame,
            gain=self.gain,
            stc=self.stc,
            ftc=self.ftc,
        )
        now = f.timestamp or time.monotonic()
        dt = (now - self._last_ts) if self._last_ts else 0.1
        self._last_ts = now

        suppressed_centers: list[tuple[float, float]] = []
        is_beam_spoke = "mcu_az_deg" in meta or "_beam_az_rad" in (f.meta or {})
        if is_beam_spoke and not self._beam_tracker_tuned:
            if abs(self.tracker.gate_m - 1.5) < 1e-6 and abs(self.tracker.sigma_az_rad - 0.035) < 1e-6:
                self.tracker.configure(gate_m=0.8, sigma_az_rad=0.06)
            self._beam_tracker_tuned = True
        if self.clutter_map.enabled:
            if is_beam_spoke and f.has_targets:
                if f.has_scan:
                    f = self.clutter_map.apply(f)
                f.targets, suppressed_centers = self.clutter_map.suppress_static_targets(
                    f.targets,
                    now,
                    sweep_dir=meta.get("sweep_dir"),
                    min_snr=min(self.thresh, 0.22),
                )
            elif f.has_scan and not f.has_targets:
                f = self.clutter_map.apply(f)
                if self.clutter_map.frames >= self.clutter_map.warmup:
                    f.targets = pipeline.detect_targets(
                        f, threshold=self.thresh,
                        max_targets=max(8, self.caps.max_targets or 8),
                        cfar_mode=self.cfar_mode,
                    )

        auto_acq_zones = extract_auto_acquire_zones(getattr(self.alarm, "rules", ()))
        tracks = self.tracker.update(f.targets, dt, auto_acquire_zones=auto_acq_zones)
        active_suppressed = suppressed_centers or (
            self.clutter_map.suppressed_centers() if self.clutter_map.enabled and is_beam_spoke else []
        )
        if active_suppressed:
            self._prune_static_tracks(active_suppressed)
            tracks = list(self.tracker.tracks)
        events = self.alarm.evaluate(tracks, self.caps)
        if self.forwarder.enabled:
            self.forwarder.send(f, tracks)
        with self._lock:
            store = self.store
            archive = self.archive
        if store is not None and store.session_id is not None and not self._stop.is_set():
            store.record_tracks(time.time(), tracks)
            for ev in events:
                store.record_event(ev.level, "alarm", ev.message,
                                   rule_id=ev.rule_id, active=ev.active, tid=ev.tid)
        if archive is not None and f.has_scan and not self._stop.is_set():
            archive.append(f)

        cpa_res = cpa.evaluate(tracks, 0.0, 0.0)
        self.frames += 1
        if "good_frames" in meta:
            self.good_frames = int(meta["good_frames"])
        elif "good" in meta:
            self.good_frames = int(meta["good"])
        elif hasattr(self.driver, "_good"):
            self.good_frames = int(getattr(self.driver, "_good") or 0)
        else:
            self.good_frames = self.frames

        if "bad_frames" in meta:
            self.bad_frames = int(meta["bad_frames"])
        elif "bad" in meta:
            self.bad_frames = int(meta["bad"])
        elif hasattr(self.driver, "_bad"):
            self.bad_frames = int(getattr(self.driver, "_bad") or 0)
        else:
            dec = getattr(self.driver, "_dec", None)
            if dec is not None and hasattr(dec, "resync_count"):
                self.bad_frames = int(dec.resync_count)

        with self._lock:
            self._latest_snapshot = {
                "frames": self.frames,
                "good_frames": self.good_frames,
                "bad_frames": self.bad_frames,
                "ts": time.time(),
                "driver": self.driver_id,
                "range_max": self.caps.range_max,
                "tracks": [
                    {
                        "tid": t.tid, "x": round(t.x, 3), "y": round(t.y, 3),
                        "z": round(getattr(t, "z", 0.0), 3),
                        "vx": round(t.vx, 3), "vy": round(t.vy, 3),
                        "rng": round(t.rng, 3), "az": round(t.az_deg, 2),
                        "snr": round(t.snr, 3), "cls": t.cls,
                    }
                    for t in tracks
                ],
                "alarms": [e.message for e in events],
                "cpa_count": len(cpa_res),
            }
        return f

    def snapshot(self) -> dict:
        with self._lock:
            return dict(self._latest_snapshot)

    def start(self, on_frame: Callable[[RadarFrame], None] | None = None) -> None:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            if not self.caps.name:
                self.open()
            self._stop.clear()

            def _loop() -> None:
                while not self._stop.is_set():
                    try:
                        f = self.step()
                        if f is not None and on_frame is not None:
                            on_frame(f)
                    except Exception as exc:
                        self.errors += 1
                        self.last_error = f"{type(exc).__name__}: {exc}"
                        LOG.warning("Headless step error: %s", self.last_error)
                        time.sleep(0.05)

            self._thread = threading.Thread(target=_loop, name="lookout-runtime", daemon=True)
            self._thread.start()

    def close(self) -> None:
        self._stop.set()
        with self._lock:
            th = self._thread
            self._thread = None
        if th is not None and th is not threading.current_thread():
            try:
                th.join(timeout=2.0)
            except Exception as exc:
                LOG.warning("Runtime thread join error: %s", exc)
            if th.is_alive():
                LOG.warning("Runtime thread did not exit within timeout")

        try:
            self.driver.close()
        except Exception as exc:
            LOG.warning("Runtime driver.close failed: %s", exc)

        try:
            self.forwarder.stop()
        except Exception as exc:
            LOG.warning("Runtime forwarder.stop failed: %s", exc)

        with self._lock:
            archive = self.archive
            self.archive = None
            store = self.store
            self.store = None

        if archive is not None:
            if store is not None and store.session_id is not None:
                try:
                    store.attach_archive(store.session_id, archive)
                except Exception as exc:
                    LOG.warning("Runtime store.attach_archive failed: %s", exc)
            try:
                archive.close()
            except Exception as exc:
                LOG.warning("Runtime archive.close failed: %s", exc)

        if store is not None:
            if store.session_id is not None:
                try:
                    store.end_session("headless退出")
                except Exception as exc:
                    LOG.warning("Runtime store.end_session failed: %s", exc)
            try:
                store.close()
            except Exception as exc:
                LOG.warning("Runtime store.close failed: %s", exc)
