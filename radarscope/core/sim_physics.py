"""高保真雷达物理仿真内核（纯 Python + math，零 PyQt5 依赖）。

对标 RadarSimPy / MATLAB radarDataGenerator / CARLA Radar 建模要素：
  1. 雷达方程 R^-4 路径衰减与 Swerling 0/1/3 RCS 扫描级统计起伏；
  2. 射线-障碍物视线遮挡阴影（墙体掩体后方目标回波能量被物理衰减/屏蔽）；
  3. 墙面二跳镜面多径鬼影（产生延迟、较弱、按反射路径排布的虚假镜像点）；
  4. Marshall-Palmer 降雨体衰减、接收机热噪虚警点与测距/测角高斯噪声。
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
import random
from typing import Sequence


@dataclass(slots=True)
class RealisticPhysicsConfig:
    """外部仿真发包台可在线调控的雷达物理真实性配置。"""

    enabled: bool = False
    swerling_case: int = 1        # 0=稳恒, 1=瑞利指数起伏, 3=4自由度Gamma起伏
    occlusion: bool = True        # 射线遮挡阴影
    multipath: bool = True        # 墙面二跳多径鬼影
    rain_mmh: float = 0.0         # 降雨强度 mm/h (0~100)
    noise_level: float = 0.12     # 接收机热噪与虚警强度 (0~1)
    sigma_r_m: float = 0.03       # 距离量测标准差 m
    sigma_az_deg: float = 0.30    # 方位角量测标准差 deg
    ref_range_m: float = 4.5      # 雷达方程参考标称距离 m

    def to_dict(self) -> dict[str, object]:
        return asdict(self)


def ray_occluded_by_walls(
    tx_x: float,
    tx_y: float,
    walls: Sequence[tuple[float, float, float, float]],
    obstacle_radius: float = 0.45,
) -> bool:
    """判断原点雷达至目标 (tx_x, tx_y) 的直达视线是否被任意近距墙体掩体阻挡。"""
    dist = math.hypot(tx_x, tx_y)
    if dist <= 0.35 or not walls:
        return False
    ux = tx_x / dist
    uy = tx_y / dist
    rad = max(0.1, float(obstacle_radius))
    for wx, wy, *_rest in walls:
        proj = wx * ux + wy * uy
        if proj <= 0.25 or proj >= dist - rad:
            continue
        perp = abs(wx * uy - wy * ux)
        if perp <= rad:
            return True
    return False


def multipath_ghost_scatterers(
    targets: Sequence[tuple[int, float, float, float, float, float, float]],
    walls: Sequence[tuple[float, float, float, float]],
    range_max: float,
    max_ghosts: int = 6,
) -> list[tuple[int, float, float, float, float, float, float]]:
    """计算目标经附近反射墙体产生的二跳镜面多径鬼影散射体列表。

    targets 项格式: (tid, bx, by, bz, bvx, bvy, rcs)
    返回同结构元组列表，tid 偏移从 951 起算以便区分真值与多径鬼影。
    """
    if not targets or not walls or range_max <= 0.5:
        return []
    ghosts: list[tuple[int, float, float, float, float, float, float]] = []
    next_tid = 951
    for _tid, bx, by, bz, bvx, bvy, rcs in targets:
        t_rng = math.hypot(bx, by)
        if t_rng < 0.4:
            continue
        best_wall: tuple[float, float, float] | None = None
        for wx, wy, *_wrest in walls:
            w_rng = math.hypot(wx, wy)
            if w_rng < 0.4 or w_rng >= range_max * 0.95:
                continue
            d_tw = math.hypot(bx - wx, by - wy)
            if d_tw > min(5.5, range_max * 0.65):
                continue
            if best_wall is None or d_tw < best_wall[2]:
                best_wall = (wx, wy, d_tw)
        if best_wall is None:
            continue
        wx, wy, d_tw = best_wall
        w_rng = math.hypot(wx, wy)
        ux, uy = wx / w_rng, wy / w_rng
        # 镜面反射双程等效距离 r_ghost = 0.5 * (r_target + r_wall + d_tw)，沿反射面方向呈现延迟鬼影
        r_ghost = 0.5 * (t_rng + w_rng + d_tw)
        if r_ghost <= w_rng + 0.15:
            r_ghost = w_rng + 0.45 * d_tw + 0.25
        if r_ghost > range_max:
            continue
        ghosts.append((
            next_tid,
            r_ghost * ux,
            r_ghost * uy,
            bz,
            bvx * 0.45,
            bvy * 0.45,
            max(0.05, rcs * 0.26),
        ))
        next_tid += 1
        if len(ghosts) >= max_ghosts:
            break
    return ghosts


def draw_swerling_factor(swerling_case: int, rng: random.Random) -> float:
    """抽取 Swerling 0/1/3 RCS 起伏乘子，并做工程安全限幅防止长时间丢光。"""
    case = int(swerling_case)
    if case == 1:
        val = rng.expovariate(1.0)
        return max(0.32, min(2.2, val))
    if case == 3:
        val = rng.gammavariate(2.0, 0.5)
        return max(0.45, min(1.9, val))
    return 1.0


def radar_eq_swerling_energy(
    r_m: float,
    rcs: float,
    range_max: float,
    cfg: RealisticPhysicsConfig,
    rng: random.Random,
    *,
    is_clutter: bool = False,
) -> float:
    """结合 R^-4 雷达方程、Swerling 起伏与降雨体衰减计算归一化物理回波能量。"""
    r_safe = max(0.25, float(r_m))
    base_e = max(0.0, float(rcs))
    if not cfg.enabled:
        return base_e

    r_ref = max(float(cfg.ref_range_m), float(range_max) * 0.42)
    r4_gain = max(0.18, min(1.85, (r_ref / r_safe) ** 2.2))
    fluct = 1.0 if is_clutter else draw_swerling_factor(cfg.swerling_case, rng)
    rain_mmh = max(0.0, min(120.0, float(cfg.rain_mmh)))
    rain_att = math.exp(-0.0022 * rain_mmh * r_safe) if rain_mmh > 0.0 else 1.0
    return base_e * r4_gain * fluct * rain_att


def apply_sensor_noise(
    bx: float,
    by: float,
    cfg: RealisticPhysicsConfig,
    rng: random.Random,
) -> tuple[float, float]:
    """在极坐标空间叠加符合雷达角/距分辨特征的高斯量测扰动。"""
    if not cfg.enabled or cfg.noise_level <= 1e-4:
        return bx, by
    r = math.hypot(bx, by)
    if r < 0.05:
        return bx, by
    az = math.atan2(bx, by)
    scale = max(0.2, min(2.5, float(cfg.noise_level) / 0.15))
    r_noisy = max(0.1, r + rng.gauss(0.0, float(cfg.sigma_r_m) * scale))
    az_noisy = az + math.radians(rng.gauss(0.0, float(cfg.sigma_az_deg) * scale))
    return r_noisy * math.sin(az_noisy), r_noisy * math.cos(az_noisy)


def sample_thermal_false_alarms(
    range_min: float,
    range_max: float,
    fov_deg: float,
    cfg: RealisticPhysicsConfig,
    rng: random.Random,
    max_fa: int = 3,
) -> list[tuple[float, float, float]]:
    """按接收机热噪水平与降雨杂波生成离散偶发 CFAR 虚警点 (bx, by, snr)。"""
    if not cfg.enabled:
        return []
    prob = min(0.65, max(0.0, float(cfg.noise_level) * 0.45 + float(cfg.rain_mmh) * 0.004))
    if prob <= 0.01:
        return []
    out: list[tuple[float, float, float]] = []
    half_fov = max(5.0, min(180.0, float(fov_deg) * 0.5))
    r_lo = max(0.3, float(range_min))
    r_hi = max(r_lo + 0.5, float(range_max) * 0.92)
    for _ in range(max_fa):
        if rng.random() >= prob:
            continue
        r = rng.uniform(r_lo, r_hi)
        az = math.radians(rng.uniform(-half_fov, half_fov))
        snr = max(0.08, min(0.38, 0.12 + 0.18 * rng.expovariate(2.5)))
        out.append((r * math.sin(az), r * math.cos(az), snr))
    return out


def apply_realistic_physics_to_frame(
    frame,
    cfg: RealisticPhysicsConfig,
    walls: Sequence[tuple[float, float, float, float]],
    rng: random.Random,
    *,
    fov_deg: float = 360.0,
    range_max: float = 12.0,
) -> None:
    """将 Swerling 起伏、雨衰、遮挡阴影、二跳多径鬼影与接收机热噪直接叠加到 RadarFrame（纯算法，零 UI）。"""
    if not cfg.enabled or frame is None:
        return

    import numpy as np
    from .model import Target

    rmax = max(1.0, float(range_max))
    if frame.targets:
        updated: list[Target] = []
        raw_tgts: list[tuple[int, float, float, float, float, float, float]] = []
        for idx, t in enumerate(frame.targets, start=1):
            tx, ty = float(t.x), float(t.y)
            tid = int(getattr(t, "tid", idx) or idx)
            snr = float(getattr(t, "snr", 0.7) or 0.7)
            rcs = max(0.1, float(getattr(t, "rcs", snr) or snr))
            r_m = math.hypot(tx, ty)
            fluct = radar_eq_swerling_energy(r_m, 1.0, rmax, cfg, rng)
            occluded = bool(cfg.occlusion and walls and ray_occluded_by_walls(tx, ty, walls, obstacle_radius=max(0.35, rmax * 0.04)))
            eff_snr = max(0.04, min(1.0, snr * (0.14 if occluded else 1.0) * max(0.35, min(1.4, fluct))))
            nx, ny = apply_sensor_noise(tx, ty, cfg, rng)
            updated.append(
                Target(
                    x=nx,
                    y=ny,
                    vx=float(getattr(t, "vx", 0.0)),
                    vy=float(getattr(t, "vy", 0.0)),
                    snr=eff_snr,
                    tid=tid,
                    z=float(getattr(t, "z", 0.0)),
                    el_deg=float(getattr(t, "el_deg", 0.0)),
                    rcs=rcs,
                    cls=str(getattr(t, "cls", "")),
                    threat=int(getattr(t, "threat", 0) or 0),
                )
            )
            if not occluded:
                raw_tgts.append((tid, nx, ny, float(getattr(t, "z", 0.0)), float(getattr(t, "vx", 0.0)), float(getattr(t, "vy", 0.0)), rcs))
        if cfg.multipath and walls:
            for gid, gx, gy, gz, gvx, gvy, grcs in multipath_ghost_scatterers(raw_tgts, walls, rmax, max_ghosts=4):
                updated.append(
                    Target(x=gx, y=gy, vx=gvx, vy=gvy, snr=max(0.18, min(0.55, grcs)), tid=gid, z=gz, cls="ghost")
                )
        for fx, fy, fsnr in sample_thermal_false_alarms(0.5, rmax, fov_deg, cfg, rng, max_fa=3):
            updated.append(Target(x=fx, y=fy, snr=fsnr, tid=-1, cls="noise"))
        frame.targets = updated

    if frame.has_scan and frame.scan is not None and frame.r_axis is not None:
        scan = np.array(frame.scan, dtype=np.float32, copy=True)
        rain_mmh = max(0.0, float(cfg.rain_mmh))
        if rain_mmh > 0.5:
            atten = np.exp(-0.0022 * rain_mmh * np.maximum(0.0, frame.r_axis.astype(np.float32)))
            if scan.ndim == 2 and atten.shape[0] == scan.shape[1]:
                scan *= atten[None, :]
            elif scan.ndim == 1 and atten.shape[0] == scan.shape[0]:
                scan *= atten
        noise_amp = max(0.0, float(cfg.noise_level) * 0.22 + rain_mmh * 0.0018)
        if noise_amp > 0.005:
            np_rng = np.random.default_rng(rng.randrange(0, 1 << 30))
            speckle = np_rng.exponential(scale=noise_amp * 0.45, size=scan.shape).astype(np.float32)
            mask = np_rng.random(scan.shape) < min(0.35, 0.05 + cfg.noise_level * 0.25 + rain_mmh * 0.002)
            scan = np.clip(scan + np.where(mask, speckle, 0.0), 0.0, 1.0)
        if cfg.occlusion and walls and frame.az_axis is not None and scan.ndim == 2:
            az_ax = frame.az_axis
            r_ax = frame.r_axis
            for wx, wy, _wz, _wrcs in walls:
                w_rng = math.hypot(wx, wy)
                if w_rng < 0.3 or w_rng >= rmax * 0.95:
                    continue
                w_az = math.atan2(wx, wy)
                d_az = np.abs((az_ax - w_az + math.pi) % (2.0 * math.pi) - math.pi)
                az_mask = d_az <= 0.10
                r_mask = r_ax > (w_rng + 0.35)
                if np.any(az_mask) and np.any(r_mask):
                    scan[np.ix_(az_mask, r_mask)] *= 0.16
                w_idx = int(np.argmin(np.abs(r_ax - w_rng)))
                if np.any(az_mask):
                    scan[az_mask, w_idx] = np.maximum(scan[az_mask, w_idx], 0.85)
        frame.scan = scan
