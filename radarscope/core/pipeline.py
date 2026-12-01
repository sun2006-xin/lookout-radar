"""数据补全流水线 —— 通用性的核心。

驱动只给你一半的数据，这里负责把另一半推出来：
    有矩阵没目标 -> 跑 CA-CFAR 峰值检测，得到目标列表
    有目标没矩阵 -> 按点扩散函数反投影，合成强度矩阵

补完之后，任何雷达在这套框架里都能同时喂饱 PPI / B 显 / A 显 / 航迹表。
"""
from __future__ import annotations

from math import degrees, hypot, radians
from typing import TYPE_CHECKING

import numpy as np

from .model import Capabilities, RadarFrame, Target

if TYPE_CHECKING:
    from .calibration import CarrierPose, SweepCalib


# --------------------------------------------------------------------------- #
# 检测：强度矩阵 -> 目标列表
# --------------------------------------------------------------------------- #
def _integral_box_sums(x: np.ndarray, r: int) -> tuple[np.ndarray, np.ndarray]:
    """基于积分图的任意半径窗口求和与计数（O(1) 复杂度）。"""
    h, w = x.shape
    ii = np.zeros((h + 1, w + 1), dtype=np.float64)
    ii[1:, 1:] = x.cumsum(0, dtype=np.float64).cumsum(1)
    y0 = np.clip(np.arange(h) - r, 0, h)
    y1 = np.clip(np.arange(h) + r + 1, 0, h)
    x0 = np.clip(np.arange(w) - r, 0, w)
    x1 = np.clip(np.arange(w) + r + 1, 0, w)
    s = (ii[y1[:, None], x1[None, :]] - ii[y0[:, None], x1[None, :]]
         - ii[y1[:, None], x0[None, :]] + ii[y0[:, None], x0[None, :]])
    cnt = (y1 - y0)[:, None] * (x1 - x0)[None, :]
    return s, cnt.astype(np.float64)


def _cfar_background(x: np.ndarray, guard: int = 2, train: int = 5) -> np.ndarray:
    """二维 CA-CFAR 背景估计：训练区取环形，中间留保护单元。"""
    s_out, c_out = _integral_box_sums(x, train)
    s_in, c_in = _integral_box_sums(x, guard)
    n = c_out - c_in
    bg = np.where(n > 0, (s_out - s_in) / np.maximum(n, 1.0), s_out / np.maximum(c_out, 1.0))
    return bg.astype(np.float32)


def _go_cfar_background(x: np.ndarray, guard: int = 2, train: int = 5) -> np.ndarray:
    """二维 GO-CFAR（选大单元平均）：在距离前后半窗取较大背景，抑制杂波边缘虚警。"""
    h, w = x.shape
    ii = np.zeros((h + 1, w + 1), dtype=np.float64)
    ii[1:, 1:] = x.cumsum(0, dtype=np.float64).cumsum(1)
    y0 = np.clip(np.arange(h) - train, 0, h)
    y1 = np.clip(np.arange(h) + train + 1, 0, h)
    # 前半窗 [j - train, j - guard) 与后半窗 [j + guard + 1, j + train + 1)
    j = np.arange(w)
    xl0, xl1 = np.clip(j - train, 0, w), np.clip(j - guard, 0, w)
    xr0, xr1 = np.clip(j + guard + 1, 0, w), np.clip(j + train + 1, 0, w)

    sl = (ii[y1[:, None], xl1[None, :]] - ii[y0[:, None], xl1[None, :]]
          - ii[y1[:, None], xl0[None, :]] + ii[y0[:, None], xl0[None, :]])
    cl = np.maximum(1.0, (y1 - y0)[:, None] * np.maximum(0, xl1 - xl0)[None, :])
    sr = (ii[y1[:, None], xr1[None, :]] - ii[y0[:, None], xr1[None, :]]
          - ii[y1[:, None], xr0[None, :]] + ii[y0[:, None], xr0[None, :]])
    cr = np.maximum(1.0, (y1 - y0)[:, None] * np.maximum(0, xr1 - xr0)[None, :])

    has_l = (xl1 > xl0)[None, :]
    has_r = (xr1 > xr0)[None, :]
    ml = np.where(has_l, sl / cl, 0.0)
    mr = np.where(has_r, sr / cr, 0.0)
    bg = np.where(has_l & has_r, np.maximum(ml, mr), np.where(has_l, ml, mr))
    return bg.astype(np.float32)


def _os_cfar_background(x: np.ndarray, guard: int = 2, train: int = 5,
                        quantile: float = 0.75) -> np.ndarray:
    """二维 OS-CFAR（有序统计）：沿距离与邻近方位训练窗取分位数，多目标靠得近时不互相抬高背景。"""
    h, w = x.shape
    pad = np.pad(x, ((2, 2), (train, train)), mode="edge")
    r_offs = [k for k in range(-train, train + 1) if abs(k) > guard]
    if not r_offs:
        return _cfar_background(x, guard, train)
    az_offs = (-2, 0, 2) if h >= 5 else (0,)
    slices = [pad[2 + da:2 + da + h, train + dr:train + dr + w]
              for da in az_offs for dr in r_offs]
    stack = np.stack(slices, axis=0)
    kth = max(0, min(len(slices) - 1, int(round(quantile * (len(slices) - 1)))))
    return np.partition(stack, kth, axis=0)[kth].astype(np.float32)


def _parabolic_offset(ym1: float, y0: float, yp1: float) -> float:
    """三点抛物线亚像素峰值偏移估计，范围限幅 [-0.5, 0.5]。"""
    denom = ym1 - 2.0 * y0 + yp1
    if abs(denom) < 1e-9 or denom >= 0.0:
        return 0.0
    delta = 0.5 * (ym1 - yp1) / denom
    return float(max(-0.5, min(0.5, delta)))


def _local_noise_std(x: np.ndarray, guard: int = 2, train: int = 5) -> np.ndarray:
    """训练环内的局部噪声标准差，用于按场景信噪比自适应缩放门限。"""
    xf = x.astype(np.float64)
    s1_out, c_out = _integral_box_sums(xf, train)
    s1_in, c_in = _integral_box_sums(xf, guard)
    s2_out, _ = _integral_box_sums(xf * xf, train)
    s2_in, _ = _integral_box_sums(xf * xf, guard)
    n = np.maximum(1.0, c_out - c_in)
    e1 = (s1_out - s1_in) / n
    e2 = (s2_out - s2_in) / n
    var = np.maximum(0.0, e2 - e1 * e1)
    return np.sqrt(var).astype(np.float32)


def apply_video_conditioning(
    scan: np.ndarray,
    r_axis: np.ndarray | None,
    gain: float = 1.0,
    stc: float = 0.0,
    ftc: float = 0.0,
) -> np.ndarray:
    """物理级视频信号调理（在 CFAR 检测前作用于原始强度矩阵）。

    - gain: 幅度增益 (>0)
    - stc:  近距灵敏度时间控制（按相对距离指数衰减近程强杂波，保留远端能量）
    - ftc:  沿距离维快速时间常数高通/局部背景抑制（抑平缓雨雪杂波，保留突变脉冲前沿）
    """
    g = max(1e-3, float(gain))
    stc_val = float(np.clip(stc, 0.0, 1.0))
    ftc_val = float(np.clip(ftc, 0.0, 1.0))
    if abs(g - 1.0) <= 1e-6 and stc_val <= 1e-6 and ftc_val <= 1e-6:
        return np.asarray(scan, dtype=np.float32)

    out = np.asarray(scan, dtype=np.float32).copy()
    if out.size == 0:
        return out

    if abs(g - 1.0) > 1e-6:
        out *= g

    n_rng = out.shape[-1]
    if stc_val > 1e-6 and n_rng > 0:
        if r_axis is not None and r_axis.size == n_rng and r_axis.size > 1:
            r = np.asarray(r_axis, dtype=np.float32)
            r_min = float(np.min(r))
            r_span = float(np.max(r) - r_min)
            u = (
                np.clip((r - r_min) / r_span, 0.0, 1.0)
                if r_span > 1e-6
                else np.linspace(0.0, 1.0, n_rng, dtype=np.float32)
            )
        else:
            u = np.linspace(0.0, 1.0, n_rng, dtype=np.float32)
        att = np.clip(1.0 - stc_val * np.exp(-u / 0.42), 0.05, 1.0).astype(np.float32)
        out *= att

    if ftc_val > 1e-6 and n_rng >= 2:
        half = min(4, max(1, n_rng // 2))
        pad_cfg = ((0, 0),) * (out.ndim - 1) + ((half, half),)
        padded = np.pad(out, pad_cfg, mode="edge")
        cs = np.zeros((*out.shape[:-1], padded.shape[-1] + 1), dtype=np.float64)
        np.cumsum(padded, axis=-1, out=cs[..., 1:])
        win_sum = cs[..., 2 * half + 1:] - cs[..., :n_rng]
        local_bg = ((win_sum - out) / float(2 * half)).astype(np.float32)
        out = np.maximum(0.0, out - ftc_val * local_bg)

    return np.clip(out, 0.0, 1.0).astype(np.float32, copy=False)


def _cfar_threshold_map(
    scan: np.ndarray,
    az_axis: np.ndarray | None,
    threshold: float = 0.30,
    floor: float = 0.15,
    cfar_mode: str = "ca",
) -> tuple[np.ndarray, np.ndarray | float, np.ndarray | float, np.ndarray, bool]:
    """计算二维 CFAR 背景、净分数、动态门限与 2D 门限包络。"""
    wrap_az = False
    if az_axis is not None and az_axis.size >= 16:
        span_rad = float(abs(az_axis[-1] - az_axis[0]))
        wrap_az = span_rad >= radians(340.0)
    pad_az = 6 if wrap_az else 0
    work = np.pad(scan, ((pad_az, pad_az), (0, 0)), mode="wrap") if pad_az else scan

    mode = (cfar_mode or "ca").lower()
    if mode == "os":
        bg_w = _os_cfar_background(work)
    elif mode in ("go", "auto"):
        bg_w = _go_cfar_background(work)
    else:
        bg_w = _cfar_background(work)
    bg = bg_w[pad_az:pad_az + scan.shape[0], :] if pad_az else bg_w
    score = scan - bg

    if mode == "auto":
        # 用 guard=3, train=6 避免宽波束目标自身旁瓣抬高局部标准差
        sig_w = _local_noise_std(work, guard=3, train=6)
        sigma = sig_w[pad_az:pad_az + scan.shape[0], :] if pad_az else sig_w
        eff_thr: np.ndarray | float = np.clip(0.06 + 3.8 * sigma, 0.09, 0.85)
        eff_floor: np.ndarray | float = np.clip(bg + 3.0 * sigma, 0.08, 0.85)
        thresh_2d = np.maximum(bg + eff_thr, eff_floor)
    else:
        eff_thr = threshold
        eff_floor = floor
        thresh_2d = np.maximum(bg + threshold, floor)
    return score, eff_thr, eff_floor, thresh_2d, wrap_az


def compute_cfar_envelope(
    frame: RadarFrame,
    threshold: float = 0.30,
    floor: float = 0.15,
    cfar_mode: str = "ca",
) -> np.ndarray | None:
    """提取 1D 距离向 CFAR 检测门限包络，供 AScopeWidget 叠加展示。"""
    if not frame.has_scan:
        return None
    scan = frame.scan.astype(np.float32, copy=False)
    _, _, _, thresh_2d, _ = _cfar_threshold_map(
        scan, frame.az_axis, threshold=threshold, floor=floor, cfar_mode=cfar_mode
    )
    return np.clip(thresh_2d.max(axis=0), 0.0, 1.0).astype(np.float32)


def detect_targets(
    frame: RadarFrame,
    threshold: float = 0.30,
    floor: float = 0.15,
    max_targets: int = 8,
    guard_az: int = 4,
    guard_rng: int = 3,
    az_indices: tuple[int, int] | None = None,
    cfar_mode: str = "ca",
) -> list[Target]:
    """在强度矩阵上做峰值检测（支持 CA / GO / OS / auto 自适应 CFAR）。

    cfar_mode:
        "ca"   -- 经典单元平均 + 固定门限（默认兼容旧接口）
        "go"   -- 选大平均（GO-CFAR），抑杂波边缘虚警
        "os"   -- 有序统计（OS-CFAR），抗邻近强目标掩蔽
        "auto" -- GO-CFAR + 局部噪声标准差自适应门限（安静更敏、杂波更稳）
    """
    if not frame.has_scan:
        return []

    scan = frame.scan.astype(np.float32, copy=False)
    score, eff_thr, eff_floor, thresh_2d, wrap_az = _cfar_threshold_map(
        scan, frame.az_axis, threshold=threshold, floor=floor, cfar_mode=cfar_mode
    )
    if frame.meta is None:
        frame.meta = {}
    frame.meta["cfar_envelope"] = np.clip(thresh_2d.max(axis=0), 0.0, 1.0).astype(np.float32)

    mask = (score > eff_thr) & (scan > eff_floor)
    if frame.r_axis is not None:
        mask &= frame.r_axis[None, :] >= 0.0
    if az_indices is not None:
        sel = np.zeros(mask.shape[0], dtype=bool)
        a0, a1 = az_indices
        idx = np.arange(a0, a1) % mask.shape[0]
        sel[idx] = True
        mask &= sel[:, None]
    if not mask.any():
        return []

    flat = np.where(mask, score, -np.inf)

    # 只取最强的若干候选，而不是把一万多个格子全排序再逐个试。
    # 原来直接 argsort 整个矩阵，NMS 循环在噪声边缘上要走八千多次
    # （每次还要做一次切片判断），单帧 14 ms 全耗在这里。
    # 由于 max_targets 通常 ≤ 16，取 12 倍候选足够，剩下的由抑制逻辑处理。
    k = int(min(flat.size, max(32, max_targets * 12)))
    flat1 = flat.ravel()                    # argpartition 默认沿最后一维，必须先展平
    cand = np.argpartition(-flat1, k - 1)[:k]
    order = cand[np.argsort(-flat1[cand])]

    n_rng = scan.shape[1]
    taken = np.zeros_like(mask, dtype=bool)
    out: list[Target] = []
    for k in order:
        if len(out) >= max_targets:
            break
        i, j = divmod(int(k), n_rng)
        if not np.isfinite(flat[i, j]) or taken[i, j]:
            continue
        az = float(frame.az_axis[i]) if frame.az_axis is not None else 0.0
        rng = float(frame.r_axis[j]) if frame.r_axis is not None else 0.0
        # 亚像素抛物线峰值插值：降低栅格离散化测距/测角量化台阶
        if frame.r_axis is not None and 0 < j < n_rng - 1:
            dj = _parabolic_offset(float(score[i, j - 1]), float(score[i, j]), float(score[i, j + 1]))
            dr = float(frame.r_axis[j + 1] - frame.r_axis[j - 1]) * 0.5
            rng = max(0.0, rng + dj * dr)
        if frame.az_axis is not None and mask.shape[0] >= 3 and (wrap_az or 0 < i < mask.shape[0] - 1):
            im1 = (i - 1) % mask.shape[0]
            ip1 = (i + 1) % mask.shape[0]
            di = _parabolic_offset(float(score[im1, j]), float(score[i, j]), float(score[ip1, j]))
            d_az = float(frame.az_axis[ip1] - frame.az_axis[im1])
            if abs(d_az) < 1.0:
                az += di * d_az * 0.5
        out.append(
            Target(
                x=rng * np.sin(az),
                y=rng * np.cos(az),
                snr=float(min(1.0, scan[i, j])),
            )
        )
        j0, j1 = max(0, j - guard_rng), min(n_rng, j + guard_rng + 1)
        if wrap_az:
            az_idx = np.arange(i - guard_az, i + guard_az + 1) % mask.shape[0]
            taken[az_idx[:, None], j0:j1] = True
        else:
            i0, i1 = max(0, i - guard_az), min(mask.shape[0], i + guard_az + 1)
            taken[i0:i1, j0:j1] = True
    return out


# --------------------------------------------------------------------------- #
# 合成：目标列表 -> 强度矩阵
# --------------------------------------------------------------------------- #
def synthesize_scan(
    caps: Capabilities,
    targets: list[Target],
    n_az: int = 121,
    n_rng: int = 72,
) -> RadarFrame:
    """把点目标反投影成一张强度图，让只有目标列表的雷达也能用 PPI。"""
    fov = radians(caps.az_fov)
    if caps.has_azimuth:
        az_axis = np.linspace(-fov / 2, fov / 2, n_az, dtype=np.float32)
    else:
        az_axis = np.zeros(1, dtype=np.float32)
    r_axis = np.linspace(caps.range_min, caps.range_max, n_rng, dtype=np.float32)

    scan = np.zeros((az_axis.size, n_rng), dtype=np.float32)
    sigma_r = max(0.08, (caps.range_max - caps.range_min) / n_rng * 0.8)
    sigma_az = radians(3.0)

    for t in targets:
        r0 = t.rng
        if not (caps.range_min * 0.5 <= r0 <= caps.range_max * 1.05):
            continue
        prof_r = np.exp(-0.5 * ((r_axis - r0) / sigma_r) ** 2)
        amp = float(max(0.25, min(1.0, t.snr)))
        if az_axis.size == 1:
            scan[0] = np.maximum(scan[0], amp * prof_r)
        else:
            prof_a = np.exp(-0.5 * ((az_axis - t.az) / sigma_az) ** 2)
            scan = np.maximum(scan, amp * np.outer(prof_a, prof_r))

    return RadarFrame(
        timestamp=0.0,
        scan=scan,
        az_axis=az_axis,
        r_axis=r_axis,
        targets=list(targets),
    )


# --------------------------------------------------------------------------- #
# 入口：一次调用补全所有缺失
# --------------------------------------------------------------------------- #
def _apply_calib_and_pose(
    frame: RadarFrame,
    calib: SweepCalib | None,
    pose: CarrierPose | None,
    world_frame: bool,
    has_velocity: bool = True,
) -> RadarFrame:
    """对帧内目标与 az_axis 施加舵机回差、安装偏置及载体世界系稳态变换（幂等）。"""
    if frame.meta is None:
        frame.meta = {}

    eff_pose = pose
    if eff_pose is None and world_frame:
        raw_pose = frame.meta.get("carrier_pose")
        if raw_pose is not None:
            from .calibration import CarrierPose
            if isinstance(raw_pose, CarrierPose):
                eff_pose = raw_pose
            elif isinstance(raw_pose, dict):
                eff_pose = CarrierPose.from_dict(raw_pose)

    want_calib = calib is not None
    want_world = bool(world_frame and eff_pose is not None)
    if not want_calib and not want_world:
        return frame

    state = frame.meta.get("_calib_pose_applied")
    if state is True:
        return frame
    applied = dict(state) if isinstance(state, dict) else {}

    do_calib = want_calib and not applied.get("calib", False)
    do_world = want_world and not applied.get("world", False)
    if not do_calib and not do_world:
        return frame

    from .calibration import apply_sweep_and_pose

    sweep_dir = int(frame.meta.get("sweep_dir") or 0)
    use_calib = calib if do_calib else None
    use_pose = eff_pose if do_world else None

    if frame.targets:
        frame.targets = [
            apply_sweep_and_pose(
                t,
                sweep_dir=sweep_dir,
                calib=use_calib,
                pose=use_pose,
                world_frame=do_world,
                has_velocity=has_velocity,
            )
            for t in frame.targets
        ]

    shift_deg = 0.0
    if use_calib is not None:
        shift_deg += use_calib.sweep_angle_deg(sweep_dir)
    if do_world and use_pose is not None:
        shift_deg += use_pose.yaw_deg

    if shift_deg != 0.0 and frame.az_axis is not None:
        dt = frame.az_axis.dtype if np.issubdtype(frame.az_axis.dtype, np.floating) else np.float32
        frame.az_axis = (frame.az_axis + radians(shift_deg)).astype(dt, copy=False)
    if frame.meta.get("mcu_az_deg") is not None:
        frame.meta["_beam_az_rad"] = radians(float(frame.meta["mcu_az_deg"]) + shift_deg)

    if do_calib:
        applied["calib"] = True
    if do_world:
        applied["world"] = True
    frame.meta["_calib_pose_applied"] = applied
    return frame


def normalize(
    frame: RadarFrame,
    caps: Capabilities,
    threshold: float = 0.30,
    cfar_mode: str = "ca",
    calib: SweepCalib | None = None,
    pose: CarrierPose | None = None,
    world_frame: bool = False,
    gain: float = 1.0,
    stc: float = 0.0,
    ftc: float = 0.0,
) -> RadarFrame:
    """把驱动交上来的帧整理成"两种原料都齐"的状态。"""
    if frame.has_scan:
        if frame.meta is None:
            frame.meta = {}
        # 裁掉无效量程，避免界面按 6m 画却只有 3m 数据
        if frame.r_axis is not None and frame.r_axis.size > 1:
            keep = frame.r_axis <= caps.range_max * 1.02
            if keep.any() and not keep.all():
                frame.scan = frame.scan[:, keep]
                if frame.rd is not None and frame.rd.shape[1] == keep.size:
                    frame.rd = frame.rd[:, keep]
                if frame.rhi is not None and frame.rhi.shape[1] == keep.size:
                    frame.rhi = frame.rhi[:, keep]
                frame.r_axis = frame.r_axis[keep]
        if frame.az_axis is None:
            frame.az_axis = np.zeros(frame.scan.shape[0], dtype=np.float32)

        cond_active = abs(float(gain) - 1.0) > 1e-6 or float(stc) > 1e-6 or float(ftc) > 1e-6
        if cond_active and not frame.meta.get("_video_conditioned"):
            frame.scan = apply_video_conditioning(
                frame.scan, frame.r_axis, gain=gain, stc=stc, ftc=ftc
            )
            frame.meta["_video_conditioned"] = True

        if not frame.has_targets:
            fresh = frame.meta.get("fresh_az")
            frame.targets = detect_targets(
                frame,
                threshold=threshold,
                max_targets=max(1, caps.max_targets or 8),
                az_indices=fresh if isinstance(fresh, tuple) else None,
                cfar_mode=cfar_mode,
            )
        elif "cfar_envelope" not in frame.meta:
            env = compute_cfar_envelope(frame, threshold=threshold, cfar_mode=cfar_mode)
            if env is not None:
                frame.meta["cfar_envelope"] = env
        return _apply_calib_and_pose(frame, calib, pose, world_frame, has_velocity=caps.has_velocity)

    if frame.has_targets:
        synth = synthesize_scan(caps, frame.targets)
        synth.timestamp = frame.timestamp
        synth.source = frame.source
        synth.meta = dict(frame.meta) if frame.meta is not None else {}
        return _apply_calib_and_pose(synth, calib, pose, world_frame, has_velocity=caps.has_velocity)

    # 什么都没有：给一张空图，界面不至于崩
    empty = synthesize_scan(caps, [])
    empty.timestamp = frame.timestamp
    empty.source = frame.source
    empty.meta = dict(frame.meta) if frame.meta is not None else {}
    return _apply_calib_and_pose(empty, calib, pose, world_frame, has_velocity=caps.has_velocity)


def range_profile(frame: RadarFrame) -> np.ndarray:
    """沿方位取最大值，得到一条距离剖面（A 显 / 瀑布图用）。"""
    if not frame.has_scan:
        return np.zeros(1, dtype=np.float32)
    return frame.scan.max(axis=0)


class ClutterMap:
    """静态杂波背景图（EMA 均值学习与静止背景抑制，支持极坐标扫描及世界系波束质心静态杂波抑制）。"""

    def __init__(
        self,
        alpha: float = 0.12,
        gain: float = 0.85,
        warmup: int = 5,
        anchor_ttl_s: float = 15.0,
        max_anchors: int = 256,
    ) -> None:
        self.alpha = float(alpha)
        self.gain = float(gain)
        self.warmup = int(warmup)
        self.anchor_ttl_s = max(1.0, float(anchor_ttl_s))
        self.max_anchors = max(16, int(max_anchors))
        self.enabled: bool = False
        self._bg: np.ndarray | None = None
        self._row_hits: np.ndarray | None = None
        self.frames: int = 0
        self._anchors: list[dict] = []
        self._sweep_id: int = 0
        self._prev_sweep_dir: int | None = None
        self._last_sweep_ts: float | None = None

    def reset(self) -> None:
        self._bg = None
        self._row_hits = None
        self.frames = 0
        self._anchors.clear()
        self._sweep_id = 0
        self._prev_sweep_dir = None
        self._last_sweep_ts = None

    def suppressed_centers(self) -> list[tuple[float, float]]:
        """返回当前杂波图中已确认为静态杂波的质心坐标列表。"""
        out: list[tuple[float, float]] = []
        for a in self._anchors:
            if a.get("suppressed") and a.get("sweeps"):
                _, wx, wy, ws, _ = a["sweeps"][-1]
                if ws > 0.0:
                    out.append((wx / ws, wy / ws))
        return out

    def apply(self, frame: RadarFrame) -> RadarFrame:
        if not self.enabled or not frame.has_scan or frame.scan is None:
            return frame
        scan = frame.scan.astype(np.float32, copy=False)
        if self._bg is None or self._bg.shape != scan.shape:
            self._bg = scan.copy()
            self._row_hits = np.zeros(scan.shape[0], dtype=np.int32)
            self.frames = 1
            return frame
        self.frames += 1

        meta = frame.meta if isinstance(frame.meta, dict) else {}
        if ("_beam_az_rad" in meta or "mcu_az_deg" in meta) and frame.az_axis is not None:
            beam_rad = float(meta.get("_beam_az_rad", radians(float(meta["mcu_az_deg"]))))
            d_az = np.abs((frame.az_axis - beam_rad + np.pi) % (2.0 * np.pi) - np.pi)
            active = d_az <= radians(8.0)
            if np.any(active):
                if self._row_hits is None or self._row_hits.size != scan.shape[0]:
                    self._row_hits = np.zeros(scan.shape[0], dtype=np.int32)
                bg_prev = self._bg[active].copy()
                self._bg[active] = (1.0 - self.alpha) * self._bg[active] + self.alpha * scan[active]
                self._row_hits[active] += 1
                ready = active & (self._row_hits >= self.warmup)
                if np.any(ready):
                    sub_prev = bg_prev[ready[active]]
                    out = scan.copy()
                    out[ready] = np.clip(scan[ready] - self.gain * sub_prev, 0.0, 1.0)
                    frame.scan = out
            return frame

        # 先用上一帧学到的静止背景做减法，再用缓慢 EMA 更新背景，避免把刚进入的运动目标也当成背景减掉
        bg_prev = self._bg
        self._bg = (1.0 - self.alpha) * self._bg + self.alpha * scan
        if self.frames >= self.warmup:
            frame.scan = np.clip(scan - self.gain * bg_prev, 0.0, 1.0)
        return frame

    def suppress_static_targets(
        self,
        targets: list[Target],
        timestamp: float,
        sweep_dir: int | None = None,
        min_snr: float = 0.0,
    ) -> tuple[list[Target], list[tuple[float, float]]]:
        """基于多扫掠 SNR 加权质心的静态目标杂波抑制，返回 (保留目标, 已抑制静态杂波中心)。"""
        if not self.enabled:
            return [t for t in targets if t.snr >= min_snr], []

        if self._anchors:
            self._anchors = [
                a for a in self._anchors
                if -1.0 <= (timestamp - float(a.get("last_ts", timestamp))) <= self.anchor_ttl_s
            ]

        revisit_gap_s = 0.25
        if sweep_dir is not None and sweep_dir != 0 and sweep_dir != self._prev_sweep_dir:
            if self._prev_sweep_dir is not None:
                self._sweep_id += 1
            self._prev_sweep_dir = sweep_dir
            self._last_sweep_ts = timestamp
        elif self._last_sweep_ts is None:
            self._last_sweep_ts = timestamp
        elif timestamp < self._last_sweep_ts or (
            (sweep_dir is None or sweep_dir == 0) and (timestamp - self._last_sweep_ts) >= revisit_gap_s
        ) or (timestamp - self._last_sweep_ts) >= 0.65:
            self._sweep_id += 1
            self._last_sweep_ts = timestamp

        kept: list[Target] = []
        suppressed_centers: list[tuple[float, float]] = []
        for t in targets:
            w = max(0.05, float(t.snr))
            matched: dict | None = None
            best_d = 0.70
            for anchor in self._anchors:
                _, wx, wy, ws, _ = anchor["sweeps"][-1]
                d = hypot(t.x - wx / ws, t.y - wy / ws)
                if d < best_d:
                    best_d = d
                    matched = anchor

            if matched is None:
                matched = {
                    "sweeps": [(timestamp, t.x * w, t.y * w, w, self._sweep_id)],
                    "suppressed": False,
                    "last_ts": timestamp,
                }
                self._anchors.append(matched)
                if t.snr >= min_snr:
                    kept.append(t)
                continue

            matched["last_ts"] = timestamp
            sws = matched["sweeps"]
            if timestamp < sws[-1][0]:
                sws[:] = [(timestamp, t.x * w, t.y * w, w, self._sweep_id)]
            elif sws[-1][4] == self._sweep_id and (timestamp - sws[-1][0]) < revisit_gap_s:
                t0, wx0, wy0, ws0, sid0 = sws[-1]
                sws[-1] = (timestamp, wx0 + t.x * w, wy0 + t.y * w, ws0 + w, sid0)
            else:
                sws.append((timestamp, t.x * w, t.y * w, w, self._sweep_id))
                if len(sws) > 16:
                    del sws[0]

            if len(sws) >= 3:
                p0x, p0y = sws[0][1] / sws[0][3], sws[0][2] / sws[0][3]
                p1x, p1y = sws[-1][1] / sws[-1][3], sws[-1][2] / sws[-1][3]
                dt_span = sws[-1][0] - sws[0][0]
                end_spd = hypot(p1x - p0x, p1y - p0y) / max(0.2, dt_span)
                if dt_span >= 0.75 and end_spd < 0.14:
                    matched["suppressed"] = True
                elif end_spd >= 0.18:
                    matched["suppressed"] = False

            if matched["suppressed"]:
                suppressed_centers.append((sws[-1][1] / sws[-1][3], sws[-1][2] / sws[-1][3]))
            elif t.snr >= min_snr:
                kept.append(t)

        if len(self._anchors) > self.max_anchors:
            self._anchors.sort(
                key=lambda a: (bool(a.get("suppressed", False)), float(a.get("last_ts", 0.0)))
            )
            self._anchors = self._anchors[-self.max_anchors:]

        return kept, suppressed_centers


class LandMask:
    """陆地静止杂波掩膜（ROADMAP E6）：按岸线/地图色彩特征或固定岸界扇区抑制陆地强反射。"""

    def __init__(self, attenuation: float = 0.85, min_land_range_m: float = 15.0) -> None:
        self.enabled: bool = False
        self.attenuation: float = max(0.1, min(1.0, float(attenuation)))
        self.min_land_range_m: float = float(min_land_range_m)
        self.sectors: list[tuple[float, float, float]] = []  # (az0_deg, az1_deg, r_min_m)
        self._grid_mask: np.ndarray | None = None

    def reset(self) -> None:
        self._grid_mask = None

    def set_sectors(self, sectors: list[tuple[float, float, float]]) -> None:
        self.sectors = [(float(a0), float(a1), float(r0)) for a0, a1, r0 in sectors]

    def update_from_map_rgb(
        self,
        rgb: np.ndarray | None,
        mpp: float,
        anchor_px: tuple[float, float],
        az_axis: np.ndarray | None,
        r_axis: np.ndarray | None,
        heading_deg: float = 0.0,
    ) -> None:
        """基于离线/在线海图 RGB 像素水陆颜色先验构建极坐标陆地掩膜。"""
        if rgb is None or rgb.ndim != 3 or mpp <= 1e-6 or az_axis is None or r_axis is None:
            self._grid_mask = None
            return
        h, w, _ = rgb.shape
        ax, ay = float(anchor_px[0]), float(anchor_px[1])
        ang = az_axis[:, None] + radians(heading_deg)
        px = np.rint(ax + np.sin(ang) * (r_axis[None, :] / mpp)).astype(np.int32)
        py = np.rint(ay - np.cos(ang) * (r_axis[None, :] / mpp)).astype(np.int32)
        inside = (px >= 0) & (px < w) & (py >= 0) & (py < h)
        px_c = np.clip(px, 0, w - 1)
        py_c = np.clip(py, 0, h - 1)
        sampled = rgb[py_c, px_c].astype(np.int16)
        r_c, g_c, b_c = sampled[..., 0], sampled[..., 1], sampled[..., 2]
        # 水体在常见海图/深浅底图中通常呈现 B 通道高于 R，或整体低亮度深海色；其余浅灰/米黄/绿色块按陆地抑制
        is_water = (b_c > r_c + 8) | ((r_c + g_c + b_c) < 80)
        far_enough = r_axis[None, :] >= self.min_land_range_m
        self._grid_mask = inside & far_enough & (~is_water)

    def apply(self, frame: RadarFrame) -> RadarFrame:
        if not self.enabled or not frame.has_scan or frame.scan is None:
            return frame
        if frame.az_axis is None or frame.r_axis is None:
            return frame
        scan = frame.scan.astype(np.float32, copy=True)
        mask = np.zeros_like(scan, dtype=bool)
        if self._grid_mask is not None and self._grid_mask.shape == scan.shape:
            mask |= self._grid_mask
        if self.sectors:
            az_deg = np.degrees(frame.az_axis) % 360.0
            for a0, a1, r_min in self.sectors:
                a0m, a1m = a0 % 360.0, a1 % 360.0
                if a0m <= a1m:
                    az_ok = (az_deg >= a0m) & (az_deg <= a1m)
                else:
                    az_ok = (az_deg >= a0m) | (az_deg <= a1m)
                r_ok = frame.r_axis >= r_min
                mask |= az_ok[:, None] & r_ok[None, :]
        if np.any(mask):
            scan[mask] *= (1.0 - self.attenuation)
            frame.scan = scan
        return frame
