"""相干 FMCW 原始中频 ADC -> Range/Doppler/Angle FFT 信号处理流水线（ROADMAP B4）。

纯 NumPy 实现（零 PyQt5 依赖），将复数 I/Q 数据立方体 (n_rx, n_chirp, n_adc) 转换为统一契约 RadarFrame：
  1. 直流偏置去除 + 可选慢时间静态杂波 MTI 对消
  2. 1D Range-FFT + 2D Doppler-FFT (`fftshift`) -> 真实 `rd` 距离-多普勒矩阵
  3. 二维 CFAR 检测（局部保护单元 / 训练单元）与抛物线亚像素峰值内插
  4. 多通道空域波束形成（3D Angle-FFT / Capon MVDR）投影生成 PPI 方位-距离矩阵 `scan` 与目标列表

物理约定（与 RadarFrame 统一）：
  - 目标 x 向右、y 向前、方位 az = atan2(x, y)，正上方 0°，顺时针为正
  - 径向速度 vr = (x*vx + y*vy) / r，与 `rd_v_axis` 对齐
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np

from .model import Capabilities, RadarFrame, Target

_C_LIGHT = 299_792_458.0
_VALID_WINDOWS = ("hann", "blackman", "hamming", "rect")
_VALID_ANGLE_METHODS = ("fft", "capon")


@dataclass(slots=True)
class FmcwConfig:
    """FMCW 相干雷达体制与采样几何参数。"""

    fc_hz: float = 77.0e9
    slope_hz_per_s: float = 30.0e12
    fs_hz: float = 4.0e6
    chirp_interval_s: float = 60.0e-6
    n_adc: int = 64
    n_chirp: int = 32
    n_rx: int = 4
    element_spacing_wl: float = 0.5
    window: str = "hann"
    mti_cancel: bool = True
    angle_method: str = "fft"
    cfar_guard: int = 2
    cfar_train: int = 4
    cfar_scale: float = 10.0
    fov_deg: float = 120.0
    n_az_bins: int = 49
    max_targets: int = 16

    def __post_init__(self) -> None:
        self.fc_hz = max(1.0e6, float(self.fc_hz))
        self.slope_hz_per_s = max(1.0e9, float(self.slope_hz_per_s))
        self.fs_hz = max(1.0e4, float(self.fs_hz))
        self.chirp_interval_s = max(1.0e-6, float(self.chirp_interval_s))
        self.n_adc = max(16, int(self.n_adc))
        self.n_chirp = max(8, int(self.n_chirp))
        self.n_rx = max(1, int(self.n_rx))
        self.element_spacing_wl = max(0.1, float(self.element_spacing_wl))
        if self.window not in _VALID_WINDOWS:
            self.window = "hann"
        if self.angle_method not in _VALID_ANGLE_METHODS:
            self.angle_method = "fft"
        self.n_az_bins = max(9, int(self.n_az_bins))

    @property
    def wavelength_m(self) -> float:
        return _C_LIGHT / self.fc_hz

    @property
    def range_max_m(self) -> float:
        return (self.fs_hz * _C_LIGHT) / (2.0 * self.slope_hz_per_s)

    @property
    def range_res_m(self) -> float:
        return self.range_max_m / max(1, self.n_adc)

    @property
    def v_max_ms(self) -> float:
        return self.wavelength_m / (4.0 * self.chirp_interval_s)

    @property
    def v_res_ms(self) -> float:
        return (2.0 * self.v_max_ms) / max(1, self.n_chirp)

    def r_axis(self) -> np.ndarray:
        return (np.arange(self.n_adc, dtype=np.float32) * self.range_res_m).astype(np.float32)

    def v_axis(self) -> np.ndarray:
        freqs = np.fft.fftshift(np.fft.fftfreq(self.n_chirp, d=1.0))
        return (freqs * (2.0 * self.v_max_ms)).astype(np.float32)

    def az_axis(self) -> np.ndarray:
        half = math.radians(min(170.0, max(20.0, self.fov_deg)) * 0.5)
        return np.linspace(-half, half, self.n_az_bins, dtype=np.float32)

    def capabilities(self, name: str = "原始 ADC / DCA1000 相干流", source: str = "device") -> Capabilities:
        return Capabilities(
            name=name,
            source=source,
            form="rd",
            has_scan=True,
            has_azimuth=True,
            has_targets=True,
            has_velocity=True,
            has_range_doppler=True,
            az_fov=float(self.fov_deg),
            az_resolution=float(self.fov_deg) / max(1, self.n_az_bins - 1),
            range_min=0.0,
            range_max=float(self.range_max_m),
            max_targets=int(self.max_targets),
            scan_mode="staring",
            scan_rate=20.0,
            tier="aesa",
            transports=("udp", "tcp", "file"),
            views=("ppi", "ascope", "waterfall", "tracks", "rd"),
            notes=f"FMCW {self.fc_hz / 1e9:.0f}GHz · {self.n_rx}Rx×{self.n_chirp}×{self.n_adc} → 2D-FFT/Angle",
        )


def _window_1d(n: int, kind: str) -> np.ndarray:
    if kind == "blackman":
        w = np.blackman(n)
    elif kind == "hamming":
        w = np.hamming(n)
    elif kind == "rect":
        w = np.ones(n, dtype=np.float64)
    else:
        w = np.hanning(n)
    s = float(np.sum(w))
    return (w / max(1e-9, s) * n).astype(np.float32)


def synthesize_iq_cube(
    cfg: FmcwConfig,
    targets: Iterable[Target],
    *,
    snr_noise: float = 0.035,
    clutter_amp: float = 0.0,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """按精确物理相位模型合成复数 baseband I/Q 立方体 (n_rx, n_chirp, n_adc)。"""
    if rng is None:
        rng = np.random.default_rng(2026)

    m = np.arange(cfg.n_adc, dtype=np.float64)[None, None, :]
    n = np.arange(cfg.n_chirp, dtype=np.float64)[None, :, None]
    k = np.arange(cfg.n_rx, dtype=np.float64)[:, None, None]

    cube = np.zeros((cfg.n_rx, cfg.n_chirp, cfg.n_adc), dtype=np.complex64)
    lam = cfg.wavelength_m
    rmax = max(1e-3, cfg.range_max_m)
    fov_half = math.radians(cfg.fov_deg * 0.5)

    for t in targets:
        r = math.hypot(float(t.x), float(t.y))
        if r < max(0.25, cfg.range_res_m * 1.1) or r > rmax * 0.98:
            continue
        az = math.atan2(float(t.x), float(t.y))
        if abs(az) > fov_half:
            continue
        vr = (float(t.x) * float(t.vx) + float(t.y) * float(t.vy)) / max(1e-6, r)
        amp = max(0.08, min(1.8, float(getattr(t, "snr", 0.9) or 0.9)))
        f_r = (2.0 * cfg.slope_hz_per_s * r) / (_C_LIGHT * cfg.fs_hz)
        f_d = (2.0 * vr * cfg.chirp_interval_s) / lam
        f_a = cfg.element_spacing_wl * math.sin(az)
        phase = 2.0 * math.pi * (f_r * m + f_d * n + f_a * k)
        cube += (amp * np.exp(1j * phase)).astype(np.complex64)

    if clutter_amp > 0.0:
        # 静止地/墙杂波：vr=0，分布在若干近距单元上，测试 MTI 静态杂波对消效果
        for rc in (rmax * 0.22, rmax * 0.45):
            f_rc = (2.0 * cfg.slope_hz_per_s * rc) / (_C_LIGHT * cfg.fs_hz)
            c_phase = 2.0 * math.pi * (f_rc * m + 0.08 * k)
            cube += (float(clutter_amp) * np.exp(1j * c_phase)).astype(np.complex64)

    if snr_noise > 0.0:
        sigma = float(snr_noise) / math.sqrt(2.0)
        noise = rng.normal(0.0, sigma, size=cube.shape) + 1j * rng.normal(0.0, sigma, size=cube.shape)
        cube += noise.astype(np.complex64)
    return cube


def iq_cube_to_int16(cube: np.ndarray, scale: float = 4096.0) -> bytes:
    """将复数立方体编码为小端 int16 I/Q 交织字节流（DCA1000 标准格式）。"""
    c = np.asarray(cube, dtype=np.complex64)
    flat = np.empty(c.size * 2, dtype=np.int16)
    re = np.clip(np.rint(c.real.ravel() * scale), -32767, 32767).astype(np.int16)
    im = np.clip(np.rint(c.imag.ravel() * scale), -32767, 32767).astype(np.int16)
    flat[0::2] = re
    flat[1::2] = im
    return flat.tobytes()


def int16_to_iq_cube(raw: bytes, cfg: FmcwConfig, scale: float = 4096.0) -> np.ndarray:
    """将小端 int16 I/Q 交织字节流恢复为复数立方体 (n_rx, n_chirp, n_adc)。"""
    need = cfg.n_rx * cfg.n_chirp * cfg.n_adc * 4
    buf = raw[:need]
    if len(buf) < need:
        buf = buf + b"\x00" * (need - len(buf))
    arr = np.frombuffer(buf, dtype="<i2").astype(np.float32) / max(1.0, float(scale))
    c = arr[0::2] + 1j * arr[1::2]
    return c.reshape(cfg.n_rx, cfg.n_chirp, cfg.n_adc)


def _subbin_offset(ym1: float, y0: float, yp1: float) -> float:
    denom = ym1 - 2.0 * y0 + yp1
    if abs(denom) < 1e-12:
        return 0.0
    delta = 0.5 * (ym1 - yp1) / denom
    return max(-0.5, min(0.5, float(delta)))


def _estimate_azimuth_rad(
    rx_vec: np.ndarray,
    cfg: FmcwConfig,
    steer_mat: np.ndarray,
    az_grid: np.ndarray,
) -> float:
    if rx_vec.size <= 1:
        return 0.0
    if cfg.angle_method == "capon" and rx_vec.size >= 2:
        rxx = np.outer(rx_vec, rx_vec.conj()) + 1e-3 * np.eye(rx_vec.size, dtype=np.complex64)
        try:
            rxx_inv = np.linalg.inv(rxx)
            # P_capon(theta) = 1 / Re(a^H R^-1 a), a = steer_mat.conj(), a^H = steer_mat
            quad = np.einsum("ar,rk,ak->a", steer_mat, rxx_inv, steer_mat.conj()).real
            idx = int(np.argmin(np.maximum(1e-9, quad)))
            return float(az_grid[idx])
        except np.linalg.LinAlgError:
            pass
    spec = np.abs(steer_mat @ rx_vec)
    idx = int(np.argmax(spec))
    if 0 < idx < az_grid.size - 1 and az_grid.size >= 3:
        d_az = float(az_grid[1] - az_grid[0])
        off = _subbin_offset(float(spec[idx - 1]), float(spec[idx]), float(spec[idx + 1]))
        return float(az_grid[idx] + off * d_az)
    return float(az_grid[idx])


def _detect_rd_peaks(rd_pow: np.ndarray, cfg: FmcwConfig) -> list[tuple[int, int, float]]:
    """二维 CA-CFAR 局部极大值检测。"""
    nd, nr = rd_pow.shape
    if nr <= 4 or nd <= 4:
        return []
    g_r = max(1, min(cfg.cfar_guard, 3))
    t_r = max(2, min(cfg.cfar_train, 6))
    # 沿距离维做一维向量化滑窗均值近似背景 + 局部 3x3 非极大抑制
    win_half = g_r + t_r
    pad = np.pad(rd_pow, ((1, 1), (win_half, win_half)), mode="edge")
    cs = np.cumsum(pad[1:-1], axis=1)
    cs = np.pad(cs, ((0, 0), (1, 0)), mode="constant")
    idx = np.arange(nr) + win_half
    left_sum = cs[:, idx - g_r] - cs[:, idx - win_half]
    right_sum = cs[:, idx + win_half + 1] - cs[:, idx + g_r + 1]
    noise_est = (left_sum + right_sum) / max(1, 2 * t_r)
    global_floor = float(np.median(rd_pow)) * 1.4
    thresh = np.maximum(noise_est * float(cfg.cfar_scale), global_floor * float(cfg.cfar_scale))

    # 完整 8 邻域非极大值抑制（含对角旁瓣抑制）
    p_ext = np.pad(rd_pow, ((1, 1), (1, 1)), mode="wrap")
    is_peak = np.ones((nd, nr), dtype=bool)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dy == 0 and dx == 0:
                continue
            is_peak &= rd_pow >= p_ext[1 + dy: 1 + dy + nd, 1 + dx: 1 + dx + nr]
    is_peak &= rd_pow >= thresh
    # 抑制 r_bin=0..1 直流近场泄漏
    is_peak[:, :2] = False

    ys, xs = np.where(is_peak)
    if ys.size == 0:
        return []
    vals = rd_pow[ys, xs]
    order = np.argsort(-vals)[: cfg.max_targets]
    peaks: list[tuple[int, int, float]] = []
    for k in order:
        iy, ix = int(ys[k]), int(xs[k])
        val = float(vals[k])
        snr_est = val / max(1e-9, float(noise_est[iy, ix]))
        peaks.append((iy, ix, snr_est))
    return peaks


def process_iq_cube(
    cube: np.ndarray,
    cfg: FmcwConfig,
    *,
    timestamp: float = 0.0,
    source: str = "raw_adc",
) -> RadarFrame:
    """将复数 ADC 立方体 (n_rx, n_chirp, n_adc) 经 1D/2D/3D FFT 流水线输出为标准 RadarFrame。"""
    c = np.asarray(cube, dtype=np.complex64)
    if c.ndim != 3:
        raise ValueError(f"Expected 3D I/Q cube (n_rx, n_chirp, n_adc), got shape={c.shape}")

    # 1. 去直流偏置 + 可选慢时间静态杂波 MTI 对消
    c = c - np.mean(c, axis=-1, keepdims=True)
    if cfg.mti_cancel and c.shape[1] >= 2:
        c = c - np.mean(c, axis=1, keepdims=True)

    # 2. 1D Range-FFT + 2D Doppler-FFT
    w_r = _window_1d(c.shape[2], cfg.window)[None, None, :]
    w_d = _window_1d(c.shape[1], cfg.window)[None, :, None]
    rng_fft = np.fft.fft(c * w_r, axis=2) / max(1, c.shape[2])
    rd_complex = np.fft.fftshift(np.fft.fft(rng_fft * w_d, axis=1), axes=1) / max(1, c.shape[1])

    # 3. 通道非相干积累得到线性功率与归一化对数 RD 图
    rd_pow = np.mean(np.abs(rd_complex) ** 2, axis=0).astype(np.float64)
    max_pow = max(1e-9, float(np.max(rd_pow)))
    rd_db = 10.0 * np.log10(np.maximum(rd_pow, max_pow * 1e-6) / max_pow)
    rd_norm = np.clip((rd_db + 36.0) / 36.0, 0.0, 1.0).astype(np.float32)

    # 4. 构造空域导向矩阵并实时反演方位-距离扫描图 (n_az, n_adc)
    az_grid = cfg.az_axis()
    r_axis = cfg.r_axis()
    v_axis = cfg.v_axis()
    rx_idx = np.arange(c.shape[0], dtype=np.float64)[None, :]
    steer_mat = np.exp(
        -1j * 2.0 * math.pi * cfg.element_spacing_wl * np.sin(az_grid)[:, None] * rx_idx
    ).astype(np.complex64)
    # 注意：合成信号相位是 +2*pi*f_a*k，这里取 steer_mat = exp(-j...) 使得匹配滤波 sum(conj(exp)...) 或 matmul 正峰对齐：
    # 若 x_k = exp(+j 2pi f k), (steer_mat @ x) 在 steer = exp(-j 2pi f k) 时相消互抵，得到峰值 |N_rx|！
    beam_doppler = (steer_mat @ rd_complex.reshape(c.shape[0], -1)).reshape(az_grid.size, c.shape[1], c.shape[2])
    beam_pow = np.mean(np.abs(beam_doppler) ** 2, axis=1)
    b_max = max(1e-9, float(np.max(beam_pow)))
    scan = np.clip((10.0 * np.log10(np.maximum(beam_pow, b_max * 1e-6) / b_max) + 32.0) / 32.0, 0.0, 1.0).astype(np.float32)
    scan[:, :2] = 0.0

    # 5. 二维 CFAR 检测 + 亚像素距离/多普勒 + 空域测角还原 Target
    peaks = _detect_rd_peaks(rd_pow, cfg)
    dr = cfg.range_res_m
    dv = cfg.v_res_ms
    targets: list[Target] = []
    for iy, ix, snr_lin in peaks:
        r_off = 0.0
        if 0 < ix < r_axis.size - 1:
            r_off = _subbin_offset(float(rd_pow[iy, ix - 1]), float(rd_pow[iy, ix]), float(rd_pow[iy, ix + 1]))
        r_m = max(0.0, float(r_axis[ix] + r_off * dr))

        v_off = 0.0
        if 0 < iy < v_axis.size - 1:
            v_off = _subbin_offset(float(rd_pow[iy - 1, ix]), float(rd_pow[iy, ix]), float(rd_pow[iy + 1, ix]))
        vr = float(v_axis[iy] + v_off * dv)

        rx_vec = rd_complex[:, iy, ix]
        az_rad = _estimate_azimuth_rad(rx_vec, cfg, steer_mat, az_grid)
        sin_a, cos_a = math.sin(az_rad), math.cos(az_rad)
        snr_norm = max(0.35, min(1.0, math.log10(max(1.0, snr_lin)) / 2.2))
        targets.append(
            Target(
                x=r_m * sin_a,
                y=r_m * cos_a,
                vx=vr * sin_a,
                vy=vr * cos_a,
                snr=float(snr_norm),
            )
        )

    peak_db = 10.0 * math.log10(max(1e-9, max_pow))
    return RadarFrame(
        timestamp=float(timestamp),
        scan=scan,
        az_axis=az_grid,
        r_axis=r_axis,
        targets=targets,
        rd=rd_norm,
        rd_v_axis=v_axis,
        source=source,
        meta={
            "mode": "staring",
            "scan_period": 0.05,
            "adc_n_rx": int(c.shape[0]),
            "adc_n_chirp": int(c.shape[1]),
            "adc_n_adc": int(c.shape[2]),
            "fft_window": cfg.window,
            "mti": bool(cfg.mti_cancel),
            "angle_method": cfg.angle_method,
            "peak_snr_db": round(peak_db, 2),
        },
    )
