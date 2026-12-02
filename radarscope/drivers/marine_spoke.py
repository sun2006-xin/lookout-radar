"""商用航海 Navico BR24 / 4G 极坐标 UDP/TCP Spoke 协议驱动（Stage 3 S3-2）。

线协议结构（对齐 OpenCPN ``radar_pi`` ``radar_frame_hdr`` + 24B SpokeHeader）：
  - 8B FrameHeader: ``NAVICO_FRAME_PREFIX`` (7B: ``01 00 00 00 00 00 00``) + ``n_spokes`` (uint8)
  - 紧随 ``n_spokes`` 条 Spoke：
      - 24B SpokeHeader (``<BBH4sHHIHHI``):
          ``header_len=24 (B), status (B), scan_no (H), mark=00 44 0D 0E (4s),``
          ``angle_4096 (H, 0..4095 -> 0..360°), heading_4096 (H),``
          ``range_dm (I, 0.1m), video_len_bytes (H), ts_lo (H), pad (I)``
      - ``video_len_bytes`` 字节 4-bit nibble 回波（低 4 位偶距门、高 4 位奇距门，强度 = nib / 15.0）
  - 下行控制命令（``0x00/0x01/0x04 + 0xC1``）：Tx/Standby、量程、视频增益。
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import struct
import time

import numpy as np

from ..core.driver import RadarDriver, register
from ..core.model import Capabilities, RadarFrame
from ..core.transport import endpoint_of, open_transport
from ..core.wire_encoders import (
    NAVICO_FRAME_PREFIX,
    NAVICO_SPOKE_HDR_FMT,
    NAVICO_SPOKE_MARK,
    encode_navico_control,
)

_FRAME_HDR_LEN = 8
_SPOKE_HDR_LEN = struct.calcsize(NAVICO_SPOKE_HDR_FMT)  # 24 bytes
_MAX_SPOKES_PER_FRAME = 64
_MAX_VIDEO_BYTES = 2048


@dataclass(slots=True)
class NavicoSpoke:
    """解码后的单条 Navico 极坐标扫描线。"""

    angle_deg: float
    heading_deg: float
    range_m: float
    scan_no: int
    status: int
    echoes: np.ndarray


def _unpack_navico_nibbles(video: bytes) -> np.ndarray:
    raw = np.frombuffer(video, dtype=np.uint8)
    out = np.empty(raw.size * 2, dtype=np.float32)
    out[0::2] = (raw & 0x0F).astype(np.float32) * (1.0 / 15.0)
    out[1::2] = ((raw >> 4) & 0x0F).astype(np.float32) * (1.0 / 15.0)
    return out


def _parse_next_navico_packet(buf: bytearray) -> tuple[list[NavicoSpoke] | None, int]:
    """从缓冲区同步并解出下一包完整的 Navico Spoke 报文。

    返回 ``(spokes, bad_inc)``；若当前缓冲不足以构成完整包则返回 ``(None, bad_inc)``。
    """
    bad = 0
    prefix_len = len(NAVICO_FRAME_PREFIX)

    while True:
        idx = buf.find(NAVICO_FRAME_PREFIX)
        if idx < 0:
            keep = prefix_len - 1
            if len(buf) > keep:
                del buf[: len(buf) - keep]
                bad += 1
            return None, bad

        if idx > 0:
            del buf[:idx]
            bad += 1

        if len(buf) < _FRAME_HDR_LEN:
            return None, bad

        n_spokes = buf[7]
        if n_spokes == 0 or n_spokes > _MAX_SPOKES_PER_FRAME:
            bad += 1
            del buf[:1]
            continue

        off = _FRAME_HDR_LEN
        parsed: list[NavicoSpoke] = []
        corrupt = False

        for _ in range(n_spokes):
            if off + _SPOKE_HDR_LEN > len(buf):
                return None, bad

            hdr_len, status, scan_no, mark, ang_4096, hdg_4096, rng_dm, vlen, _ts_lo, _pad = (
                struct.unpack_from(NAVICO_SPOKE_HDR_FMT, buf, off)
            )
            if hdr_len != _SPOKE_HDR_LEN or mark != NAVICO_SPOKE_MARK or vlen == 0 or vlen > _MAX_VIDEO_BYTES:
                corrupt = True
                break

            off += _SPOKE_HDR_LEN
            if off + vlen > len(buf):
                return None, bad

            video = bytes(buf[off: off + vlen])
            off += vlen
            parsed.append(
                NavicoSpoke(
                    angle_deg=((ang_4096 & 0x0FFF) * 360.0) / 4096.0,
                    heading_deg=((hdg_4096 & 0x0FFF) * 360.0) / 4096.0,
                    range_m=max(0.1, float(rng_dm) * 0.1),
                    scan_no=int(scan_no),
                    status=int(status),
                    echoes=_unpack_navico_nibbles(video),
                )
            )

        if corrupt:
            bad += 1
            del buf[:1]
            continue

        del buf[:off]
        return parsed, bad


def parse_navico_spoke_packets(buf: bytearray) -> tuple[list[NavicoSpoke], int]:
    """从字节流缓冲中同步解析所有完整的 Navico Spoke 报文，返回 ``(spokes, bad_frames)``。"""
    spokes: list[NavicoSpoke] = []
    bad_total = 0
    while True:
        pkt, bad_inc = _parse_next_navico_packet(buf)
        bad_total += bad_inc
        if pkt is None:
            break
        spokes.extend(pkt)
    return spokes, bad_total


@register
class MarineSpokeDriver(RadarDriver):
    """商用航海 Navico BR24 / 4G UDP/TCP Spoke 驱动。"""

    id = "marine_spoke"
    label = "商用航海 · Navico BR24/4G UDP Spoke"
    source = "device"
    form = "omni"
    vendor = "Navico"
    supports_control = True
    simulated = False

    N_AZ = 180
    N_RNG = 128
    RANGE_MIN = 2.0

    def __init__(self) -> None:
        self._tr = None
        self._endpoint = ""
        self._buf = bytearray()
        self._range_max: float = 120.0
        self._az = np.radians(np.linspace(-180.0, 180.0, self.N_AZ, endpoint=False)).astype(np.float32)
        self._r = np.linspace(self.RANGE_MIN, self._range_max, self.N_RNG, dtype=np.float32)
        self._scan = np.zeros((self.N_AZ, self.N_RNG), dtype=np.float32)
        self._pending: deque[RadarFrame] = deque()
        self._good = 0
        self._bad = 0
        self._heading_deg = 0.0
        self._ctl: dict[str, float | bool] = {"gain": 1.0, "range_max": 120.0, "tx": True}
        self._last_cmd_status = ""

    def capabilities(self) -> Capabilities:
        return Capabilities(
            name="Navico BR24/4G Spoke",
            source=self.source,
            form=self.form,
            vendor=self.vendor,
            has_scan=True,
            has_azimuth=True,
            has_targets=False,
            has_velocity=False,
            az_fov=360.0,
            az_resolution=360.0 / self.N_AZ,
            range_min=self.RANGE_MIN,
            range_max=self._range_max,
            max_targets=32,
            scan_mode="rotating",
            scan_rate=24.0,
            tier="sensor",
            transports=("udp", "tcp", "file"),
            views=("ppi", "bscope", "ascope", "waterfall", "tracks"),
            notes="Navico BR24/4G 8B FrameHeader + 24B SpokeHeader + 4-bit nibble 极坐标视频流",
        )

    def open(self, **kwargs) -> None:
        self._endpoint = endpoint_of(kwargs, 0)
        if not self._endpoint:
            raise RuntimeError(
                "Navico BR24/4G 需要指定端点，例如 udp://0.0.0.0:6678 或 tcp://127.0.0.1:9100"
            )
        self._tr = open_transport(self._endpoint)
        self._buf.clear()
        self._pending.clear()
        self._range_max = float(kwargs.get("range_max", 120.0))
        self._r = np.linspace(self.RANGE_MIN, self._range_max, self.N_RNG, dtype=np.float32)
        self._scan.fill(0.0)
        self._good = 0
        self._bad = 0
        self._heading_deg = 0.0
        self._ctl = {"gain": 1.0, "range_max": self._range_max, "tx": True}
        self._last_cmd_status = ""

    def close(self) -> None:
        self._pending.clear()
        if self._tr is not None:
            try:
                self._tr.close()
            except Exception:
                pass
            self._tr = None

    def _apply_spokes(self, spokes: list[NavicoSpoke]) -> RadarFrame:
        az_scale = self.N_AZ / 360.0
        self._scan *= 0.92

        prev_ia: int | None = None
        prev_row: np.ndarray | None = None

        for sp in spokes:
            if (
                self._r.size == 0 or abs(sp.range_m - float(self._r[-1])) > 0.5
            ) and sp.range_m >= self.RANGE_MIN + 1.0:
                self._range_max = float(sp.range_m)
                self._r = np.linspace(self.RANGE_MIN, self._range_max, self.N_RNG, dtype=np.float32)
                self._scan.fill(0.0)
                self._ctl["range_max"] = self._range_max

            self._heading_deg = sp.heading_deg
            r_src = np.linspace(0.0, max(self.RANGE_MIN + 0.1, sp.range_m), sp.echoes.size, dtype=np.float32)
            row = np.interp(self._r, r_src, sp.echoes, left=0.0, right=0.0).astype(np.float32)

            ia = int(round(((sp.angle_deg + 180.0) % 360.0) * az_scale)) % self.N_AZ
            self._scan[ia, :] = row

            if prev_ia is not None and prev_row is not None:
                diff = (ia - prev_ia) % self.N_AZ
                if 1 < diff <= 4:
                    for step in range(1, diff):
                        w = step / float(diff)
                        self._scan[(prev_ia + step) % self.N_AZ, :] = (1.0 - w) * prev_row + w * row
            prev_ia = ia
            prev_row = row

        meta: dict = {
            "mode": "rotating",
            "scan_period": 0.35,
            "good": self._good,
            "bad": self._bad,
            "good_frames": self._good,
            "bad_frames": self._bad,
            "range_m": float(self._range_max),
            "heading_deg": float(self._heading_deg),
            "spokes": len(spokes),
        }

        return RadarFrame(
            timestamp=time.monotonic(),
            scan=self._scan.copy(),
            az_axis=self._az.copy(),
            r_axis=self._r.copy(),
            source=self.label,
            meta=meta,
        )

    def _ingest(self, raw: bytes) -> None:
        self._buf.extend(raw)
        while True:
            pkt_spokes, bad_inc = _parse_next_navico_packet(self._buf)
            self._bad += bad_inc
            if pkt_spokes is None:
                break
            if not pkt_spokes:
                continue
            self._good += 1
            self._pending.append(self._apply_spokes(pkt_spokes))

    def read(self) -> RadarFrame | None:
        if self._pending:
            return self._pending.popleft()
        if self._tr is None:
            return None
        raw = self._tr.read(65536)
        if raw:
            self._ingest(raw)
        return self._pending.popleft() if self._pending else None

    def set_control(
        self,
        range_max: float | None = None,
        gain: float | None = None,
        tx: bool | None = None,
        stc: float | None = None,
        ftc: float | None = None,
        **params,
    ) -> bool:
        """向 Navico 雷达下发二进制控制指令（0x00/0x01/0x04 + 0xC1），仅全参数合法且写成功后更新本地状态。"""
        if range_max is None and "range" in params:
            range_max = params["range"]
        if tx is None and "paused" in params:
            p_val = params["paused"]
            if not isinstance(p_val, bool):
                self._last_cmd_status = "invalid_param:paused"
                return False
            tx = not p_val

        for key, val in (("stc", stc), ("ftc", ftc)):
            if val is None:
                continue
            try:
                fval = float(val)
            except (TypeError, ValueError):
                self._last_cmd_status = f"invalid_param:{key}"
                return False
            if not math.isfinite(fval):
                self._last_cmd_status = f"invalid_param:{key}"
                return False
            if abs(fval) > 1e-6:
                self._last_cmd_status = (
                    f"unsupported_param:{key}(Navico 硬件不支持该调理参数，交由上位机软件后处理)"
                )
                return False

        pending_range: float | None = None
        if range_max is not None:
            try:
                f_rng = float(range_max)
            except (TypeError, ValueError):
                self._last_cmd_status = "invalid_param:range_max"
                return False
            if not math.isfinite(f_rng) or f_rng < self.RANGE_MIN:
                self._last_cmd_status = "invalid_param:range_max"
                return False
            pending_range = f_rng

        pending_gain: float | None = None
        if gain is not None:
            try:
                f_gain = float(gain)
            except (TypeError, ValueError):
                self._last_cmd_status = "invalid_param:gain"
                return False
            if not math.isfinite(f_gain) or f_gain < 0.0:
                self._last_cmd_status = "invalid_param:gain"
                return False
            if f_gain > 1.0:
                self._last_cmd_status = (
                    f"unsupported_param:gain={f_gain:g}(Navico 硬件仅支持 0.0..1.0，超限交由上位机软件后处理)"
                )
                return False
            pending_gain = f_gain

        pending_tx: bool | None = None
        if tx is not None:
            if not isinstance(tx, bool):
                self._last_cmd_status = "invalid_param:tx"
                return False
            pending_tx = tx

        if pending_range is None and pending_gain is None and pending_tx is None:
            self._last_cmd_status = "empty"
            return False

        if self._tr is None:
            self._last_cmd_status = "not_connected"
            return False

        payload = encode_navico_control(gain=pending_gain, range_m=pending_range, tx=pending_tx)
        if not payload:
            self._last_cmd_status = "empty"
            return False

        try:
            self._tr.write(payload)
        except Exception as exc:
            self._last_cmd_status = f"error:{exc}"
            return False

        if pending_range is not None:
            range_changed = (
                self._r.size == 0
                or abs(pending_range - self._range_max) > 0.5
                or abs(pending_range - float(self._r[-1])) > 0.5
            )
            self._range_max = pending_range
            self._ctl["range_max"] = pending_range
            if range_changed:
                self._r = np.linspace(self.RANGE_MIN, self._range_max, self.N_RNG, dtype=np.float32)
                self._scan.fill(0.0)
        if pending_gain is not None:
            self._ctl["gain"] = pending_gain
        if pending_tx is not None:
            self._ctl["tx"] = pending_tx
        self._last_cmd_status = "ok"
        return True

    def control_state(self) -> dict:
        return {**self._ctl, "last_cmd_status": self._last_cmd_status}

    def describe(self) -> str:
        return (
            f"{self._endpoint} · 量程 {self._range_max:.0f}m · "
            f"好帧 {self._good} / 错帧 {self._bad}"
        )
