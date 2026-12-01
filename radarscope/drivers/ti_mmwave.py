"""TI mmWave IWR6843 / AWR1843 / AWR2944 标准 UART TLV 二进制驱动（ROADMAP G1）。

协议结构（TI mmWave SDK Out-of-Box / People-Counting）：
  - Frame Header (40B): MagicWord(8B: 02 01 04 03 06 05 08 07) + 8 × uint32
      version, totalPacketLen, platform, frameNumber, timeCpuCycles,
      numDetectedObj, numTLVs, subFrameNumber
  - 紧随 numTLVs 个 TLV 块：Header(8B: type u32, length u32) + payload[length]
      TLV 1    : Detected Points (N × 16B: x, y, z, doppler float32)
      TLV 2    : Range Profile (N × 2B: uint16 Q8)
      TLV 7    : Side Info (N × 4B: snr int16, noise int16, 单位 0.1 dB)
      TLV 1010 : 3D Target List (M × 112B 或 28B 简化结构体，提取 tid/x/y/z/vx/vy/vz)
      TLV 1011 : Target Index (N × uint8)
      TLV 1012 : Target Height (M × 8B: maxZ, minZ float32)
      TLV 1020 : Compressed Spherical Point Cloud (20B unit <5f + N × 8B <bbhHH)
"""
from __future__ import annotations

from collections import deque
import math
import struct
import time

import numpy as np

from ..core.driver import RadarDriver, register
from ..core.model import Capabilities, RadarFrame, Target
from ..core.transport import endpoint_of, open_transport

TI_MAGIC = b"\x02\x01\x04\x03\x06\x05\x08\x07"
_HDR_FMT = "<8s8I"
_HDR_SIZE = struct.calcsize(_HDR_FMT)  # 40 bytes


def _detect_tlv1010_record_size(payload: bytes) -> int:
    """区分 4×28B=112B 简化航迹列表与标准 112B 全量航迹结构体（Ruling 1b）。"""
    if len(payload) < 112 or len(payload) % 112 != 0:
        return 28
    n28 = len(payload) // 28
    for i in range(n28):
        tid, x, y, z, vx, vy, vz = struct.unpack_from("<I6f", payload, i * 28)
        if tid >= 100_000 or not all(math.isfinite(v) and abs(v) < 1e6 for v in (x, y, z, vx, vy, vz)):
            return 112
        if i > 0 and tid == 0 and (abs(x) + abs(y) + abs(z)) < 1e-6:
            return 112
    return 28


def parse_ti_tlv_packet(pkt: bytes) -> tuple[list[Target], dict]:
    """解析一帧完整 TI mmWave UART TLV 报文，返回 (targets, meta)。"""
    if len(pkt) < _HDR_SIZE:
        return [], {}
    magic, version, total_len, platform, frame_no, _cycles, num_obj, num_tlvs, sub_frame = (
        struct.unpack_from(_HDR_FMT, pkt, 0)
    )
    if magic != TI_MAGIC or total_len < _HDR_SIZE or total_len > len(pkt):
        return [], {}

    pts: list[tuple[float, float, float, float]] = []
    snrs: list[float] = []
    compressed_pts: list[Target] = []
    tracked: list[Target] = []
    range_profile: list[float] | None = None
    target_indices: list[int] | None = None
    target_heights: list[tuple[float, float]] | None = None

    off = _HDR_SIZE
    for _ in range(min(num_tlvs, 32)):
        if off + 8 > total_len:
            break
        tlv_type, tlv_len = struct.unpack_from("<2I", pkt, off)
        off += 8
        if tlv_len < 0 or off + tlv_len > total_len:
            break
        payload = pkt[off: off + tlv_len]
        off += tlv_len

        if tlv_type == 1:
            count = len(payload) // 16
            for i in range(count):
                x, y, z, dop = struct.unpack_from("<4f", payload, i * 16)
                if all(math.isfinite(v) for v in (x, y, z, dop)) and (x * x + y * y) > 1e-4:
                    pts.append((float(x), float(y), float(z), float(dop)))
        elif tlv_type == 2:
            count = len(payload) // 2
            if count > 0:
                raw_vals = struct.unpack_from(f"<{count}H", payload, 0)
                range_profile = [float(v) / 256.0 for v in raw_vals]
        elif tlv_type == 7:
            count = len(payload) // 4
            for i in range(count):
                snr_01db, _noise = struct.unpack_from("<2h", payload, i * 4)
                snrs.append(max(0.1, min(1.0, (snr_01db * 0.1) / 35.0)))
        elif tlv_type == 1010:
            rec_sz = _detect_tlv1010_record_size(payload)
            count = len(payload) // rec_sz
            for i in range(count):
                tid, x, y, z, vx, vy, vz = struct.unpack_from("<I6f", payload, i * rec_sz)
                if all(math.isfinite(v) for v in (x, y, z, vx, vy, vz)):
                    r_xy = math.hypot(x, y)
                    el = math.degrees(math.atan2(z, max(1e-3, r_xy)))
                    tracked.append(Target(
                        x=float(x), y=float(y), vx=float(vx), vy=float(vy),
                        z=float(z), vz=float(vz), el_deg=el,
                        snr=0.88, tid=int(tid),
                    ))
        elif tlv_type == 1011:
            target_indices = [int(b) for b in payload]
        elif tlv_type == 1012:
            count = len(payload) // 8
            heights: list[tuple[float, float]] = []
            for i in range(count):
                max_z, min_z = struct.unpack_from("<2f", payload, i * 8)
                if math.isfinite(max_z) and math.isfinite(min_z):
                    heights.append((float(max_z), float(min_z)))
            target_heights = heights
        elif tlv_type == 1020 and len(payload) >= 20:
            el_u, az_u, dop_u, rng_u, snr_u = struct.unpack_from("<5f", payload, 0)
            if all(math.isfinite(u) for u in (el_u, az_u, dop_u, rng_u, snr_u)) and rng_u >= 0.0:
                count = (len(payload) - 20) // 8
                for i in range(count):
                    el_q, az_q, dop_q, r_q, snr_q = struct.unpack_from("<bbhHH", payload, 20 + i * 8)
                    el = el_q * el_u
                    az = az_q * az_u
                    dop = dop_q * dop_u
                    r = r_q * rng_u
                    snr_db = snr_q * snr_u
                    cos_el = math.cos(el)
                    r_xy = r * cos_el
                    z = r * math.sin(el)
                    x = r_xy * math.sin(az)
                    y = r_xy * math.cos(az)
                    if all(math.isfinite(v) for v in (x, y, z, dop, snr_db)) and (x * x + y * y + z * z) > 1e-6:
                        vx = dop * cos_el * math.sin(az)
                        vy = dop * cos_el * math.cos(az)
                        vz = dop * math.sin(el)
                        snr = max(0.1, min(1.0, snr_db / 35.0))
                        compressed_pts.append(Target(
                            x=float(x), y=float(y), vx=float(vx), vy=float(vy),
                            z=float(z), vz=float(vz), el_deg=math.degrees(el), snr=snr,
                        ))

    if tracked and target_heights:
        for idx, tgt in enumerate(tracked):
            if idx < len(target_heights) and abs(tgt.z) < 1e-6:
                max_z, min_z = target_heights[idx]
                tgt.z = 0.5 * (max_z + min_z)
                tgt.el_deg = math.degrees(math.atan2(tgt.z, max(1e-3, math.hypot(tgt.x, tgt.y))))

    targets: list[Target] = list(tracked)
    if not targets:
        if pts:
            for idx, (x, y, z, dop) in enumerate(pts):
                r_xy = math.hypot(x, y)
                ux, uy = (x / r_xy, y / r_xy) if r_xy > 1e-4 else (0.0, 1.0)
                el = math.degrees(math.atan2(z, max(1e-3, r_xy)))
                snr = snrs[idx] if idx < len(snrs) else 0.78
                targets.append(Target(
                    x=x, y=y, vx=dop * ux, vy=dop * uy,
                    z=z, el_deg=el, snr=snr,
                ))
        elif compressed_pts:
            targets = list(compressed_pts)

    meta: dict = {
        "ti_frame": int(frame_no),
        "ti_platform": hex(int(platform)),
        "ti_sdk": hex(int(version)),
        "ti_num_obj": int(num_obj),
        "subframe": int(sub_frame),
    }
    if range_profile is not None:
        meta["range_profile"] = range_profile
    if target_indices is not None:
        meta["target_indices"] = target_indices
    if target_heights is not None:
        meta["target_heights"] = target_heights
    return targets, meta


class _TiPacketDecoder:
    """TI UART TLV 流切帧器（基于 magic + offset=12 totalPacketLen）。"""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.resync_count = 0

    def feed(self, chunk: bytes) -> list[bytes]:
        if chunk:
            self._buf.extend(chunk)
        pkts: list[bytes] = []
        while True:
            idx = self._buf.find(TI_MAGIC)
            if idx < 0:
                keep = len(TI_MAGIC) - 1
                if len(self._buf) > keep:
                    self.resync_count += len(self._buf) - keep
                    del self._buf[:len(self._buf) - keep]
                break
            if idx > 0:
                self.resync_count += idx
                del self._buf[:idx]
            if len(self._buf) < _HDR_SIZE:
                break
            total_len = struct.unpack_from("<I", self._buf, 12)[0]
            if total_len < _HDR_SIZE or total_len > 65536:
                self.resync_count += 1
                del self._buf[0]
                continue
            if len(self._buf) < total_len:
                break
            pkts.append(bytes(self._buf[:total_len]))
            del self._buf[:total_len]
        return pkts


@register
class TIMmWaveDriver(RadarDriver):
    """TI IWR6843 / AWR1843 / AWR2944 毫米波雷达 UART TLV 真机驱动。"""

    id = "ti_mmwave"
    label = "TI IWR6843 / AWR1843 · UART TLV 毫米波"
    source = "device"
    form = "rd"
    vendor = "Texas Instruments"
    supports_control = True
    default_baud = 921600
    simulated = False

    def __init__(self) -> None:
        self._tr = None
        self._dec = _TiPacketDecoder()
        self._pending: deque[RadarFrame] = deque(maxlen=32)
        self._endpoint = ""
        self._good = 0
        self._bad = 0
        self._ctl: dict[str, float] = {"gain": 1.0, "stc": 0.0, "ftc": 0.0}
        self._last_cmd_status = ""

    def capabilities(self) -> Capabilities:
        return Capabilities(
            name="TI mmWave UART TLV",
            has_scan=True,
            has_azimuth=True,
            has_targets=True,
            has_velocity=True,
            has_elevation=True,
            range_min=0.2,
            range_max=50.0,
            az_fov=120.0,
            az_resolution=4.0,
            max_targets=64,
            scan_mode="staring",
            scan_rate=20.0,
            tier="mmwave",
            transports=("serial", "tcp", "udp", "file"),
            views=("ppi", "ascope", "waterfall", "rhi", "tracks"),
            notes="支持 TI mmWave SDK TLV 1/2/7/1010/1011/1012/1020 与 CLI 下行指令（默认 921600 波特）",
        )

    def open(self, **kwargs) -> None:
        self._endpoint = endpoint_of(kwargs, self.default_baud)
        self._tr = open_transport(self._endpoint, default_baud=self.default_baud)
        self._dec = _TiPacketDecoder()
        self._pending.clear()
        self._good = 0
        self._bad = 0
        self._last_cmd_status = ""

    def _frame_from_packet(self, pkt: bytes, caps: Capabilities) -> RadarFrame:
        targets, meta = parse_ti_tlv_packet(pkt)
        scan = None
        az_axis = None
        r_axis = None
        rp = meta.get("range_profile")
        if isinstance(rp, list) and len(rp) > 0:
            arr = np.asarray(rp, dtype=np.float32)
            peak = float(arr.max()) if arr.size else 0.0
            if peak > 1.0:
                arr = arr / peak
            arr = np.clip(arr, 0.0, 1.0)
            scan = arr.reshape(1, -1)
            az_axis = np.array([0.0], dtype=np.float32)
            r_axis = np.linspace(caps.range_min, caps.range_max, arr.size, dtype=np.float32)
        return RadarFrame(
            timestamp=time.monotonic(),
            scan=scan,
            az_axis=az_axis,
            r_axis=r_axis,
            targets=targets,
            source=self.label,
            meta={"good_frames": self._good, "bad_frames": self._bad, **meta},
        )

    def read(self) -> RadarFrame | None:
        if self._pending:
            return self._pending.popleft()
        if self._tr is None:
            return None
        chunk = self._tr.read(4096)
        if not chunk:
            time.sleep(0.01)
            return None
        pkts = self._dec.feed(chunk)
        self._bad = self._dec.resync_count
        if not pkts:
            return None
        caps = self.capabilities()
        for pkt in pkts:
            self._good += 1
            self._pending.append(self._frame_from_packet(pkt, caps))
        return self._pending.popleft() if self._pending else None

    def set_control(
        self,
        cmd: str | None = None,
        cfg_lines: list[str] | None = None,
        cli_endpoint: str | None = None,
        **params,
    ) -> bool:
        """向 TI mmWave CLI 口或当前通道下发 .cfg 指令或 SET GAIN/STC/FTC/RANGE/RATE。"""
        lines: list[str] = []
        for raw_ln in ([cmd] if cmd is not None else []) + list(cfg_lines or []):
            s = str(raw_ln).strip()
            if not s:
                continue
            try:
                s.encode("ascii")
            except UnicodeEncodeError:
                self._last_cmd_status = "invalid_ascii"
                return False
            lines.append(s)
        key_map = {
            "gain": "GAIN",
            "stc": "STC",
            "ftc": "FTC",
            "range": "RANGE",
            "range_max": "RANGE",
            "rate": "RATE",
            "rate_hz": "RATE",
            "paused": "PAUSED",
        }
        pending_ctl: dict[str, float] = {}
        for key, val in params.items():
            kl = key.lower()
            tag = key_map.get(kl)
            if tag is None:
                continue
            if kl == "paused":
                val_str = "1" if val else "0"
            else:
                try:
                    fval = float(val)
                except (TypeError, ValueError):
                    self._last_cmd_status = f"invalid_param:{key}"
                    return False
                if not math.isfinite(fval):
                    self._last_cmd_status = f"invalid_param:{key}"
                    return False
                val_str = f"{fval:g}"
                if kl in self._ctl:
                    pending_ctl[kl] = fval
            lines.append(f"SET {tag} {val_str}")

        if not lines:
            self._last_cmd_status = "empty"
            return False

        payload = ("\n".join(lines) + "\n").encode("ascii")
        if not payload.strip(b"\r\n\t "):
            self._last_cmd_status = "empty"
            return False
        if cli_endpoint:
            tr = None
            try:
                tr = open_transport(cli_endpoint, default_baud=115200)
                tr.write(payload)
            except Exception as exc:
                self._last_cmd_status = f"error:{exc}"
                return False
            finally:
                if tr is not None:
                    try:
                        tr.close()
                    except Exception:
                        pass
            self._ctl.update(pending_ctl)
            self._last_cmd_status = f"ok:{lines[-1]}"
            return True

        if self._tr is None:
            self._last_cmd_status = "not_connected"
            return False
        try:
            self._tr.write(payload)
        except Exception as exc:
            self._last_cmd_status = f"error:{exc}"
            return False
        self._ctl.update(pending_ctl)
        self._last_cmd_status = f"ok:{lines[-1]}"
        return True

    def control_state(self) -> dict:
        return {**self._ctl, "last_cmd_status": self._last_cmd_status}

    def close(self) -> None:
        self._pending.clear()
        if self._tr is not None:
            self._tr.close()
            self._tr = None

    def describe(self) -> str:
        return f"{self.label} ({self._endpoint}) 好帧 {self._good} 错帧 {self._bad}"
