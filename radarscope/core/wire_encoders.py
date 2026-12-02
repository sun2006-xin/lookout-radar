"""严格对齐公开 ICD 的真实线协议编码库（用于外部仿真器、闭环回放与控制命令解析）。

本模块不依赖 PyQt5，可独立运行于 headless 仿真进程与单元测试中：
  - TI mmWave SDK (IWR6843 / AWR1843) 40B FrameHeader + TLV 1 / 2 / 7 / 1010 / 1020
  - 海凌科 HLK-LD2450 30B 定长帧（bit15 独立符号位）
  - LDROBOT LD19 / LD06 47B 扫描包（标准 CRC8 0x4D 查表）
  - 通用 MCU `AA 55` 变长帧族（极坐标回波 0x01 / 小车位姿 0x02 / 控制命令 0x03 + CRC16-Modbus）
"""
from __future__ import annotations

import math
import struct

import numpy as np

from .custom_proto import _crc16_modbus

TI_MAGIC = b"\x02\x01\x04\x03\x06\x05\x08\x07"
TI_SDK_VERSION = 0x03060000
TI_PLATFORM_6843 = 0x6843

_LD2450_HEADER = b"\xaa\xff\x03\x00"
_LD2450_TAIL = b"\x55\xcc"
_MCU_HEADER = b"\xaa\x55"

NAVICO_FRAME_PREFIX = b"\x01\x00\x00\x00\x00\x00\x00"
NAVICO_SPOKE_MARK = b"\x00\x44\x0d\x0e"
NAVICO_SPOKE_HDR_FMT = "<BBH4sHHIHHI"
_NAVICO_MAX_SPOKES_PER_PKT = 32


def _build_ld19_crc8_table(poly: int = 0x4D) -> tuple[int, ...]:
    table: list[int] = []
    for byte in range(256):
        crc = byte
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
        table.append(crc)
    return tuple(table)


_LD19_CRC8_TABLE = _build_ld19_crc8_table(0x4D)


def crc8_ld19(data: bytes) -> int:
    """LD19 标准 CRC8（多项式 0x4D，初值 0x00，MSB first，查表实现）。"""
    crc = 0
    table = _LD19_CRC8_TABLE
    for b in data:
        crc = table[crc ^ b]
    return crc


def _clamp_int(val: int, lo: int, hi: int) -> int:
    return lo if val < lo else (hi if val > hi else val)


def _pack_tlv(tlv_type: int, payload: bytes) -> bytes:
    return struct.pack("<2I", tlv_type, len(payload)) + payload


def encode_ti_tlv_packet(
    frame_no: int,
    points: list[tuple[float, float, float, float, float]],
    range_profile: list[float] | None = None,
    tracks: list[tuple] | None = None,
    include_compressed: bool = False,
) -> bytes:
    """编码 TI mmWave SDK UART TLV 数据包（40B Header + TLV 块）。"""
    tlvs: list[bytes] = []

    if points:
        if include_compressed:
            spherical: list[tuple[float, float, float, float, float]] = []
            for x, y, z, dop, snr_db in points:
                r_xy = math.hypot(x, y)
                r = math.hypot(r_xy, z)
                el = math.atan2(z, r_xy)
                az = math.atan2(x, y)
                spherical.append((el, az, float(dop), r, max(0.0, float(snr_db))))

            el_unit = max(0.01, max(abs(p[0]) for p in spherical) / 127.0)
            az_unit = max(0.01, max(abs(p[1]) for p in spherical) / 127.0)
            dop_unit = max(0.05, max(abs(p[2]) for p in spherical) / 32767.0)
            rng_unit = max(0.001, max(p[3] for p in spherical) / 65535.0)
            snr_unit = max(0.1, max(p[4] for p in spherical) / 65535.0)

            parts = [struct.pack("<5f", el_unit, az_unit, dop_unit, rng_unit, snr_unit)]
            for el, az, dop, r, snr_db in spherical:
                parts.append(
                    struct.pack(
                        "<bbhHH",
                        _clamp_int(int(round(el / el_unit)), -127, 127),
                        _clamp_int(int(round(az / az_unit)), -127, 127),
                        _clamp_int(int(round(dop / dop_unit)), -32768, 32767),
                        _clamp_int(int(round(r / rng_unit)), 0, 65535),
                        _clamp_int(int(round(snr_db / snr_unit)), 0, 65535),
                    )
                )
            tlvs.append(_pack_tlv(1020, b"".join(parts)))
        else:
            pts_payload = b"".join(
                struct.pack("<4f", float(x), float(y), float(z), float(dop))
                for x, y, z, dop, _ in points
            )
            side_payload = b"".join(
                struct.pack("<2h", _clamp_int(int(round(float(snr_db) * 10.0)), -32768, 32767), 50)
                for _, _, _, _, snr_db in points
            )
            tlvs.append(_pack_tlv(1, pts_payload))
            tlvs.append(_pack_tlv(7, side_payload))

    if range_profile:
        rp_vals = [
            _clamp_int(int(round(max(0.0, float(v)) * 256.0)), 0, 65535)
            for v in range_profile
        ]
        tlvs.append(_pack_tlv(2, struct.pack(f"<{len(rp_vals)}H", *rp_vals)))

    if tracks:
        trk_payload = b"".join(
            struct.pack(
                "<I6f",
                int(tid) & 0xFFFFFFFF,
                float(x),
                float(y),
                float(z),
                float(vx),
                float(vy),
                float(vz),
            )
            for tid, x, y, z, vx, vy, vz in tracks
        )
        tlvs.append(_pack_tlv(1010, trk_payload))

    body = b"".join(tlvs)
    total_len = 40 + len(body)
    fno = int(frame_no) & 0xFFFFFFFF
    header = struct.pack(
        "<8s8I",
        TI_MAGIC,
        TI_SDK_VERSION,
        total_len,
        TI_PLATFORM_6843,
        fno,
        (fno * 1000) & 0xFFFFFFFF,
        len(points),
        len(tlvs),
        0,
    )
    return header + body


def _encode_ld2450_sign_mag(val: int) -> int:
    """HLK-LD2450 bit15 独立符号位：正数 0x8000 | mag，负数/零直接取 mag（不可用补码）。"""
    v = int(val)
    mag = min(0x7FFF, abs(v))
    return (0x8000 | mag) if v > 0 else mag


def encode_ld2450_frame(targets_mm_cms: list[tuple[int, int, int, int]]) -> bytes:
    """编码海凌科 HLK-LD2450 30 字节定长目标帧。"""
    slots: list[bytes] = []
    for idx in range(3):
        if idx < len(targets_mm_cms):
            x_mm, y_mm, speed_cms, res_mm = targets_mm_cms[idx]
            slots.append(
                struct.pack(
                    "<4H",
                    _encode_ld2450_sign_mag(x_mm),
                    _encode_ld2450_sign_mag(y_mm),
                    _encode_ld2450_sign_mag(speed_cms),
                    _clamp_int(int(res_mm), 0, 0xFFFF),
                )
            )
        else:
            slots.append(b"\x00" * 8)
    return _LD2450_HEADER + b"".join(slots) + _LD2450_TAIL


def encode_ld19_packet(
    start_deg: float,
    end_deg: float,
    ranges_m: list[float],
    speed_dps: int = 2160,
    ts_ms: int = 0,
) -> bytes:
    """编码 LDROBOT LD19 / LD06 47 字节扫描数据包（含标准 CRC8）。"""
    start_001 = int(round((float(start_deg) % 360.0) * 100.0)) % 36000
    end_001 = int(round((float(end_deg) % 360.0) * 100.0)) % 36000
    pts: list[bytes] = []
    for idx in range(12):
        if idx < len(ranges_m):
            dist_mm = _clamp_int(int(round(max(0.0, float(ranges_m[idx])) * 1000.0)), 0, 65535)
            pts.append(struct.pack("<HB", dist_mm, 200))
        else:
            pts.append(b"\x00\x00\x00")
    body = (
        struct.pack("<BBHH", 0x54, 0x2C, _clamp_int(int(speed_dps), 0, 65535), start_001)
        + b"".join(pts)
        + struct.pack("<HH", end_001, int(ts_ms) % 30000)
    )
    return body + bytes((crc8_ld19(body),))


def _wrap_mcu_frame(msg_type: int, payload: bytes) -> bytes:
    payload_len = 1 + len(payload) + 2
    body = _MCU_HEADER + struct.pack("<HB", payload_len, msg_type & 0xFF) + payload
    return body + struct.pack("<H", _crc16_modbus(body))


def encode_mcu_polar_frame(
    ts_ms: int,
    az_deg: float,
    direction: int,
    samples: list[tuple[float, float]],
) -> bytes:
    """编码通用 MCU `AA 55` 极坐标回波帧（msg_type=0x01 + CRC16-Modbus）。"""
    if len(samples) > 255:
        raise ValueError(f"samples count {len(samples)} exceeds uint8 max 255")
    hdr = struct.pack(
        "<IibB",
        int(ts_ms) & 0xFFFFFFFF,
        int(round(float(az_deg) * 100.0)),
        _clamp_int(int(direction), -128, 127),
        len(samples),
    )
    pts = b"".join(
        struct.pack(
            "<fB",
            float(rng),
            _clamp_int(int(round(max(0.0, min(1.0, float(snr))) * 255.0)), 0, 255),
        )
        for rng, snr in samples
    )
    return _wrap_mcu_frame(0x01, hdr + pts)


def encode_car_pose_frame(
    ts_ms: int,
    x: float,
    y: float,
    yaw_deg: float,
    vx: float,
    vy: float,
) -> bytes:
    """编码同帧族小车位姿帧（msg_type=0x02，总长 31 字节）。"""
    payload = struct.pack(
        "<I5f",
        int(ts_ms) & 0xFFFFFFFF,
        float(x),
        float(y),
        float(yaw_deg),
        float(vx),
        float(vy),
    )
    return _wrap_mcu_frame(0x02, payload)


def _deg_to_4096(deg: float) -> int:
    return int(round(((float(deg) % 360.0) / 360.0) * 4096.0)) % 4096


def _pack_navico_nibbles(echoes: np.ndarray | list[float]) -> bytes:
    """将归一化 [0, 1] 回波强度打包为 4-bit nibble 字节（偶距门在低 4 位，奇距门在高 4 位）。"""
    arr = np.asarray(echoes, dtype=np.float32).ravel()
    if arr.size == 0:
        return b""
    if arr.size % 2 == 1:
        arr = np.concatenate((arr, np.zeros(1, dtype=np.float32)))
    q = np.rint(np.clip(arr, 0.0, 1.0) * 15.0).astype(np.uint8)
    packed = (q[0::2] & 0x0F) | ((q[1::2] & 0x0F) << 4)
    return packed.astype(np.uint8, copy=False).tobytes()


def encode_navico_spoke_packet(
    spokes: list[tuple[float, np.ndarray | list[float]]],
    range_m: float = 120.0,
    heading_deg: float = 0.0,
    scan_start: int = 0,
    status: int = 0x02,
) -> bytes:
    """编码 Navico BR24/4G 极坐标 Spoke 报文（8B 帧头 + 24B SpokeHeader + 4-bit nibble 回波）。

    每帧最多打包 32 根 Spoke；超出 32 根自动拆分为多帧拼接返回。
    """
    if not spokes:
        return b""
    range_dm = max(1, int(round(max(0.1, float(range_m)) * 10.0))) & 0xFFFFFFFF
    hdg_4096 = _deg_to_4096(heading_deg)
    st_byte = int(status) & 0xFF
    out: list[bytes] = []
    global_idx = 0

    for off in range(0, len(spokes), _NAVICO_MAX_SPOKES_PER_PKT):
        batch = spokes[off: off + _NAVICO_MAX_SPOKES_PER_PKT]
        parts = [NAVICO_FRAME_PREFIX, bytes((len(batch),))]
        for az_deg, echoes in batch:
            video = _pack_navico_nibbles(echoes)
            if len(video) > 0xFFFF:
                raise ValueError(
                    f"Navico spoke video_len_bytes={len(video)} exceeds 16-bit limit (65535)"
                )
            scan_no = (int(scan_start) + global_idx) & 0xFFFF
            ts_lo = (global_idx * 10) & 0xFFFF
            hdr = struct.pack(
                NAVICO_SPOKE_HDR_FMT,
                24,
                st_byte,
                scan_no,
                NAVICO_SPOKE_MARK,
                _deg_to_4096(az_deg),
                hdg_4096,
                range_dm,
                len(video),
                ts_lo,
                0,
            )
            parts.append(hdr)
            parts.append(video)
            global_idx += 1
        out.append(b"".join(parts))
    return b"".join(out)


def encode_navico_control(
    gain: float | None = None,
    range_m: float | None = None,
    tx: bool | None = None,
) -> bytes:
    """构造标准 Navico BR24/4G 下行控制报文（0x00/0x01/0x04 + 0xC1）。"""
    parts: list[bytes] = []
    if tx is not None:
        parts.append(b"\x00\xc1" + bytes((1 if tx else 0,)))
    if range_m is not None:
        range_dm = max(1, int(round(float(range_m) * 10.0))) & 0xFFFFFFFF
        parts.append(b"\x01\xc1" + struct.pack("<I", range_dm))
    if gain is not None:
        gain_255 = _clamp_int(int(round(max(0.0, min(1.0, float(gain))) * 255.0)), 0, 255)
        parts.append(b"\x04\xc1\x00\x00\x00\x00" + struct.pack("<I", gain_255))
    return b"".join(parts)


def _parse_text_command(text: str, raw: bytes) -> dict:
    tokens = text.strip().split()
    if not tokens:
        return {"cmd": "", "args": [], "params": {}, "raw": raw}
    cmd = tokens[0]
    args = tokens[1:]
    params: dict[str, float] = {}
    idx = 0
    is_set = cmd.upper() == "SET"
    while idx < len(args):
        tok = args[idx]
        if "=" in tok:
            k, v = tok.split("=", 1)
            try:
                params[k.strip().lower()] = float(v)
            except ValueError:
                pass
            idx += 1
        elif is_set and idx + 1 < len(args):
            try:
                params[tok.lower()] = float(args[idx + 1])
                idx += 2
                continue
            except ValueError:
                pass
            idx += 1
        else:
            idx += 1
    return {"cmd": cmd, "args": args, "params": params, "raw": raw}


def _parse_navico_command(raw: bytes) -> dict:
    off = 0
    cmds: list[str] = []
    params: dict[str, float] = {}
    while off < len(raw):
        if off + 2 > len(raw) or raw[off + 1] != 0xC1:
            return {"cmd": "", "error": "invalid_navico", "raw": raw}
        op = raw[off]
        if op == 0x00:
            if off + 3 > len(raw):
                return {"cmd": "", "error": "truncated", "raw": raw}
            tx_on = bool(raw[off + 2] != 0)
            params["tx"] = 1.0 if tx_on else 0.0
            params["paused"] = 0.0 if tx_on else 1.0
            cmds.append("NAVICO_TX")
            off += 3
        elif op == 0x01:
            if off + 6 > len(raw):
                return {"cmd": "", "error": "truncated", "raw": raw}
            range_dm = struct.unpack_from("<I", raw, off + 2)[0]
            range_m = float(range_dm) * 0.1
            params["range_max"] = range_m
            params["range"] = range_m
            cmds.append("NAVICO_RANGE")
            off += 6
        elif op == 0x04:
            if off + 10 > len(raw):
                return {"cmd": "", "error": "truncated", "raw": raw}
            gain_255 = struct.unpack_from("<I", raw, off + 6)[0]
            params["gain"] = min(255, int(gain_255)) / 255.0
            params["gain_255"] = float(gain_255)
            cmds.append("NAVICO_GAIN")
            off += 10
        else:
            return {"cmd": "", "error": "invalid_navico_op", "raw": raw}
    return {
        "cmd": cmds[0] if len(cmds) == 1 else "NAVICO_CTRL",
        "args": cmds,
        "params": params,
        "raw": raw,
        "protocol": "marine_spoke",
    }


def parse_host_command(raw: bytes) -> dict:
    """解析上位机文本控制命令、Navico 二进制命令（0x00/0x01/0x04 0xC1）或 `AA 55` MCU 控制命令。"""
    if len(raw) >= 2 and raw[1] == 0xC1 and raw[0] in (0x00, 0x01, 0x04):
        return _parse_navico_command(raw)

    if raw.startswith(_MCU_HEADER):
        if len(raw) < 7:
            return {"cmd": "", "error": "crc", "raw": raw}
        payload_len = struct.unpack_from("<H", raw, 2)[0]
        if 4 + payload_len != len(raw) or payload_len < 3:
            return {"cmd": "", "error": "crc", "raw": raw}
        want_crc = struct.unpack_from("<H", raw, len(raw) - 2)[0]
        if _crc16_modbus(raw[:-2]) != want_crc:
            return {"cmd": "", "error": "crc", "raw": raw}
        msg_type = raw[4]
        inner = raw[5:-2]
        if msg_type == 0x03 and inner and all(32 <= b <= 126 or b in (9, 10, 13) for b in inner):
            res = _parse_text_command(inner.decode("ascii"), raw)
            res["msg_type"] = msg_type
            return res
        cmd_name = f"MCU_0x{inner[0]:02X}" if (msg_type == 0x03 and inner) else f"MCU_0x{msg_type:02X}"
        cmd_args = [inner[1:].hex()] if (msg_type == 0x03 and len(inner) > 1) else ([inner.hex()] if inner else [])
        return {"cmd": cmd_name, "args": cmd_args, "params": {}, "raw": raw, "msg_type": msg_type}

    return _parse_text_command(raw.decode("utf-8", errors="ignore"), raw)
