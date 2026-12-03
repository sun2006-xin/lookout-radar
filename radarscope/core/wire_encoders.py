"""严格对齐公开 ICD 的真实线协议编码库（用于外部仿真器、闭环回放与控制命令解析）。

本模块不依赖 PyQt5，可独立运行于 headless 仿真进程与单元测试中：
  - TI mmWave SDK (IWR6843 / AWR1843) 40B FrameHeader + TLV 1 / 2 / 7 / 1010 / 1020
  - 海凌科 HLK-LD2450 30B 定长帧（bit15 独立符号位）
  - LDROBOT LD19 / LD06 47B 扫描包（标准 CRC8 0x4D 查表）
  - 通用 MCU `AA 55` 变长帧族（极坐标回波 0x01 / 小车位姿 0x02 / 控制命令 0x03 + CRC16-Modbus）
  - Navico BR24/4G 以太网 Spoke 帧（8B FrameHeader + 24B SpokeHeader + 4-bit nibble + 0xC1 控制帧）
  - EUROCONTROL ASTERIX CAT 048 全量 FRN 数据块（I048/010..220..240..161..200）
  - ADS-B Mode-S Beast 30005 二进制流（0x1A 转义 + DF17 CPR + CRC24 0x1FFF409）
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

_MODES_CRC24_POLY = 0x1FFF409
_NM_TO_M = 1852.0
_FL_TO_M = 30.48
_KN_TO_MS = 1852.0 / 3600.0
ICAO_6BIT_CHARSET = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######"
_ICAO_6BIT_ENC: dict[str, int] = {
    ch: idx for idx, ch in enumerate(ICAO_6BIT_CHARSET) if ch != "#"
}
_ICAO_6BIT_ENC[" "] = 32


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
        return {"cmd": "", "args": [], "params": {}, "kv": {}, "raw": raw}
    cmd = tokens[0]
    args = tokens[1:]
    params: dict[str, float] = {}
    kv: dict[str, str] = {}
    idx = 0
    is_set = cmd.upper() == "SET"
    while idx < len(args):
        tok = args[idx]
        if "=" in tok:
            k, v = tok.split("=", 1)
            key_l = k.strip().lower()
            val_s = v.strip()
            kv[key_l] = val_s
            try:
                num = float(val_s)
                if math.isfinite(num):
                    params[key_l] = num
            except ValueError:
                pass
            idx += 1
        elif is_set and idx + 1 < len(args):
            key_l = tok.lower()
            val_s = args[idx + 1]
            kv[key_l] = val_s
            try:
                num = float(val_s)
                if math.isfinite(num):
                    params[key_l] = num
                    idx += 2
                    continue
            except ValueError:
                pass
            idx += 1
        else:
            idx += 1
    return {"cmd": cmd, "args": args, "params": params, "kv": kv, "raw": raw}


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


def encode_icao_6bit(text: str) -> bytes:
    """将 1~8 位呼号编码为 ICAO Annex 10 / ASTERIX I048/240 6-bit IA5 紧凑 6 字节。"""
    norm = str(text or "").upper().ljust(8, " ")[:8]
    val = 0
    for ch in norm:
        code = _ICAO_6BIT_ENC.get(ch, 32)
        val = (val << 6) | (code & 0x3F)
    return val.to_bytes(6, "big")


def decode_icao_6bit(data: bytes) -> str:
    """解码 6 字节（8x6-bit）ICAO Annex 10 IA5 呼号文本，去除首尾空白与非法字符。"""
    if len(data) < 6:
        return ""
    val = int.from_bytes(data[:6], "big")
    chars = [ICAO_6BIT_CHARSET[(val >> (42 - 6 * idx)) & 0x3F] for idx in range(8)]
    return "".join(" " if ch == "#" else ch for ch in chars).strip()


def modes_crc24(frame_no_parity: bytes) -> int:
    """按 ICAO Annex 10 多项式 0x1FFF409 计算 Mode-S 24-bit CRC；14B 完整 DF17 帧校验余数为 0。"""
    crc = 0
    poly = _MODES_CRC24_POLY
    for b in frame_no_parity:
        crc ^= (b << 16)
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= poly
    return crc & 0xFFFFFF


def cpr_nl(lat_deg: float) -> int:
    """计算给定纬度对应的 CPR 经度分区数 NL(lat)（1..59）。"""
    alat = abs(float(lat_deg))
    if alat >= 87.0:
        return 1
    if alat == 0.0:
        return 59
    a = 1.0 - math.cos(math.pi / 30.0)
    b = math.cos(math.radians(alat)) ** 2
    if b <= 1e-12:
        return 1
    ratio = a / b
    if ratio >= 1.0:
        return 1
    return _clamp_int(int(math.floor(2.0 * math.pi / math.acos(1.0 - ratio))), 1, 59)


def cpr_encode(lat_deg: float, lon_deg: float, even_odd: int = 0) -> tuple[int, int]:
    """将 WGS84 经纬度编码为 17-bit CPR (lat_cpr, lon_cpr)，even_odd=0 偶帧 / 1 奇帧。"""
    odd = int(even_odd) & 1
    dlat = 360.0 / (60.0 - odd)
    yz = int(math.floor(131072.0 * ((float(lat_deg) % dlat) / dlat) + 0.5)) & 0x1FFFF
    rlat = dlat * (math.floor(float(lat_deg) / dlat) + yz / 131072.0)
    ni = max(1, cpr_nl(rlat) - odd)
    dlon = 360.0 / ni
    xz = int(math.floor(131072.0 * ((float(lon_deg) % dlon) / dlon) + 0.5)) & 0x1FFFF
    return yz, xz


def cpr_decode_local(
    lat_cpr: int, lon_cpr: int, even_odd: int, ref_lat: float, ref_lon: float
) -> tuple[float, float]:
    """基于单一地面参考点 (ref_lat, ref_lon) 还原单帧 CPR 经纬度（适用于 180 NM 范围内）。"""
    odd = int(even_odd) & 1
    dlat = 360.0 / (60.0 - odd)
    lat_n = float(lat_cpr) / 131072.0
    j = math.floor(float(ref_lat) / dlat) + math.floor(((float(ref_lat) % dlat) / dlat) - lat_n + 0.5)
    rlat = dlat * (j + lat_n)
    ni = max(1, cpr_nl(rlat) - odd)
    dlon = 360.0 / ni
    lon_n = float(lon_cpr) / 131072.0
    m = math.floor(float(ref_lon) / dlon) + math.floor(((float(ref_lon) % dlon) / dlon) - lon_n + 0.5)
    rlon = dlon * (m + lon_n)
    if rlon > 180.0:
        rlon -= 360.0
    elif rlon < -180.0:
        rlon += 360.0
    return float(rlat), float(rlon)


def cpr_decode_global(
    even_lat_cpr: int,
    even_lon_cpr: int,
    odd_lat_cpr: int,
    odd_lon_cpr: int,
    most_recent_odd: bool = True,
) -> tuple[float, float] | None:
    """结合偶/奇两帧 CPR 全局无参考解算 WGS84 经纬度；跨 NL 区界时返回 None。"""
    le = float(even_lat_cpr) / 131072.0
    loe = float(even_lon_cpr) / 131072.0
    lo = float(odd_lat_cpr) / 131072.0
    loo = float(odd_lon_cpr) / 131072.0

    j = math.floor(59.0 * le - 60.0 * lo + 0.5)
    rlat_e = (360.0 / 60.0) * ((j % 60) + le)
    rlat_o = (360.0 / 59.0) * ((j % 59) + lo)
    if rlat_e >= 270.0:
        rlat_e -= 360.0
    if rlat_o >= 270.0:
        rlat_o -= 360.0

    nl_e = cpr_nl(rlat_e)
    nl_o = cpr_nl(rlat_o)
    if nl_e != nl_o:
        return None

    if most_recent_odd:
        rlat = rlat_o
        ni = max(1, nl_o - 1)
        m = math.floor(loe * (nl_o - 1) - loo * nl_o + 0.5)
        rlon = (360.0 / ni) * ((m % ni) + loo)
    else:
        rlat = rlat_e
        ni = max(1, nl_e)
        m = math.floor(loe * (nl_e - 1) - loo * nl_e + 0.5)
        rlon = (360.0 / ni) * ((m % ni) + loe)

    if rlon > 180.0:
        rlon -= 360.0
    elif rlon < -180.0:
        rlon += 360.0
    return float(rlat), float(rlon)


def _wrap_beast_df17(icao_val: int, me_bytes: bytes, mlat_ticks: int = 0, signal: int = 0x96) -> bytes:
    head = bytes((0x8D,)) + (icao_val & 0xFFFFFF).to_bytes(3, "big") + me_bytes
    df17 = head + modes_crc24(head).to_bytes(3, "big")
    mlat = (int(mlat_ticks) & 0xFFFFFFFFFFFF).to_bytes(6, "big")
    body = mlat + bytes((int(signal) & 0xFF,)) + df17
    return b"\x1a\x33" + body.replace(b"\x1a", b"\x1a\x1a")


def encode_adsb_beast_frame(
    icao_hex: str,
    lat: float,
    lon: float,
    alt_ft: float,
    speed_kn: float,
    track_deg: float,
    callsign: str = "",
    vr_fpm: float = 0.0,
    even_odd: int = 0,
) -> bytes:
    """编码 Mode-S Beast 0x1A 转义二进制流（TC 1-4 呼号 + TC 11 CPR/Q-bit 位置 + TC 19 速度）。"""
    icao_val = int(str(icao_hex).strip(), 16) & 0xFFFFFF
    frames: list[bytes] = []

    cs = str(callsign or "").strip()
    if cs:
        me_id = bytes((0x20,)) + encode_icao_6bit(cs)
        frames.append(_wrap_beast_df17(icao_val, me_id))

    alt_q = _clamp_int(int(round((float(alt_ft) + 1000.0) / 25.0)), 0, 2047)
    alt12 = ((alt_q & 0x7F0) << 1) | 0x10 | (alt_q & 0x00F)
    odd = int(even_odd) & 1
    lat_cpr, lon_cpr = cpr_encode(float(lat), float(lon), odd)
    me_pos = (11 << 51) | (alt12 << 36) | (odd << 34) | (lat_cpr << 17) | lon_cpr
    frames.append(_wrap_beast_df17(icao_val, me_pos.to_bytes(7, "big")))

    tr_rad = math.radians(float(track_deg))
    vx_kn = float(speed_kn) * math.sin(tr_rad)
    vy_kn = float(speed_kn) * math.cos(tr_rad)
    s_ew = 1 if vx_kn < 0.0 else 0
    v_ew = _clamp_int(int(round(abs(vx_kn))) + 1, 1, 1023)
    s_ns = 1 if vy_kn < 0.0 else 0
    v_ns = _clamp_int(int(round(abs(vy_kn))) + 1, 1, 1023)
    s_vr = 1 if float(vr_fpm) < 0.0 else 0
    vr_mag = _clamp_int(int(round(abs(float(vr_fpm)) / 64.0)) + 1, 1, 511)
    me_vel = (
        (19 << 51)
        | (1 << 48)
        | (s_ew << 42)
        | (v_ew << 32)
        | (s_ns << 31)
        | (v_ns << 21)
        | (1 << 20)
        | (s_vr << 19)
        | (vr_mag << 10)
    )
    frames.append(_wrap_beast_df17(icao_val, me_vel.to_bytes(7, "big")))
    return b"".join(frames)


def encode_asterix_cat048_block(
    records: list[dict],
    sac: int = 1,
    sic: int = 2,
) -> bytes:
    """构造 EUROCONTROL ASTERIX CAT 048 标准大端 Data Block（支持 FRN 1..13 变长 FSPEC）。"""
    encoded_recs: list[bytes] = []
    for rec in records:
        items: dict[int, bytes] = {}
        items[1] = bytes((int(rec.get("sac", sac)) & 0xFF, int(rec.get("sic", sic)) & 0xFF))

        tod_ticks = int(round((float(rec.get("tod_s", 0.0)) % 86400.0) * 128.0)) & 0xFFFFFF
        items[2] = tod_ticks.to_bytes(3, "big")
        items[3] = bytes((int(rec.get("descriptor", 0x20)) & 0xFE,))

        if "rho_nm" in rec or "theta_deg" in rec:
            rng_m = float(rec.get("rho_nm", 0.0)) * _NM_TO_M
            az_deg = float(rec.get("theta_deg", 0.0))
        elif "rng_m" in rec or "az_deg" in rec:
            rng_m = float(rec.get("rng_m", 0.0))
            az_deg = float(rec.get("az_deg", 0.0))
        else:
            x = float(rec.get("x", 0.0))
            y = float(rec.get("y", 0.0))
            rng_m = math.hypot(x, y)
            az_deg = math.degrees(math.atan2(x, y)) % 360.0
        rho_raw = _clamp_int(int(round((max(0.0, rng_m) / _NM_TO_M) * 256.0)), 0, 65535)
        theta_raw = int(round(((az_deg % 360.0) / 360.0) * 65536.0)) % 65536
        items[4] = struct.pack(">HH", rho_raw, theta_raw)

        if "mode3a" in rec or "squawk" in rec:
            raw_sq = rec.get("mode3a", rec.get("squawk"))
            if isinstance(raw_sq, str):
                sq_clean = raw_sq.strip().upper().removeprefix("SQ")
                sq_code = int(sq_clean or "0", 8) & 0x0FFF
            else:
                sq_code = int(raw_sq) & 0x0FFF
            items[5] = struct.pack(">H", sq_code)

        if any(k in rec for k in ("fl", "alt_m", "z", "alt_ft")):
            if "fl" in rec:
                fl = float(rec["fl"])
            elif "alt_ft" in rec:
                fl = float(rec["alt_ft"]) / 100.0
            else:
                fl = float(rec.get("alt_m", rec.get("z", 0.0))) / _FL_TO_M
            fl_q = _clamp_int(int(round(fl * 4.0)), -8192, 8191)
            items[6] = struct.pack(">H", fl_q & 0x3FFF)

        if rec.get("icao") is not None:
            raw_ic = rec["icao"]
            ic_val = int(str(raw_ic).strip(), 16) if isinstance(raw_ic, str) else int(raw_ic)
            items[8] = (ic_val & 0xFFFFFF).to_bytes(3, "big")

        cs = str(rec.get("callsign", rec.get("cls", "")) or "").strip()
        if cs:
            items[9] = encode_icao_6bit(cs)

        if "tid" in rec or "track_no" in rec:
            tno = int(rec.get("tid", rec.get("track_no", 0))) & 0x0FFF
            items[11] = struct.pack(">H", tno)

        if any(k in rec for k in ("gs_ms", "gs_kn", "hdg_deg")) or ("vx" in rec and "vy" in rec):
            if "vx" in rec and "vy" in rec:
                vx, vy = float(rec["vx"]), float(rec["vy"])
                gs_ms = math.hypot(vx, vy)
                hdg_deg = float(rec.get("hdg_deg", math.degrees(math.atan2(vx, vy)) % 360.0))
            else:
                gs_ms = float(rec["gs_ms"]) if "gs_ms" in rec else float(rec.get("gs_kn", 0.0)) * _KN_TO_MS
                hdg_deg = float(rec.get("hdg_deg", 0.0))
            gs_raw = _clamp_int(int(round((max(0.0, gs_ms) / _NM_TO_M) * 16384.0)), 0, 65535)
            hdg_raw = int(round(((hdg_deg % 360.0) / 360.0) * 65536.0)) % 65536
            items[13] = struct.pack(">HH", gs_raw, hdg_raw)

        max_frn = max(items)
        n_fspec = max(1, (max_frn - 1) // 7 + 1)
        fspec = bytearray()
        for bi in range(n_fspec):
            b = 0
            for k in range(7):
                frn = bi * 7 + k + 1
                if frn in items:
                    b |= (1 << (7 - k))
            if bi < n_fspec - 1:
                b |= 0x01
            fspec.append(b)

        encoded_recs.append(bytes(fspec) + b"".join(items[frn] for frn in sorted(items)))

    body = b"".join(encoded_recs)
    return struct.pack(">BH", 48, 3 + len(body)) + body


RAW_ADC_MAGIC = b"RSAD"
RAW_ADC_HDR_FMT = "<4sHHHffffII"
RAW_ADC_HDR_SIZE = struct.calcsize(RAW_ADC_HDR_FMT)  # 34 bytes


def encode_dca1000_udp_packets(
    iq_bytes: bytes,
    *,
    start_seq: int = 1,
    start_byte_count: int = 0,
    mtu_payload: int = 1456,
) -> list[bytes]:
    """将交织 int16 I/Q 负载拆分为标准 TI DCA1000 10B UDP 头 + payload 分片。"""
    step = max(16, int(mtu_payload) & ~3)
    packets: list[bytes] = []
    seq = max(1, int(start_seq))
    byte_count = max(0, int(start_byte_count))
    for off in range(0, len(iq_bytes), step):
        chunk = iq_bytes[off: off + step]
        hdr = struct.pack("<I", seq & 0xFFFFFFFF) + (byte_count & 0xFFFFFFFFFFFF).to_bytes(6, "little")
        packets.append(hdr + chunk)
        seq += 1
        byte_count += len(chunk)
    return packets


def encode_raw_adc_frame(
    cube: np.ndarray,
    *,
    fc_hz: float = 77.0e9,
    slope_hz_per_s: float = 30.0e12,
    fs_hz: float = 4.0e6,
    chirp_interval_s: float = 60.0e-6,
    seq: int = 0,
    scale: float = 4096.0,
) -> bytes:
    """将复数 ADC 立方体 (n_rx, n_chirp, n_adc) 封装为带 CRC16 的 RSAD 二进制帧。"""
    from .dsp import iq_cube_to_int16

    c = np.asarray(cube, dtype=np.complex64)
    if c.ndim != 3:
        raise ValueError(f"Expected 3D ADC cube, got shape={c.shape}")
    n_rx, n_chirp, n_adc = c.shape
    payload = iq_cube_to_int16(c, scale=scale)
    hdr = struct.pack(
        RAW_ADC_HDR_FMT,
        RAW_ADC_MAGIC,
        int(n_rx),
        int(n_chirp),
        int(n_adc),
        float(fc_hz / 1e9),
        float(slope_hz_per_s / 1e12),
        float(fs_hz / 1e6),
        float(chirp_interval_s * 1e6),
        len(payload),
        int(seq) & 0xFFFFFFFF,
    )
    frame_wo_crc = hdr + payload
    crc = _crc16_modbus(frame_wo_crc)
    return frame_wo_crc + struct.pack("<H", crc)
