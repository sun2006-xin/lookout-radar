"""通用零代码雷达协议适配器：用声明式 JSON 描述常见文本 / 二进制雷达帧并动态注册驱动。

目标：让用户无需改动 Python 源码，即可开箱连接：
  1. 航海 ARPA / NMEA-0183 目标报文（$RATTM / $--TTM）
  2. 车载 77G / 工业 ASCII 目标文本流（$TGT,x,y,vx,vy,snr）
  3. 常见 MCU 串口定帧二进制协议（自定义帧头/帧尾/字序/字段缩放）
"""
from __future__ import annotations

from collections import deque
import json
import math
import string
import struct
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

from . import pipeline
from .codec import FrameSpec, StreamDecoder
from .driver import RadarDriver, register
from .model import Capabilities, RadarFrame, Target
from .transport import endpoint_of, open_transport

# NMEA 0183 距离/速度单位换算到米制（m / m/s）
_NM_TO_M = 1852.0
_KN_TO_MS = 1852.0 / 3600.0
_BINARY_MODES = ("binary_fixed", "binary_point", "binary_polar", "binary_mcu_polar")


@dataclass(slots=True)
class CustomProtocolSpec:
    id: str
    label: str
    mode: str = "csv_xy"            # nmea_ttm | csv_xy | csv_polar | json_lines | binary_fixed | binary_point | binary_polar | binary_mcu_polar
    form: str = "sector"            # point | sector | omni | tracking
    vendor: str = "通用协议"
    range_min: float = 0.2
    range_max: float = 50.0
    az_fov: float = 180.0
    baud_rate: int = 115200
    # 文本协议配置
    delimiter: str = ","
    prefix: str = ""
    col_a: int = 1                  # x 或 rng 或 tid
    col_b: int = 2                  # y 或 az_deg
    col_vx: int = 3                 # vx 或 -1
    col_vy: int = 4                 # vy 或 -1
    col_snr: int = 5                # snr 或 -1
    scale: float = 1.0              # 坐标/距离缩放系数（例如 mm -> 0.001）
    angle_scale: float = 1.0        # binary_polar 角度缩放（如 0.1 表示 0.1°）
    # 二进制协议配置
    header_hex: str = "AA 55"
    tail_hex: str = ""
    frame_len: int = 12             # 含帧头的总帧长（0=用帧头后2字节长度）
    endian: str = "<"               # < 小端 | > 大端
    payload_offset: int = 2         # 第一目标起始字节偏移
    struct_fmt: str = "hhh"         # 例：hh -> (x,y); hhh -> (x,y,snr); ffff -> (x,y,vx,vy)
    checksum: str = "none"          # none | sum8 | xor8 | crc16_modbus
    multi_target: bool = False      # True 时按步长循环解包同一帧内多目标
    tx_templates: list[str] = field(default_factory=list)
    transports: tuple[str, ...] = ("serial", "tcp", "udp", "file")
    notes: str = ""

    def to_dict(self) -> dict:
        d = asdict(self)
        d["transports"] = list(self.transports)
        return d

    @classmethod
    def from_dict(cls, raw: dict) -> "CustomProtocolSpec":
        valid = {k: raw[k] for k in cls.__dataclass_fields__ if k in raw}
        if "transports" in valid and isinstance(valid["transports"], list):
            valid["transports"] = tuple(str(t) for t in valid["transports"])
        if "tx_templates" in valid:
            raw_tx = valid["tx_templates"]
            valid["tx_templates"] = [str(t) for t in raw_tx] if isinstance(raw_tx, (list, tuple)) else []
        spec = cls(**valid)
        spec.id = "".join(ch if ch.isalnum() or ch in ("_", "-") else "_" for ch in spec.id).strip("_") or "custom_proto"
        return spec


def builtin_presets() -> list[CustomProtocolSpec]:
    """开箱内置 11 套通用消费/工业/航海/车载雷达协议模板。"""
    return [
        CustomProtocolSpec(
            id="nmea_ttm",
            label="航海雷达 · NMEA TTM 目标流",
            mode="nmea_ttm",
            form="omni",
            vendor="NMEA-0183 / ARPA",
            range_min=5.0,
            range_max=2000.0,
            az_fov=360.0,
            prefix="$",
            notes="兼容标准 IEC 61162 / NMEA $RATTM 报文（支持海里/公里/法定英里自动转米制）",
        ),
        CustomProtocolSpec(
            id="traffic_csv",
            label="车载/交通 77G · ASCII 目标流 ($TGT)",
            mode="csv_xy",
            form="sector",
            vendor="通用 CSV",
            range_min=0.5,
            range_max=80.0,
            az_fov=120.0,
            delimiter=",",
            prefix="$TGT",
            col_a=1,
            col_b=2,
            col_vx=3,
            col_vy=4,
            col_snr=5,
            scale=1.0,
            notes="文本行格式：$TGT,x_m,y_m,vx_ms,vy_ms,snr（每行一个目标）",
        ),
        CustomProtocolSpec(
            id="polar_scan_ascii",
            label="二维激光 / 扇扫 · 极坐标 ASCII ($SCAN)",
            mode="csv_polar",
            form="omni",
            vendor="通用激光/机械扫描",
            range_min=0.1,
            range_max=25.0,
            az_fov=360.0,
            delimiter=",",
            prefix="$SCAN",
            col_a=1,
            col_b=2,
            col_vx=-1,
            col_vy=-1,
            col_snr=3,
            scale=1.0,
            notes="文本行格式：$SCAN,距离(m),方位角(deg),强度(0~1)",
        ),
        CustomProtocolSpec(
            id="uart_bin_cm",
            label="嵌入式串口 · 通用二进制帧 (AA55 · cm)",
            mode="binary_fixed",
            form="sector",
            vendor="通用 MCU",
            range_min=0.2,
            range_max=15.0,
            az_fov=120.0,
            header_hex="AA 55",
            tail_hex="0D 0A",
            frame_len=10,
            endian="<",
            payload_offset=2,
            struct_fmt="hhh",
            scale=0.01,
            notes="10字节定长帧：AA 55 + int16(x_cm) + int16(y_cm) + int16(snr*100) + 0D 0A",
        ),
        CustomProtocolSpec(
            id="tf_point_bin",
            label="北醒 TF 系列 / 激光单点 · 9B 串口帧 (59 59)",
            mode="binary_point",
            form="point",
            vendor="Benewake / 单点测距",
            range_min=0.1,
            range_max=20.0,
            az_fov=15.0,
            header_hex="59 59",
            tail_hex="",
            frame_len=9,
            endian="<",
            payload_offset=2,
            struct_fmt="HH",
            scale=0.01,
            notes="9字节定长帧：59 59 + uint16(dist_cm) + uint16(strength) + 温度/校验",
        ),
        CustomProtocolSpec(
            id="can_udp_77g",
            label="77G 毫米波网口 · 浮点四元组 UDP 帧 (AB CD)",
            mode="binary_fixed",
            form="sector",
            vendor="77G 车载/安防",
            range_min=0.5,
            range_max=120.0,
            az_fov=120.0,
            header_hex="AB CD",
            tail_hex="0D 0A",
            frame_len=20,
            endian="<",
            payload_offset=2,
            struct_fmt="ffff",
            scale=1.0,
            transports=("udp", "tcp", "file"),
            notes="20字节定长帧：AB CD + float32(x, y, vx, vy) + 0D 0A",
        ),
        CustomProtocolSpec(
            id="modbus_u16_dist",
            label="工业 Modbus-RTU 测距读数帧 (01 03 · mm)",
            mode="binary_point",
            form="point",
            vendor="工业测距传感器",
            range_min=0.05,
            range_max=50.0,
            az_fov=15.0,
            baud_rate=9600,
            header_hex="01 03",
            tail_hex="",
            frame_len=7,
            endian=">",
            payload_offset=3,
            struct_fmt="H",
            scale=0.001,
            notes="7字节大端帧：01 03 byte_cnt + uint16(dist_mm) + CRC16",
        ),
        CustomProtocolSpec(
            id="json_radar_stream",
            label="网络 / ESP32 JSON 行目标流 (TCP/UDP/串口)",
            mode="json_lines",
            form="sector",
            vendor="通用 JSON 传感器",
            range_min=0.2,
            range_max=80.0,
            az_fov=180.0,
            baud_rate=115200,
            transports=("tcp", "udp", "serial", "file"),
            notes="支持 {\"x\":1.2,\"y\":3.4}、{\"rng\":5.0,\"az\":30} 或 {\"targets\":[...]}",
        ),
        CustomProtocolSpec(
            id="polar_bin_radar",
            label="毫米波/ToF · 二进制极坐标帧 (AA 56 · cm/0.1°)",
            mode="binary_polar",
            form="sector",
            vendor="通用极坐标二进制",
            range_min=0.2,
            range_max=40.0,
            az_fov=120.0,
            baud_rate=115200,
            header_hex="AA 56",
            tail_hex="0D 0A",
            frame_len=10,
            endian="<",
            payload_offset=2,
            struct_fmt="HhH",
            scale=0.01,
            angle_scale=0.1,
            notes="10字节帧：AA 56 + uint16(dist_cm) + int16(az_0.1deg) + uint16(snr) + 0D 0A",
        ),
        CustomProtocolSpec(
            id="mcu_servo",
            label="通用 MCU · AA55 舵机极坐标扫掠 (mcu_servo)",
            mode="binary_mcu_polar",
            form="sector",
            vendor="通用 MCU",
            range_min=0.2,
            range_max=20.0,
            az_fov=180.0,
            baud_rate=115200,
            header_hex="AA 55",
            tail_hex="",
            frame_len=0,
            endian="<",
            payload_offset=4,
            checksum="crc16_modbus",
            tx_templates=[
                "SET GAIN {gain}",
                "SET STC {stc}",
                "SET FTC {ftc}",
                "SET RANGE {range}",
                "SET RATE {rate}",
                "PAUSE",
                "RESUME",
            ],
            notes="AA 55 + payload_len(u16) + msg_type(0x01极坐标扫掠/0x02位姿) + CRC16-Modbus",
        ),
        CustomProtocolSpec(
            id="mcu_car",
            label="通用 MCU · AA55 小车位姿遥测 (mcu_car)",
            mode="binary_mcu_polar",
            form="omni",
            vendor="通用 MCU",
            range_min=0.2,
            range_max=20.0,
            az_fov=360.0,
            baud_rate=115200,
            header_hex="AA 55",
            tail_hex="",
            frame_len=0,
            endian="<",
            payload_offset=4,
            checksum="crc16_modbus",
            tx_templates=[
                "SET GAIN {gain}",
                "SET RATE {rate}",
                "PAUSE",
                "RESUME",
            ],
            notes="AA 55 + payload_len(u16) + msg_type(0x02小车位姿/0x01极坐标) + CRC16-Modbus",
        ),
    ]


def nmea_checksum_ok(line: str) -> bool:
    s = line.strip()
    if "*" not in s:
        return True
    body, _, cs = s.partition("*")
    body = body.lstrip("$!")
    want = 0
    for ch in body:
        want ^= ord(ch)
    try:
        return int(cs[:2], 16) == want
    except ValueError:
        return False


def parse_nmea_ttm(line: str) -> Target | None:
    """解析标准 NMEA 0183 TTM（Tracked Target Message）报文。"""
    s = line.strip()
    if not s or "TTM," not in s or not nmea_checksum_ok(s):
        return None
    if "*" in s:
        s = s.split("*", 1)[0]
    fields = s.split(",")
    if len(fields) < 7:
        return None
    try:
        tid = int(fields[1] or "0")
        dist = float(fields[2])
        brg_deg = float(fields[3])
    except ValueError:
        return None
    spd = 0.0
    crs_deg = 0.0
    try:
        if fields[5]:
            spd = float(fields[5])
        if fields[6]:
            crs_deg = float(fields[6])
    except ValueError:
        pass
    unit = (fields[10] if len(fields) > 10 else "N").upper()
    if unit == "N":
        dist_m = dist * _NM_TO_M
        spd_ms = spd * _KN_TO_MS
    elif unit == "K":
        dist_m = dist * 1000.0
        spd_ms = spd / 3.6
    elif unit == "S":
        dist_m = dist * 1609.344
        spd_ms = spd * 0.44704
    else:
        dist_m = dist
        spd_ms = spd

    brg = math.radians(brg_deg)
    crs = math.radians(crs_deg)
    x = dist_m * math.sin(brg)
    y = dist_m * math.cos(brg)
    vx = spd_ms * math.sin(crs)
    vy = spd_ms * math.cos(crs)
    return Target(x=x, y=y, vx=vx, vy=vy, snr=0.85, tid=tid)


def parse_hex_bytes(text: str) -> bytes:
    cleaned = "".join(ch for ch in (text or "").replace("0x", "").replace("0X", "") if not ch.isspace())
    if not cleaned:
        return b""
    if len(cleaned) % 2 != 0:
        raise ValueError("十六进制长度必须为偶数")
    return bytes.fromhex(cleaned)


def _finite_target(
    x: float, y: float, vx: float = 0.0, vy: float = 0.0,
    snr: float = 0.85, tid: int = -1, z: float = 0.0, cls: str = "",
) -> Target | None:
    if not all(math.isfinite(v) for v in (x, y, vx, vy, snr, z)):
        return None
    return Target(
        x=float(x), y=float(y), vx=float(vx), vy=float(vy),
        snr=max(0.1, min(1.0, float(snr))), tid=int(tid), z=float(z), cls=str(cls),
    )


def _target_from_mapping(item: dict, scale: float = 1.0, angle_scale: float = 1.0) -> Target | None:
    if not isinstance(item, dict):
        return None
    try:
        if "x" in item and "y" in item:
            x = float(item["x"]) * scale
            y = float(item["y"]) * scale
        elif any(k in item for k in ("rng", "range", "dist", "r")):
            rk = next(k for k in ("rng", "range", "dist", "r") if k in item)
            ak = next((k for k in ("az", "az_deg", "angle", "bearing", "theta") if k in item), None)
            rng = float(item[rk]) * scale
            az_deg = float(item[ak]) * angle_scale if ak else 0.0
            az = math.radians(az_deg)
            x, y = rng * math.sin(az), rng * math.cos(az)
        else:
            return None
        vx = float(item.get("vx", 0.0) or 0.0)
        vy = float(item.get("vy", 0.0) or 0.0)
        raw_s = float(item.get("snr", item.get("strength", 0.85)) or 0.85)
        snr = raw_s / 100.0 if raw_s > 1.5 else raw_s
        tid = int(item.get("tid", item.get("id", -1)) or -1)
        z = float(item.get("z", 0.0) or 0.0)
        cls = str(item.get("cls", item.get("type", "")) or "")
    except (TypeError, ValueError):
        return None
    return _finite_target(x, y, vx, vy, snr, tid=tid, z=z, cls=cls)


def parse_json_line(spec: CustomProtocolSpec, line: str) -> list[Target]:
    """解析单行 JSON 雷达目标或 {"targets":[...]} 目标列表。"""
    s = line.strip()
    if not s or not (s.startswith("{") or s.startswith("[")):
        return []
    try:
        data = json.loads(s)
    except ValueError:
        return []
    items = data.get("targets", []) if isinstance(data, dict) and "targets" in data else (data if isinstance(data, list) else [data])
    out: list[Target] = []
    for item in items:
        t = _target_from_mapping(item, scale=spec.scale, angle_scale=spec.angle_scale)
        if t is not None:
            out.append(t)
    return out


def parse_custom_line(spec: CustomProtocolSpec, line: str) -> list[Target]:
    """按文本协议规则解析一行报文为目标列表。"""
    s = line.strip()
    if not s:
        return []
    if spec.mode == "nmea_ttm":
        t = parse_nmea_ttm(s)
        return [t] if t is not None else []
    if spec.mode == "json_lines":
        return parse_json_line(spec, s)
    if spec.prefix and not s.startswith(spec.prefix):
        return []
    parts = [p.strip() for p in s.split(spec.delimiter or ",")]
    need_idx = max(spec.col_a, spec.col_b)
    if len(parts) <= need_idx:
        return []
    try:
        va = float(parts[spec.col_a]) * spec.scale
        vb = float(parts[spec.col_b])
        if spec.mode == "csv_polar":
            # col_a = 距离（乘 scale），col_b = 方位角（度，正北为0顺时针）
            az = math.radians(vb * spec.angle_scale)
            x, y = va * math.sin(az), va * math.cos(az)
        else:
            x, y = va, vb * spec.scale
        vx = float(parts[spec.col_vx]) if 0 <= spec.col_vx < len(parts) and parts[spec.col_vx] else 0.0
        vy = float(parts[spec.col_vy]) if 0 <= spec.col_vy < len(parts) and parts[spec.col_vy] else 0.0
        raw_s = float(parts[spec.col_snr]) if 0 <= spec.col_snr < len(parts) and parts[spec.col_snr] else 0.85
        snr = raw_s / 100.0 if raw_s > 1.5 else raw_s
    except ValueError:
        return []
    t = _finite_target(x, y, vx, vy, snr)
    return [t] if t is not None else []


def _crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc


def _verify_binary_checksum(spec: CustomProtocolSpec, pkt: bytes) -> tuple[bool, int]:
    """校验二进制帧尾前校验和并返回数据区截止偏移（无校验时返回整个 pkt 长度）。"""
    mode = (spec.checksum or "none").lower()
    if mode in ("", "none"):
        return True, len(pkt)
    tail_len = len(parse_hex_bytes(spec.tail_hex))
    body_end = len(pkt) - tail_len
    csum_len = 2 if mode == "crc16_modbus" else 1
    if body_end <= spec.payload_offset + csum_len:
        return False, body_end
    data_end = body_end - csum_len
    body = pkt[:data_end]
    if mode == "sum8":
        return (sum(body) & 0xFF) == pkt[data_end], data_end
    if mode == "xor8":
        x = 0
        for b in body:
            x ^= b
        return x == pkt[data_end], data_end
    if mode == "crc16_modbus":
        want = struct.unpack_from("<H", pkt, data_end)[0]
        return _crc16_modbus(body) == want, data_end
    return True, body_end


def _unpack_one_record(spec: CustomProtocolSpec, vals: tuple) -> Target | None:
    if not vals:
        return None
    if spec.mode == "binary_point":
        dist = float(vals[0]) * spec.scale
        if dist <= 0.0:
            return None
        snr = 0.85
        if len(vals) >= 2:
            raw_s = float(vals[1])
            snr = min(1.0, raw_s / 1000.0) if raw_s > 100.0 else (raw_s / 100.0 if raw_s > 1.5 else raw_s)
        return _finite_target(0.0, dist, snr=snr)
    if len(vals) < 2:
        return None
    if spec.mode == "binary_polar":
        dist = float(vals[0]) * spec.scale
        if dist <= 0.0:
            return None
        az_deg = float(vals[1]) * spec.angle_scale
        az = math.radians(az_deg)
        x, y = dist * math.sin(az), dist * math.cos(az)
        vx, vy, snr = 0.0, 0.0, 0.85
        if len(vals) >= 3:
            raw_s = float(vals[2])
            snr = min(1.0, raw_s / 1000.0) if raw_s > 100.0 else (raw_s / 100.0 if raw_s > 1.5 else raw_s)
        return _finite_target(x, y, vx, vy, snr)
    x = float(vals[0]) * spec.scale
    y = float(vals[1]) * spec.scale
    vx, vy, snr = 0.0, 0.0, 0.85
    if len(vals) == 3:
        raw_s = float(vals[2])
        snr = raw_s / 100.0 if raw_s > 1.5 else raw_s
    elif len(vals) >= 4:
        vx = float(vals[2]) * spec.scale
        vy = float(vals[3]) * spec.scale
        if len(vals) >= 5:
            raw_s = float(vals[4])
            snr = raw_s / 100.0 if raw_s > 1.5 else raw_s
    return _finite_target(x, y, vx, vy, snr)


def parse_mcu_polar_packet(pkt: bytes) -> tuple[list[Target], dict, bool]:
    """解析通用 MCU `AA 55` 变长二进制帧（msg_type=0x01 极坐标扫掠 / 0x02 位姿 + CRC16-Modbus）。

    返回 (targets, extra_meta, ok)。CRC 或长度校验失败时返回 ([], {}, False)。
    """
    if len(pkt) < 7 or pkt[:2] != b"\xaa\x55":
        return [], {}, False
    payload_len = struct.unpack_from("<H", pkt, 2)[0]
    if payload_len < 3 or 4 + payload_len != len(pkt):
        return [], {}, False
    want_crc = struct.unpack_from("<H", pkt, len(pkt) - 2)[0]
    if _crc16_modbus(pkt[:-2]) != want_crc:
        return [], {}, False

    msg_type = pkt[4]
    body = pkt[5:-2]
    if msg_type == 0x01:
        if len(body) < 10:
            return [], {}, False
        ts_ms, az_cdeg, direction, count = struct.unpack_from("<IibB", body, 0)
        if len(body) < 10 + count * 5:
            return [], {}, False
        az_deg = az_cdeg / 100.0
        az_rad = math.radians(az_deg)
        sin_az, cos_az = math.sin(az_rad), math.cos(az_rad)
        targets: list[Target] = []
        for idx in range(count):
            rng, snr_u8 = struct.unpack_from("<fB", body, 10 + idx * 5)
            if not math.isfinite(rng) or rng <= 0.0:
                continue
            snr = max(0.1, min(1.0, float(snr_u8) / 255.0))
            t = _finite_target(rng * sin_az, rng * cos_az, snr=snr)
            if t is not None:
                targets.append(t)
        return targets, {
            "sweep_dir": int(direction),
            "mcu_ts_ms": int(ts_ms),
            "mcu_az_deg": float(az_deg),
        }, True

    if msg_type == 0x02:
        if len(body) < 24:
            return [], {}, False
        ts_ms, x, y, yaw_deg, vx, vy = struct.unpack_from("<I5f", body, 0)
        if not all(math.isfinite(v) for v in (x, y, yaw_deg, vx, vy)):
            return [], {}, False
        return [], {
            "mcu_ts_ms": int(ts_ms),
            "carrier_pose": {
                "ts_ms": int(ts_ms),
                "x": float(x),
                "y": float(y),
                "yaw_deg": float(yaw_deg),
                "vx": float(vx),
                "vy": float(vy),
            },
        }, True

    return [], {"mcu_msg_type": int(msg_type)}, True


def parse_custom_binary(spec: CustomProtocolSpec, pkt: bytes) -> list[Target]:
    """按声明式结构体格式解析二进制报文（支持单目标、multi_target 与 binary_mcu_polar）。"""
    if spec.mode == "binary_mcu_polar":
        tgts, _, ok = parse_mcu_polar_packet(pkt)
        return tgts if ok else []
    ok_csum, data_end = _verify_binary_checksum(spec, pkt)
    if not ok_csum:
        return []
    fmt = f"{spec.endian}{spec.struct_fmt}"
    sz = struct.calcsize(fmt)
    if sz <= 0 or data_end < spec.payload_offset + sz:
        return []
    out: list[Target] = []
    off = spec.payload_offset
    while off + sz <= data_end:
        vals = struct.unpack_from(fmt, pkt, off)
        t = _unpack_one_record(spec, vals)
        if t is not None:
            out.append(t)
        if not spec.multi_target:
            break
        off += sz
    return out


def _make_decoder(spec: CustomProtocolSpec) -> StreamDecoder:
    hdr = parse_hex_bytes(spec.header_hex)
    tail = parse_hex_bytes(spec.tail_hex)
    ft = max(0, int(spec.frame_len))
    return StreamDecoder(FrameSpec(
        header=hdr,
        tail=tail,
        length_size=0 if ft > 0 else 2,
        fixed_total=ft,
    ))


def preview_sample(spec: CustomProtocolSpec, sample_text: str) -> list[Target]:
    """UI 向导调测用：把一段文本行或十六进制字节样本送入规则解析。"""
    if spec.mode in _BINARY_MODES:
        raw = parse_hex_bytes(sample_text)
        dec = _make_decoder(spec)
        out: list[Target] = []
        for pkt in dec.feed(raw):
            out.extend(parse_custom_binary(spec, pkt))
        return out
    out = []
    for line in sample_text.splitlines():
        out.extend(parse_custom_line(spec, line))
    return out


def load_custom_specs(path: Path) -> list[CustomProtocolSpec]:
    """读取用户保存的自定义协议；始终保留内置预设，用户同 ID 覆盖预设。"""
    by_id: dict[str, CustomProtocolSpec] = {s.id: s for s in builtin_presets()}
    if path.exists():
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
            for item in raw if isinstance(raw, list) else []:
                if isinstance(item, dict) and item.get("id"):
                    spec = CustomProtocolSpec.from_dict(item)
                    by_id[spec.id] = spec
        except Exception:
            pass
    return list(by_id.values())


def save_custom_specs(path: Path, specs: list[CustomProtocolSpec]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps([s.to_dict() for s in specs], ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


def _build_custom_tx_payload(spec: CustomProtocolSpec, cmd: str | bytes | None, params: dict) -> bytes:
    """将 cmd 或关键字参数编码为通用协议下行文本/字节命令。"""
    if isinstance(cmd, (bytes, bytearray)):
        return bytes(cmd)
    if isinstance(cmd, str) and cmd.strip():
        text = cmd if cmd.endswith(("\n", "\r")) else (cmd + "\n")
        return text.encode("utf-8")
    if "raw" in params and isinstance(params["raw"], (bytes, bytearray)):
        return bytes(params["raw"])

    lines: list[str] = []
    used_keys: set[str] = set()
    fmt_parser = string.Formatter()
    lower_params = {str(k).lower(): v for k, v in params.items()}
    for tpl in spec.tx_templates:
        fields = [fname.lower() for _, fname, _, _ in fmt_parser.parse(tpl) if fname]
        if fields and all(f in lower_params for f in fields):
            try:
                lines.append(tpl.format(**{f: lower_params[f] for f in fields}))
                used_keys.update(fields)
            except (KeyError, ValueError):
                pass
    for key, val in lower_params.items():
        if key in used_keys or key == "raw":
            continue
        lines.append(f"SET {key.upper()} {val}")
    if not lines:
        return b""
    return ("\n".join(lines) + "\n").encode("utf-8")


class CustomGenericDriver(RadarDriver):
    """通用协议适配器驱动基类，支持二进制/文本解码、帧排队与下行命令发送。"""

    _spec: CustomProtocolSpec

    def __init__(self, spec: CustomProtocolSpec | None = None) -> None:
        if spec is not None:
            self._spec = spec
        self._tr = None
        self._dec: StreamDecoder | None = None
        self._pending: deque[RadarFrame] = deque(maxlen=32)
        self._txt_buf = ""
        self._endpoint = ""
        self._good = 0
        self._bad = 0
        self._crc_bad = 0
        self._ctl: dict[str, float] = {"gain": 1.0, "stc": 0.0, "ftc": 0.0}
        self._last_cmd_status = ""
        self._prev_mcu_ts_ms: int | None = None
        self._prev_was_pose: bool = False
        self._mcu_t_offset: float | None = None
        self._last_frame_ts: float = 0.0

    def capabilities(self) -> Capabilities:
        spec = self._spec
        has_v = (
            spec.mode in ("nmea_ttm", "json_lines")
            or (spec.mode in ("csv_xy", "csv_polar") and spec.col_vx >= 0)
            or (spec.mode == "binary_fixed" and len(spec.struct_fmt) >= 4)
        )
        return Capabilities(
            name=spec.label,
            form=spec.form,
            source="device",
            vendor=spec.vendor,
            has_scan=True,
            has_azimuth=(spec.form != "point"),
            has_targets=True,
            has_velocity=has_v,
            az_fov=spec.az_fov,
            range_min=spec.range_min,
            range_max=spec.range_max,
            max_targets=32,
            scan_mode="rotating" if spec.form == "omni" else "staring",
            scan_rate=10.0,
            transports=spec.transports,
            views=("ppi", "ascope", "waterfall", "tracks"),
            notes=spec.notes or f"零代码通用协议适配器（{spec.mode}）",
        )

    def open(self, **kwargs) -> None:
        baud = int(self._spec.baud_rate or 115200)
        self._endpoint = endpoint_of(kwargs, baud)
        self._tr = open_transport(self._endpoint, default_baud=baud)
        self._good = 0
        self._bad = 0
        self._crc_bad = 0
        self._pending.clear()
        self._txt_buf = ""
        self._last_cmd_status = ""
        self._prev_mcu_ts_ms = None
        self._prev_was_pose = False
        self._mcu_t_offset = None
        self._last_frame_ts = 0.0
        if self._spec.mode in _BINARY_MODES:
            self._dec = _make_decoder(self._spec)
        else:
            self._dec = None

    def _resolve_frame_timestamp(self, mcu_ts_ms: int | None, is_pose: bool = False) -> float:
        """优先按硬件单调毫秒时钟还原物理帧间隔，防止 TCP 粘包突发把 dt 压扁为 1ms。"""
        wall_now = time.monotonic()
        if mcu_ts_ms is None:
            self._prev_mcu_ts_ms = None
            self._prev_was_pose = False
            self._mcu_t_offset = None
            ts = max(wall_now, self._last_frame_ts)
            self._last_frame_ts = ts
            return ts

        mcu_s = float(mcu_ts_ms) / 1000.0
        if (
            mcu_ts_ms == self._prev_mcu_ts_ms
            and self._prev_was_pose
            and not is_pose
            and self._last_frame_ts > 0.0
        ):
            # 同一硬件时刻的复合报文（如 mcu_car 先 pose 后 polar）共享时间戳，禁止重置偏移
            self._prev_was_pose = False
            return self._last_frame_ts

        if (
            self._prev_mcu_ts_ms is None
            or self._mcu_t_offset is None
            or mcu_ts_ms <= self._prev_mcu_ts_ms
            or (mcu_ts_ms - self._prev_mcu_ts_ms) > 5000
        ):
            self._prev_mcu_ts_ms = int(mcu_ts_ms)
            self._prev_was_pose = is_pose
            self._mcu_t_offset = wall_now - mcu_s
            ts = max(wall_now, self._last_frame_ts + 1e-4 if self._last_frame_ts > 0.0 else wall_now)
            self._last_frame_ts = ts
            return ts

        self._prev_mcu_ts_ms = int(mcu_ts_ms)
        self._prev_was_pose = is_pose
        ts = mcu_s + self._mcu_t_offset
        if abs(wall_now - ts) > 2.0:
            self._mcu_t_offset = wall_now - mcu_s
            ts = wall_now
        if self._last_frame_ts > 0.0:
            ts = max(ts, self._last_frame_ts + 1e-4)
        self._last_frame_ts = ts
        return ts

    def _build_frame(self, caps: Capabilities, tgts: list[Target], extra_meta: dict | None = None) -> RadarFrame:
        meta = {
            "good": self._good,
            "bad": self._bad,
            "mode": caps.scan_mode,
            "scan_period": 1.0 / caps.scan_rate,
        }
        if extra_meta:
            meta.update(extra_meta)
        raw_ts = meta.get("mcu_ts_ms")
        mcu_ts_ms = int(raw_ts) if isinstance(raw_ts, (int, float)) else None
        is_pose = bool(extra_meta and "carrier_pose" in extra_meta and not tgts and "sweep_dir" not in extra_meta)
        frame_ts = self._resolve_frame_timestamp(mcu_ts_ms, is_pose=is_pose)
        if is_pose:
            return RadarFrame(
                timestamp=frame_ts,
                targets=[],
                source=self._endpoint,
                meta=meta,
            )
        f = pipeline.synthesize_scan(caps, tgts)
        f.timestamp = frame_ts
        f.source = self._endpoint
        f.meta = meta
        return f

    def read(self) -> RadarFrame | None:
        if self._pending:
            return self._pending.popleft()
        if self._tr is None:
            return None
        caps = self.capabilities()
        if self._spec.mode == "binary_mcu_polar" and self._dec is not None:
            chunk = self._tr.read(4096)
            if not chunk:
                time.sleep(0.01)
                return None
            pkts = self._dec.feed(chunk)
            for p in pkts:
                tgts, extra_meta, ok = parse_mcu_polar_packet(p)
                if not ok:
                    self._crc_bad += 1
                    continue
                self._good += 1
                self._bad = self._dec.resync_count + self._crc_bad
                self._pending.append(self._build_frame(caps, tgts, extra_meta))
            self._bad = self._dec.resync_count + self._crc_bad
            return self._pending.popleft() if self._pending else None

        tgts: list[Target] = []
        if self._spec.mode in _BINARY_MODES and self._dec is not None:
            chunk = self._tr.read(4096)
            if not chunk:
                time.sleep(0.01)
                return None
            pkts = self._dec.feed(chunk)
            self._good += len(pkts)
            self._bad = self._dec.resync_count
            for p in pkts:
                tgts.extend(parse_custom_binary(self._spec, p))
            if not pkts:
                return None
        else:
            # 批量读取缓冲并按行切分，防止多目标 NMEA/CSV/JSON 突发报文一次只画一个目标
            chunk = self._tr.read(4096)
            if chunk:
                self._txt_buf += chunk.decode("utf-8", errors="ignore")
            if len(self._txt_buf) > 65536:
                self._txt_buf = self._txt_buf[-32768:]
            if "\n" not in self._txt_buf:
                raw_line = self._tr.readline()
                if raw_line:
                    self._txt_buf += raw_line.decode("utf-8", errors="ignore")
            if "\n" not in self._txt_buf:
                time.sleep(0.01)
                return None
            lines = self._txt_buf.split("\n")
            self._txt_buf = lines.pop()
            for ln in lines[:64]:
                if not ln.strip():
                    continue
                parsed = parse_custom_line(self._spec, ln)
                if parsed:
                    self._good += 1
                    tgts.extend(parsed)
                else:
                    self._bad += 1
            if not tgts:
                return None

        return self._build_frame(caps, tgts)

    def set_control(self, cmd: str | bytes | None = None, **params) -> bool:
        """向设备发送下行文本或原始字节命令，返回实际写入是否成功。"""
        if self._tr is None:
            self._last_cmd_status = "not_connected"
            return False
        data = _build_custom_tx_payload(self._spec, cmd, params)
        if not data:
            self._last_cmd_status = "empty"
            return False
        try:
            self._tr.write(data)
        except Exception as exc:
            self._last_cmd_status = f"error:{exc}"
            return False
        for k in ("gain", "stc", "ftc"):
            if k in params:
                try:
                    self._ctl[k] = float(params[k])
                except (TypeError, ValueError):
                    pass
        self._last_cmd_status = "ok"
        return True

    def control_state(self) -> dict:
        return {**self._ctl, "last_cmd_status": self._last_cmd_status}

    def close(self) -> None:
        self._pending.clear()
        if self._tr is not None:
            self._tr.close()
            self._tr = None

    def describe(self) -> str:
        return f"{self.label} | {self._endpoint}"


def build_driver_class(spec: CustomProtocolSpec) -> type[RadarDriver]:
    """为声明式协议构造并注册一个标准 RadarDriver 子类。"""

    class _CustomProtoDriver(CustomGenericDriver):
        id = spec.id
        label = spec.label
        simulated = False
        source = "device"
        form = spec.form
        vendor = spec.vendor
        supports_control = bool(spec.tx_templates or spec.mode == "binary_mcu_polar")
        default_baud = int(spec.baud_rate or 115200)
        _spec = spec

    _CustomProtoDriver.__name__ = f"CustomDriver_{spec.id}"
    return register(_CustomProtoDriver)


def register_specs(specs: list[CustomProtocolSpec]) -> list[str]:
    return [build_driver_class(s).id for s in specs]
