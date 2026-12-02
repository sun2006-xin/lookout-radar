"""ADS-B 航空监视驱动（SBS-1 BaseStation 30003 / dump1090 aircraft.json / Mode-S Beast 30005）。

将航空器经纬度/气压几何高度按本地参考站投影为 (x, y, z) 米制坐标与地速矢量，
兼容真实 RTL-SDR + dump1090/readsb 接收机与本地回放文件。
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass

from ..core.driver import RadarDriver, register
from ..core.model import Capabilities, RadarFrame, Target
from ..core.transport import endpoint_of, open_transport, parse_spec
from ..core.wire_encoders import (
    cpr_decode_global,
    cpr_decode_local,
    decode_icao_6bit,
    modes_crc24,
)

_FT_TO_M = 0.3048
_KN_TO_MS = 1852.0 / 3600.0
_FPM_TO_MS = 0.00508
_BEAST_PAYLOAD_LEN = {
    0x31: 2,   # Mode-AC
    0x32: 7,   # Mode-S Short (56-bit)
    0x33: 14,  # Mode-S Extended Squitter (112-bit DF17/18)
}


@dataclass
class _AcState:
    hex_id: str
    lat: float | None = None
    lon: float | None = None
    alt_m: float = 0.0
    gs_ms: float = 0.0
    track_deg: float = 0.0
    vr_ms: float = 0.0
    callsign: str = ""
    seen: float = 0.0
    cpr_even: tuple[int, int, float] | None = None
    cpr_odd: tuple[int, int, float] | None = None


def _geodetic_to_local(lat: float, lon: float, alt_m: float,
                       ref_lat: float, ref_lon: float) -> tuple[float, float, float]:
    """WGS84 -> ECEF -> ENU 转换（含远距地球曲率垂向修正，x=东, y=北, z=高度）。"""
    from ..core.geodesy import geodetic_to_enu

    return geodetic_to_enu(lat, lon, alt_m, ref_lat, ref_lon, 0.0)


@register
class AdsbDriver(RadarDriver):
    """ADS-B 空管监视驱动（SBS-1 30003 / dump1090 aircraft.json / Mode-S Beast 30005）。"""

    id = "adsb"
    label = "ADS-B 航空监视 · SBS-1 / dump1090 / Beast"
    source = "device"
    form = "omni"
    vendor = "ADS-B / Mode-S"
    default_baud = 115200
    simulated = False

    def __init__(self) -> None:
        self._tr = None
        self._endpoint = ""
        self._ref_lat = 39.9
        self._ref_lon = 116.4
        self._range_max = 100_000.0
        self._bin_buf = bytearray()
        self._stream_mode: str | None = None
        self._ac: dict[str, _AcState] = {}
        self._good = 0
        self._bad = 0

    def capabilities(self) -> Capabilities:
        return Capabilities(
            name="ADS-B 空管监视",
            has_scan=False,
            has_azimuth=True,
            has_targets=True,
            has_velocity=True,
            has_elevation=True,
            has_iff=True,
            range_min=100.0,
            range_max=self._range_max,
            az_fov=360.0,
            az_resolution=1.0,
            max_targets=64,
            scan_mode="rotating",
            scan_rate=1.0,
            tier="airborne",
            transports=("tcp", "udp", "file", "serial"),
            views=("ppi", "ascope", "waterfall", "rhi", "tracks"),
            notes="支持 tcp://host:30003(SBS-1/JSON) 与 tcp://host:30005(Mode-S Beast 0x1A)?lat=..&lon=..&rmax=100000",
        )

    def open(self, **kwargs) -> None:
        self._endpoint = endpoint_of(kwargs, self.default_baud) or "tcp://127.0.0.1:30003"
        try:
            opts = parse_spec(self._endpoint)["options"]
            if "lat" in opts:
                self._ref_lat = float(opts["lat"])
            if "lon" in opts:
                self._ref_lon = float(opts["lon"])
            if "rmax" in opts:
                self._range_max = max(1000.0, float(opts["rmax"]))
        except Exception:
            pass
        self._tr = open_transport(self._endpoint, default_baud=self.default_baud)
        self._bin_buf.clear()
        self._stream_mode = None
        self._ac.clear()
        self._good = 0
        self._bad = 0

    def _ingest_line(self, line: str, now: float) -> bool:
        s = line.strip()
        if not s:
            return False
        if s.startswith("{"):
            try:
                obj = json.loads(s)
            except ValueError:
                self._bad += 1
                return False
            items = obj.get("aircraft") if isinstance(obj, dict) and isinstance(obj.get("aircraft"), list) else [obj]
            hit = False
            for ac in items:
                if not isinstance(ac, dict):
                    continue
                hid = str(ac.get("hex") or ac.get("icao") or "").strip()
                if not hid:
                    continue
                st = self._ac.setdefault(hid, _AcState(hex_id=hid))
                if ac.get("lat") is not None and ac.get("lon") is not None:
                    st.lat = float(ac["lat"])
                    st.lon = float(ac["lon"])
                alt_ft = ac.get("alt_geom") if ac.get("alt_geom") is not None else ac.get("alt_baro")
                if isinstance(alt_ft, (int, float)):
                    st.alt_m = float(alt_ft) * _FT_TO_M
                if ac.get("gs") is not None:
                    st.gs_ms = float(ac["gs"]) * _KN_TO_MS
                if ac.get("track") is not None:
                    st.track_deg = float(ac["track"])
                if ac.get("baro_rate") is not None:
                    st.vr_ms = float(ac["baro_rate"]) * _FPM_TO_MS
                if ac.get("flight"):
                    st.callsign = str(ac["flight"]).strip()
                st.seen = now
                hit = True
            return hit

        if s.startswith("MSG,"):
            f = s.split(",")
            if len(f) < 11:
                self._bad += 1
                return False
            hid = f[4].strip()
            if not hid:
                return False
            st = self._ac.setdefault(hid, _AcState(hex_id=hid))
            st.seen = now
            if f[10].strip():
                st.callsign = f[10].strip()
            if len(f) > 11 and f[11].strip():
                try:
                    st.alt_m = float(f[11]) * _FT_TO_M
                except ValueError:
                    pass
            if len(f) > 12 and f[12].strip():
                try:
                    st.gs_ms = float(f[12]) * _KN_TO_MS
                except ValueError:
                    pass
            if len(f) > 13 and f[13].strip():
                try:
                    st.track_deg = float(f[13])
                except ValueError:
                    pass
            if len(f) > 15 and f[14].strip() and f[15].strip():
                try:
                    st.lat = float(f[14])
                    st.lon = float(f[15])
                except ValueError:
                    pass
            if len(f) > 16 and f[16].strip():
                try:
                    st.vr_ms = float(f[16]) * _FPM_TO_MS
                except ValueError:
                    pass
            return True
        return False

    def _detect_stream_mode(self) -> str | None:
        buf = self._bin_buf
        if not buf:
            return None
        if any(marker in buf for marker in (b"\x1a\x33", b"\x1a\x32", b"\x1a\x31")):
            return "beast"
        nl = buf.find(b"\n")
        if nl >= 0:
            head = bytes(buf[:nl])
            is_ctrl_clean = all(b in (9, 13) or b >= 32 for b in head)
            if is_ctrl_clean:
                try:
                    head.decode("utf-8")
                    return "text"
                except UnicodeDecodeError:
                    pass
        if len(buf) >= 64:
            if any((b < 32 and b not in (9, 10, 13)) for b in buf):
                return "beast"
            try:
                buf.decode("utf-8")
            except UnicodeDecodeError:
                return "beast"
        return None

    def _ingest_df17(self, payload: bytes, now: float) -> bool:
        if len(payload) != 14:
            return False
        df = (payload[0] >> 3) & 0x1F
        if df not in (17, 18):
            return False
        if modes_crc24(payload) != 0:
            self._bad += 1
            return False

        icao_hex = payload[1:4].hex().upper()
        me = int.from_bytes(payload[4:11], "big")
        tc = (me >> 51) & 0x1F
        st = self._ac.setdefault(icao_hex, _AcState(hex_id=icao_hex))
        st.seen = now

        if 1 <= tc <= 4:
            cs = decode_icao_6bit(payload[5:11])
            if cs:
                st.callsign = cs
            return True

        if 9 <= tc <= 18:
            alt12 = (me >> 36) & 0xFFF
            q_bit = (alt12 >> 4) & 0x01
            if q_bit == 1:
                n_alt = ((alt12 & 0xFE0) >> 1) | (alt12 & 0x0F)
                st.alt_m = max(0.0, float(n_alt * 25 - 1000) * _FT_TO_M)
            f_bit = (me >> 34) & 0x01
            lat_cpr = (me >> 17) & 0x1FFFF
            lon_cpr = me & 0x1FFFF
            if f_bit == 0:
                st.cpr_even = (lat_cpr, lon_cpr, now)
            else:
                st.cpr_odd = (lat_cpr, lon_cpr, now)

            pos_deg: tuple[float, float] | None = None
            if (
                st.cpr_even is not None
                and st.cpr_odd is not None
                and abs(st.cpr_even[2] - st.cpr_odd[2]) <= 10.0
            ):
                pos_deg = cpr_decode_global(
                    st.cpr_even[0], st.cpr_even[1],
                    st.cpr_odd[0], st.cpr_odd[1],
                    most_recent_odd=(f_bit == 1),
                )
            if pos_deg is None:
                pos_deg = cpr_decode_local(lat_cpr, lon_cpr, f_bit, self._ref_lat, self._ref_lon)
            st.lat, st.lon = pos_deg
            return True

        if tc == 19:
            subtype = (me >> 48) & 0x07
            if subtype in (1, 2):
                scale = 4.0 if subtype == 2 else 1.0
                s_ew = (me >> 42) & 0x01
                v_ew = (me >> 32) & 0x3FF
                s_ns = (me >> 31) & 0x01
                v_ns = (me >> 21) & 0x3FF
                if v_ew > 0 and v_ns > 0:
                    vx_kn = (-float(v_ew - 1) if s_ew else float(v_ew - 1)) * scale
                    vy_kn = (-float(v_ns - 1) if s_ns else float(v_ns - 1)) * scale
                    st.gs_ms = math.hypot(vx_kn, vy_kn) * _KN_TO_MS
                    st.track_deg = math.degrees(math.atan2(vx_kn, vy_kn)) % 360.0
                s_vr = (me >> 19) & 0x01
                vr_raw = (me >> 10) & 0x1FF
                if vr_raw > 0:
                    vr_fpm = (-float(vr_raw - 1) if s_vr else float(vr_raw - 1)) * 64.0
                    st.vr_ms = vr_fpm * _FPM_TO_MS
            return True

        return True

    def _drain_beast_frames(self, now: float) -> bool:
        buf = self._bin_buf
        any_ok = False
        while buf:
            esc_idx = buf.find(b"\x1a")
            if esc_idx < 0:
                self._bad += 1
                buf.clear()
                break
            if esc_idx > 0:
                del buf[:esc_idx]
                self._bad += 1
            if len(buf) < 2:
                break
            ftype = buf[1]
            payload_len = _BEAST_PAYLOAD_LEN.get(ftype)
            if payload_len is None:
                self._bad += 1
                if ftype == 0x1A:
                    del buf[:2]
                else:
                    del buf[:1]
                continue

            need_unesc = 7 + payload_len
            unesc = bytearray()
            i = 2
            incomplete = False
            frame_err = False
            while len(unesc) < need_unesc:
                if i >= len(buf):
                    incomplete = True
                    break
                b = buf[i]
                if b == 0x1A:
                    if i + 1 >= len(buf):
                        incomplete = True
                        break
                    if buf[i + 1] == 0x1A:
                        unesc.append(0x1A)
                        i += 2
                    else:
                        frame_err = True
                        break
                else:
                    unesc.append(b)
                    i += 1
            if incomplete:
                break
            if frame_err:
                self._bad += 1
                del buf[:i]
                continue

            del buf[:i]
            if ftype == 0x33:
                payload = bytes(unesc[7:])
                df = (payload[0] >> 3) & 0x1F
                if df in (17, 18):
                    if self._ingest_df17(payload, now):
                        self._good += 1
                        any_ok = True
        return any_ok

    def _drain_text_lines(self, now: float) -> bool:
        if b"\n" not in self._bin_buf:
            return False
        raw = bytes(self._bin_buf)
        raw_lines = raw.splitlines(keepends=True)
        if not raw_lines[-1].endswith((b"\n", b"\r")):
            tail = raw_lines.pop()
            self._bin_buf = bytearray(tail)
        else:
            self._bin_buf.clear()

        any_ok = False
        for raw_ln in raw_lines:
            if self._ingest_line(raw_ln.decode("utf-8", errors="ignore"), now):
                self._good += 1
                any_ok = True
        return any_ok

    def read(self) -> RadarFrame | None:
        if self._tr is None:
            return None
        chunk = self._tr.read(4096)
        if not chunk:
            time.sleep(0.02)
            return None
        self._bin_buf.extend(chunk)
        if len(self._bin_buf) > 131072:
            del self._bin_buf[: len(self._bin_buf) - 65536]

        if self._stream_mode is None:
            self._stream_mode = self._detect_stream_mode()
        if self._stream_mode is None:
            return None

        now = time.monotonic()
        if self._stream_mode == "beast":
            any_ok = self._drain_beast_frames(now)
        else:
            any_ok = self._drain_text_lines(now)
        if not any_ok:
            return None

        # 清理 30 秒未更新的过期飞机
        stale = [k for k, v in self._ac.items() if now - v.seen > 30.0]
        for k in stale:
            del self._ac[k]

        targets: list[Target] = []
        for hid, st in self._ac.items():
            if st.lat is None or st.lon is None:
                continue
            x, y, z = _geodetic_to_local(st.lat, st.lon, st.alt_m, self._ref_lat, self._ref_lon)
            r_xy = math.hypot(x, y)
            if r_xy > self._range_max * 1.1:
                continue
            tr_rad = math.radians(st.track_deg)
            vx = st.gs_ms * math.sin(tr_rad)
            vy = st.gs_ms * math.cos(tr_rad)
            el = math.degrees(math.atan2(z, max(1.0, r_xy)))
            targets.append(Target(
                x=x, y=y, vx=vx, vy=vy, z=z, vz=st.vr_ms, el_deg=el,
                snr=0.90, cls=st.callsign or hid, tid=int(hid, 16) % 100000 if all(c in "0123456789abcdefABCDEF" for c in hid) else -1,
            ))

        return RadarFrame(
            timestamp=now,
            targets=targets,
            source=self.label,
            meta={"good_frames": self._good, "bad_frames": self._bad, "aircraft_count": len(targets)},
        )

    def close(self) -> None:
        if self._tr is not None:
            self._tr.close()
            self._tr = None

    def describe(self) -> str:
        return f"{self.label} ({self._endpoint}) 跟踪 {len(self._ac)} 架"
