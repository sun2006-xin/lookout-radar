"""原始相干 ADC / TI DCA1000 I/Q 数据流驱动（ROADMAP B4）。

支持两类输入流：
  1. `RSAD` 自描述帧协议（TCP / UDP / `.bin` 录包回放），含 34B 物理体制头与 CRC16 校验及碎片重同步；
  2. 原生 TI DCA1000 10B UDP 头分片流（`<I seq + 6B byte_count`），按通道/Chirp/采样点数自动拼帧。

经由 `radarscope.core.dsp.process_iq_cube` 实时完成 DC 去除、MTI 对消、Range/Doppler/Angle FFT 与 2D CFAR。
"""
from __future__ import annotations

from collections import deque
import math
import struct
import time

from ..core.custom_proto import _crc16_modbus
from ..core.driver import RadarDriver, register
from ..core.dsp import FmcwConfig, int16_to_iq_cube, process_iq_cube
from ..core.model import Capabilities, RadarFrame
from ..core.transport import endpoint_of, open_transport
from ..core.wire_encoders import RAW_ADC_HDR_FMT, RAW_ADC_HDR_SIZE, RAW_ADC_MAGIC


@register
class RawAdcDriver(RadarDriver):
    id = "raw_adc"
    label = "原始 ADC / DCA1000 UDP 相干流 (1D/2D/3D FFT)"
    simulated = False
    source = "device"
    form = "rd"
    vendor = "TI DCA1000 / Custom FMCW"
    supports_control = True
    default_baud = 921600

    def __init__(self) -> None:
        self._t = None
        self._cfg = FmcwConfig()
        self._ep = ""
        self._buf = bytearray()
        self._dca_buf = bytearray()
        self._pending: deque[RadarFrame] = deque(maxlen=32)
        self._last_dca_seq = 0
        self._good = 0
        self._bad = 0
        self._scale = 4096.0

    def capabilities(self) -> Capabilities:
        return self._cfg.capabilities(name="原始 ADC / DCA1000 相干流", source=self.source)

    def open(self, **kwargs) -> None:
        self._cfg = FmcwConfig(
            fc_hz=float(kwargs.get("fc_hz", 77.0e9)),
            slope_hz_per_s=float(kwargs.get("slope_hz_per_s", 30.0e12)),
            fs_hz=float(kwargs.get("fs_hz", 4.0e6)),
            chirp_interval_s=float(kwargs.get("chirp_interval_s", 60.0e-6)),
            n_adc=int(kwargs.get("n_adc", 64)),
            n_chirp=int(kwargs.get("n_chirp", 32)),
            n_rx=int(kwargs.get("n_rx", 4)),
            window=str(kwargs.get("window", "hann")),
            mti_cancel=bool(kwargs.get("mti", True)),
            angle_method=str(kwargs.get("angle_method", "fft")),
            cfar_scale=float(kwargs.get("cfar_scale", 10.0)),
        )
        self._scale = max(1.0, float(kwargs.get("scale", 4096.0)))
        ep = endpoint_of(kwargs, self.default_baud)
        if not ep or ep.startswith("serial://") and "endpoint" not in kwargs and "port" not in kwargs:
            ep = "udp://0.0.0.0:4098"
        self._ep = ep
        self._buf.clear()
        self._dca_buf.clear()
        self._pending.clear()
        self._last_dca_seq = 0
        self._good = 0
        self._bad = 0
        self._t = open_transport(ep, default_baud=self.default_baud)

    def close(self) -> None:
        if self._t is not None:
            try:
                self._t.close()
            finally:
                self._t = None

    def set_control(self, **params) -> bool:
        changed = False
        if "window" in params:
            win = str(params["window"])
            if win in ("hann", "blackman", "hamming", "rect"):
                self._cfg.window = win
                changed = True
        if "mti" in params:
            self._cfg.mti_cancel = bool(params["mti"])
            changed = True
        if "angle_method" in params:
            am = str(params["angle_method"])
            if am in ("fft", "capon"):
                self._cfg.angle_method = am
                changed = True
        if "cfar_scale" in params:
            self._cfg.cfar_scale = max(1.5, min(12.0, float(params["cfar_scale"])))
            changed = True
        return changed

    def control_state(self) -> dict:
        return {
            "window": self._cfg.window,
            "mti": self._cfg.mti_cancel,
            "angle_method": self._cfg.angle_method,
            "cfar_scale": self._cfg.cfar_scale,
        }

    def _try_pop_rsad(self) -> tuple[FmcwConfig, bytes] | None:
        while True:
            pos = self._buf.find(RAW_ADC_MAGIC)
            if pos < 0:
                if len(self._buf) > 3:
                    self._bad += 1
                    del self._buf[:-3]
                return None
            if pos > 0:
                self._bad += 1
                del self._buf[:pos]
            if len(self._buf) < RAW_ADC_HDR_SIZE + 2:
                return None

            magic, n_rx, n_chirp, n_adc, fc_ghz, slope_mhz_us, fs_mhz, chirp_us, plen, _seq = (
                struct.unpack_from(RAW_ADC_HDR_FMT, self._buf, 0)
            )
            expected_len = int(n_rx) * int(n_chirp) * int(n_adc) * 4
            valid_hdr = (
                magic == RAW_ADC_MAGIC
                and 1 <= n_rx <= 32
                and 4 <= n_chirp <= 512
                and 8 <= n_adc <= 2048
                and plen == expected_len
                and all(math.isfinite(v) and v > 0.0 for v in (fc_ghz, slope_mhz_us, fs_mhz, chirp_us))
            )
            if not valid_hdr:
                self._bad += 1
                del self._buf[:4]
                continue
            total = RAW_ADC_HDR_SIZE + plen + 2
            if len(self._buf) < total:
                return None

            pkt = bytes(self._buf[:total])
            crc_rx = struct.unpack_from("<H", pkt, total - 2)[0]
            if _crc16_modbus(pkt[:-2]) != crc_rx:
                self._bad += 1
                del self._buf[:4]
                continue

            del self._buf[:total]
            cfg = FmcwConfig(
                fc_hz=float(fc_ghz) * 1e9,
                slope_hz_per_s=float(slope_mhz_us) * 1e12,
                fs_hz=float(fs_mhz) * 1e6,
                chirp_interval_s=float(chirp_us) * 1e-6,
                n_adc=int(n_adc),
                n_chirp=int(n_chirp),
                n_rx=int(n_rx),
                window=self._cfg.window,
                mti_cancel=self._cfg.mti_cancel,
                angle_method=self._cfg.angle_method,
                cfar_scale=self._cfg.cfar_scale,
            )
            self._cfg = cfg
            return cfg, pkt[RAW_ADC_HDR_SIZE: total - 2]

    def _try_ingest_dca1000_udp(self, chunk: bytes) -> bytes | None:
        if len(chunk) <= 10 or not self._ep.startswith("udp://"):
            return None
        seq = struct.unpack_from("<I", chunk, 0)[0]
        if seq == 0:
            return None
        if self._last_dca_seq and seq > self._last_dca_seq + 1:
            self._bad += int(seq - self._last_dca_seq - 1)
        self._last_dca_seq = seq
        self._dca_buf.extend(chunk[10:])
        need = self._cfg.n_rx * self._cfg.n_chirp * self._cfg.n_adc * 4
        if len(self._dca_buf) >= need:
            frame_bytes = bytes(self._dca_buf[:need])
            del self._dca_buf[:need]
            return frame_bytes
        return None

    def _build_frame(self, cfg: FmcwConfig, raw_payload: bytes) -> RadarFrame:
        self._good += 1
        cube = int16_to_iq_cube(raw_payload, cfg, scale=self._scale)
        frame = process_iq_cube(cube, cfg, timestamp=time.monotonic(), source=self.label)
        frame.meta["good"] = self._good
        frame.meta["bad"] = self._bad
        frame.meta["good_frames"] = self._good
        frame.meta["bad_frames"] = self._bad
        return frame

    def read(self) -> RadarFrame | None:
        if self._pending:
            return self._pending.popleft()
        if self._t is None:
            return None
        chunk = self._t.read(65536)
        if chunk:
            if self._ep.startswith("udp://") and not self._buf and not chunk.startswith(RAW_ADC_MAGIC):
                raw_payload = self._try_ingest_dca1000_udp(chunk)
                if raw_payload is not None:
                    return self._build_frame(self._cfg, raw_payload)
            else:
                self._buf.extend(chunk)
        elif not self._buf:
            time.sleep(0.005)
            return None

        while True:
            popped = self._try_pop_rsad()
            if popped is None:
                break
            use_cfg, raw_payload = popped
            self._pending.append(self._build_frame(use_cfg, raw_payload))
        return self._pending.popleft() if self._pending else None

    def describe(self) -> str:
        return f"{self.label} · {self._cfg.range_max_m:.1f}m / ±{self._cfg.v_max_ms:.1f}m/s"
