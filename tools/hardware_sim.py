"""独立外部虚拟硬件与场景发包台（TCP / UDP / Serial + 物理场景推进 + 下行控制）。

本模块完全独立于 PyQt5 与主控 UI 进程运行，通过真实网络/串口字节流与 Lookout 通信：
  - 支持协议表驱动分派：ti_mmwave / ld2450 / ld19 / mcu_servo / mcu_car / marine_spoke / asterix_cat048 / adsb_beast / ew_deception
  - 支持外部 .bin 原始字节流分片回放（--replay）
  - 支持物理推进（静态墙体杂波 + 多运动目标 + 小车自运动 + 舵机反向 backlash）
  - 支持同一连接/端口非阻塞接收上位机下行命令（SET GAIN/STC/FTC/RANGE/RATE/PAUSED 等）

用法：
    python tools/hardware_sim.py --protocol mcu_servo --transport tcp --host 127.0.0.1 --port 9100 --rate 20
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import logging
import math
from pathlib import Path
import random
import select
import signal
import socket
import struct
import sys
import threading
import time
from typing import Callable

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from radarscope.core.dsp import FmcwConfig, synthesize_iq_cube
from radarscope.core.geodesy import enu_to_geodetic
from radarscope.core.model import Target
from radarscope.core.sim_physics import (
    RealisticPhysicsConfig,
    apply_sensor_noise,
    multipath_ghost_scatterers,
    radar_eq_swerling_energy,
    ray_occluded_by_walls,
    sample_thermal_false_alarms,
)
from radarscope.core.wire_encoders import (
    encode_adsb_beast_frame,
    encode_asterix_cat048_block,
    encode_car_pose_frame,
    encode_ld19_packet,
    encode_ld2450_frame,
    encode_mcu_polar_frame,
    encode_navico_spoke_packet,
    encode_raw_adc_frame,
    encode_ti_tlv_packet,
    parse_host_command,
)

LOG = logging.getLogger("hardware_sim")

_SUPPORTED_TRANSPORTS = ("tcp", "udp", "serial")
_MAX_RX_BUF = 65536


def _send_all_nonblocking(sock: socket.socket, data: bytes, timeout_s: float = 0.2) -> bool:
    """在非阻塞 TCP socket 上以偏移推进 + 有界可写等待发送完整数据。"""
    view = memoryview(data)
    sent = 0
    total = len(data)
    deadline = time.monotonic() + timeout_s
    while sent < total:
        try:
            n = sock.send(view[sent:])
            if n == 0:
                return False
            sent += n
        except BlockingIOError:
            rem = deadline - time.monotonic()
            if rem <= 0.0:
                return False
            try:
                _, writable, _ = select.select([], [sock], [], min(0.02, rem))
            except (OSError, ValueError):
                return False
            if not writable:
                continue
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            return False
    return True


@dataclass
class _SimTarget:
    name: str
    tid: int
    x: float
    y: float
    z: float
    vx: float
    vy: float
    rcs: float


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def _bounce_axis(p0: float, v: float, lo: float, hi: float, elapsed: float) -> tuple[float, float]:
    span = max(1e-6, hi - lo)
    if abs(v) < 1e-12:
        return _clamp(p0, lo, hi), 0.0
    u = (_clamp(p0, lo, hi) - lo) + v * elapsed
    q = math.floor(u / span)
    rem = u - q * span
    if (q & 1) == 0:
        return lo + rem, v
    return hi - rem, -v


_NAVICO_CMD_LEN: dict[bytes, int] = {
    b"\x00\xc1": 3,
    b"\x01\xc1": 6,
    b"\x04\xc1": 10,
}


def _extract_commands(buf: bytearray, flush_incomplete_text: bool = False) -> list[bytes]:
    """从字节流缓冲中切出文本命令（换行结束）、Navico 二进制命令与 AA 55 MCU 控制帧。"""
    cmds: list[bytes] = []
    while buf:
        if buf.startswith(b"\xaa\x55"):
            if len(buf) < 4:
                break
            payload_len = struct.unpack_from("<H", buf, 2)[0]
            if payload_len < 3 or payload_len > 4096:
                del buf[:1]
                continue
            total = 4 + payload_len
            if len(buf) < total:
                break
            cmds.append(bytes(buf[:total]))
            del buf[:total]
            continue

        nav_len = _NAVICO_CMD_LEN.get(bytes(buf[:2])) if len(buf) >= 2 else None
        if nav_len is not None:
            if len(buf) < nav_len:
                break
            cmds.append(bytes(buf[:nav_len]))
            del buf[:nav_len]
            continue

        nl = buf.find(b"\n")
        bin_positions = [
            pos for pos in (
                buf.find(b"\xaa\x55"),
                buf.find(b"\x00\xc1"),
                buf.find(b"\x01\xc1"),
                buf.find(b"\x04\xc1"),
            ) if pos >= 0
        ]
        bin_pos = min(bin_positions) if bin_positions else -1
        if nl >= 0 and (bin_pos < 0 or nl < bin_pos):
            line = bytes(buf[: nl + 1]).strip()
            del buf[: nl + 1]
            if line:
                cmds.append(line)
        elif bin_pos > 0:
            chunk = bytes(buf[:bin_pos]).strip()
            del buf[:bin_pos]
            if chunk:
                cmds.append(chunk)
        elif flush_incomplete_text:
            if len(buf) == 1 and buf[0] in (0x00, 0x01, 0x04):
                break
            chunk = bytes(buf).strip()
            buf.clear()
            if chunk:
                cmds.append(chunk)
        else:
            break
    return cmds


def _ray_circle_hit(sin_a: float, cos_a: float, cx: float, cy: float, radius: float) -> float | None:
    """从原点沿 (sin_a, cos_a) 射线与圆 (cx, cy, radius) 的最近正交点距离。"""
    proj = cx * sin_a + cy * cos_a
    if proj <= 0.0:
        return None
    perp_sq = (cx * cx + cy * cy) - proj * proj
    r_sq = radius * radius
    if perp_sq > r_sq:
        return None
    dist = proj - math.sqrt(max(0.0, r_sq - perp_sq))
    return dist if dist > 0.05 else None


class HardwareSimServer:
    """独立外部虚拟硬件发包与下行命令响应服务器。"""

    def __init__(
        self,
        protocol: str = "mcu_servo",
        transport: str = "tcp",
        host: str = "127.0.0.1",
        port: int = 0,
        rate_hz: float = 20.0,
        chunk_jitter: bool = False,
        drop_rate: float = 0.0,
        backlash_deg: float = 0.0,
        car_speed: float = 0.0,
        replay_file: str | Path | None = None,
        station_x: float = 0.0,
        station_y: float = 0.0,
        station_bearing_deg: float = 0.0,
        deception_targets: list[tuple[str, int, float, float, float, float, float, float]] | None = None,
        world_t0: float | None = None,
        realistic_physics: bool = False,
        rain_mmh: float = 0.0,
        noise_level: float = 0.12,
        swerling_case: int = 1,
    ) -> None:
        if protocol not in _PROTOCOL_ENCODERS:
            raise ValueError(
                f"Unsupported protocol {protocol!r}; expected one of {sorted(_PROTOCOL_ENCODERS)}"
            )
        if transport not in _SUPPORTED_TRANSPORTS:
            raise ValueError(
                f"Unsupported transport {transport!r}; expected one of {_SUPPORTED_TRANSPORTS}"
            )

        self.protocol = str(protocol)
        self.transport = str(transport)
        self.host = str(host)
        self.port = int(port)
        self.bound_port: int = int(port)
        self.chunk_jitter = bool(chunk_jitter)
        self.drop_rate = _clamp(float(drop_rate), 0.0, 1.0)
        self.backlash_deg = float(backlash_deg)
        self.car_speed = max(0.0, float(car_speed))
        self.replay_file = Path(replay_file) if replay_file is not None else None
        self._world_t0: float | None = float(world_t0) if world_t0 is not None else None
        self._physics_cfg = RealisticPhysicsConfig(
            enabled=bool(realistic_physics),
            swerling_case=int(swerling_case),
            rain_mmh=max(0.0, float(rain_mmh)),
            noise_level=_clamp(float(noise_level), 0.0, 1.0),
        )
        self._injected_targets: list[_SimTarget] = []
        self._injected_clutter: list[tuple[float, float, float, float]] = []
        self._next_injected_tid: int = 700
        self._fault_crc_remaining: int = 0
        self._fault_drop_remaining: int = 0
        self._fault_stall_until: float = 0.0
        self._fault_injected_frames: int = 0

        self._lock = threading.Lock()
        self._io_lock = threading.Lock()
        self._stop_ev = threading.Event()
        self._thread: threading.Thread | None = None
        self._rng = random.Random(2026)

        # 运行时可调控制参数
        self._gain: float = 1.0
        self._stc: float = 0.0
        self._ftc: float = 0.0
        self._range_max: float = 12.0
        self._rate_hz: float = _clamp(float(rate_hz), 0.5, 200.0)
        self._paused: bool = False
        self._tx_bytes: int = 0
        self._tx_frames: int = 0
        self._rx_cmds: int = 0

        # 物理场景真值状态
        self._sim_ts: float = 0.0
        self._frame_no: int = 0
        self._carrier_x: float = float(station_x)
        self._carrier_y: float = float(station_y)
        self._carrier_yaw_deg: float = float(station_bearing_deg)
        self._carrier_vx: float = 0.0
        self._carrier_vy: float = 0.0

        self._servo_az_deg: float = -60.0
        self._servo_dir: int = 1
        self._ld19_az_deg: float = 0.0
        self._marine_az_deg: float = 0.0
        self._marine_scan_no: int = 0

        self._deception_targets: list[_SimTarget] = []
        if self.protocol == "marine_spoke":
            self._range_max = 120.0
            self._targets = [
                _SimTarget("Ship-1", 1, 22.0, 38.0, 0.0, 1.8, -0.9, 0.92),
                _SimTarget("Ship-2", 2, -40.0, 46.0, 0.0, 1.4, 1.5, 0.90),
                _SimTarget("Ship-3", 3, 32.0, -52.0, 0.0, -1.6, 1.2, 0.88),
            ]
            self._wall_clutter = ()
        elif self.protocol in ("asterix_cat048", "adsb_beast"):
            self._range_max = 100_000.0
            self._targets = [
                _SimTarget("CCA101", 101, 6000.0, 8000.0, 1800.0, 35.0, -15.0, 0.92),
                _SimTarget("CES202", 202, -9000.0, 11000.0, 2700.0, 25.0, 30.0, 0.90),
                _SimTarget("CSN303", 303, 7500.0, -10500.0, 3600.0, -32.0, 24.0, 0.88),
            ]
            self._wall_clutter = ()
        elif self.protocol == "ew_deception":
            self._range_max = 30.0
            self._targets = [
                _SimTarget("EW-Real-1", 1, -2.5, 9.0, 1.0, 3.2, 0.3, 0.90),
                _SimTarget("EW-Real-2", 2, 2.0, 13.0, 1.2, -2.4, 0.5, 0.85),
            ]
            self._wall_clutter = ()
            if deception_targets is None:
                self._deception_targets = [
                    _SimTarget("DRFM-Decoy-1", 901, 0.2, 17.5, 0.9, 0.0, 1.2, 0.78),
                ]
            else:
                self._deception_targets = [_SimTarget(*t) for t in deception_targets]
        elif self.protocol == "raw_adc":
            self._range_max = 20.0
            self._targets = [
                _SimTarget("ADC-1", 1, 2.1, 6.2, 0.0, 0.35, 1.4, 0.92),
                _SimTarget("ADC-2", 2, -3.0, 10.4, 0.0, -0.25, -2.1, 0.88),
                _SimTarget("ADC-3", 3, 1.6, 14.5, 0.0, 0.15, 2.6, 0.86),
            ]
            self._wall_clutter = (
                (-1.2, 4.4, 0.0, 0.65),
                (2.4, 9.0, 0.0, 0.55),
            )
        else:
            self._targets = [
                _SimTarget("T1", 1, 1.2, 2.5, 0.8, 0.35, -0.12, 0.85),
                _SimTarget("T2", 2, -1.6, 3.8, 1.2, 0.18, 0.25, 0.68),
                _SimTarget("T3", 3, 2.2, 4.6, 0.5, -0.30, 0.08, 0.52),
            ]
            self._wall_clutter = (
                (-2.5, 5.4, 0.0, 0.52),
                (0.9, 5.5, 0.0, 0.58),
                (2.8, 5.1, 0.0, 0.48),
            )
            if deception_targets:
                self._deception_targets = [_SimTarget(*t) for t in deception_targets]

        self._t0_targets = [(t.x, t.y, t.vx, t.vy) for t in self._targets]
        self._t0_deception = [(t.x, t.y, t.vx, t.vy) for t in self._deception_targets]

        # 传输句柄
        self._srv_sock: socket.socket | None = None
        self._udp_sock: socket.socket | None = None
        self._serial_dev = None
        self._tcp_clients: dict[socket.socket, bytearray] = {}
        self._udp_peers: set[tuple[str, int]] = set()
        self._serial_rx_buf = bytearray()

        # 回放缓冲
        self._replay_data: bytes = b""
        self._replay_off: int = 0

    def start(self) -> None:
        """绑定监听端口或打开串口，并启动后台仿真与网络循环线程。"""
        if self._thread is not None and self._thread.is_alive():
            return
        if self.replay_file is not None:
            if not self.replay_file.exists():
                raise FileNotFoundError(f"Replay file not found: {self.replay_file}")
            data = self.replay_file.read_bytes()
            if not data:
                raise ValueError(f"Replay file is empty (0 bytes): {self.replay_file}")
            self._replay_data = data
            self._replay_off = 0

        self._stop_ev.clear()
        self._open_transport()
        self._thread = threading.Thread(
            target=self._run_loop,
            name=f"hw-sim-{self.protocol}",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        """安全停止后台线程并释放所有 socket / 串口句柄（可重复调用）。"""
        self._stop_ev.set()
        thr = self._thread
        if thr is not None and thr.is_alive():
            thr.join(timeout=2.0)
        self._thread = None
        self._close_transport()

    def state(self) -> dict:
        """返回当前内部运行时控制参数与收发计数快照。"""
        with self._lock:
            return {
                "gain": self._gain,
                "stc": self._stc,
                "ftc": self._ftc,
                "range_max": self._range_max,
                "rate_hz": self._rate_hz,
                "paused": self._paused,
                "tx_bytes": self._tx_bytes,
                "tx_frames": self._tx_frames,
                "rx_cmds": self._rx_cmds,
                "protocol": self.protocol,
                "transport": self.transport,
                "bound_port": self.bound_port,
            }

    def truth_snapshot(self) -> dict:
        """返回当前真实世界物理基准（供 SIL 闭环精度评测对比）。"""
        with self._lock:
            if self._world_t0 is not None and self.car_speed <= 0.0:
                self._sync_world_targets_locked(max(0.0, time.monotonic() - self._world_t0))
            snap = {
                "ts": self._sim_ts,
                "carrier": {
                    "x": self._carrier_x,
                    "y": self._carrier_y,
                    "yaw_deg": self._carrier_yaw_deg,
                    "vx": self._carrier_vx,
                    "vy": self._carrier_vy,
                },
                "targets": [
                    {
                        "name": t.name,
                        "x": t.x,
                        "y": t.y,
                        "z": t.z,
                        "vx": t.vx,
                        "vy": t.vy,
                        "rcs": t.rcs,
                    }
                    for t in self._targets
                ],
            }
            if self._deception_targets:
                snap["deception_targets"] = [
                    {
                        "name": t.name,
                        "x": t.x,
                        "y": t.y,
                        "z": t.z,
                        "vx": t.vx,
                        "vy": t.vy,
                        "rcs": t.rcs,
                    }
                    for t in self._deception_targets
                ]
            return snap

    # ------------------------------------------------------------------ #
    # 传输生命周期
    # ------------------------------------------------------------------ #
    def _open_transport(self) -> None:
        if self.transport == "tcp":
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.host, self.port))
            sock.listen(8)
            sock.setblocking(False)
            with self._io_lock:
                self._srv_sock = sock
            self.bound_port = int(sock.getsockname()[1])
        elif self.transport == "udp":
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.host, self.port))
            sock.setblocking(False)
            with self._io_lock:
                self._udp_sock = sock
            self.bound_port = int(sock.getsockname()[1])
        else:
            try:
                import serial
            except ImportError as exc:
                raise RuntimeError("Serial transport requires pyserial to be installed") from exc
            baud = self.port if self.port > 300 else 256000
            dev = serial.serial_for_url(self.host, baudrate=baud, timeout=0, write_timeout=0.2)
            with self._io_lock:
                self._serial_dev = dev
            self.bound_port = 0

    def _close_transport(self) -> None:
        with self._io_lock:
            clients = list(self._tcp_clients.keys())
            self._tcp_clients.clear()
            self._udp_peers.clear()
            srv_sock = self._srv_sock
            self._srv_sock = None
            udp_sock = self._udp_sock
            self._udp_sock = None
            serial_dev = self._serial_dev
            self._serial_dev = None
            self._serial_rx_buf.clear()

        for sock in clients:
            try:
                sock.close()
            except OSError as exc:
                LOG.debug("Client socket close ignored: %s", exc)

        for sock in (srv_sock, udp_sock):
            if sock is not None:
                try:
                    sock.close()
                except OSError as exc:
                    LOG.debug("Socket close ignored: %s", exc)

        if serial_dev is not None:
            try:
                serial_dev.close()
            except OSError as exc:
                LOG.debug("Serial close ignored: %s", exc)

    def _drop_tcp_client(self, sock: socket.socket) -> None:
        with self._io_lock:
            popped = self._tcp_clients.pop(sock, None)
        if popped is None:
            return
        try:
            sock.close()
        except OSError as exc:
            LOG.debug("Client socket close ignored: %s", exc)

    def _prune_bad_tcp_clients(self) -> None:
        bad: list[socket.socket] = []
        with self._io_lock:
            for sock in list(self._tcp_clients.keys()):
                try:
                    if sock.fileno() < 0:
                        bad.append(sock)
                        continue
                    select.select([sock], [], [], 0.0)
                except (OSError, ValueError):
                    bad.append(sock)
        for sock in bad:
            self._drop_tcp_client(sock)

    # ------------------------------------------------------------------ #
    # 主循环与 IO 调度
    # ------------------------------------------------------------------ #
    def _run_loop(self) -> None:
        last_mono = time.monotonic()
        next_tx = last_mono
        while not self._stop_ev.is_set():
            with self._lock:
                rate_hz = self._rate_hz
            interval = 1.0 / max(0.5, rate_hz)
            wait_s = min(0.02, max(0.001, next_tx - time.monotonic()))
            self._poll_io(wait_s)

            now = time.monotonic()
            if now < next_tx:
                continue
            dt = _clamp(now - last_mono, 0.0, 0.25)
            last_mono = now
            next_tx = (now + interval) if (now - next_tx > interval * 3.0) else (next_tx + interval)
            self._step_and_emit(dt)

    def _poll_io(self, timeout_s: float) -> None:
        if self.transport == "tcp":
            self._poll_tcp(timeout_s)
        elif self.transport == "udp":
            self._poll_udp(timeout_s)
        else:
            self._poll_serial(timeout_s)

    def _poll_tcp(self, timeout_s: float) -> None:
        with self._io_lock:
            srv_sock = self._srv_sock
            if srv_sock is None:
                return
            rlist: list[socket.socket] = [srv_sock, *self._tcp_clients.keys()]
        try:
            readable, _, _ = select.select(rlist, [], [], timeout_s)
        except (OSError, ValueError):
            if not self._stop_ev.is_set():
                self._prune_bad_tcp_clients()
                time.sleep(0.01)
            return

        for sock in readable:
            if sock is srv_sock:
                try:
                    conn, _addr = srv_sock.accept()
                except OSError:
                    continue
                conn.setblocking(False)
                with self._io_lock:
                    if self._srv_sock is srv_sock and not self._stop_ev.is_set():
                        self._tcp_clients[conn] = bytearray()
                        conn = None
                if conn is not None:
                    try:
                        conn.close()
                    except OSError as exc:
                        LOG.debug("Rejected client close ignored: %s", exc)
                continue

            try:
                chunk = sock.recv(4096)
            except BlockingIOError:
                continue
            except OSError:
                self._drop_tcp_client(sock)
                continue
            if not chunk:
                self._drop_tcp_client(sock)
                continue
            with self._io_lock:
                buf = self._tcp_clients.get(sock)
                if buf is None:
                    continue
                buf.extend(chunk)
                cmds = _extract_commands(buf, flush_incomplete_text=False)
                if len(buf) > _MAX_RX_BUF:
                    LOG.warning("TCP RX buffer exceeded %d bytes; trimming oldest data", _MAX_RX_BUF)
                    del buf[: len(buf) - _MAX_RX_BUF]
            for raw_cmd in cmds:
                self._handle_command(raw_cmd)

    def _poll_udp(self, timeout_s: float) -> None:
        with self._io_lock:
            udp_sock = self._udp_sock
        if udp_sock is None:
            return
        try:
            readable, _, _ = select.select([udp_sock], [], [], timeout_s)
        except (OSError, ValueError):
            if not self._stop_ev.is_set():
                time.sleep(0.01)
            return
        if not readable:
            return
        while not self._stop_ev.is_set():
            try:
                data, peer = udp_sock.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError:
                break
            with self._io_lock:
                if self._udp_sock is not udp_sock:
                    break
                self._udp_peers.add(peer)
            if data:
                for raw_cmd in _extract_commands(bytearray(data), flush_incomplete_text=True):
                    self._handle_command(raw_cmd)

    def _poll_serial(self, timeout_s: float) -> None:
        with self._io_lock:
            ser = self._serial_dev
            if ser is None:
                chunk = b""
                has_dev = False
            else:
                has_dev = True
                try:
                    waiting = getattr(ser, "in_waiting", 0)
                    chunk = ser.read(max(1, int(waiting))) if waiting else b""
                except OSError as exc:
                    LOG.warning("Serial read failed: %s", exc)
                    chunk = b""
            if chunk:
                self._serial_rx_buf.extend(chunk)
                cmds = _extract_commands(self._serial_rx_buf, flush_incomplete_text=False)
                if len(self._serial_rx_buf) > _MAX_RX_BUF:
                    LOG.warning("Serial RX buffer exceeded %d bytes; trimming oldest data", _MAX_RX_BUF)
                    del self._serial_rx_buf[: len(self._serial_rx_buf) - _MAX_RX_BUF]
            else:
                cmds = []
        if not has_dev or not chunk:
            time.sleep(timeout_s)
            return
        for raw_cmd in cmds:
            self._handle_command(raw_cmd)

    def _handle_command(self, raw_cmd: bytes) -> None:
        parsed = parse_host_command(raw_cmd)
        if parsed.get("error") or not parsed.get("cmd"):
            return
        cmd_upper = str(parsed["cmd"]).upper()
        params: dict[str, float] = parsed.get("params", {})
        args = [str(a).upper() for a in parsed.get("args", [])]
        kv: dict[str, str] = {str(k).lower(): str(v) for k, v in parsed.get("kv", {}).items()}

        def _as_bool(raw: object, default: bool) -> bool:
            if isinstance(raw, (int, float)):
                return float(raw) != 0.0
            tok = str(raw).strip().upper()
            if tok in ("1", "TRUE", "ON", "YES", "ENABLE", "ENABLED"):
                return True
            if tok in ("0", "FALSE", "OFF", "NO", "DISABLE", "DISABLED"):
                return False
            return default

        with self._lock:
            self._rx_cmds += 1
            if "gain" in params:
                self._gain = _clamp(float(params["gain"]), 0.01, 20.0)
            if "stc" in params:
                self._stc = _clamp(float(params["stc"]), 0.0, 1.0)
            if "ftc" in params:
                self._ftc = _clamp(float(params["ftc"]), 0.0, 1.0)
            if "range_max" in params:
                self._range_max = max(0.5, float(params["range_max"]))
            elif "range" in params:
                self._range_max = max(0.5, float(params["range"]))
            if "rate_hz" in params:
                self._rate_hz = _clamp(float(params["rate_hz"]), 0.5, 200.0)
            elif "rate" in params:
                self._rate_hz = _clamp(float(params["rate"]), 0.5, 200.0)
            if "backlash_deg" in params:
                self.backlash_deg = _clamp(float(params["backlash_deg"]), -15.0, 15.0)
            elif "backlash" in params:
                self.backlash_deg = _clamp(float(params["backlash"]), -15.0, 15.0)
            if "car_speed" in params:
                self.car_speed = max(0.0, min(30.0, float(params["car_speed"])))
            if "drop_rate" in params:
                self.drop_rate = _clamp(float(params["drop_rate"]), 0.0, 1.0)
            if "paused" in params:
                self._paused = bool(float(params["paused"]) != 0.0)
            elif cmd_upper == "SET" and len(args) >= 2:
                sub = args[0]
                if sub == "PAUSED":
                    self._paused = _as_bool(args[1], self._paused)
                elif sub in ("BACKLASH", "BACKLASH_DEG"):
                    try:
                        self.backlash_deg = _clamp(float(args[1]), -15.0, 15.0)
                    except ValueError:
                        pass
                elif sub == "CAR_SPEED":
                    try:
                        self.car_speed = max(0.0, min(30.0, float(args[1])))
                    except ValueError:
                        pass
                elif sub == "DROP_RATE":
                    try:
                        self.drop_rate = _clamp(float(args[1]), 0.0, 1.0)
                    except ValueError:
                        pass

            if cmd_upper == "SET" and ((args and args[0] == "PHYSICS") or any(
                k in params or k in kv
                for k in ("enabled", "swerling", "occlusion", "multipath", "rain", "rain_mmh", "noise", "noise_level", "sigma_r", "sigma_az")
            )):
                if "enabled" in kv:
                    self._physics_cfg.enabled = _as_bool(kv["enabled"], self._physics_cfg.enabled)
                elif len(args) >= 2 and args[0] == "PHYSICS":
                    self._physics_cfg.enabled = _as_bool(args[1], True)
                if "swerling" in params:
                    sc = int(params["swerling"])
                    if sc in (0, 1, 3):
                        self._physics_cfg.swerling_case = sc
                if "occlusion" in kv:
                    self._physics_cfg.occlusion = _as_bool(kv["occlusion"], self._physics_cfg.occlusion)
                if "multipath" in kv:
                    self._physics_cfg.multipath = _as_bool(kv["multipath"], self._physics_cfg.multipath)
                if "rain_mmh" in params or "rain" in params:
                    rval = float(params.get("rain_mmh", params.get("rain", 0.0)))
                    self._physics_cfg.rain_mmh = _clamp(rval, 0.0, 120.0)
                if "noise_level" in params or "noise" in params:
                    nval = float(params.get("noise_level", params.get("noise", 0.12)))
                    self._physics_cfg.noise_level = _clamp(nval, 0.0, 1.0)
                if "sigma_r" in params:
                    self._physics_cfg.sigma_r_m = _clamp(float(params["sigma_r"]), 0.0, 0.5)
                if "sigma_az" in params:
                    self._physics_cfg.sigma_az_deg = _clamp(float(params["sigma_az"]), 0.0, 3.0)

            elif cmd_upper == "INJECT":
                sub = args[0] if args else "TARGET"
                if sub == "TARGET":
                    tx = float(params.get("x", 0.5))
                    ty = float(params.get("y", min(self._range_max * 0.5, 4.5)))
                    tz = float(params.get("z", 0.6))
                    vx = float(params.get("vx", 0.0))
                    vy = float(params.get("vy", 0.45))
                    rcs = max(0.05, float(params.get("rcs", 0.95)))
                    tid = self._next_injected_tid
                    self._next_injected_tid += 1
                    self._injected_targets.append(
                        _SimTarget(f"INJ-{tid}", tid, tx, ty, tz, vx, vy, rcs)
                    )
                    if len(self._injected_targets) > 16:
                        self._injected_targets = self._injected_targets[-16:]
                elif sub == "CLUTTER":
                    cx = float(params.get("x", 0.0))
                    cy = float(params.get("y", min(self._range_max * 0.45, 3.2)))
                    rcs = max(0.1, float(params.get("rcs", 0.72)))
                    spread = _clamp(float(params.get("radius", 0.35)), 0.05, 2.0)
                    for dx, dy in ((0.0, 0.0), (-spread, 0.15 * spread), (spread, -0.1 * spread)):
                        self._injected_clutter.append((cx + dx, cy + dy, 0.0, rcs))
                    if len(self._injected_clutter) > 48:
                        self._injected_clutter = self._injected_clutter[-48:]
                elif sub == "FAULT":
                    kind = kv.get("kind", "crc_burst").strip().lower()
                    count = max(1, min(100, int(params.get("count", 5))))
                    if kind in ("crc", "crc_burst", "bad_crc"):
                        self._fault_crc_remaining += count
                    elif kind in ("drop", "drop_burst", "loss"):
                        self._fault_drop_remaining += count
                    elif kind in ("stall", "freeze"):
                        dur = _clamp(float(params.get("sec", 2.0)), 0.2, 15.0)
                        self._fault_stall_until = max(self._fault_stall_until, time.monotonic() + dur)

            elif cmd_upper == "CLEAR" and (not args or args[0] in ("INJECTED", "EVENTS", "ALL")):
                self._injected_targets.clear()
                self._injected_clutter.clear()
                self._fault_crc_remaining = 0
                self._fault_drop_remaining = 0
                self._fault_stall_until = 0.0

            if cmd_upper in ("PAUSE", "SENSORSTOP", "STOP"):
                self._paused = True
            elif cmd_upper in ("RESUME", "SENSORSTART", "START"):
                self._paused = False

    # ------------------------------------------------------------------ #
    # 物理推进与协议编码
    # ------------------------------------------------------------------ #
    def _step_and_emit(self, dt: float) -> None:
        if self.transport == "tcp" and self._world_t0 is None:
            with self._io_lock:
                has_clients = bool(self._tcp_clients)
            if not has_clients:
                return
        now = time.monotonic()
        with self._lock:
            paused = self._paused
            if paused or now < self._fault_stall_until:
                return
            if self._fault_drop_remaining > 0:
                self._fault_drop_remaining -= 1
                self._fault_injected_frames += 1
                self._advance_physics_locked(dt)
                self._frame_no += 1
                return
            self._advance_physics_locked(dt)
            self._frame_no += 1
            if self._replay_data:
                payload = self._next_replay_chunk_locked()
            else:
                payload = _PROTOCOL_ENCODERS[self.protocol](self)
            if self._fault_crc_remaining > 0 and len(payload) >= 16:
                self._fault_crc_remaining -= 1
                self._fault_injected_frames += 1
                if self.protocol == "ti_mmwave":
                    b = bytearray(payload)
                    b[15] ^= 0x55
                    payload = bytes(b)
                else:
                    payload = payload[:-2] + bytes((payload[-2] ^ 0xFF, payload[-1] ^ 0x5A))
            elif self._fault_crc_remaining > 0 and len(payload) >= 4:
                self._fault_crc_remaining -= 1
                self._fault_injected_frames += 1
                payload = payload[:-2] + bytes((payload[-2] ^ 0xFF, payload[-1] ^ 0x5A))
            drop_rate = self.drop_rate

        if not payload:
            return
        if drop_rate > 0.0 and self._rng.random() < drop_rate:
            return

        sent_ok = self._transmit_payload(payload)
        if sent_ok:
            with self._lock:
                self._tx_frames += 1
                self._tx_bytes += len(payload)

    def _sync_world_targets_locked(self, elapsed: float) -> None:
        self._sim_ts = elapsed
        bound = max(4.0, self._range_max * 0.85)
        is_omni = self.protocol in ("marine_spoke", "asterix_cat048", "adsb_beast")
        y_lo = -bound if is_omni else 0.8
        for tgt, (x0, y0, vx0, vy0) in zip(self._targets, self._t0_targets):
            tgt.x, tgt.vx = _bounce_axis(x0, vx0, -bound, bound, elapsed)
            tgt.y, tgt.vy = _bounce_axis(y0, vy0, y_lo, bound, elapsed)
        for tgt, (x0, y0, vx0, vy0) in zip(self._deception_targets, self._t0_deception):
            tgt.x, tgt.vx = _bounce_axis(x0, vx0, -bound, bound, elapsed)
            tgt.y, tgt.vy = _bounce_axis(y0, vy0, y_lo, bound, elapsed)

    def _advance_physics_locked(self, dt: float) -> None:
        if self._world_t0 is not None and self.car_speed <= 0.0:
            self._carrier_vx = 0.0
            self._carrier_vy = 0.0
            self._sync_world_targets_locked(max(0.0, time.monotonic() - self._world_t0))
        else:
            self._sim_ts += dt

            # 1. 小车自身运动（0° 为正前方 +Y，90° 为正右方 +X）
            if self.car_speed > 0.0:
                turn_dps = 12.0
                self._carrier_yaw_deg = (self._carrier_yaw_deg + turn_dps * dt) % 360.0
                yaw_rad = math.radians(self._carrier_yaw_deg)
                self._carrier_vx = self.car_speed * math.sin(yaw_rad)
                self._carrier_vy = self.car_speed * math.cos(yaw_rad)
                self._carrier_x += self._carrier_vx * dt
                self._carrier_y += self._carrier_vy * dt
            else:
                self._carrier_vx = 0.0
                self._carrier_vy = 0.0

            # 2. 运动目标与单站欺骗假目标推进与边界反射
            bound = max(4.0, self._range_max * 0.85)
            is_omni = self.protocol in ("marine_spoke", "asterix_cat048", "adsb_beast")
            for tgt in (*self._targets, *self._deception_targets, *self._injected_targets):
                tgt.x += tgt.vx * dt
                tgt.y += tgt.vy * dt
                if abs(tgt.x - self._carrier_x) > bound:
                    tgt.vx = -tgt.vx
                    tgt.x = self._carrier_x + math.copysign(bound, tgt.x - self._carrier_x)
                if is_omni:
                    if abs(tgt.y - self._carrier_y) > bound:
                        tgt.vy = -tgt.vy
                        tgt.y = self._carrier_y + math.copysign(bound, tgt.y - self._carrier_y)
                else:
                    if (tgt.y - self._carrier_y) < 0.8 or (tgt.y - self._carrier_y) > bound:
                        tgt.vy = -tgt.vy
                        tgt.y = _clamp(tgt.y, self._carrier_y + 0.8, self._carrier_y + bound)

        if self._world_t0 is not None and self.car_speed <= 0.0 and self._injected_targets:
            bound = max(4.0, self._range_max * 0.85)
            is_omni = self.protocol in ("marine_spoke", "asterix_cat048", "adsb_beast")
            for tgt in self._injected_targets:
                tgt.x += tgt.vx * dt
                tgt.y += tgt.vy * dt
                if abs(tgt.x - self._carrier_x) > bound:
                    tgt.vx = -tgt.vx
                    tgt.x = self._carrier_x + math.copysign(bound, tgt.x - self._carrier_x)
                if is_omni:
                    if abs(tgt.y - self._carrier_y) > bound:
                        tgt.vy = -tgt.vy
                        tgt.y = self._carrier_y + math.copysign(bound, tgt.y - self._carrier_y)
                elif (tgt.y - self._carrier_y) < 0.8 or (tgt.y - self._carrier_y) > bound:
                    tgt.vy = -tgt.vy
                    tgt.y = _clamp(tgt.y, self._carrier_y + 0.8, self._carrier_y + bound)

        # 3. 舵机往复扫掠（-60° ~ +60°）与全向旋转雷达推进
        next_az = self._servo_az_deg + self._servo_dir * 6.0
        if next_az >= 60.0:
            self._servo_az_deg = 60.0
            self._servo_dir = -1
        elif next_az <= -60.0:
            self._servo_az_deg = -60.0
            self._servo_dir = 1
        else:
            self._servo_az_deg = next_az

        self._ld19_az_deg = (self._ld19_az_deg + 36.0) % 360.0
        self._marine_az_deg = (self._marine_az_deg + 36.0) % 360.0

    def _body_scatterers_locked(self) -> list[tuple[int, float, float, float, float, float, float, bool]]:
        """将世界坐标目标与静态杂波变换至本车体坐标系（需在锁内调用）。

        当开启 ``realistic_physics`` 时叠加视线遮挡阴影、二跳多径鬼影、
        量测高斯噪声与接收机热噪虚警点。
        返回元组列表：(tid, bx, by, bz, bvx, bvy, rcs, is_clutter)
        """
        yaw_rad = math.radians(self._carrier_yaw_deg)
        cy_cos = math.cos(yaw_rad)
        cy_sin = math.sin(yaw_rad)
        cfg = self._physics_cfg

        body_clutter: list[tuple[int, float, float, float, float, float, float, bool]] = []
        body_walls: list[tuple[float, float, float, float]] = []
        for idx, (wx, wy, wz, rcs) in enumerate((*self._wall_clutter, *self._injected_clutter), start=101):
            dx = wx - self._carrier_x
            dy = wy - self._carrier_y
            bx = dx * cy_cos - dy * cy_sin
            by = dx * cy_sin + dy * cy_cos
            if cfg.enabled:
                bx, by = apply_sensor_noise(bx, by, cfg, self._rng)
            bvx = -self._carrier_vx * cy_cos + self._carrier_vy * cy_sin
            bvy = -self._carrier_vx * cy_sin - self._carrier_vy * cy_cos
            body_clutter.append((idx, bx, by, wz, bvx, bvy, rcs, True))
            body_walls.append((bx, by, wz, rcs))

        body_targets: list[tuple[int, float, float, float, float, float, float]] = []
        for tgt in (*self._targets, *self._deception_targets, *self._injected_targets):
            dx = tgt.x - self._carrier_x
            dy = tgt.y - self._carrier_y
            bx = dx * cy_cos - dy * cy_sin
            by = dx * cy_sin + dy * cy_cos
            rvx = tgt.vx - self._carrier_vx
            rvy = tgt.vy - self._carrier_vy
            bvx = rvx * cy_cos - rvy * cy_sin
            bvy = rvx * cy_sin + rvy * cy_cos
            eff_rcs = tgt.rcs
            if cfg.enabled:
                if cfg.occlusion and ray_occluded_by_walls(bx, by, body_walls, obstacle_radius=0.45):
                    eff_rcs = tgt.rcs * 0.06
                bx, by = apply_sensor_noise(bx, by, cfg, self._rng)
            body_targets.append((tgt.tid, bx, by, tgt.z, bvx, bvy, eff_rcs))

        out: list[tuple[int, float, float, float, float, float, float, bool]] = [
            (tid, bx, by, bz, bvx, bvy, rcs, False)
            for tid, bx, by, bz, bvx, bvy, rcs in body_targets
        ]
        out.extend(body_clutter)

        if cfg.enabled:
            if cfg.multipath:
                for gid, gx, gy, gz, gvx, gvy, grcs in multipath_ghost_scatterers(
                    body_targets, body_walls, self._range_max, max_ghosts=6
                ):
                    out.append((gid, gx, gy, gz, gvx, gvy, grcs, True))
            fov = (
                360.0
                if self.protocol in ("ld19", "marine_spoke", "asterix_cat048", "adsb_beast")
                else 120.0
            )
            for fa_idx, (fx, fy, fsnr) in enumerate(
                sample_thermal_false_alarms(0.4, self._range_max, fov, cfg, self._rng),
                start=981,
            ):
                out.append((fa_idx, fx, fy, 0.0, 0.0, 0.0, fsnr, True))

        return out

    def _effective_energy_locked(self, r_m: float, rcs: float, is_clutter: bool) -> float:
        phys_rcs = (
            radar_eq_swerling_energy(
                r_m,
                rcs,
                self._range_max,
                self._physics_cfg,
                self._rng,
                is_clutter=is_clutter,
            )
            if self._physics_cfg.enabled
            else rcs
        )
        stc_factor = max(0.05, 1.0 - self._stc * math.exp(-r_m / 2.5))
        ftc_factor = max(0.05, 1.0 - 0.8 * self._ftc) if is_clutter else max(0.2, 1.0 - 0.25 * self._ftc)
        return phys_rcs * self._gain * stc_factor * ftc_factor

    def _next_replay_chunk_locked(self) -> bytes:
        data = self._replay_data
        if not data:
            return b""
        step = min(128, max(16, len(data) // 20))
        end = self._replay_off + step
        if end <= len(data):
            chunk = data[self._replay_off:end]
            self._replay_off = 0 if end == len(data) else end
            return chunk
        part1 = data[self._replay_off:]
        rem = step - len(part1)
        part2 = data[:rem]
        self._replay_off = rem % len(data)
        return part1 + part2

    def _encode_ti_mmwave_locked(self) -> bytes:
        scatterers = self._body_scatterers_locked()
        points: list[tuple[float, float, float, float, float]] = []
        tracks: list[tuple[int, float, float, float, float, float, float]] = []
        rp = [0.05 * self._gain] * 32

        for tid, bx, by, bz, bvx, bvy, rcs, is_clutter in scatterers:
            r_m = math.hypot(bx, by)
            if r_m < 0.1 or r_m > self._range_max:
                continue
            energy = self._effective_energy_locked(r_m, rcs, is_clutter)
            if energy < 0.05:
                continue
            dop = (bvx * bx + bvy * by) / r_m
            snr_db = _clamp(18.0 * energy, 1.0, 45.0)
            points.append((bx, by, bz, dop, snr_db))
            rp_bin = min(31, max(0, int((r_m / self._range_max) * 32)))
            rp[rp_bin] = max(rp[rp_bin], energy)
            if not is_clutter:
                tracks.append((tid, bx, by, bz, bvx, bvy, 0.0))

        return encode_ti_tlv_packet(
            frame_no=self._frame_no,
            points=points,
            range_profile=rp,
            tracks=tracks,
        )

    def _encode_ld2450_locked(self) -> bytes:
        scatterers = self._body_scatterers_locked()
        slots: list[tuple[int, int, int, int]] = []
        for _tid, bx, by, _bz, bvx, bvy, rcs, is_clutter in scatterers:
            if is_clutter or len(slots) >= 3:
                continue
            r_m = math.hypot(bx, by)
            if r_m < 0.1 or r_m > self._range_max:
                continue
            if self._effective_energy_locked(r_m, rcs, False) < 0.08:
                continue
            radial_out = (bvx * bx + bvy * by) / r_m
            speed_cms = int(round(-radial_out * 100.0))
            slots.append((int(round(bx * 1000.0)), int(round(by * 1000.0)), speed_cms, 300))
        return encode_ld2450_frame(slots)

    def _encode_ld19_locked(self) -> bytes:
        scatterers = self._body_scatterers_locked()
        circles = [
            (bx, by, 0.35)
            for _tid, bx, by, _bz, _bvx, _bvy, _rcs, _ic in scatterers
            if math.hypot(bx, by) <= self._range_max
        ]
        ts_ms = int(self._sim_ts * 1000.0) & 0xFFFFFFFF
        packets: list[bytes] = []
        base_az = (self._ld19_az_deg - 36.0) % 360.0
        for sector in range(3):
            start_deg = (base_az + sector * 12.0) % 360.0
            end_deg = (start_deg + 11.0) % 360.0
            ranges_m: list[float] = []
            for i in range(12):
                ang_rad = math.radians((start_deg + i) % 360.0)
                sin_a, cos_a = math.sin(ang_rad), math.cos(ang_rad)
                best_r = self._range_max
                if cos_a > 0.1:
                    wall_r = 5.5 / cos_a
                    if 0.1 < wall_r < best_r:
                        best_r = wall_r
                for cx, cy, rad in circles:
                    hit = _ray_circle_hit(sin_a, cos_a, cx, cy, rad)
                    if hit is not None and hit < best_r:
                        best_r = hit
                ranges_m.append(best_r)
            packets.append(encode_ld19_packet(start_deg, end_deg, ranges_m, speed_dps=2160, ts_ms=ts_ms))
        return b"".join(packets)

    def _encode_mcu_servo_locked(self) -> bytes:
        true_az = self._servo_az_deg
        reported_az = true_az - self.backlash_deg if self._servo_dir < 0 else true_az
        ts_ms = int(self._sim_ts * 1000.0) & 0xFFFFFFFF

        samples: list[tuple[float, float]] = []
        for _tid, bx, by, _bz, _bvx, _bvy, rcs, is_clutter in self._body_scatterers_locked():
            r_m = math.hypot(bx, by)
            if r_m < 0.1 or r_m > self._range_max:
                continue
            az = math.degrees(math.atan2(bx, by))
            d_az = abs((az - true_az + 180.0) % 360.0 - 180.0)
            if d_az > 6.0:
                continue
            beam_gain = math.exp(-0.5 * (d_az / 2.5) ** 2)
            energy = self._effective_energy_locked(r_m, rcs, is_clutter) * beam_gain
            if energy >= 0.02:
                samples.append((r_m, min(1.0, energy)))

        samples.sort(key=lambda item: item[0])
        return encode_mcu_polar_frame(ts_ms, reported_az, self._servo_dir, samples[:255])

    def _encode_mcu_car_locked(self) -> bytes:
        ts_ms = int(self._sim_ts * 1000.0) & 0xFFFFFFFF
        yaw_rad = math.radians(self._carrier_yaw_deg)
        cy_cos = math.cos(yaw_rad)
        cy_sin = math.sin(yaw_rad)
        body_vx = self._carrier_vx * cy_cos - self._carrier_vy * cy_sin
        body_vy = self._carrier_vx * cy_sin + self._carrier_vy * cy_cos
        pose = encode_car_pose_frame(
            ts_ms,
            self._carrier_x,
            self._carrier_y,
            self._carrier_yaw_deg,
            body_vx,
            body_vy,
        )
        polar = self._encode_mcu_servo_locked()
        return pose + polar

    def _encode_marine_spoke_locked(self) -> bytes:
        n_spokes = 18
        n_bins = 512
        range_max = max(10.0, self._range_max)
        dr = range_max / float(n_bins - 1)
        sigma_r = max(0.9, range_max * 0.01)
        inv_2sr2 = 0.5 / (sigma_r * sigma_r)
        scatterers = self._body_scatterers_locked()

        sea_max_bin = min(n_bins, max(2, int(16.0 / dr)))
        gain_scale = min(1.5, max(0.1, self._gain))
        stc_scale = max(0.05, 1.0 - self._stc)
        base_az = (self._marine_az_deg - 36.0) % 360.0
        spokes: list[tuple[float, list[float]]] = []

        for idx in range(n_spokes):
            az_deg = (base_az + idx * 2.0) % 360.0
            echoes = [0.0] * n_bins
            for b in range(1, sea_max_bin):
                r_b = b * dr
                sea = 0.14 * math.exp(-r_b / 9.0) * (0.5 + 0.5 * self._rng.random()) * gain_scale * stc_scale
                if sea > echoes[b]:
                    echoes[b] = min(0.26, sea)

            for _tid, bx, by, _bz, _bvx, _bvy, rcs, is_clutter in scatterers:
                r_m = math.hypot(bx, by)
                if r_m < 2.0 or r_m > range_max:
                    continue
                t_az = math.degrees(math.atan2(bx, by)) % 360.0
                d_az = abs((t_az - az_deg + 180.0) % 360.0 - 180.0)
                if d_az > 6.5:
                    continue
                beam_gain = math.exp(-0.5 * (d_az / 2.2) ** 2)
                energy = min(1.0, self._effective_energy_locked(r_m, rcs, is_clutter) * beam_gain)
                if energy < 0.05:
                    continue
                c_bin = int(round(r_m / dr))
                span = max(3, int(math.ceil(3.5 * sigma_r / dr)))
                b0 = max(1, c_bin - span)
                b1 = min(n_bins - 1, c_bin + span)
                for b in range(b0, b1 + 1):
                    d_r = b * dr - r_m
                    val = energy * math.exp(-(d_r * d_r) * inv_2sr2)
                    if val > echoes[b]:
                        echoes[b] = val

            spokes.append((az_deg, echoes))

        scan_start = self._marine_scan_no
        self._marine_scan_no = (self._marine_scan_no + n_spokes) & 0xFFFF
        return encode_navico_spoke_packet(
            spokes,
            range_m=range_max,
            heading_deg=self._carrier_yaw_deg,
            scan_start=scan_start,
        )

    def _encode_asterix_cat048_locked(self) -> bytes:
        name_by_tid = {t.tid: t.name for t in self._targets}
        records: list[dict] = []
        for tid, bx, by, bz, bvx, bvy, _rcs, is_clutter in self._body_scatterers_locked():
            if is_clutter:
                continue
            r_m = math.hypot(bx, by)
            if r_m < 1.0 or r_m > self._range_max:
                continue
            records.append(
                {
                    "tod_s": self._sim_ts,
                    "x": bx,
                    "y": by,
                    "z": bz,
                    "vx": bvx,
                    "vy": bvy,
                    "tid": tid,
                    "icao": f"{0x780A00 + tid:06X}",
                    "callsign": name_by_tid.get(tid, f"FLT{tid:03d}"),
                    "mode3a": f"{(0o1200 + (tid % 100)):04o}",
                }
            )
        return encode_asterix_cat048_block(records, sac=1, sic=2) if records else b""

    def _encode_adsb_beast_locked(self) -> bytes:
        name_by_tid = {t.tid: t.name for t in self._targets}
        odd_flag = self._frame_no & 1
        chunks: list[bytes] = []
        for tid, bx, by, bz, bvx, bvy, _rcs, is_clutter in self._body_scatterers_locked():
            if is_clutter:
                continue
            r_m = math.hypot(bx, by)
            if r_m < 1.0 or r_m > self._range_max:
                continue
            lat, lon, alt_m = enu_to_geodetic(bx, by, bz, 39.9, 116.4, 0.0)
            alt_ft = alt_m / 0.3048
            speed_kn = math.hypot(bvx, bvy) / (1852.0 / 3600.0)
            track_deg = math.degrees(math.atan2(bvx, bvy)) % 360.0
            chunks.append(
                encode_adsb_beast_frame(
                    icao_hex=f"{0x780A00 + tid:06X}",
                    lat=lat,
                    lon=lon,
                    alt_ft=alt_ft,
                    speed_kn=speed_kn,
                    track_deg=track_deg,
                    callsign=name_by_tid.get(tid, f"FLT{tid:03d}"),
                    vr_fpm=0.0,
                    even_odd=odd_flag,
                )
            )
        return b"".join(chunks)

    def _encode_raw_adc_locked(self) -> bytes:
        cfg = FmcwConfig(
            fc_hz=77.0e9,
            slope_hz_per_s=30.0e12,
            fs_hz=4.0e6,
            chirp_interval_s=60.0e-6,
            n_adc=64,
            n_chirp=32,
            n_rx=4,
            fov_deg=120.0,
        )
        sim_targets: list[Target] = []
        has_clutter = False
        for _tid, bx, by, bz, bvx, bvy, rcs, is_clutter in self._body_scatterers_locked():
            if is_clutter:
                has_clutter = True
                continue
            sim_targets.append(
                Target(
                    x=bx,
                    y=by,
                    z=bz,
                    vx=bvx,
                    vy=bvy,
                    snr=max(0.25, min(1.5, float(rcs) * self._gain)),
                )
            )
        noise = 0.035 + (self._physics_cfg.noise_level * 0.25 if self._physics_cfg.enabled else 0.0)
        cube = synthesize_iq_cube(
            cfg,
            sim_targets,
            snr_noise=noise,
            clutter_amp=0.55 if has_clutter else 0.0,
        )
        return encode_raw_adc_frame(
            cube,
            fc_hz=cfg.fc_hz,
            slope_hz_per_s=cfg.slope_hz_per_s,
            fs_hz=cfg.fs_hz,
            chirp_interval_s=cfg.chirp_interval_s,
            seq=self._frame_no,
        )

    def _split_chunks(self, payload: bytes) -> list[bytes]:
        if not self.chunk_jitter or len(payload) <= 4:
            return [payload]
        chunks: list[bytes] = []
        off = 0
        while off < len(payload):
            step = self._rng.randint(2, max(2, min(11, len(payload) - off)))
            chunks.append(payload[off: off + step])
            off += step
        return chunks

    def _transmit_payload(self, payload: bytes) -> bool:
        chunks = self._split_chunks(payload)
        sent_any = False

        if self.transport == "tcp":
            with self._io_lock:
                clients = list(self._tcp_clients.keys())
            if not clients:
                return False
            for sock in clients:
                ok_client = True
                for part in chunks:
                    if not _send_all_nonblocking(sock, part, timeout_s=0.2):
                        ok_client = False
                        break
                    if len(chunks) > 1:
                        time.sleep(0.0005)
                if ok_client:
                    sent_any = True
                else:
                    self._drop_tcp_client(sock)
            return sent_any

        if self.transport == "udp":
            with self._io_lock:
                udp_sock = self._udp_sock
                peers = list(self._udp_peers)
            if udp_sock is None or not peers:
                return False
            for peer in peers:
                try:
                    for part in chunks:
                        udp_sock.sendto(part, peer)
                    sent_any = True
                except OSError as exc:
                    LOG.debug("UDP sendto %s failed (evicting peer): %s", peer, exc)
                    with self._io_lock:
                        self._udp_peers.discard(peer)
            return sent_any

        with self._io_lock:
            ser = self._serial_dev
            if ser is None:
                return False
            try:
                for part in chunks:
                    ser.write(part)
                    if len(chunks) > 1:
                        time.sleep(0.0005)
                ser.flush()
                return True
            except OSError as exc:
                LOG.warning("Serial write failed: %s", exc)
                return False


_PROTOCOL_ENCODERS: dict[str, Callable[[HardwareSimServer], bytes]] = {
    "ti_mmwave": HardwareSimServer._encode_ti_mmwave_locked,
    "ld2450": HardwareSimServer._encode_ld2450_locked,
    "ld19": HardwareSimServer._encode_ld19_locked,
    "mcu_servo": HardwareSimServer._encode_mcu_servo_locked,
    "mcu_car": HardwareSimServer._encode_mcu_car_locked,
    "marine_spoke": HardwareSimServer._encode_marine_spoke_locked,
    "asterix_cat048": HardwareSimServer._encode_asterix_cat048_locked,
    "adsb_beast": HardwareSimServer._encode_adsb_beast_locked,
    "ew_deception": HardwareSimServer._encode_ti_mmwave_locked,
    "raw_adc": HardwareSimServer._encode_raw_adc_locked,
}


def _build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Lookout 独立外部虚拟硬件与场景发包台")
    p.add_argument("--protocol", default="mcu_servo", choices=sorted(_PROTOCOL_ENCODERS))
    p.add_argument("--transport", default="tcp", choices=list(_SUPPORTED_TRANSPORTS))
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=9100)
    p.add_argument("--rate", type=float, default=20.0, dest="rate_hz")
    p.add_argument("--backlash-deg", type=float, default=0.0)
    p.add_argument("--car-speed", type=float, default=0.0)
    p.add_argument("--replay", default=None, dest="replay_file")
    p.add_argument("--drop-rate", type=float, default=0.0)
    p.add_argument("--chunk-jitter", action="store_true")
    p.add_argument("--realistic", action="store_true", help="启用 R^-4/Swerling/遮挡/多径真实雷达物理")
    p.add_argument("--rain-mmh", type=float, default=0.0)
    p.add_argument("--noise-level", type=float, default=0.12)
    p.add_argument("--swerling", type=int, default=1, choices=(0, 1, 3))
    return p


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if stream is not None and hasattr(stream, "reconfigure"):
            try:
                stream.reconfigure(encoding="utf-8", errors="replace")
            except (AttributeError, OSError, ValueError) as exc:
                LOG.debug("Stream reconfigure skipped: %s", exc)

    args = _build_arg_parser().parse_args(argv)
    srv = HardwareSimServer(
        protocol=args.protocol,
        transport=args.transport,
        host=args.host,
        port=args.port,
        rate_hz=args.rate_hz,
        chunk_jitter=args.chunk_jitter,
        drop_rate=args.drop_rate,
        backlash_deg=args.backlash_deg,
        car_speed=args.car_speed,
        replay_file=args.replay_file,
        realistic_physics=args.realistic,
        rain_mmh=args.rain_mmh,
        noise_level=args.noise_level,
        swerling_case=args.swerling,
    )
    stop_flag = threading.Event()

    def _on_signal(_signum, _frame) -> None:
        stop_flag.set()

    for sig_name in ("SIGINT", "SIGTERM"):
        sig = getattr(signal, sig_name, None)
        if sig is not None:
            try:
                signal.signal(sig, _on_signal)
            except (ValueError, OSError):
                pass

    srv.start()
    ep = f"{args.transport}://{args.host}:{srv.bound_port}" if args.transport != "serial" else f"serial://{args.host}"
    print(f"LISTENING {ep} protocol={args.protocol}", flush=True)
    try:
        while not stop_flag.is_set():
            stop_flag.wait(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        srv.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
