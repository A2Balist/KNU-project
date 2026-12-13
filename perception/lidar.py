"""상단 라이다 (YDLIDAR X4 PRO) 읽기 — 설계 문서의 라이다 노드(P-03 스캔 수신, P-04 장애물 점 추출) 역할.

라이다는 차 위에 달려 있어 '라이다 높이만큼 키가 큰' 물체만 보인다 (2D 라이다: 수평면 하나만 잼).
여기서는 스캔을 받아 차량 좌표계 점(m, X 전방 / Y 왼쪽 +)으로 바꿔 주기만 하고,
지도에 넣는 일은 판단(parking_nav.lidar_map)이 한다. 초음파 코드는 건드리지 않는다.

통신 (X4 PRO 개발 매뉴얼):
  - 128000 bps, 라이다 → 파이 한 방향. 전원이 들어오면 알아서 돌며 스캔을 보냄.
  - 패킷: PH(0x55AA, 바이트 순서 AA 55) CT LSN FSA LSA CS Si×LSN, 16비트 값은 모두 리틀엔디언.
    CT bit0 = 1이면 한 바퀴 시작 패킷. 거리 = Si >> 2 (mm), Si 하위 2비트 = 간섭 표시.
    각도 = (FSA >> 1) / 64 (deg, 시계방향), 중간 점은 FSA~LSA를 고르게 나눔, 거리별 보정각 더함.
    CS = 16비트 단위 XOR.

사용 (판단 run_hw --lidar 가 아래처럼 씀):
    lid = Lidar(load_config()); lid.start()
    scans = lid.read_obstacle_scans()   # 차가 멈춘 뒤 새로 돈 바퀴들, 바퀴마다 [(x, y), ...] (m)
    lid.close()
"""

from __future__ import annotations

import glob
import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
LIDAR_CONFIG_PATH = HERE / "lidar.yaml"

HEADER = b"\xaa\x55"
HEADER_LEN = 10                   # PH(2) CT(1) LSN(1) FSA(2) LSA(2) CS(2)
BAUDS_TO_TRY = (128000, 115200, 230400)


# --------------------------------------------------------------------------- 설정

@dataclass
class LidarConfig:
    port: str = "auto"
    baud: int = 128000
    mount_x_m: float = 0.0
    mount_y_m: float = 0.0
    yaw_deg: float | None = None          # None = 방향 보정 전 (지도에 쓰지 않음)
    clockwise: bool = True
    min_range_m: float = 0.12
    max_range_m: float = 1.5
    self_box_m: tuple[float, float, float, float] = (-0.15, 0.18, -0.11, 0.11)
    drop_flags: tuple[int, ...] = (2, 3)
    scans: int = 2
    min_scans: int = 2
    timeout_s: float = 1.5


def load_config(path: str | Path = LIDAR_CONFIG_PATH) -> LidarConfig:
    import yaml

    with open(path, "r", encoding="utf-8") as f:
        c = yaml.safe_load(f) or {}
    m = c.get("mount") or {}
    yaw = m.get("yaw_deg")
    return LidarConfig(
        port=str(c.get("port", "auto")),
        baud=int(c.get("baud", 128000)),
        mount_x_m=float(m.get("x_m", 0.0)),
        mount_y_m=float(m.get("y_m", 0.0)),
        yaw_deg=None if yaw is None else float(yaw),
        clockwise=bool(c.get("clockwise", True)),
        min_range_m=float(c.get("min_range_m", 0.12)),
        max_range_m=float(c.get("max_range_m", 1.5)),
        self_box_m=tuple(float(v) for v in c.get("self_box_m", (-0.15, 0.18, -0.11, 0.11))),
        drop_flags=tuple(int(v) for v in c.get("drop_flags", (2, 3))),
        scans=max(1, int(c.get("scans", 2))),
        min_scans=max(1, int(c.get("min_scans", 2))),
        timeout_s=float(c.get("timeout_s", 1.5)),
    )


def find_port() -> str | None:
    """라이다 USB 포트. CP2102(Silicon Labs)를 by-id 이름으로 찾는다 (Mega의 CH340은 고르지 않음)."""
    byid = sorted(glob.glob("/dev/serial/by-id/*"))
    for p in byid:
        name = os.path.basename(p).lower()
        if "silicon_labs" in name or "cp210" in name:
            return p
    return None


# --------------------------------------------------------------------------- 패킷 해석

def angle_correction_deg(dist_mm: float) -> float:
    """X4 PRO 거리별 보정각 (매뉴얼 식). 거리 0(무효)은 0."""
    if dist_mm <= 0:
        return 0.0
    return math.degrees(math.atan(21.8 * (155.3 - dist_mm) / (155.3 * dist_mm)))


@dataclass
class Packet:
    start: bool                    # 한 바퀴 시작 패킷
    freq_hz: float | None          # 시작 패킷이면 회전 속도 (CT[7:1] / 10)
    angles: np.ndarray             # deg, 라이다 기준 (보정 후, 0~360)
    dists: np.ndarray              # mm (0 = 무효)
    flags: np.ndarray              # 간섭 표시 0~3


def _checksum(buf: bytes | bytearray, n_samples: int) -> int:
    words = np.frombuffer(bytes(buf[:HEADER_LEN + 2 * n_samples]), dtype="<u2")
    # words: [PH, CT|LSN<<8, FSA, LSA, CS, S1..Sn] → CS 자리를 빼고 XOR
    cs = 0
    for i, w in enumerate(words):
        if i != 4:
            cs ^= int(w)
    return cs


def decode_packet(buf: bytes | bytearray) -> Packet | None:
    """buf 맨 앞이 완전한 패킷이라고 보고 해석. 검사합이 틀리면 None."""
    ct, lsn = buf[2], buf[3]
    fsa = buf[4] | (buf[5] << 8)
    lsa = buf[6] | (buf[7] << 8)
    cs = buf[8] | (buf[9] << 8)
    if _checksum(buf, lsn) != cs:
        return None
    s = np.frombuffer(bytes(buf[HEADER_LEN:HEADER_LEN + 2 * lsn]), dtype="<u2").astype(np.int64)
    dists = (s >> 2).astype(np.float64)
    flags = (s & 0x3).astype(np.int64)
    a0 = (fsa >> 1) / 64.0
    a1 = (lsa >> 1) / 64.0
    diff = (a1 - a0) % 360.0
    if lsn > 1:
        ang = a0 + diff * np.arange(lsn) / (lsn - 1)
    else:
        ang = np.array([a0])
    corr = np.zeros(lsn)
    ok = dists > 0
    corr[ok] = np.degrees(np.arctan(21.8 * (155.3 - dists[ok]) / (155.3 * dists[ok])))
    ang = (ang + corr) % 360.0
    start = bool(ct & 0x01)
    freq = ((ct >> 1) / 10.0) if start else None
    return Packet(start, freq, ang, dists, flags)


class PacketParser:
    """바이트 흐름 → 패킷. 헤더를 찾고 검사합이 틀리면 1바이트 밀어서 다시 맞춘다."""

    def __init__(self):
        self.buf = bytearray()
        self.ok = 0
        self.bad = 0

    def feed(self, data: bytes) -> list[Packet]:
        self.buf += data
        out: list[Packet] = []
        while True:
            i = self.buf.find(HEADER)
            if i < 0:
                del self.buf[:-1]                        # 마지막 0xAA는 다음 헤더 앞부분일 수 있음
                return out
            if i:
                del self.buf[:i]
            if len(self.buf) < HEADER_LEN:
                return out
            lsn = self.buf[3]
            if lsn == 0:
                self.bad += 1
                del self.buf[:2]
                continue
            need = HEADER_LEN + 2 * lsn
            if len(self.buf) < need:
                return out
            pkt = decode_packet(self.buf)
            if pkt is None:
                self.bad += 1
                del self.buf[:2]                         # 가짜 헤더 → 그 뒤에서 다시 찾음
                continue
            self.ok += 1
            out.append(pkt)
            del self.buf[:need]


# --------------------------------------------------------------------------- 한 바퀴 모으기

@dataclass
class Scan:
    t_start: float                                       # 이 바퀴 첫 패킷을 받은 시각 (monotonic)
    t_end: float
    angles: np.ndarray                                   # deg (라이다 기준)
    dists: np.ndarray                                    # mm
    flags: np.ndarray
    freq_hz: float | None = None


class ScanAssembler:
    """패킷을 한 바퀴 단위로 묶는다. 시작 패킷(CT bit0) 또는 각도가 360→0으로 넘어갈 때 끊는다."""

    def __init__(self):
        self._parts: list[Packet] = []
        self._t0: float | None = None
        self._t1: float = 0.0
        self._last_angle: float | None = None
        self._freq: float | None = None

    def add(self, pkt: Packet, t: float) -> Scan | None:
        done = None
        wrap = (
            self._last_angle is not None
            and len(pkt.angles)
            and pkt.angles[0] < self._last_angle - 180.0
        )
        if (pkt.start or wrap) and self._parts:
            done = Scan(
                self._t0, self._t1,
                np.concatenate([p.angles for p in self._parts]),
                np.concatenate([p.dists for p in self._parts]),
                np.concatenate([p.flags for p in self._parts]),
                self._freq,
            )
            self._parts = []
            self._t0 = None
        if pkt.start:
            self._freq = pkt.freq_hz
        if self._t0 is None:
            self._t0 = t
        self._t1 = t
        self._parts.append(pkt)
        if len(pkt.angles):
            self._last_angle = float(pkt.angles[-1])
        return done


# --------------------------------------------------------------------------- 좌표 변환

def scan_to_vehicle(scan: Scan, cfg: LidarConfig, keep_self: bool = False) -> np.ndarray:
    """한 바퀴 → 차량 좌표계 점 (k, 2) m. 거리 범위·간섭 표시·차체 영역 밖 점만 남김."""
    if cfg.yaw_deg is None:
        raise RuntimeError("라이다 방향(mount.yaw_deg)이 비어 있음: lidar_diag.py --write로 먼저 구하세요")
    d = scan.dists / 1000.0
    ok = (d >= cfg.min_range_m) & (d <= cfg.max_range_m)
    if cfg.drop_flags:
        ok &= ~np.isin(scan.flags, cfg.drop_flags)
    a = scan.angles[ok]
    d = d[ok]
    va = np.radians(cfg.yaw_deg - a if cfg.clockwise else cfg.yaw_deg + a)
    x = cfg.mount_x_m + d * np.cos(va)
    y = cfg.mount_y_m + d * np.sin(va)
    pts = np.stack([x, y], axis=1)
    if not keep_self:
        x0, x1, y0, y1 = cfg.self_box_m
        inside = (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
        pts = pts[~inside]
    return pts


# --------------------------------------------------------------------------- 장치

class Lidar:
    """시리얼을 백그라운드 스레드로 계속 읽어 최근 바퀴를 보관한다."""

    def __init__(self, cfg: LidarConfig, log=print, serial_factory=None):
        self.cfg = cfg
        self.log = log
        self._serial_factory = serial_factory      # 시험용 (기본: pyserial)
        self.ser = None
        self.port: str | None = None
        self.parser = PacketParser()
        self._asm = ScanAssembler()
        self._scans: deque[Scan] = deque(maxlen=30)
        self._cv = threading.Condition()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.error: str | None = None

    # --- 열기 ----------------------------------------------------------------
    def _open(self, port: str, baud: int):
        if self._serial_factory is not None:
            return self._serial_factory(port, baud)
        try:
            import serial  # pyserial
        except ImportError as e:
            raise RuntimeError("pyserial 없음: pip install pyserial (또는 sudo apt install python3-serial)") from e
        return serial.Serial(port, baud, timeout=0.05)

    def _probe(self, ser, seconds: float) -> tuple[int, int]:
        """seconds 동안 읽어 (받은 바이트 수, 맞는 패킷 수)."""
        p = PacketParser()
        n = 0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            data = ser.read(2048)
            if data:
                n += len(data)
                p.feed(data)
                if p.ok >= 5:
                    break
        return n, p.ok

    def start(self) -> None:
        port = self.cfg.port
        if port == "auto":
            port = find_port()
            if port is None:
                raise RuntimeError("라이다 포트를 못 찾음: /dev/serial/by-id에 Silicon Labs(CP2102) 장치가 없음. 꽂혔는지 확인")
        self.port = port
        bauds = [self.cfg.baud] + [b for b in BAUDS_TO_TRY if b != self.cfg.baud]
        last = ""
        for baud in bauds:
            ser = self._open(port, baud)
            nbytes, ok = self._probe(ser, 1.5)
            if ok < 3 and nbytes == 0:
                # 데이터가 아예 없으면 모터가 꺼져 있을 수 있음: DTR(모터 제어선)을 바꾸고 다시 기다림
                for dtr in (True, False):
                    try:
                        ser.dtr = dtr
                    except Exception:  # noqa: BLE001 - 시험용 가짜 포트 등
                        pass
                    try:
                        ser.write(b"\xa5\x60")            # 스캔 시작 명령 (받는 모델이면)
                    except Exception:  # noqa: BLE001
                        pass
                    nbytes, ok = self._probe(ser, 2.0)
                    if ok >= 3 or nbytes:
                        break
            if ok >= 3:
                self.ser = ser
                if baud != self.cfg.baud:
                    self.log(f"라이다: {baud} bps로 연결됨 (설정 {self.cfg.baud})")
                break
            last = f"{baud} bps: {nbytes} 바이트, 맞는 패킷 {ok}개"
            ser.close()
            if nbytes == 0:
                break                                     # 아무것도 안 오면 속도 바꿔도 소용없음
        if self.ser is None:
            raise RuntimeError(f"라이다 데이터 없음 ({port}, {last}). 전원·USB·모터 회전 확인")
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="lidar", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                data = self.ser.read(2048)
                if not data:
                    continue
                t = time.monotonic()
                for pkt in self.parser.feed(data):
                    scan = self._asm.add(pkt, t)
                    if scan is not None:
                        with self._cv:
                            self._scans.append(scan)
                            self._cv.notify_all()
        except Exception as e:  # noqa: BLE001 - USB 뽑힘 등: 기록만 하고 멈춤 (판단은 초음파만으로 계속)
            self.error = f"{type(e).__name__}: {e}"

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001
                pass
        self.ser = None

    # --- 읽기 ----------------------------------------------------------------
    def scans_after(self, t: float, n: int, timeout: float) -> list[Scan]:
        """시각 t 이후에 시작한 바퀴 n개 (모자라면 timeout까지 모은 만큼)."""
        end = time.monotonic() + timeout
        with self._cv:
            while True:
                got = [s for s in self._scans if s.t_start >= t]
                if len(got) >= n or self.error:
                    return got[:n]
                left = end - time.monotonic()
                if left <= 0:
                    return got
                self._cv.wait(left)

    def read_obstacle_scans(self, n: int | None = None, timeout: float | None = None) -> list[list[tuple[float, float]]]:
        """차가 멈춘 지금부터 새로 돈 바퀴들을 차량 좌표계 점 목록으로. 바퀴마다 [(x, y), ...] (m)."""
        if self.error:
            raise RuntimeError(f"라이다 읽기 중단: {self.error}")
        t = time.monotonic()
        scans = self.scans_after(t, n or self.cfg.scans, self.cfg.timeout_s if timeout is None else timeout)
        return [[(float(x), float(y)) for x, y in scan_to_vehicle(s, self.cfg)] for s in scans]

    @property
    def min_scans(self) -> int:
        return self.cfg.min_scans


def open_lidar(config_path: str | Path = LIDAR_CONFIG_PATH, log=print) -> Lidar:
    """설정을 읽고 라이다를 연다. 방향 보정 전이거나 열기 실패면 RuntimeError."""
    cfg = load_config(config_path)
    if cfg.yaw_deg is None:
        raise RuntimeError("lidar.yaml의 mount.yaw_deg가 비어 있음: lidar_diag.py --write로 라이다 방향을 먼저 구하세요")
    lid = Lidar(cfg, log=log)
    lid.start()
    return lid
