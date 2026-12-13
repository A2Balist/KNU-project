"""가상 X4 PRO: 장애물 선분을 보고 매뉴얼 형식 그대로 패킷 바이트를 만든다 (시험용).

각 점의 '진짜 방향' = 패킷 보간 각도 + 거리 보정각 이 되도록 거리를 맞춰서 만든다 (해석기의 역).
"""
from __future__ import annotations

import math
import struct
import threading
import time

import numpy as np


def corr(d_mm: float) -> float:
    if d_mm <= 0:
        return 0.0
    return math.degrees(math.atan(21.8 * (155.3 - d_mm) / (155.3 * d_mm)))


def encode_packet(start: bool, fsa_deg: float, lsa_deg: float, samples: list[int], freq_hz: float = 7.0) -> bytes:
    """samples: Si 원값 (거리 mm << 2 | 간섭 표시)."""
    ct = ((int(round(freq_hz * 10)) << 1) | 1) & 0xFF if start else 0
    lsn = len(samples)
    fsa = ((int(round(fsa_deg * 64)) % (360 * 64)) << 1) | 1
    lsa = ((int(round(lsa_deg * 64)) % (360 * 64)) << 1) | 1
    words = [0x55AA, ct | (lsn << 8), fsa, lsa] + [s & 0xFFFF for s in samples]
    cs = 0
    for w in words:
        cs ^= w
    return struct.pack("<HBBHHH", 0x55AA, ct, lsn, fsa, lsa, cs) + struct.pack(f"<{lsn}H", *samples)


def ray_hit(ox, oy, ang_rad, segs, max_m=8.0):
    """원점에서 방향 ang으로 쏜 레이가 선분에 처음 닿는 거리 (m), 없으면 None."""
    ux, uy = math.cos(ang_rad), math.sin(ang_rad)
    best = None
    for (ax, ay), (bx, by) in segs:
        wx, wy = bx - ax, by - ay
        det = ux * wy - uy * wx
        if abs(det) < 1e-12:
            continue
        t = ((ax - ox) * wy - (ay - oy) * wx) / det
        s = ((ax - ox) * uy - (ay - oy) * ux) / det
        if t > 1e-6 and 0.0 <= s <= 1.0 and t <= max_m and (best is None or t < best):
            best = t
    return best


class FakeX4Pro:
    """차량 좌표계 장애물 선분 + 라이다 장착(mount, yaw, 시계방향)으로 한 바퀴씩 패킷을 만든다."""

    def __init__(self, segs, mount=(0.0, 0.0), yaw_deg=0.0, clockwise=True,
                 freq_hz=8.0, samples_per_rev=640, per_packet=40, flags_fn=None):
        self.segs = segs
        self.mount = mount
        self.yaw = yaw_deg
        self.cw = clockwise
        self.freq = freq_hz
        self.n = samples_per_rev
        self.per = per_packet
        self.flags_fn = flags_fn or (lambda a: 0)

    def vehicle_dir_rad(self, a_lidar):
        return math.radians(self.yaw - a_lidar if self.cw else self.yaw + a_lidar)

    def sample(self, a_raw):
        """보간 각도 a_raw의 Si. 진짜 방향 = a_raw + corr(D)를 만족하는 가장 가까운 D를 찾는다."""
        mx, my = self.mount
        best = None
        for c0 in np.linspace(-9.0, 9.0, 37):             # 보정각 후보마다 출발해서 맞춤
            d = ray_hit(mx, my, self.vehicle_dir_rad(a_raw + c0), self.segs)
            for _ in range(8):
                if d is None:
                    break
                d = ray_hit(mx, my, self.vehicle_dir_rad(a_raw + corr(d * 1000)), self.segs)
            if d is None:
                continue
            d_chk = ray_hit(mx, my, self.vehicle_dir_rad(a_raw + corr(d * 1000)), self.segs)
            if d_chk is not None and abs(d_chk - d) < 5e-4 and (best is None or d < best):
                best = d
        if best is None:
            return 0
        mm = int(round(best * 1000))
        return (mm << 2) | (self.flags_fn(a_raw) & 3)

    def revolution(self) -> list[bytes]:
        step = 360.0 / self.n
        pkts = [encode_packet(True, 0.0, 0.0, [0], self.freq)]       # 시작(영점) 패킷
        i = 0
        while i < self.n:
            k = min(self.per, self.n - i)
            angs = [(i + j) * step for j in range(k)]
            pkts.append(encode_packet(False, angs[0], angs[-1], [self.sample(a) for a in angs]))
            i += k
        return pkts


class FakeSerial:
    """시간에 맞춰 바퀴를 흘려보내는 가짜 시리얼 (pyserial의 read/close/dtr/write만)."""

    def __init__(self, dev: FakeX4Pro | None, garbage: bool = False, silent: bool = False):
        self.dev = dev
        self.garbage = garbage
        self.silent = silent
        self.dtr = True
        self._q: list[bytes] = []
        self._rng = np.random.default_rng(1)
        self._rev_cache = dev.revolution() if dev else []
        self.closed = False
        self._lock = threading.Lock()
        self.written = b""

    def write(self, b):
        self.written += b

    def read(self, n):
        if self.closed:
            raise OSError("closed")
        if self.silent:
            time.sleep(0.05)
            return b""
        if self.garbage:
            time.sleep(0.01)
            return bytes(self._rng.integers(0, 256, 64, dtype=np.uint8))
        with self._lock:
            if not self._q:
                self._q = list(self._rev_cache)
                # 깨진 바이트 몇 개 + 검사합 틀린 패킷 하나 섞기 (다시 맞추기 시험)
                bad = bytearray(self._q[3])
                bad[-1] ^= 0x5A
                self._q.insert(3, b"\x00\x13\xaa" + bytes(bad))
            pkt = self._q.pop(0)
        time.sleep(1.0 / self.dev.freq / len(self._rev_cache))
        return pkt

    def close(self):
        self.closed = True
