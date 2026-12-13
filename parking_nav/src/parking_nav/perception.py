"""인지 모듈 연결부.

실제 인지 코드는 별도 repo에 있으므로, 여기서는
- ParkingRectangle 데이터클래스 (인지팀 스펙 그대로, 스텁)
- ParkingPerceptor 어댑터 (detect 함수를 주입받아 목표 자세로 변환)

을 제공한다. 실제 카메라 연결은 open_camera_detector(인지 폴더)로 하고
run_hw --perception 이 이를 사용한다 (2026-12-02).
상단 라이다는 open_lidar(인지 폴더)로 열고 run_hw --lidar 가 사용한다 (2026-12-03).
"""

from __future__ import annotations

import importlib
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

import numpy as np

from .interfaces import ParkingTarget, Perceptor


@dataclass
class ParkingRectangle:
    """인지팀 스펙 복사본.

    A detected quadrilateral, ordered clockwise in image coordinates.
    width_px is the longer side; height_px is the shorter side. angle_deg is
    the direction of width_px relative to the image +x axis (clockwise because
    image y increases downward). Dimensions are approximate because this is a
    fitted rectangle in BEV pixel coordinates.
    """

    corners_px: np.ndarray
    center_px: np.ndarray
    width_px: float
    height_px: float
    angle_deg: float
    score: float
    width_cm: Optional[float] = None
    height_cm: Optional[float] = None
    center_cm: Optional[np.ndarray] = None

    @property
    def area_px2(self) -> float:
        return float(self.width_px * self.height_px)

    def as_dict(self) -> dict:
        return {
            "corners_px": self.corners_px.copy(),
            "center_px": self.center_px.copy(),
            "center_cm": None
            if self.center_cm is None
            else self.center_cm.copy(),
            "width_px": self.width_px,
            "height_px": self.height_px,
            "angle_deg": self.angle_deg,
            "score": self.score,
            "width_cm": self.width_cm,
            "height_cm": self.height_cm,
        }


class TargetNotFound(RuntimeError):
    """인지 모듈이 주차칸을 찾지 못함 (정해진 횟수 안에 유효한 검출 없음)."""


class ParkingPerceptor(Perceptor):
    """인지 모듈 → 목표 자세 어댑터.

    detect_fn: 호출할 때마다 ParkingRectangle 하나 또는 None(못 찾음)을 돌려주는 함수.
               인지 perceive.detectParkingTarget(cx)를 연결한다 (open_camera_detector 참고).
    angle_convention:
      "robot" = angle_deg가 이미 차량 좌표계(전방 +X에서 CCW) — 인지 2026-12-02 수정본
      "image" = 이미지 좌표계(시계방향) — 예전 인지 코드, 부호를 뒤집음
    samples: 유효 검출을 이만큼 모아 합친다 (중심·크기는 중앙값, 축 각도는 2배각 평균).
    tries:   detect_fn 최대 호출 횟수. 이 안에 samples개를 못 모으면,
             1개 이상이면 모은 것으로 진행, 0개면 TargetNotFound.

    좌표: center_cm은 차량 중심 기준 X 전방 +, Y 왼쪽 + (인지 수정본에서 Y 부호를 판단에 맞춤).
    """

    def __init__(
        self,
        detect_fn: Callable[[], Optional[ParkingRectangle]] | None = None,
        angle_convention: str = "image",
        samples: int = 1,
        tries: int = 1,
        log: Callable[[str], None] | None = None,
    ):
        if angle_convention not in ("image", "robot"):
            raise ValueError(f"angle_convention은 image 또는 robot: {angle_convention}")
        self._detect_fn = detect_fn
        self._angle_convention = angle_convention
        self._samples = max(1, int(samples))
        self._tries = max(self._samples, int(tries))
        self._log = log or (lambda _s: None)

    def _to_target(self, rect) -> ParkingTarget | None:
        """검출 하나 → ParkingTarget. 지면 값이 없거나 NaN이면 None."""
        if rect is None or rect.center_cm is None:
            return None
        x = float(rect.center_cm[0]) / 100.0          # cm → m
        y = float(rect.center_cm[1]) / 100.0
        phi = float(rect.angle_deg)
        if not all(map(math.isfinite, (x, y, phi))):
            return None
        if self._angle_convention == "image":
            phi = -phi  # 이미지 시계방향 → 로봇 CCW
        # width가 긴 변 = 슬롯 긴 축. angle_deg는 그 방향이므로 phi와 대응
        slot_len = float(rect.width_cm) / 100.0 if rect.width_cm else None
        slot_wid = float(rect.height_cm) / 100.0 if rect.height_cm else None
        return ParkingTarget(x, y, phi, slot_len, slot_wid)

    def detect_target(self) -> ParkingTarget:
        if self._detect_fn is None:
            raise NotImplementedError(
                "실제 인지 모듈 연결 필요: detect_fn을 주입하거나 open_camera_detector 사용"
            )
        got: list[ParkingTarget] = []
        for i in range(self._tries):
            t = self._to_target(self._detect_fn())
            if t is None:
                self._log(f"인지 {i + 1}/{self._tries}: 주차칸 없음")
                continue
            self._log(
                f"인지 {i + 1}/{self._tries}: 중심=({t.x_m:.3f},{t.y_m:.3f}) m "
                f"축={t.phi_deg:.1f}°"
            )
            got.append(t)
            if len(got) >= self._samples:
                break
        if not got:
            raise TargetNotFound(f"주차칸을 찾지 못함 ({self._tries}회 시도)")
        return _merge_targets(got)


def _merge_targets(ts: list[ParkingTarget]) -> ParkingTarget:
    """여러 검출 합치기. 축 각도는 180° 주기라 2배각으로 평균한다 (0°와 179°가 같은 축)."""
    if len(ts) == 1:
        return ts[0]
    x = float(np.median([t.x_m for t in ts]))
    y = float(np.median([t.y_m for t in ts]))
    c = sum(math.cos(math.radians(2 * t.phi_deg)) for t in ts)
    s = sum(math.sin(math.radians(2 * t.phi_deg)) for t in ts)
    phi = (math.degrees(math.atan2(s, c)) / 2.0) % 180.0
    lens = [t.slot_len_m for t in ts if t.slot_len_m]
    wids = [t.slot_wid_m for t in ts if t.slot_wid_m]
    return ParkingTarget(
        x, y, phi,
        float(np.median(lens)) if lens else None,
        float(np.median(wids)) if wids else None,
    )


def open_camera_detector(
    perception_dir: str | Path, choose: str = "score"
) -> tuple[Callable[[], object], Callable[[], None]]:
    """인지 폴더(perceive.py, contour.py, config.yaml, fisheye_params.npz)를 불러와 카메라를 연다.

    반환: (detect_fn, close_fn)
      detect_fn() → perceive.detectParkingTarget(cx, choose) 결과 (사각형 또는 None)
      close_fn()  → 카메라 닫기 (반드시 호출)
    카메라를 못 열면 perceive.initPerceive가 RuntimeError를 낸다.
    """
    d = Path(perception_dir).expanduser().resolve()
    if not (d / "perceive.py").is_file():
        raise FileNotFoundError(f"인지 코드가 없음: {d / 'perceive.py'}")
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))  # perceive.py가 'from contour import ...'로 불러옴
    perceive = importlib.import_module("perceive")
    if not hasattr(perceive, "detectParkingTarget"):
        raise ImportError("perceive.detectParkingTarget 없음: 인지 2026-12-02 수정본이 필요함")
    cx = perceive.initPerceive()

    def detect():
        return perceive.detectParkingTarget(cx, choose=choose)

    def close():
        perceive.destroyPerceive(cx)

    return detect, close


def open_lidar(perception_dir: str | Path, log: Callable[[str], None] = print):
    """인지 폴더의 lidar.py(상단 라이다)를 불러와 연다 (2026-12-03).

    반환: 열린 lidar.Lidar (read_obstacle_scans(), min_scans, close()).
    lidar.yaml에 라이다 방향(mount.yaw_deg)이 없거나, 포트·데이터가 없으면 RuntimeError.
    """
    d = Path(perception_dir).expanduser().resolve()
    if not (d / "lidar.py").is_file():
        raise FileNotFoundError(f"라이다 코드가 없음: {d / 'lidar.py'}")
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))
    lidar = importlib.import_module("lidar")
    return lidar.open_lidar(d / "lidar.yaml", log=log)


class StubPerceptor(Perceptor):
    """테스트/시뮬레이션용 스텁. 목표를 직접 지정."""

    def __init__(
        self,
        x_m: float,
        y_m: float,
        phi_deg: float,
        slot_len_m: float = 0.30,
        slot_wid_m: float = 0.24,
    ):
        self._target = ParkingTarget(
            float(x_m), float(y_m), float(phi_deg), slot_len_m, slot_wid_m
        )

    def detect_target(self) -> ParkingTarget:
        return self._target
