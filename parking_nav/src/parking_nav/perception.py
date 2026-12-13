"""인지 모듈 연결부.

실제 인지 코드는 별도 repo에 있으므로, 여기서는
- ParkingRectangle 데이터클래스 (인지팀 스펙 그대로, 스텁)
- ParkingPerceptor 어댑터 (detect 함수를 주입받아 목표 자세로 변환)

을 제공한다. 인지팀 repo가 확정되면 detect_fn에 실제 detectParkingSpace(cx)
를 연결하거나 import 경로로 교체하면 된다.
"""

from __future__ import annotations

from dataclasses import dataclass, field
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


class ParkingPerceptor(Perceptor):
    """인지 모듈 → 목표 자세 어댑터.

    TODO(인지팀 협의):
    - center_cm이 RC카 상대좌표계와 동일하다는 답변을 받았지만, 원점/축 정합성
      (특히 y축 방향)은 실측으로 최종 확인 필요.
    - angle_deg는 이미지 좌표계(시계방향, y 아래쪽) 기준이므로 기본으로 부호를
      뒤집는다. 인지팀이 이미 CCW로 변환해 준다면 angle_convention="robot" 사용.
    """

    def __init__(
        self,
        detect_fn: Callable[[], ParkingRectangle] | None = None,
        angle_convention: str = "image",
    ):
        self._detect_fn = detect_fn
        self._angle_convention = angle_convention

    def detect_target(self) -> ParkingTarget:
        if self._detect_fn is None:
            raise NotImplementedError(
                "실제 인지 모듈 연결 필요: detect_fn을 주입하거나 import 경로 지정"
            )
        rect = self._detect_fn()
        if rect.center_cm is None:
            raise RuntimeError("인지 모듈이 center_cm을 제공하지 않음")
        # cm → m, 좌표계 동일 전제
        x = float(rect.center_cm[0]) / 100.0
        y = float(rect.center_cm[1]) / 100.0
        phi = rect.angle_deg
        if self._angle_convention == "image":
            phi = -phi  # 이미지 시계방향 → 로봇 CCW
        # width_px가 긴 변 = 슬롯 긴 축. angle_deg는 그 방향이므로 phi와 대응
        slot_len = float(rect.width_cm) / 100.0 if rect.width_cm else None
        slot_wid = float(rect.height_cm) / 100.0 if rect.height_cm else None
        return ParkingTarget(x, y, float(phi), slot_len, slot_wid)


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
