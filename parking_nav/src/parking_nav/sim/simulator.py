"""시뮬레이터: 명령 완료/긴급정지/초음파를 에뮬레이션하는 가상 RC카.

전제 반영:
- 명령 완료 시 정확히 목표 값만큼 이동/회전 (오차 없음)
- 이동 중 HW가 센서를 감시하며 측정거리 < X일 때 긴급정지
- 회전 중에는 긴급정지 없음 (전제)
- 초음파: 빔 원뿔(±7.5°) 내 가장 가까운 표면까지의 거리, 1m 초과 시 리턴 없음
"""

from __future__ import annotations

import math

from ..geometry import Pose, normalize_deg, unit
from ..interfaces import CarInterface, MoveResult


class SimCar(CarInterface):
    def __init__(
        self,
        obstacle_segments: list[tuple[tuple[float, float], tuple[float, float]]],
        estop_threshold_m: float = 0.05,
        sensor_offset: float = 0.10,
        beam_half_deg: float = 7.5,
        step_m: float = 0.005,
    ):
        self.pose = Pose(0.0, 0.0, 0.0)
        self.obstacle_segments = obstacle_segments
        self.estop_threshold_m = estop_threshold_m
        self.sensor_offset = sensor_offset
        self.beam_half_deg = beam_half_deg
        self.step_m = step_m
        self.estop_count = 0

    # --- 센서 ---------------------------------------------------------------

    def _distance(self, ox: float, oy: float, direction_deg: float) -> float | None:
        """해당 방향의 초음파 측정값. None이면 리턴 없음.

        빔 원뿔(±beam_half)과 선분의 교차 부분 중 가장 가까운 표면까지의
        거리를 해석적으로 계산한다. 선분 위에서 원점까지 거리가 최소인 점은
        (a) 수직 발이 원뿔 안에 있으면 수직 발, (b) 아니면 원뿔 경계 레이
        (±beam_half)와 선분의 교차점 또는 선분 끝점 중 하나다.
        """
        ux, uy = unit(direction_deg)
        best = math.inf
        for (ax, ay), (bx, by) in self.obstacle_segments:
            w = (bx - ax, by - ay)
            w2 = w[0] * w[0] + w[1] * w[1]
            if w2 < 1e-18:
                continue  # 퇴화 선분
            # (a) 수직 발
            t0 = max(0.0, min(1.0, ((ox - ax) * w[0] + (oy - ay) * w[1]) / w2))
            qx, qy = ax + w[0] * t0, ay + w[1] * t0
            vx, vy = qx - ox, qy - oy
            r0 = math.hypot(vx, vy)
            if r0 < 1e-9:
                return 0.0  # 센서가 장애물 겉면 위
            d0 = abs(normalize_deg(math.degrees(math.atan2(vy, vx)) - direction_deg))
            if d0 <= self.beam_half_deg:
                best = min(best, r0)
            # (b) 원뿔 경계 레이와 선분의 교차
            for sign in (-1.0, 1.0):
                sux, suy = unit(direction_deg + sign * self.beam_half_deg)
                det = sux * w[1] - suy * w[0]
                if abs(det) < 1e-12:
                    continue  # 경계 레이와 선분이 평행
                rho = ((ax - ox) * w[1] - (ay - oy) * w[0]) / det
                if rho <= 1e-9:
                    continue
                px, py = ox + sux * rho, oy + suy * rho
                t = ((px - ax) * w[0] + (py - ay) * w[1]) / w2
                if 0.0 <= t <= 1.0:
                    best = min(best, rho)
        return None if best > 1.0 else best

    def read_sonar(self) -> tuple[float | None, float | None]:
        ux, uy = unit(self.pose.theta_deg)
        off = self.sensor_offset
        front = self._distance(
            self.pose.x + ux * off, self.pose.y + uy * off, self.pose.theta_deg
        )
        rear_dir = normalize_deg(self.pose.theta_deg + 180.0)
        rear = self._distance(
            self.pose.x - ux * off, self.pose.y - uy * off, rear_dir
        )
        return front, rear

    # --- 명령 ---------------------------------------------------------------

    def move(self, distance_m: float, max_speed_mps: float) -> MoveResult:
        """이동 중 초음파 감시를 시뮬레이션. 임계거리 미만이 되는 즉시 정지."""
        sign = 1.0 if distance_m >= 0.0 else -1.0
        total = abs(distance_m)
        traveled = 0.0
        while traveled < total - 1e-12:
            chunk = min(self.step_m, total - traveled)
            traveled += chunk
            self.pose = self.pose.moved(sign * chunk)
            ux, uy = unit(self.pose.theta_deg)
            off = self.sensor_offset
            if sign > 0.0:
                ox, oy = self.pose.x + ux * off, self.pose.y + uy * off
                d = self._distance(ox, oy, self.pose.theta_deg)
            else:
                rd = normalize_deg(self.pose.theta_deg + 180.0)
                ox, oy = self.pose.x - ux * off, self.pose.y - uy * off
                d = self._distance(ox, oy, rd)
            if d is not None and d < self.estop_threshold_m:
                self.estop_count += 1
                return MoveResult.ESTOPPED
        return MoveResult.COMPLETED

    def rotate(self, target_deg: float, max_rate_dps: float) -> MoveResult:
        # 전제: 회전 중 충돌/긴급정지 없음 → 즉시 완료
        self.pose.theta_deg = normalize_deg(target_deg)
        return MoveResult.COMPLETED
