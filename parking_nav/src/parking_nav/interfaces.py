"""모듈 간 인터페이스 정의.

- CarInterface: 제어/센서 하드웨어 쪽 연결부 (HW팀 모듈이 구현)
- Perceptor: 인지 모듈 쪽 연결부 (perception.py 의 어댑터가 구현)
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum


class MoveResult(Enum):
    COMPLETED = "completed"
    ESTOPPED = "estopped"
    REFUSED = "refused"  # 명령 거부 (실행 전 거부: 범위/장애물/E-STOP 래치 등)
    # 판단 AEB-L1(TTC)이 이동 중 제동해 멈춤 (2026-12-05). 차는 일부만 움직였고 E-STOP은 아님.
    # 실측 이동거리는 last_feedback(done)의 actual_mm. 장애물이 사라지면 재계획해 이어 감.
    AEB_STOPPED = "aeb_stopped"


@dataclass
class ParkingTarget:
    """주차 목표: 슬롯 중심·축 각도·크기 (상대좌표계, m).

    phi_deg는 슬롯 긴 축의 방향(선분 각도). 후진 진입 시 차량은 축 방향 정렬 후
    후진으로 들어가며 최종 머리 방향은 축의 바깥쪽이 된다 (축+180도는 같은 축).
    slot_len_m/slot_wid_m: 주차칸 긴축/짧은축 길이. 없으면 navigator 기본값 사용.
    """

    x_m: float
    y_m: float
    phi_deg: float
    slot_len_m: float | None = None
    slot_wid_m: float | None = None


class CarInterface(ABC):
    """RC카 제어·센서 하드웨어 인터페이스.

    모든 메서드는 블로킹 호출로 정의한다. 실제 하드웨어 어댑터는
    내부에서 명령 전송/메시지 수신을 처리하고 결과만 돌려준다.
    """

    @abstractmethod
    def move(self, distance_m: float, max_speed_mps: float) -> MoveResult:
        """전/후방 직진. distance_m > 0 전방, < 0 후방.

        완료 메시지 수신 시 COMPLETED, 긴급정지 발동 시 ESTOPPED.
        """

    @abstractmethod
    def rotate(self, target_deg: float, max_rate_dps: float) -> MoveResult:
        """제자리 회전. target_deg는 상대좌표계 절대 목표 방향(deg).

        현재 방향에서 목표까지 최단 경로로 회전한다.
        """

    @abstractmethod
    def read_sonar(self) -> tuple[float | None, float | None]:
        """(전방 거리 m, 후방 거리 m). None = 리턴 없음(최대 거리 1m 이내 장애물 없음).

        정지 상태에서만 호출한다.
        """


class Perceptor(ABC):
    """인지 모듈 인터페이스."""

    @abstractmethod
    def detect_target(self) -> ParkingTarget:
        """주차 목표 (ParkingTarget) — 상대좌표계.

        ParkingRectangle.center_cm은 RC카 상대좌표계와 동일(확인됨),
        width_cm(긴 변)/height_cm(짧은 변)을 슬롯 크기로 변환한다.
        """
