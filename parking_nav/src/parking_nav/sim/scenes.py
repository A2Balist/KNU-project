"""테스트/데모용 장면 모음.

좌표 단위: m. target = (x, y, phi_deg).
"""

from __future__ import annotations

from dataclasses import dataclass

Segment = tuple[tuple[float, float], tuple[float, float]]


@dataclass
class Scene:
    name: str
    description: str
    obstacles: list[Segment]
    target: tuple[float, float, float]
    slot_len_m: float = 0.30   # 주차칸 긴 축 길이 ( 후진 진입의 기준 )
    slot_wid_m: float = 0.24   # 주차칸 짧은 축 길이


def box(x0: float, y0: float, x1: float, y1: float) -> list[Segment]:
    """축정렬 사각형 장애물(바깥 경계 4개 선분)."""
    return [
        ((x0, y0), (x1, y0)),
        ((x1, y0), (x1, y1)),
        ((x1, y1), (x0, y1)),
        ((x0, y1), (x0, y0)),
    ]


SCENES: dict[str, Scene] = {
    "straight": Scene(
        "straight",
        "장애물 없음. 대각 방향 목표로 직선 주행 검증.",
        [],
        (1.2, 0.6, 30.0),
    ),
    "gap": Scene(
        "gap",
        "가로 벽에 40cm 틈. 틈을 통과해 목표 도달.",
        box(-1.8, 1.14, -0.2, 1.26) + box(0.2, 1.14, 1.8, 1.26),
        (0.0, 1.6, 0.0),
    ),
    "corner": Scene(
        "corner",
        "세로 벽이 정면을 막음. 북쪽으로 우회 후 동진.",
        box(0.55, -0.6, 0.65, 0.9),
        (1.4, 1.4, 0.0),
    ),
    "blocked": Scene(
        "blocked",
        "갈 수 없는 장면. K 전체를 막는 벽 → 실패 판정 검증.",
        box(-0.6, 0.87, 1.0, 0.93),
        (0.0, 1.3, 0.0),
    ),
    "wall_back": Scene(
        "wall_back",
        "주차칸 바로 뒤에 벽. 목표 셀 근처 INFLATED → 최종 접근 예외 허용 검증.",
        box(0.4, 1.13, 1.6, 1.28),
        (1.0, 0.95, 0.0),
    ),
}
