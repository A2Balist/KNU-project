"""온라인 경로 탐색기 — DESIGN.md 알고리즘 구현.

루프: 정지 상태 폴링(지도 갱신) → 도달 판정 → 경로 계획(A*) →
세그먼트 선택(swept area 검증) → 회전/이동 명령 → 완료/긴급정지 처리.

안전 정책 (DESIGN.md 6장 v2):
1. swept area에 OCCUPIED(실측 장애물)/OUTSIDE(K 밖) 셀 있으면 이동 금지,
   INFLATED(추정 버퍼)도 차단하되 목표 셀 최종 접근 시에는 예외 허용
   - unknown은 통과 허용: 축 방향 빔만으로는 측면 영역을 증명할 수 없어
     'unknown 통과 금지' 정책은 출발 직후 전진 불능(deadlock)에 빠진다.
2. 이동 직전 측정값 d_f에 대해 d_f >= L + M 보장 → 이동 종료 시 예측
   센서값 >= X(5cm) 침범하지 않음 (긴급정지 예방)
3. 위치는 항상 K 내부 (OUTSIDE 셀이 swept area에 들어오면 차단)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import (
    Pose,
    angle_diff_deg,
    convex_hull,
    normalize_deg,
    poly_aabb_intersect,
    round_dir_45,
    unit,
)
from .grid_map import Cell, GridMap
from .interfaces import CarInterface, MoveResult, Perceptor
from .planner import astar


def _fmt_dist(d: float | None) -> str:
    return "\u221e(\u22651m)" if d is None else f"{d:.2f}m"


@dataclass
class NavParams:
    """알고리즘 파라미터 (DESIGN.md 4장)."""

    res: float = 0.05  # 격자 해상도 (m)
    l_max: float = 0.50  # 이동 스텝 최대 길이
    car_len: float = 0.20  # 차체 길이
    car_wid: float = 0.15  # 차체 폭
    sensor_offset: float = 0.10  # 차체 중심 → 센서 거리 (전/후 면)
    beam_half_deg: float = 7.5  # 초음파 빔 반각
    free_half_deg: float = 7.5  # free 판정에 쓸 빔 반각 (보수적으로 축소 가능)
    inflation_cells: int = 1  # 장애물 셀 inflation (셀 단위, 원형 버퍼)
    margin_m: float = 0.15  # 이동 안전 마진 M (종료 예측 여유. 실차 AEB 100mm 대응)
    w_expand: float = 0.20  # 탐색 영역 K 확장
    v_max: float = 0.15  # 이동 최대 속도 (m/s)
    omega_max: float = 45.0  # 회전 최대 각속도 (deg/s)
    budget: int = 48  # 이동+회전 명령 총합 한도 (후진 주차 여유 포함)
    min_step: float = 0.05  # 최소 의미 있는 이동 거리
    goal_tol: float = 0.075  # 진입점 도달 허용 반경 (셀 대각선 7.07cm 커버 + 여유)
    unknown_cost: float = 30.0  # A* unknown 셀 통과 페널티
    angle_tol: float = 0.5  # 최종 정렬 각도 허용 오차 (deg)
    rotate_tol_deg: float = 2.5  # 회전 수렴 허용 (HW: 1° 조기 정지 + 2° 미만 오차 무보정)
    stall_limit: int = 30  # 명령 없는 재계획 연속 한도 (초과 시 강제 wander)
    # --- 후진 주차 ---
    parking_slot_len_m: float = 0.30  # 주차칸 긴 축 길이 (인지 미제공 시 기본값)
    parking_slot_wid_m: float = 0.24  # 주차칸 짧은 축 길이 (인지 미제공 시 기본값)
    entry_margin_m: float = 0.05  # 진입점: 자기 코와 슬롯 입구 사이 여유
    align_tol_m: float = 0.05  # 진입 정렬: 축 옆 허용오차 (격자 도달 오차 + 센서 제약 흡수)
    parking_pos_tol_m: float = 0.05  # 주차 완료 판정: 슬롯 중심 위치 허용오차
    clearance_m: float = 0.15  # 주차 단계 이동: 진행 방향 필수 여유 (AEB 100mm 대응)
    max_parking_fix: int = 2  # 주차 보정(정렬/최종) 최대 횟수


@dataclass
class _Segment:
    direction: float  # 45도 단위 방향 (0..315)
    length: float  # 사영 길이 (m)
    si: int  # 경로 셀 시작 인덱스
    sj: int  # 경로 셀 끝 인덱스


class Navigator:
    def __init__(
        self,
        car: CarInterface,
        perceptor: Perceptor,
        params: NavParams | None = None,
    ):
        self.car = car
        self.perceptor = perceptor
        self.params = params or NavParams()
        self.trace: list[str] = []
        self.fail_reason: str | None = None
        # run()에서 채워지는 런타임 상태
        self.map: GridMap | None = None
        self.goal_cell: tuple[int, int] | None = None
        self.target: tuple[float, float] | None = None
        self.phi: float | None = None
        self.pose: Pose | None = None
        self.budget: int = 0
        self.banned: set = set()
        self.traversed: set = set()  # 이동으로 통과한 간선 (재통과 금지)
        self._wander_fail: set = set()  # 이동 실패한 (셀, 방향) → wander 제외
        self._edge_cache: dict = {}
        self._pending_move: tuple[float, float] | None = None  # wander 예약 이동
        self._front: float | None = None
        self._rear: float | None = None

    # --- 내부 유틸 ---------------------------------------------------------

    def _log(self, msg: str) -> None:
        self.trace.append(msg)

    def _sensor_origins(self, heading_deg: float) -> tuple[tuple[float, float], tuple[float, float]]:
        ux, uy = unit(heading_deg)
        off = self.params.sensor_offset
        front = (self.pose.x + ux * off, self.pose.y + uy * off)
        rear = (self.pose.x - ux * off, self.pose.y - uy * off)
        return front, rear

    def _unknown_along(self, ox: float, oy: float, direction_deg: float) -> int:
        """센서 위치에서 해당 방향 레이로 새로 파악할 수 있는 unknown 셀 수.

        지도 갱신(mark_ray)과 동일한 기준으로 센다: 빔 원뿔(±free_half) 안,
        최대 측정거리 이내의 셀만 마킹되므로, 카운트도 같은 조건을 적용해야
        현재 자세에서 이미 다 본 방향을 유효 탐사로 오판하지 않는다.
        occupied/outside 셀을 만나면 그 이전까지만 볼 수 있다.
        """
        p = self.params
        seen: set[tuple[int, int]] = set()
        ux, uy = unit(direction_deg)
        r_limit = 1.0 - p.res * 0.6  # mark_ray의 no-return d_free와 동일
        r = 0.02
        while r <= r_limit:
            cell = self.map.cell_of(ox + ux * r, oy + uy * r)
            if cell is None:
                break
            s = self.map.state(cell)
            if s in (Cell.OCCUPIED, Cell.OUTSIDE):
                break
            if s == Cell.UNKNOWN:
                # 실제 마킹되는 원뿔 안 셀만 카운트
                cx, cy = self.map.cell_center(*cell)
                vx, vy = cx - ox, cy - oy
                rr = math.hypot(vx, vy)
                if rr < 1e-9:
                    rr = 1e-9
                cosd = (vx * ux + vy * uy) / rr
                if cosd > 0.0:
                    delta = math.degrees(math.acos(min(1.0, cosd)))
                    if delta <= p.free_half_deg:
                        seen.add(cell)
            r += p.res * 0.5
        return len(seen)

    def _choose_probe(self) -> float | None:
        """탐사에 가장 유용한 45도 단위 방향. 없으면 None.

        점수 = 보이는 unknown 셀 수 + (목표 방향 정렬 보너스) - (회전량 페널티)
        """
        p = self.params
        gdx = self.target[0] - self.pose.x
        gdy = self.target[1] - self.pose.y
        gl = math.hypot(gdx, gdy) or 1.0
        gdx, gdy = gdx / gl, gdy / gl

        best: float | None = None
        best_score = -1e9
        for a in range(0, 360, 45):
            af = float(a)
            front_orig, rear_orig = self._sensor_origins(af)
            cnt = self._unknown_along(*front_orig, af) + self._unknown_along(
                *rear_orig, (a + 180) % 360
            )
            if cnt == 0:
                continue
            ux, uy = unit(af)
            align = max(0.0, ux * gdx + uy * gdy)
            rotate_penalty = angle_diff_deg(self.pose.theta_deg, af) / 360.0 * 0.3
            score = cnt + 0.5 * align - rotate_penalty
            if score > best_score:
                best_score = score
                best = af
        return best

    def _swept_blocked(
        self,
        sx: float,
        sy: float,
        direction_deg: float,
        length: float,
        allow_inflated: bool = False,
    ) -> tuple[bool, dict[tuple[int, int], int]]:
        """(sx,sy)에서 direction 방향으로 length 이동 시 swept area(차체가
        지나가는 영역)에 장애 셀이 있나?

        OCCUPIED(실측 장애물)와 OUTSIDE(K 밖)는 항상 차단.
        INFLATED(추정 버퍼)는 기본 차단되지만, 목표 셀로 접근하는
        최종 구간에서는 허용한다(주차칸이 벽 근처인 경우 대응).

        반환: (차단 여부, 검사한 셀들의 epoch 스냅샷) — epoch 스냅샷은
        간선 검증 캐시의 유효성 판정에 쓰인다.
        """
        p = self.params
        ux, uy = unit(direction_deg)
        nx, ny = -uy, ux
        hl, hw = p.car_len / 2.0, p.car_wid / 2.0
        ex, ey = sx + ux * length, sy + uy * length
        pts: list[tuple[float, float]] = []
        for cx, cy in ((sx, sy), (ex, ey)):
            for su in (hl, -hl):
                for sw in (hw, -hw):
                    pts.append((cx + su * ux + sw * nx, cy + su * uy + sw * ny))
        hull = convex_hull(pts)
        xs = [q[0] for q in hull]
        ys = [q[1] for q in hull]
        ix0, iy0, ix1, iy1 = self.map.cell_range(min(xs), min(ys), max(xs), max(ys))
        r = p.res
        covered: dict[tuple[int, int], int] = {}
        blocked = False
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                cell = (ix, iy)
                covered[cell] = self.map.epoch_of(cell)
                if blocked:
                    continue  # 차단은 확정됐지만 나머지 셀도 epoch 기록
                cx0 = self.map.xmin + ix * r
                cy0 = self.map.ymin + iy * r
                if not poly_aabb_intersect(hull, cx0, cy0, cx0 + r, cy0 + r):
                    continue
                s = Cell(int(self.map.grid[iy, ix]))
                if s in (Cell.OCCUPIED, Cell.OUTSIDE):
                    blocked = True
                elif s == Cell.INFLATED and not allow_inflated:
                    blocked = True
        return blocked, covered

    def _edge_ok(self, from_cell: tuple[int, int], to_cell: tuple[int, int]) -> bool:
        """A* 간선 실행 가능성: 셀 중심→셀 중심 직선 이동의 swept area 검증.

        계획 단계에서 기하 도달성을 반영해, 실행할 수 없는 경로를
        애초에 제안하지 않도록 한다. 목표 셀로 들어가는 간선만
        INFLATED(추정 버퍼) 통과를 허용한다.

        결과 캐시는 간선 검증이 실제로 살펴본 셀들의 epoch로 유효성을
        판정한다 — 그 셀들이 변경되지 않았으면 지도 전체가 바뀌어도 재사용.
        """
        allow_inflated = to_cell == self.goal_cell
        key = (from_cell, to_cell, allow_inflated)
        entry = self._edge_cache.get(key)
        if entry is not None:
            result, covered = entry
            for cell, epoch in covered.items():
                if self.map.epoch_of(cell) != epoch:
                    break  # 검사 범위 셀이 변경됨 → 재계산
            else:
                return result
        m = self.map
        ax, ay = m.cell_center(*from_cell)
        bx, by = m.cell_center(*to_cell)
        direction = math.degrees(math.atan2(by - ay, bx - ax))
        length = math.hypot(bx - ax, by - ay)
        blocked, covered = self._swept_blocked(
            ax, ay, direction, length, allow_inflated=allow_inflated
        )
        self._edge_cache[key] = (not blocked, covered)
        return not blocked

    def _segments(self, path: list[tuple[int, int]]) -> list[_Segment]:
        """A* 경로 셀들을 (방향 45도, 길이) 세그먼트로 병합.

        첫 시작점은 실제 현재 위치(격자에서 어긋날 수 있음), 이후는 셀 중심.
        같은 방향 연속 셀을 l_max 이하까지만 합친다.
        """
        p = self.params
        pts = [(self.pose.x, self.pose.y)] + [
            self.map.cell_center(*c) for c in path[1:]
        ]
        segs: list[_Segment] = []
        i = 0
        while i < len(pts) - 1:
            vx = pts[i + 1][0] - pts[i][0]
            vy = pts[i + 1][1] - pts[i][1]
            d = round_dir_45(math.degrees(math.atan2(vy, vx)))
            ux, uy = unit(float(d))
            total = vx * ux + vy * uy
            j = i + 1
            while j + 1 < len(pts):
                v2x = pts[j + 1][0] - pts[j][0]
                v2y = pts[j + 1][1] - pts[j][1]
                if round_dir_45(math.degrees(math.atan2(v2y, v2x))) != d:
                    break
                t2 = v2x * ux + v2y * uy
                if t2 <= 0.0 or total + t2 > p.l_max + 1e-9:
                    break
                total += t2
                j += 1
            segs.append(_Segment(float(d), max(total, 0.0), i, j))
            i = j
        return segs

    def _pick_segment(
        self, path: list[tuple[int, int]]
    ) -> tuple[float | None, float | None, _Segment]:
        """첫 세그먼트와 이동 가능한 최대 격자 길이를 고른다.

        swept area 검증을 통과하는 가장 긴 격자 스텝을 고른다.
        전부 실패 시 (None, None, seg) 반환 → 호출부가 간선 차단 후 재계획.
        """
        p = self.params
        segs = self._segments(path)
        seg = segs[0]
        step = (
            p.res
            if abs(seg.direction % 90.0) < 1e-9
            else p.res * math.sqrt(2.0)
        )
        k_max = max(1, int(math.floor(min(seg.length, p.l_max) / step + 1e-9)))
        for k in range(k_max, 0, -1):
            cand = k * step
            # 목표 셀에 최종 도착하는 이동이면 INFLATED(버퍼) 통과 허용
            end_x = self.pose.x + math.cos(math.radians(seg.direction)) * cand
            end_y = self.pose.y + math.sin(math.radians(seg.direction)) * cand
            allow_inflated = self.map.cell_of(end_x, end_y) == self.goal_cell
            if not self._swept_blocked(
                self.pose.x, self.pose.y, seg.direction, cand,
                allow_inflated=allow_inflated,
            )[0]:
                return seg.direction, cand, seg
        return None, None, seg

    def _ban_segment(self, path: list[tuple[int, int]], seg: _Segment) -> None:
        for c in range(seg.si, seg.sj):
            self.banned.add(tuple(sorted((path[c], path[c + 1]))))

    def _rotate(self, target_deg: float) -> bool:
        p = self.params
        t = normalize_deg(target_deg)
        # HW 회전 정밀도(ROT_EARLY_DEG 등) 내 오차는 목표값으로 수용 (무한 재시도 방지)
        if angle_diff_deg(self.pose.theta_deg, t) <= p.rotate_tol_deg:
            self.pose.theta_deg = t
            return True
        before = self.pose.theta_deg
        result = self.car.rotate(t, p.omega_max)
        self.budget += 1
        self._log(
            f"[{self.budget:02d}] 회전 → {t:.1f}° (이전 {before:.1f}°)"
        )
        if result == MoveResult.REFUSED:
            code = getattr(self.car, "last_refused_code", "?")
            if code == "ESTOP":
                # E-STOP 래치: 판단 문서상 즉시 실패 (clear_estop이 있어야 함)
                self.fail_reason = "E-STOP 래치 거부 (rotate)"
                self._log("실패: " + self.fail_reason)
                return False
            self._log(f"회전 거부(code={code}) → 재계획")
            return True  # 방향 유지, 재계획으로 처리
        if result == MoveResult.ESTOPPED:
            self.fail_reason = "회전 중 긴급정지 (전제 위반)"
            self._log("실패: " + self.fail_reason)
            return False
        # 완료: done의 실측 회전각(actual_deg)으로 자세 스냅
        fb = getattr(self.car, "last_feedback", None)
        actual = fb.get("actual_deg") if fb else None
        if actual is not None:
            self.pose.theta_deg = normalize_deg(before + float(actual))
        else:
            self.pose.theta_deg = t
        self._stall = 0
        return True

    def _execute_move(
        self,
        psi: float,
        length: float,
        path: list | None = None,
        seg: _Segment | None = None,
    ) -> bool | None:
        """한 스텝 이동을 실행한다.

        - 직전 거리 검증 (d_f − L ≥ X + 여유) 후 격자 단위로 절단
        - 이미 다녀온 간선의 재통과는 진동 신호이므로 금지하고 재계획
        - 반환: True=이동 완료 / None=재계획 필요 / False=긴급정지 실패
        """
        p = self.params
        step = (
            p.res
            if abs(psi % 90.0) < 1e-9
            else p.res * math.sqrt(2.0)
        )
        # 직전 거리 검증: 이동 종료 시 예측 센서값 = d_f - L >= X + 여유
        d_avail = (
            float("inf")
            if self._front is None
            else self._front - p.margin_m
        )
        l_cmd = math.floor(min(length, d_avail) / step + 1e-9) * step
        if l_cmd < p.min_step - 1e-9:
            if path is not None and seg is not None:
                self._ban_segment(path, seg)
            self._log(
                f"전방 여유 부족 (d={_fmt_dist(self._front)}) → 재계획"
            )
            return None

        ux, uy = unit(psi)
        start_cell = self.map.cell_of(self.pose.x, self.pose.y)
        end_cell = self.map.cell_of(
            self.pose.x + ux * l_cmd, self.pose.y + uy * l_cmd
        )
        pair = (
            tuple(sorted((start_cell, end_cell)))
            if start_cell is not None and end_cell is not None
            else None
        )
        if pair is not None and pair in self.traversed:
            self.banned.add(pair)
            self._log("이미 다녀온 간선 → 금지 후 재계획 (진동 방지)")
            return None

        # HW 명령 전송
        result = self.car.move(l_cmd, p.v_max)
        self.budget += 1
        self._log(
            f"[{self.budget:02d}] 이동 {l_cmd:.2f}m 방향 {self.pose.theta_deg:.0f}°"
        )
        if result == MoveResult.REFUSED:
            code = getattr(self.car, "last_refused_code", "?")
            if code == "ESTOP":
                self.fail_reason = "E-STOP 래치 거부 (move)"
                self._log("실패: " + self.fail_reason)
                return False
            # 실행 전 거부(OBSTACLE 등): 충돌 위험이 아닌 막힘 → 재계획
            if path is not None and seg is not None:
                self._ban_segment(path, seg)
            self._log(f"명령 거부(code={code}) → 간선 금지 후 재계획")
            return None
        if result == MoveResult.ESTOPPED:
            self.fail_reason = "이동 중 긴급정지 발동"
            self._log("실패: 긴급정지 발동 → 즉시 실패")
            return False
        # 완료: done의 실측 이동거리(actual_mm)로 자세 스냅 (feedback 없으면 목표값)
        self._apply_move_feedback(l_cmd)
        self._stall = 0
        if pair is not None:
            self.traversed.add(pair)
        return True

    def _apply_move_feedback(self, l_cmd: float) -> None:
        """이동 완료 후 done의 실측값(actual_mm)으로 자세 보정.

        CarInterface 계약상 기본은 '정확히 l_cmd 만큼 이동'. 실 HW 어댑터가
        last_feedback에 done(OK)을 제공하면 실측 이동거리를 우선 쓴다.
        """
        fb = getattr(self.car, "last_feedback", None)
        actual = fb.get("actual_mm") if fb else None
        if actual is not None:
            self.pose = self.pose.moved(float(actual) / 1000.0)
        else:
            self.pose = self.pose.moved(l_cmd)

    # --- 후진 주차 단계 -----------------------------------------------------

    def _pmove(
        self,
        direction_deg: float,
        length: float,
        reverse: bool = False,
        what: str = "정밀 이동",
    ) -> bool:
        """주차 단계의 정밀(격자 무관) 이동.

        회전(필요시) → swept 검증(INFLATED 허용, 실측 장애물은 차단) →
        회전 후 신규 폴링으로 진행 방향 필수 여유 검증 → 이동 → done 실측 스냅.
        실패 시 fail_reason을 남기고 False.
        """
        p = self.params
        if not self._rotate(direction_deg):
            return False
        # swept는 실제 이동 방향 기준: 후진이면 이동은 heading 반대쪽으로 일어난다
        sweep_dir = normalize_deg(direction_deg + (180.0 if reverse else 0.0))
        blocked, _ = self._swept_blocked(
            self.pose.x, self.pose.y, sweep_dir, length, allow_inflated=True
        )
        if blocked:
            self.fail_reason = f"{what}: swept area 차단"
            self._log("실패: " + self.fail_reason)
            return False
        # 회전 후 최신 센서값으로 재폴링 (진행 방향 여유는 실측 기준)
        front, rear = self.car.read_sonar()
        self.map.update_from_pose(
            self.pose, front, rear, p.sensor_offset, p.free_half_deg, p.inflation_cells
        )
        self._front, self._rear = front, rear
        d = rear if reverse else front
        if d is not None and length + p.clearance_m > d:
            self.fail_reason = (
                f"{what}: 진행 방향 여유 부족 "
                f"(측정 {_fmt_dist(d)}, 필요 {length + p.clearance_m:.2f}m)"
            )
            self._log("실패: " + self.fail_reason)
            return False
        dist = -length if reverse else length
        result = self.car.move(dist, p.v_max)
        self.budget += 1
        self._log(
            f"[{self.budget:02d}] {what}: {length:.3f}m "
            f"{'후진' if reverse else '전진'} (방향 {self.pose.theta_deg:.0f}°)"
        )
        if result == MoveResult.REFUSED:
            code = getattr(self.car, "last_refused_code", "?")
            self.fail_reason = (
                f"{what}: E-STOP 래치 거부" if code == "ESTOP"
                else f"{what}: 명령 거부 (code={code})"
            )
            self._log("실패: " + self.fail_reason)
            return False
        if result == MoveResult.ESTOPPED:
            self.fail_reason = f"{what}: 긴급정지 발동"
            self._log("실패: 긴급정지 발동 → 즉시 실패")
            return False
        fb = getattr(self.car, "last_feedback", None)
        actual = fb.get("actual_mm") if fb else None
        if actual is not None:
            self.pose = self.pose.moved(float(actual) / 1000.0)
        else:
            self.pose = self.pose.moved(dist)
        self._stall = 0
        return True

    def _lateral_offset(self) -> float:
        """진입 축의 법선(+90°) 방향 오프셋. + = 현재 위치가 법선 쪽."""
        ux, uy = unit(self.axis_deg)
        nx, ny = -uy, ux
        dx = self.entry_point[0] - self.pose.x
        dy = self.entry_point[1] - self.pose.y
        return dx * nx + dy * ny

    def _park_align_step(self) -> str:
        """② 정렬: 축 오프셋 보정(자유 각도) → 축 방향 회전(코 = 진입점 쪽)."""
        p = self.params
        lateral = self._lateral_offset()
        if abs(lateral) > p.align_tol_m:
            self._fix_count += 1
            if self._fix_count > p.max_parking_fix:
                self.fail_reason = (
                    f"진입 정렬 초과 시도 (옆 오차 {lateral*100:.1f}cm)"
                )
                self._log("실패: " + self.fail_reason)
                return "fail"
            side_deg = (
                self.normal_deg
                if lateral > 0
                else normalize_deg(self.normal_deg + 180.0)
            )
            if not self._pmove(side_deg, abs(lateral), what="옆 정렬"):
                return "fail"
            return "pending"
        if angle_diff_deg(self.pose.theta_deg, self.axis_deg) > p.angle_tol:
            if not self._rotate(self.axis_deg):
                return "fail"
            return "pending"
        return "ok"

    def _park_entry_step(self) -> str:
        """③ 진입: 슬롯 중심까지 남은 축 방향 거리를 정확히 후진.

        along = (pose − C)·u: 슬롯 중심에서 축 바깥쪽으로 나와 있는 거리.
        후진하면 along이 0이 된다.
        """
        ux, uy = unit(self.axis_deg)
        along = (
            (self.pose.x - self.slot_center[0]) * ux
            + (self.pose.y - self.slot_center[1]) * uy
        )
        if along <= self.params.parking_pos_tol_m:
            self._phase = "finish"  # 이미 들어옴 → 판정 단계로
            return "pending"
        self._phase = "finish"
        if not self._pmove(self.axis_deg, along, reverse=True, what="후진 진입"):
            return "fail"
        return "pending"

    def _park_finish_step(self) -> str:
        """④ 판정·보정: 슬롯 중심에 차체가 있는지, 없으면 최대 보정 횟수만큼."""
        p = self.params
        ex_err = self.slot_center[0] - self.pose.x
        ey_err = self.slot_center[1] - self.pose.y
        pos_err = math.hypot(ex_err, ey_err)
        ang_ok = angle_diff_deg(self.pose.theta_deg, self.axis_deg) <= p.angle_tol
        if pos_err <= p.parking_pos_tol_m and ang_ok:
            return "ok"
        self._fix_count += 1
        if self._fix_count > p.max_parking_fix:
            self.fail_reason = (
                f"주차 보정 초과 (위치오차 {pos_err*100:.1f}cm, "
                f"각도 {angle_diff_deg(self.pose.theta_deg, self.axis_deg):.1f}°)"
            )
            self._log("실패: " + self.fail_reason)
            return "fail"
        ux, uy = unit(self.axis_deg)
        along = (-ex_err) * ux + (-ey_err) * uy    # + = 더 후진 필요, - = 지나침
        lat = ex_err * (-uy) + ey_err * ux         # + = 법선 쪽 보정 필요
        self._log(
            f"주차 오차: 위치 {pos_err*100:.1f}cm (옆 {lat*100:+.1f}cm, 축 {along*100:+.1f}cm)"
        )
        if abs(lat) > p.align_tol_m:
            side = (
                self.normal_deg
                if lat > 0
                else normalize_deg(self.normal_deg + 180.0)
            )
            if not self._pmove(side, abs(lat), what="주차 보정(옆)"):
                return "fail"
            return "pending"
        if abs(along) > p.parking_pos_tol_m:
            if not self._pmove(
                self.axis_deg, abs(along), reverse=(along > 0), what="주차 보정(축)"
            ):
                return "fail"
            return "pending"
        if not self._rotate(self.axis_deg):
            return "fail"
        return "pending"

    def _choose_wander(self) -> tuple[float | None, float]:
        """경로·탐사 모두 불가 시의 임기응변.

        도달 가능한 이웃 셀 중, 이동 후 새로 얻을 정보(unknown)가 가장 많은
        45도 방향 한 스텝을 고른다. INFLATED(추정 버퍼)는 허용한다
        (실측 장애물은 여전히 금지). 새 자세에서 폴링/재계획으로 탈출을 노린다.
        """
        p = self.params
        cur = self.map.cell_of(self.pose.x, self.pose.y)
        if cur is None:
            return (None, 0.0)
        cx, cy = self.map.cell_center(*cur)
        best: float | None = None
        best_score = 0.0
        best_len = 0.0
        for a in range(0, 360, 45):
            af = float(a)
            if (cur, af) in self._wander_fail:
                continue  # 이전에 실패한 방향 제외
            step = p.res if a % 90 == 0 else p.res * math.sqrt(2.0)
            ux, uy = unit(af)
            nb = self.map.cell_of(cx + ux * step, cy + uy * step)
            if nb is None or nb == cur:
                continue
            pair = tuple(sorted((cur, nb)))
            if pair in self.traversed:
                continue
            if self._swept_blocked(cx, cy, af, step, allow_inflated=True)[0]:
                continue
            fx, fy = cx + ux * step + ux * p.sensor_offset, cy + uy * step + uy * p.sensor_offset
            rx, ry = cx + ux * step - ux * p.sensor_offset, cy + uy * step - uy * p.sensor_offset
            cnt = self._unknown_along(fx, fy, af) + self._unknown_along(rx, ry, (a + 180) % 360)
            score = cnt - angle_diff_deg(self.pose.theta_deg, af) / 360.0 * 0.2
            if score > best_score:
                best_score = score
                best = af
                best_len = step
        return (best, best_len)

    # --- 메인 루프 ---------------------------------------------------------

    def run(self) -> bool:
        """자동주차 (후진 진입) 실행. 성공 True, 실패 False.

        ① travel: 진입점 E(슬롯 축 위, 입구 앞)까지 45도 격자 루프로 기동
        ② align: 축 법선 옆 정렬 보정 → 축 방향 회전 (코가 진입점 쪽)
        ③ entry: 정확한 남은 거리만큼 후진 (후방 여유 검증)
        ④ finish: 위치·각도 판정, 미달 시 최대 보정 횟수만큼 보정
        """
        p = self.params
        target = self.perceptor.detect_target()
        cx, cy = target.x_m, target.y_m
        slot_len = target.slot_len_m or p.parking_slot_len_m
        slot_wid = target.slot_wid_m or p.parking_slot_wid_m

        # 진입 축: 슬롯 축의 두 방향 중, 진입점이 시작점에 가까운 쪽.
        # 진입점 E = 슬롯 중심 + 축방향 × (슬롯 반길이 + 차체 반장 + 여유)
        entry_dist = slot_len / 2.0 + p.car_len / 2.0 + p.entry_margin_m
        best = None
        for axis in (normalize_deg(target.phi_deg), normalize_deg(target.phi_deg + 180.0)):
            ux, uy = unit(axis)
            ex, ey = cx + ux * entry_dist, cy + uy * entry_dist
            d = math.hypot(ex, ey)  # 시작점에서의 거리
            if best is None or d < best[0]:
                best = (d, axis, (ex, ey))
        _, self.axis_deg, (ex, ey) = best
        self.normal_deg = normalize_deg(self.axis_deg + 90.0)
        self.slot_center = (cx, cy)
        self.entry_point = (ex, ey)
        self.slot_len = slot_len
        self.slot_wid = slot_wid
        self.entry_dist = entry_dist
        self._fix_count = 0
        self._phase = "travel"
        self.target = (ex, ey)  # 탐사 점수용 진행 목표 (진입점)
        self.phi = normalize_deg(target.phi_deg)  # 기록용

        # 탐색 영역 K: 시작점·슬롯 중심·진입점을 포함하는 AABB ± w_expand
        pts = ((0.0, 0.0), (cx, cy), (ex, ey))
        kx0 = min(q[0] for q in pts) - p.w_expand
        kx1 = max(q[0] for q in pts) + p.w_expand
        ky0 = min(q[1] for q in pts) - p.w_expand
        ky1 = max(q[1] for q in pts) + p.w_expand
        self.map = GridMap(
            (kx0 - p.res, ky0 - p.res, kx1 + p.res, ky1 + p.res), p.res
        )
        self.map.set_outside_k((kx0, ky0, kx1, ky1))

        self.goal_cell = self.map.cell_of(ex, ey)  # travel 단계 격자 목표 = 진입점
        self.pose = Pose(0.0, 0.0, 0.0)
        self.budget = 0
        self.banned = set()
        self.traversed = set()
        self._wander_fail = set()
        self._edge_cache = {}
        self._stall = 0
        self._pending_move = None
        self.fail_reason = None
        self.trace = []
        self._front = None
        self._rear = None
        prev_version = -1
        self._log(
            f"슬롯 중심=({cx:.2f},{cy:.2f}) 축={self.axis_deg:.1f}° "
            f"후진 진입, 진입점=({ex:.2f},{ey:.2f}) "
            f"슬롯 {slot_len*100:.0f}x{slot_wid*100:.0f}cm 격자={self.map.nx}x{self.map.ny}"
        )

        while True:
            # 1) 정지 상태 폴링 → 지도 갱신
            front, rear = self.car.read_sonar()
            self.map.update_from_pose(
                self.pose,
                front,
                rear,
                p.sensor_offset,
                p.free_half_deg,
                p.inflation_cells,
            )
            self._front, self._rear = front, rear
            self._log(
                f"측정 @({self.pose.x:.2f},{self.pose.y:.2f},{self.pose.theta_deg:.1f}°) "
                f"전방={_fmt_dist(front)} 후방={_fmt_dist(rear)}"
            )
            # 지도가 실제로 바뀌면 정체 카운터 리셋
            if self.map.version != prev_version:
                self._stall = 0
                prev_version = self.map.version

            # 2) 예산 검사 (모든 단계의 명령 공통)
            if self.budget >= p.budget:
                self.fail_reason = f"명령 예산 초과 (N={p.budget})"
                self._log("실패: " + self.fail_reason)
                return False

            # 3) 단계 머신 (travel → align → entry → finish)
            if self._phase == "travel":
                # 진입점 도달 검사
                if math.hypot(self.pose.x - ex, self.pose.y - ey) <= p.goal_tol:
                    self._log("진입점 도달 → 사이드 정렬")
                    self._phase = "align"
                    continue  # 이 반복의 travel 계획은 건너뛴다
            elif self._phase == "align":
                status = self._park_align_step()
                if status == "fail":
                    return False
                if status == "ok":
                    self._phase = "entry"
                continue
            elif self._phase == "entry":
                status = self._park_entry_step()
                if status == "fail":
                    return False
                continue
            elif self._phase == "finish":
                status = self._park_finish_step()
                if status == "ok":
                    self._log("주차 완료 → 성공")
                    return True
                if status == "fail":
                    return False
                continue

            # 3-b) 정체 감지: 명령 없이 재계획만 반복 중이면 강제 wander로
            #      새 자세를 만들어 루프를 깬다 (주머니 갇힘 / 오프래티스 차단 대응)
            if self._stall > p.stall_limit:
                psi_w, length_w = self._choose_wander()
                if psi_w is None:
                    self.fail_reason = "계획 정체 & 탈출 불가"
                    self._log("실패: 재계획 정체, 새로 볼 방향 없음")
                    return False
                self._log(f"정체 감지 (>{p.stall_limit}) → 강제 wander")
                if angle_diff_deg(self.pose.theta_deg, psi_w) > 1e-6:
                    if not self._rotate(psi_w):
                        return False
                # 회전 완료 후 다음 폴링에서 예약 이동 실행 (중간에 계획기가 가로채지 않게)
                self._pending_move = (psi_w, length_w)
                continue

            # 3-c) wander 예약 이동 실행: 회전한 방향으로 반드시 한 스텝 전진
            if self._pending_move is not None:
                psi_w, length_w = self._pending_move
                self._pending_move = None
                cur = self.map.cell_of(self.pose.x, self.pose.y)
                wkey = (cur, psi_w) if cur is not None else None
                if not self._swept_blocked(
                    self.pose.x, self.pose.y, psi_w, length_w, allow_inflated=True
                )[0]:
                    result = self._execute_move(psi_w, length_w)
                    if result is False:
                        return False
                    if result is None:
                        self._stall += 1
                        if wkey is not None:
                            self._wander_fail.add(wkey)
                else:
                    self._stall += 1
                    if wkey is not None:
                        self._wander_fail.add(wkey)
                continue

            # 4) 경로 계획 (기하 실행 가능성 검증 포함)
            start_cell = self.map.cell_of(self.pose.x, self.pose.y)
            path = astar(
                self.map,
                start_cell,
                self.goal_cell,
                p.unknown_cost,
                self.banned,
                edge_ok=self._edge_ok,
            )
            # 4-b) 경로·탐사 모두 불가 → 임기응변(wander):
            #      도달 가능한 이웃 셀 중 이동 후 새로 얻을 정보가 가장 많은
            #      방향으로 한 스텝 이동해, 새 자세에서 정보를 얻어 탈출 시도.
            if path is None or len(path) < 2:
                probe_dir = self._choose_probe()
                if probe_dir is None:
                    psi_w, length_w = self._choose_wander()
                    if psi_w is None:
                        self.fail_reason = "경로 없음 & 탐사 불가"
                        self._log("실패: 경로 없음 & 새로 볼 방향 없음")
                        return False
                    if angle_diff_deg(self.pose.theta_deg, psi_w) > 1e-6:
                        if not self._rotate(psi_w):
                            return False
                    # 회전 후 예약 이동 (중간에 계획기가 가로채지 않게)
                    self._pending_move = (psi_w, length_w)
                    continue
                if angle_diff_deg(self.pose.theta_deg, probe_dir) < 1e-6:
                    self.fail_reason = "경로 없음 & 탐사 불가"
                    self._log("실패: 경로 없음 & 새로 볼 방향 없음")
                    return False
                if not self._rotate(probe_dir):
                    return False
                continue

            # 5) 이동 스텝
            psi, length, seg = self._pick_segment(path)
            if psi is None:
                self._ban_segment(path, seg)
                self._stall += 1
                self._log("세그먼트 차단 → 간선 금지 후 재계획")
                continue
            if angle_diff_deg(self.pose.theta_deg, psi) > 1e-6:
                if not self._rotate(psi):
                    return False
                continue

            result = self._execute_move(psi, length, path, seg)
            if result is False:
                return False
            if result is None:
                self._stall += 1
