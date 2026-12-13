"""mcu_bridge (제어 파트, TCP 5000 JSON) 연결 어댑터.

프로토콜: mega_pi/README.md '판단 모듈 연결 규격' (펌웨어 1.7 기준).

- 명령은 JSON 한 줄 (move/rotate/brake/clear_estop/ping), 응답은 ack/done.
- tel(20ms)에서 전·후방 초음파(front_mm/rear_mm)를 구독한다.
- 500ms 안에 1줄 이상 보내야 하므로 백그라운드 스레드가 150ms마다 ping을 보낸다.
- Mega rotate는 '상대 각도'인데 our rotate 계약은 '절대 목표 각도'이므로
  내부에서 현재 방향(_heading_deg)을 추적해 상대값으로 변환한다.
- done의 실측값(actual_mm/actual_deg)을 last_feedback으로 노출해,
  navigator가 자세 스냅에 쓸 수 있게 한다.
- AEB-L1 (판단 경로 긴급 제동, D-04, DEC-F-05/06, 2026-12-05): 이동 중 20 ms마다 오는 tel로
  진행 방향 초음파 거리 / 속도 = TTC를 계산해, 임계값 이하가 연속으로 나오면 즉시 brake.
  Mega AEB-L0(거리 100 mm)보다 먼저, 판단이 계획한 정지점 안쪽에 새로 나타난 장애물에 반응한다.
"""

from __future__ import annotations

import json
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Callable

from ..geometry import normalize_deg
from ..interfaces import CarInterface, MoveResult

# Mega 명령 범위 (mega_pi/README.md)
MOVE_DIST_LIMIT_MM = 5000.0
MOVE_SPEED_MIN_MMPS = 50.0
MOVE_SPEED_MAX_MMPS = 400.0
ROTATE_ANGLE_LIMIT_DEG = 360.0
ROTATE_RATE_MIN_DPS = 15.0
ROTATE_RATE_MAX_DPS = 90.0

# tel: 거리 9999 = 물체 없음, -1 = 측정 전
SONAR_NONE_MM = 9999.0


@dataclass
class BridgeConfig:
    host: str = "127.0.0.1"
    port: int = 5000
    connect_timeout: float = 5.0
    boot_timeout: float = 8.0  # boot/tel 첫 수신 대기
    hb_interval: float = 0.15  # 500ms 규칙 여유
    ack_timeout: float = 10.0
    manual_release_timeout: float = 2.0
    # AEB-L1 (TTC) — DEC-F-05/06. ttc_s: 이 시간 안에 닿을 거리면 위험 (150 mm/s에서 1.0 s = 15 cm).
    #   Mega AEB-L0(100 mm)보다 충분히 먼저 서도록 (연속 2번 확인 + 제동 거리 약 15 mm를 빼도 약 13 cm에 섬).
    # ttc_margin_mm: 계획한 정지점(남은 이동거리)보다 이만큼 안쪽에 있는 장애물만 위험으로 봄.
    #   판단은 출발 전 '이동 거리 + 15 cm' 여유를 확인하므로, 원래 있던 벽에는 반응하지 않고
    #   이동 중 새로 나타난 장애물에만 반응한다.
    # ttc_confirm: 초음파 한 번 튐을 거르려고 연속 몇 번 위험이어야 제동하는지 (Mega AEB와 같은 2번)
    ttc_enable: bool = True
    ttc_s: float = 1.0
    ttc_margin_mm: float = 100.0
    ttc_min_speed_mmps: float = 30.0
    ttc_confirm: int = 2


class McuBridgeCar(CarInterface):
    """mcu_bridge TCP 서버에 붙어 CarInterface 계약을 수행한다.

    사용 후 close() (또는 context manager)로 정리한다.
    """

    def __init__(
        self,
        cfg: BridgeConfig | None = None,
        log: Callable[[str], None] | None = None,
    ):
        self.cfg = cfg or BridgeConfig()
        self._log = log or (lambda _s: None)
        self._sock = socket.create_connection(
            (self.cfg.host, self.cfg.port), timeout=self.cfg.connect_timeout
        )
        self._sock.settimeout(1.0)
        self._rfile = self._sock.makefile("r", encoding="utf-8")
        self._write_lock = threading.Lock()
        self._cond = threading.Condition()
        self._id = 0
        self._pending: dict[int, dict] = {}  # id -> {"ack":…, "done":…}
        self._tel: dict | None = None
        self._boot: dict | None = None
        self._estop_latched = False
        self._closed = False
        self._heading_deg = 0.0  # 우리 좌표계 기준 차량 방향 (rotate로만 변함)
        # 마지막 완료 명령의 실측값 (자세 스냅용) — navigator가 읽는다
        self.last_feedback: dict | None = None
        self.last_refused_code: str = "?"
        # tel yaw 기반 회전각 추적 (실차에서 정확. SimCar는 이 속성이 없어 done 기반 유지)
        self._track_tel_yaw = True
        self._yaw0_deg: float | None = None  # 세션 시작 시 Mega yaw (좌표계 원점 오프셋)
        self._tel_count = 0  # 받은 tel 수 (명령 완료 뒤 새 tel을 기다리는 데 씀)
        # AEB-L1 (TTC): 진행 중인 move 하나를 감시. 마지막 발동 정보와 계산 시간 통계 (DEC-NF-02)
        self._active_move: dict | None = None
        self.last_aeb: dict | None = None
        self.ttc_stats = {"checks": 0, "max_us": 0.0, "fired": 0}

        self._reader = threading.Thread(target=self._reader_loop, daemon=True)
        self._heartbeat = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self._reader.start()
        self._heartbeat.start()
        # Mega 부팅/상태 보고 첫 수신 대기 (부트 중 명령은 NO_MEGA로 거부됨)
        deadline = time.monotonic() + self.cfg.boot_timeout
        while time.monotonic() < deadline:
            if self._boot is not None or self._tel is not None:
                break
            time.sleep(0.05)

    # --- 상·하위 프로토콜 ---------------------------------------------------

    def _send(self, obj: dict) -> None:
        line = json.dumps(obj, ensure_ascii=False) + "\n"
        with self._write_lock:
            self._sock.sendall(line.encode("utf-8"))

    def _reader_loop(self) -> None:
        try:
            for line in self._rfile:
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except (json.JSONDecodeError, UnicodeDecodeError):
                    continue  # 브리지가 ? 로 바꾼 깨진 줄 등
                self._dispatch(msg)
        except (OSError, ValueError):
            pass
        finally:
            # 연결 끊김: 기다리던 명령들에 거부로 응답해 블로킹 해제
            with self._cond:
                for wid, pend in self._pending.items():
                    pend.setdefault("done", {"type": "done", "result": "FAIL", "reason": "BRIDGE_LOST"})
                self._cond.notify_all()

    def _dispatch(self, msg: dict) -> None:
        t = msg.get("type")
        if t == "tel":
            self._tel = msg
            self._tel_count += 1
            # Mega 기체 측정 yaw로 회전 상대각 계산 정확도를 높인다.
            # 주의: Mega yaw는 '부팅 자세' 기준이 아니라 세션 시작 자세를 원점으로 둔다
            # (차를 미리 조종했을 수 있음). 판단 좌표계 = 세션 시작 자세.
            if self._track_tel_yaw and msg.get("yaw_deg") is not None:
                yaw = float(msg["yaw_deg"])
                if self._yaw0_deg is None:
                    self._yaw0_deg = yaw
                self._heading_deg = normalize_deg(yaw - self._yaw0_deg)
            self._ttc_check(msg)
        elif t == "boot":
            self._boot = msg
        elif t == "event" and msg.get("event") == "ESTOP":
            self._estop_latched = True
            self._log("event ESTOP 수신")
        elif t in ("ack", "done"):
            wid = msg.get("id")
            if wid is not None:
                with self._cond:
                    pend = self._pending.get(wid)
                    if pend is not None:
                        pend[msg["type"]] = msg
                        self._cond.notify_all()
            # 이동·회전의 done만 실측값으로 씀 (AEB-L1이 보낸 brake의 done이 move 실측값을 덮지 않게)
            if t == "done" and msg.get("cmd") in ("move", "rotate"):
                self.last_feedback = msg
        else:
            self._log(f"bridge[{t}]: {msg}")

    def _heartbeat_loop(self) -> None:
        while not self._closed:
            time.sleep(self.cfg.hb_interval)
            try:
                self._send({"cmd": "ping"})
            except OSError:
                return

    # --- 명령 전송 ----------------------------------------------------------

    def _next_id(self) -> int:
        self._id += 1
        return self._id

    def _ttc_check(self, tel: dict) -> None:
        """AEB-L1: tel 한 줄마다 TTC 계산 (리더 스레드에서 바로 실행 → 감지부터 brake까지 tel 1주기 안)."""
        am = self._active_move
        if am is None or am["fired"] or not self.cfg.ttc_enable:
            return
        t0 = time.perf_counter()
        ack = am["pend"].get("ack")
        if ack is None or not ack.get("ok", False):
            return
        seq = ack.get("seq")
        if seq is not None and tel.get("cmd_seq") is not None and tel["cmd_seq"] != seq:
            return  # 이전 명령의 tel
        key = "front_mm" if am["sign"] > 0 else "rear_mm"
        dist = tel.get(key)
        v = abs(float(tel.get("v_mmps") or 0.0))
        risk = False
        ttc = rem = None
        if dist is not None and 0 <= float(dist) < SONAR_NONE_MM and v >= self.cfg.ttc_min_speed_mmps:
            dist = float(dist)
            ttc = dist / v
            cd = tel.get("cmd_dist_mm")
            rem = max(0.0, am["target_mm"] - abs(float(cd))) if cd is not None else None
            risk = ttc <= self.cfg.ttc_s and (rem is None or dist <= rem + self.cfg.ttc_margin_mm)
        am["hits"] = am["hits"] + 1 if risk else 0
        fire = am["hits"] >= self.cfg.ttc_confirm
        if fire:
            am["fired"] = True
            try:
                self._send({"cmd": "brake"})
            except OSError:
                pass
        us = (time.perf_counter() - t0) * 1e6
        st = self.ttc_stats
        st["checks"] += 1
        st["max_us"] = max(st["max_us"], us)
        if fire:
            st["fired"] += 1
            info = {"sensor": key[:-3], "dist_mm": dist, "v_mmps": v, "ttc_s": round(ttc, 3),
                    "remaining_mm": rem, "calc_us": round(us, 1)}
            with self._cond:
                am["pend"]["ttc"] = info
                self._cond.notify_all()
            self._log(f"AEB-L1: TTC {ttc:.2f}s ({info['sensor']} {dist:.0f}mm, {v:.0f}mm/s, "
                      f"남은 이동 {rem if rem is None else round(rem)}mm) → brake")

    def _move_cmd(self, cmd: dict, motion_timeout: float, ttc_sign: int = 0) -> MoveResult:
        wid = self._next_id()
        cmd = {"id": wid, **cmd}
        pend: dict = {}
        with self._cond:
            self._pending[wid] = pend
        if ttc_sign:
            self._active_move = {"id": wid, "pend": pend, "sign": ttc_sign,
                                 "target_mm": abs(float(cmd.get("dist_mm", 0))), "hits": 0, "fired": False}
        try:
            self._send(cmd)
            deadline = time.monotonic() + max(motion_timeout, self.cfg.ack_timeout)
            with self._cond:
                while pend.get("done") is None:
                    ack = pend.get("ack")
                    if ack is not None and not ack.get("ok", False):
                        break  # 실행 전 거부 → done은 오지 않음
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        self.last_refused_code = "LOCAL_TIMEOUT"
                        return MoveResult.REFUSED
                    self._cond.wait(timeout=min(remaining, 0.5))
            # 대기 해제: ack 거부 / done 도착 / 연결 끊김
            ack = pend.get("ack")
            if ack is not None and not ack.get("ok", False):
                code = ack.get("code", "?")
                self.last_refused_code = code
                self._log(f"ack 거부: {cmd['cmd']} code={code}")
                return MoveResult.REFUSED
            done = pend.get("done")
            if done is None:  # 연결 끊김 등
                self.last_refused_code = "BRIDGE_LOST"
                return MoveResult.REFUSED
            result = done.get("result")
            reason = done.get("reason", "NONE")
            if result == "OK":
                return MoveResult.COMPLETED
            if pend.get("ttc") is not None and reason in ("BRAKE", "PREEMPT", "NONE"):
                # 판단 AEB-L1이 세운 것 (Mega가 brake로 ABORT 보고). E-STOP 아님
                self.last_aeb = dict(pend["ttc"], actual_mm=done.get("actual_mm"))
                return MoveResult.AEB_STOPPED
            if reason == "OBSTACLE" and result == "FAIL":
                # 출발 전 초음파 확인 거부 — 긴급정지가 아니라 경로 막힘
                self.last_refused_code = "OBSTACLE"
                return MoveResult.REFUSED
            # ABORT/FAIL: AEB·감시 정지 등 → 긴급정지 취급
            self._log(f"done 실패: {cmd['cmd']} result={result} reason={reason}")
            return MoveResult.ESTOPPED
        finally:
            self._active_move = None
            with self._cond:
                self._pending.pop(wid, None)

    def _ensure_auto(self) -> bool:
        """수동(MANUAL) 모드였으면 brake로 해제하고 IDLE 복귀를 기다린다.

        tel이 아직 없으면(초기) 모드를 알 수 없으므로 미리 brake를 한 번 보낸다.
        IDLE에서의 brake는 무해하다 (멈춘 상태 유지).
        """
        # tel 첫 수신까지 짧게 대기
        deadline = time.monotonic() + 1.0
        while self._tel is None and time.monotonic() < deadline:
            time.sleep(0.05)
        mode = (self._tel or {}).get("mode")
        if mode is None:
            try:
                self._send({"cmd": "brake"})  # 모드 미상 → 안전하게 정지 후 진행
            except OSError:
                return False
            mode = (self._tel or {}).get("mode")
        release_deadline = time.monotonic() + self.cfg.manual_release_timeout
        for _ in range(3):
            if mode != "MANUAL":
                return True
            self._log("MANUAL 감지 → brake로 해제 시도")
            try:
                self._send({"cmd": "brake"})
            except OSError:
                return False
            while time.monotonic() < release_deadline:
                time.sleep(0.1)
                if (self._tel or {}).get("mode") != "MANUAL":
                    return True
            mode = (self._tel or {}).get("mode")
        self._log("MANUAL 해제 실패")
        return False

    # --- CarInterface 계약 --------------------------------------------------

    def move(self, distance_m: float, max_speed_mps: float) -> MoveResult:
        dist_mm = max(-MOVE_DIST_LIMIT_MM, min(MOVE_DIST_LIMIT_MM, distance_m * 1000.0))
        speed_mmps = max(
            MOVE_SPEED_MIN_MMPS,
            min(MOVE_SPEED_MAX_MMPS, max_speed_mps * 1000.0),
        )
        if not self._ensure_auto():
            self.last_refused_code = "MANUAL"
            return MoveResult.REFUSED
        motion_timeout = abs(dist_mm) / speed_mmps + 15.0
        result = self._move_cmd(
            {"cmd": "move", "dist_mm": int(round(dist_mm)), "speed_mmps": int(round(speed_mmps))},
            motion_timeout,
            ttc_sign=1 if dist_mm > 0 else -1,
        )
        if result in (MoveResult.COMPLETED, MoveResult.AEB_STOPPED) and self._yaw_tracking():
            self._wait_fresh_tel()  # 직진 뒤 실측 방향(heading_deg)을 최신으로
        return result

    def rotate(self, target_deg: float, max_rate_dps: float) -> MoveResult:
        # 계약은 절대 목표 각도, Mega rotate는 상대 각도 → 내부에서 변환
        delta = normalize_deg(target_deg - self._heading_deg)
        clamped = max(-ROTATE_ANGLE_LIMIT_DEG, min(ROTATE_ANGLE_LIMIT_DEG, delta))
        rate = max(
            ROTATE_RATE_MIN_DPS,
            min(ROTATE_RATE_MAX_DPS, max_rate_dps),
        )
        if not self._ensure_auto():
            self.last_refused_code = "MANUAL"
            return MoveResult.REFUSED
        motion_timeout = (abs(clamped) / rate) + 15.0
        result = self._move_cmd(
            # 0.1° 단위로 보냄 (Mega 규격). 예전엔 정수로 반올림해 0.5° 미만 오차가 0°로 나갔음
            {"cmd": "rotate", "angle_deg": round(clamped, 1), "rate_dps": int(round(rate))},
            motion_timeout,
        )
        if result == MoveResult.COMPLETED:
            if self._yaw_tracking():
                # tel yaw로 방향을 추적 중: done 값을 더하면, done보다 먼저 온 tel이 이미 반영한
                # 회전을 한 번 더 더하게 된다 (이중 계산). done 뒤의 새 tel을 기다려 그 값을 쓴다.
                self._wait_fresh_tel()
            else:
                fb = self.last_feedback or {}
                if fb.get("actual_deg") is not None:
                    self._heading_deg = normalize_deg(
                        self._heading_deg + float(fb["actual_deg"])
                    )
        return result

    def _yaw_tracking(self) -> bool:
        return self._track_tel_yaw and self._yaw0_deg is not None

    def _wait_fresh_tel(self, timeout: float = 0.2) -> None:
        """명령 완료(done) 뒤에 온 tel을 하나 받을 때까지 기다린다 (tel 20 ms 주기)."""
        n0 = self._tel_count
        deadline = time.monotonic() + timeout
        while self._tel_count == n0 and time.monotonic() < deadline:
            time.sleep(0.005)

    @property
    def heading_deg(self) -> float | None:
        """실측 방향 (deg, 세션 시작 자세 기준 CCW). tel yaw 추적 중일 때만, 아니면 None.

        navigator가 자기 자세의 방향을 이 값으로 맞춘다 (직진 중 틀어짐 반영).
        """
        return self._heading_deg if self._yaw_tracking() else None

    def read_sonar(self) -> tuple[float | None, float | None]:
        tel = self._tel
        if tel is None:
            return None, None
        return _mm_to_m(tel.get("front_mm")), _mm_to_m(tel.get("rear_mm"))

    # --- 보조 ---------------------------------------------------------------

    @property
    def mode(self) -> str | None:
        return (self._tel or {}).get("mode")

    @property
    def pose_report(self) -> dict | None:
        """Mega의 odometry 추정값 (tel의 x/y/yaw) — 디버그용."""
        tel = self._tel
        if tel is None:
            return None
        return {
            "x_mm": tel.get("x_mm"),
            "y_mm": tel.get("y_mm"),
            "yaw_deg": tel.get("yaw_deg"),
        }

    def close(self) -> None:
        self._closed = True
        try:
            self._send({"cmd": "brake"})  # 차를 멈춘 뒤 연결 종료
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass

    def __enter__(self) -> "McuBridgeCar":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def _mm_to_m(v) -> float | None:
    if v is None:
        return None
    v = float(v)
    if v == SONAR_NONE_MM or v < 0:
        return None  # 물체 없음 / 측정 전
    return v / 1000.0
