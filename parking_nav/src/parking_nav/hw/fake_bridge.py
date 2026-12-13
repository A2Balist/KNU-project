"""mcu_bridge 프로토콜의 오프라인 테스트용 가짜 서버.

실제 mcu_bridge의 응답 규격(boot/ack/done/tel)을 흉내 내어,
HW 어댑터와 navigator↔HW 경로를 실차 없이 검증한다.

- tel을 주기적으로 흘려보내며 sonar 값을 설정할 수 있다
- move/rotate는 ack(지연) → done(OK, actual 약간의 오차 포함)으로 응답
- 결함 주입: refusal_codes(실행 전 거부), estop_after(E-STOP 시뮬레이션),
  manual_mode(수동 → brake로 해제해야 함)
- 끼어드는 장애물(Intruder, 2026-12-05): 이동 중 진행 방향에 장애물이 나타나 다가옴.
  이때 move는 실제 Mega처럼 tel에 v_mmps·cmd_dist_mm·cmd_seq를 내고, brake를 받으면 ABORT(BRAKE),
  mega_aeb_mm 안으로 들어오면 Mega AEB-L0(ABORT AEB)로 멈춘다. 판단 AEB-L1(TTC) 시험용.
"""

from __future__ import annotations

import json
import socket
import threading
import time
from dataclasses import dataclass, field


@dataclass
class Intruder:
    """이동 중 진행 방향에 나타나는 장애물. 차가 after_mm 간 순간 gap_mm 앞에 나타나 차가 가는 만큼 가까워짐.

    clear_after_s: 나타난 뒤 이 시간(실제 초)이 지나면 사라짐 (None = 계속 있음).
    """

    after_mm: float = 100.0
    gap_mm: float = 250.0
    sensor: str = "front"
    clear_after_s: float | None = 0.6


@dataclass
class Faults:
    """결함 주입 시나리오."""

    refusal_codes: list[str] = field(default_factory=list)  # motion 명령마다 소모
    estop_after: int | None = None  # n번째 motion 명령의 done을 ABORT(AEB)로
    ack_lost: bool = False  # ack를 보내지 않음 (TIMEOUT 경로)


class FakeBridgeServer:
    """pytest에서 127.0.0.1:0 으로 띄워 실제 포트번호를 받아 쓴다."""

    def __init__(
        self,
        sonar_front_mm: float = 800.0,
        sonar_rear_mm: float = 9999.0,
        manual_mode: bool = False,
        faults: Faults | None = None,
        motion_scale: float = 0.02,  # 실제 이동 시간 축소 배율
        move_yaw_drift_deg: float = 0.0,  # 직진 한 번마다 방향이 틀어지는 양 (실차 흉내, tel yaw에 반영)
        tel_period: float = 0.02,
        intruder: Intruder | None = None,
        mega_aeb_mm: float | None = None,
    ):
        self.sonar_front_mm = sonar_front_mm
        self.sonar_rear_mm = sonar_rear_mm
        self.mode = "MANUAL" if manual_mode else "IDLE"
        self.faults = faults or Faults()
        self.motion_scale = motion_scale
        self.move_yaw_drift_deg = move_yaw_drift_deg
        self.tel_period = tel_period
        self.motion_count = 0
        self.yaw_deg = 0.0  # 누적 회전 (tel yaw_deg — 실차의 자이로 부합)
        self.intruder = intruder
        self.mega_aeb_mm = mega_aeb_mm
        self._intr = None           # {"t0": 나타난 시각, "at": 나타날 때 이동량, "seen": 감지된 값}
        self._motion: dict | None = None  # 진행 중 move (tel용)
        self._brake = threading.Event()
        self.brakes = 0
        self.aeb_count = 0

        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", 0))
        self._srv.listen(4)
        self.port = self._srv.getsockname()[1]
        self._stop = False
        self._threads: list[threading.Thread] = []
        self._t = threading.Thread(target=self._accept_loop, daemon=True)
        self._t.start()

    def sonar(self, which: str) -> float:
        base = self.sonar_front_mm if which == "front" else self.sonar_rear_mm
        it, st = self.intruder, self._intr
        if it is None or st is None or it.sensor != which:
            return base
        if it.clear_after_s is not None and time.monotonic() - st["t0"] > it.clear_after_s:
            return base
        mv = st.get("traveled", 0.0) - st["at"]
        return max(0.0, min(base, it.gap_mm - mv))

    @property
    def host(self) -> str:
        return "127.0.0.1"

    def _accept_loop(self) -> None:
        self._srv.settimeout(0.2)
        while not self._stop:
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            th = threading.Thread(
                target=self._client_loop, args=(conn,), daemon=True
            )
            th.start()
            self._threads.append(th)

    def _client_loop(self, conn: socket.socket) -> None:
        f = conn.makefile("r", encoding="utf-8")
        lock = threading.Lock()

        def send(obj: dict) -> None:
            try:
                with lock:
                    conn.sendall((json.dumps(obj) + "\n").encode("utf-8"))
            except OSError:
                pass

        send({"type": "boot", "fw": "1.7", "driver_ok": True, "imu": "ok"})

        stop_tel = threading.Event()

        def tel_loop() -> None:
            i = 0
            while not stop_tel.wait(self.tel_period):
                i += 1
                m = self._motion
                send({
                    "type": "tel",
                    "t_ms": i * 20,
                    "mode": self.mode,
                    "v_mmps": m["v"] if m else 0,
                    "cmd_dist_mm": m["dist"] if m else 0,
                    "cmd_seq": m["seq"] if m else 0,
                    "odo_mm": 0,
                    "x_mm": 0.0,
                    "y_mm": 0.0,
                    "yaw_deg": self.yaw_deg,   # 실제 Mega처럼 누적 회전각을 보냄 (예전엔 0 고정)
                    "yaw_rate_dps": 0.0,
                    "front_mm": self.sonar("front"),
                    "rear_mm": self.sonar("rear"),
                    "batt_v": 11.8,
                    "estop": False,
                })

        tt = threading.Thread(target=tel_loop, daemon=True)
        tt.start()
        self._threads.append(tt)

        def handle_motion(cmd: dict, is_move: bool) -> None:
            self.motion_count += 1
            n = self.motion_count
            faults = self.faults
            if faults.ack_lost:
                return  # 아무 답도 없음 (어댑터 타임아웃 경로)
            if self.mode == "MANUAL":
                cmd_name = cmd["cmd"]
                send({
                    "type": "ack", "seq": n, "cmd": cmd_name, "id": cmd.get("id"),
                    "ok": False, "code": "BUSY",
                })
                return
            code = faults.refusal_codes.pop(0) if faults.refusal_codes else "OK"
            if code != "OK":
                send({"type": "ack", "seq": n, "cmd": cmd["cmd"], "id": cmd.get("id"),
                      "ok": False, "code": code})
                return
            send({"type": "ack", "seq": n, "cmd": cmd["cmd"], "id": cmd.get("id"),
                  "ok": True, "code": "OK", "latency_us": 900})
            if is_move and (self.intruder is not None or self.mega_aeb_mm is not None):
                stepped_move(cmd, n)
                return
            if is_move:
                duration = abs(cmd["dist_mm"]) / max(cmd["speed_mmps"], 1)
                actual = cmd["dist_mm"] + (1 if cmd["dist_mm"] >= 0 else -1)
                done_extra = {"target_mm": cmd["dist_mm"],
                              "actual_mm": actual, "error_mm": actual - cmd["dist_mm"],
                              "heading_deg": 0.2}
            else:
                duration = abs(cmd["angle_deg"]) / max(cmd["rate_dps"], 1)
                actual = cmd["angle_deg"] + 1
                done_extra = {"target_deg": cmd["angle_deg"], "actual_deg": actual}
            time.sleep(duration * self.motion_scale)
            if self.faults.estop_after is not None and n >= self.faults.estop_after:
                send({"type": "event", "event": "AEB", "sensor": "front",
                      "dist_mm": 95, "v_mmps": 150})
                send({"type": "event", "event": "ESTOP"})
                send({"type": "done", "seq": n, "cmd": cmd["cmd"], "id": cmd.get("id"),
                      "result": "ABORT", "reason": "AEB", **done_extra})
                return
            if not is_move:
                self.yaw_deg += actual  # tel yaw_deg 갱신 (정상 완료분만)
            else:
                self.yaw_deg += self.move_yaw_drift_deg
            send({"type": "done", "seq": n, "cmd": cmd["cmd"], "id": cmd.get("id"),
                  "result": "OK", "reason": "NONE", **done_extra})

        def stepped_move(cmd: dict, n: int) -> None:
            """실제처럼 조금씩 움직이며 tel에 속도·이동량을 내고, brake·AEB로 중간에 섬."""
            sign = 1.0 if cmd["dist_mm"] >= 0 else -1.0
            target = abs(float(cmd["dist_mm"]))
            speed = float(cmd["speed_mmps"])
            which = "front" if sign > 0 else "rear"
            self._brake.clear()
            traveled = 0.0
            self._motion = {"seq": n, "v": sign * speed, "dist": 0.0}
            step = 0.005
            result, reason = "OK", "NONE"
            while traveled < target:
                if self._brake.is_set():
                    traveled = min(target, traveled + 10.0)  # 제동 거리
                    result, reason = "ABORT", "BRAKE"
                    break
                traveled = min(target, traveled + speed * step / self.motion_scale)
                self._motion["dist"] = sign * traveled
                it = self.intruder
                if it is not None and it.sensor == which:
                    if self._intr is None and traveled >= it.after_mm:
                        self._intr = {"t0": time.monotonic(), "at": traveled}
                    if self._intr is not None:
                        self._intr["traveled"] = traveled
                if self.mega_aeb_mm is not None and self.sonar(which) <= self.mega_aeb_mm:
                    self.aeb_count += 1
                    send({"type": "event", "event": "AEB", "sensor": which,
                          "dist_mm": self.sonar(which), "v_mmps": sign * speed})
                    send({"type": "event", "event": "ESTOP"})
                    result, reason = "ABORT", "AEB"
                    break
                time.sleep(step)
            self._motion = None
            actual = sign * traveled
            send({"type": "done", "seq": n, "cmd": "move", "id": cmd.get("id"),
                  "result": result, "reason": reason, "target_mm": cmd["dist_mm"],
                  "actual_mm": round(actual), "error_mm": round(cmd["dist_mm"] - actual),
                  "heading_deg": 0.0})

        try:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    continue
                cmd = msg.get("cmd")
                if cmd == "move":
                    threading.Thread(
                        target=handle_motion, args=(msg, True), daemon=True
                    ).start()
                elif cmd == "rotate":
                    threading.Thread(
                        target=handle_motion, args=(msg, False), daemon=True
                    ).start()
                elif cmd == "brake":
                    self.brakes += 1
                    self._brake.set()
                    if self.mode == "MANUAL":
                        self.mode = "IDLE"
                    send({"type": "ack", "seq": 0, "cmd": "brake", "id": msg.get("id"),
                          "ok": True, "code": "OK"})
                    send({"type": "done", "seq": 0, "cmd": "brake", "id": msg.get("id"),
                          "result": "OK", "reason": "NONE", "brake_mm": 5})
                elif cmd == "clear_estop":
                    send({"type": "ack", "seq": 0, "cmd": "clear_estop",
                          "id": msg.get("id"), "ok": True, "code": "OK"})
                elif cmd == "ping":
                    pass  # 응답 없음 (규격)
                else:
                    send({"type": "ack", "seq": 0, "cmd": cmd, "id": msg.get("id"),
                          "ok": False, "code": "UNKNOWN"})
        except OSError:
            pass
        finally:
            stop_tel.set()
            try:
                conn.close()
            except OSError:
                pass

    def stop(self) -> None:
        self._stop = True
        self._srv.close()
