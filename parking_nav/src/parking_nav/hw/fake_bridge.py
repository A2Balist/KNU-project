"""mcu_bridge 프로토콜의 오프라인 테스트용 가짜 서버.

실제 mcu_bridge의 응답 규격(boot/ack/done/tel)을 흉내 내어,
HW 어댑터와 navigator↔HW 경로를 실차 없이 검증한다.

- tel을 주기적으로 흘려보내며 sonar 값을 설정할 수 있다
- move/rotate는 ack(지연) → done(OK, actual 약간의 오차 포함)으로 응답
- 결함 주입: refusal_codes(실행 전 거부), estop_after(E-STOP 시뮬레이션),
  manual_mode(수동 → brake로 해제해야 함)
"""

from __future__ import annotations

import json
import socket
import threading
import time
from dataclasses import dataclass, field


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
        tel_period: float = 0.02,
    ):
        self.sonar_front_mm = sonar_front_mm
        self.sonar_rear_mm = sonar_rear_mm
        self.mode = "MANUAL" if manual_mode else "IDLE"
        self.faults = faults or Faults()
        self.motion_scale = motion_scale
        self.tel_period = tel_period
        self.motion_count = 0
        self.yaw_deg = 0.0  # 누적 회전 (tel yaw_deg — 실차의 자이로 부합)

        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", 0))
        self._srv.listen(4)
        self.port = self._srv.getsockname()[1]
        self._stop = False
        self._threads: list[threading.Thread] = []
        self._t = threading.Thread(target=self._accept_loop, daemon=True)
        self._t.start()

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
                send({
                    "type": "tel",
                    "t_ms": i * 20,
                    "mode": self.mode,
                    "v_mmps": 0,
                    "odo_mm": 0,
                    "x_mm": 0.0,
                    "y_mm": 0.0,
                    "yaw_deg": 0.0,
                    "yaw_rate_dps": 0.0,
                    "front_mm": self.sonar_front_mm,
                    "rear_mm": self.sonar_rear_mm,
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
            send({"type": "done", "seq": n, "cmd": cmd["cmd"], "id": cmd.get("id"),
                  "result": "OK", "reason": "NONE", **done_extra})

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
