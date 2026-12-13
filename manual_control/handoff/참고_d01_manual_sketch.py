"""[참고 스케치] D-01 ModeManager에 수동 제어를 붙이는 예시

이 파일은 '판단_수동제어_구현_요청.md'의 규칙을 코드로 옮겨 본 예시일 뿐이다.
실제 core_node의 클래스·함수·변수 이름(self.state, self.to, self.send_ctrl 등)에 맞춰
필요한 부분만 옮겨 넣는다. 그대로 복사해 쓰는 파일이 아니다.
"""
import os
import time

import zmq

UI_CMD_ADDR = os.environ.get("UI_CMD_ADDR", "tcp://127.0.0.1:5601")   # ui/cmd          (임시)
STATUS_ADDR = os.environ.get("STATUS_ADDR", "tcp://127.0.0.1:5602")   # decision/status (임시)

MANUAL = "MANUAL"
AUTO_STATES = {"SEARCH", "PLAN", "MANEUVER", "AEB_HOLD"}
VMAX_MM_S = 300          # C-NF-07 (임시)
DRIVE_TIMEOUT_S = 0.2    # C-F-18과 같은 값 (임시)
STALE_S = 0.5            # 이보다 오래된 ui/cmd는 버림
STATUS_PERIOD_S = 0.5


def open_ui_sockets(ctx: zmq.Context):
    ui_pull = ctx.socket(zmq.PULL)
    ui_pull.bind(UI_CMD_ADDR)
    status_pub = ctx.socket(zmq.PUB)
    status_pub.bind(STATUS_ADDR)
    return ui_pull, status_pub


class ManualMixin:
    """기존 ModeManager에 옮겨 넣을 메서드 모음 (예시)."""

    # ---- 초기화 때 추가 ----
    def manual_init(self, status_pub):
        self.status_pub = status_pub
        self.reason = ""
        self.last_drive_t = 0.0
        self.manual_moving = False
        self.last_status_t = 0.0
        self.aeb_block_forward = False      # MANUAL 중 AEB-L1 발동 시 전진 막기

    # ---- 50 Hz 틱 맨 앞에서 호출: ui/cmd를 쌓인 만큼 처리 ----
    def poll_ui(self, ui_pull):
        while True:
            try:
                msg = ui_pull.recv_json(flags=zmq.NOBLOCK)
            except zmq.Again:
                break
            if not isinstance(msg, dict):
                continue
            if time.time() - float(msg.get("ts", 0)) > STALE_S:
                continue
            self.on_ui_cmd(msg)

    def on_ui_cmd(self, msg: dict):
        t = msg.get("type")

        if t == "stop":                                         # DEC-F-08: 모든 상태
            self.send_ctrl({"type": "CMD_BRAKE", "strength": 100})
            self.manual_moving = False
            if self.state in AUTO_STATES:
                self.to("FAIL", reason="사용자 정지")
            return

        if t == "manual_on":                                    # DEC-F-07: STANDBY에서만
            if self.state == "STANDBY":
                self.to(MANUAL)
            else:
                self.set_reason(f"{self.state}에서는 수동 모드로 갈 수 없음")
            return

        if t == "manual_off":
            if self.state == MANUAL:
                self.send_ctrl({"type": "CMD_BRAKE", "strength": 100})
                self.manual_moving = False
                self.to("STANDBY")
            return

        if t == "drive":
            if self.state != MANUAL:
                return
            vl = self._clamp(msg.get("v_left", 0))
            vr = self._clamp(msg.get("v_right", 0))
            if self.aeb_block_forward and (vl + vr) > 0:        # 앞에 장애물: 전진 성분 막음
                vl, vr = min(vl, 0), min(vr, 0)
            self.send_ctrl({"type": "CMD_DRIVE", "v_left": vl, "v_right": vr})
            self.last_drive_t = time.monotonic()
            self.manual_moving = (vl, vr) != (0, 0)
            return

        if t == "start":                                        # 기존 시작 입력
            if self.state == "STANDBY":
                self.to("SEARCH")
            elif self.state == MANUAL:
                self.set_reason("수동 모드를 해제한 뒤 시작하세요")
            return

        if t == "confirm":                                      # FAIL/DONE → STANDBY
            if self.state in ("FAIL", "DONE"):
                self.to("STANDBY")
            return

    # ---- 50 Hz 틱에서 호출 ----
    def manual_tick(self, aeb_l1_triggered: bool):
        now = time.monotonic()
        if self.state == MANUAL:
            if self.manual_moving and now - self.last_drive_t > DRIVE_TIMEOUT_S:
                self.send_ctrl({"type": "CMD_DRIVE", "v_left": 0, "v_right": 0})
                self.manual_moving = False
            if aeb_l1_triggered and not self.aeb_block_forward:
                self.send_ctrl({"type": "CMD_BRAKE", "strength": 100})
                self.manual_moving = False
                self.set_reason("전방 장애물: 전진 차단")
            self.aeb_block_forward = aeb_l1_triggered
        else:
            self.aeb_block_forward = False
        if now - self.last_status_t > STATUS_PERIOD_S:
            self.publish_status()

    # ---- 상태 보고 ----
    def publish_status(self):
        self.status_pub.send_json({"state": self.state, "reason": self.reason, "ts": time.time()})
        self.last_status_t = time.monotonic()

    def set_reason(self, text: str):
        self.reason = text
        self.publish_status()

    @staticmethod
    def _clamp(v) -> int:
        try:
            v = int(v)
        except (TypeError, ValueError):
            return 0
        return max(-VMAX_MM_S, min(VMAX_MM_S, v))

    # 기존 self.to(state, reason="")가 상태를 바꾼 직후 self.reason = reason; self.publish_status()를 부르도록 한다.
