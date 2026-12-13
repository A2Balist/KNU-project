"""fake_core: core_node(판단 D-01) 없이 manual_node와 웹 화면을 시험하는 모의 노드

- ui/cmd를 받아 판단_수동제어_구현_요청.md의 규칙대로 상태를 바꾸고 decision/status로 내보낸다.
- 제어로 보낼 명령(CMD_DRIVE, CMD_BRAKE)은 화면에 찍기만 한다 (차량·Mega 불필요).
- SEARCH는 5초 뒤 '모의 실패'로 FAIL이 된다. 확인 버튼 시험용.

실행: python fake_core.py   (manual_node보다 먼저 또는 나중 아무 때나)
"""
import os
import time

import zmq

UI_CMD_ADDR = os.environ.get("UI_CMD_ADDR", "tcp://127.0.0.1:5601")
STATUS_ADDR = os.environ.get("STATUS_ADDR", "tcp://127.0.0.1:5602")
VMAX_MM_S = 300
DRIVE_TIMEOUT_S = 0.2
STALE_S = 0.5
AUTO = {"SEARCH", "PLAN", "MANEUVER", "AEB_HOLD"}

ctx = zmq.Context()
pull = ctx.socket(zmq.PULL); pull.bind(UI_CMD_ADDR)
pub = ctx.socket(zmq.PUB);   pub.bind(STATUS_ADDR)

state, reason, entered = "STANDBY", "", time.monotonic()
last_pub = 0.0
last_drive = 0.0
moving = False


def ctrl(msg):
    print(f"  -> control/cmd {msg}")


def publish():
    global last_pub
    pub.send_json({"state": state, "reason": reason, "ts": time.time()})
    last_pub = time.monotonic()


def to(s, why=""):
    global state, reason, entered
    print(f"[상태] {state} -> {s} {why}")
    state, reason, entered = s, why, time.monotonic()
    publish()


def note(why):
    global reason
    reason = why
    print(f"[거부] {why}")
    publish()


print("fake_core 시작: STANDBY")
publish()
while True:
    if pull.poll(20):
        m = pull.recv_json()
        t = m.get("type")
        if time.time() - float(m.get("ts", 0)) > STALE_S:
            print(f"[무시] 오래된 메시지 {t}")
            continue

        if t == "stop":                                    # DEC-F-08
            ctrl({"type": "CMD_BRAKE", "strength": 100}); moving = False
            if state in AUTO:
                to("FAIL", "사용자 정지")
        elif t == "manual_on":
            if state == "STANDBY": to("MANUAL")
            else: note(f"{state}에서는 수동 모드로 갈 수 없음")
        elif t == "manual_off":
            if state == "MANUAL":
                ctrl({"type": "CMD_BRAKE", "strength": 100}); moving = False
                to("STANDBY")
        elif t == "drive":
            if state == "MANUAL":
                vl = max(-VMAX_MM_S, min(VMAX_MM_S, int(m.get("v_left", 0))))
                vr = max(-VMAX_MM_S, min(VMAX_MM_S, int(m.get("v_right", 0))))
                ctrl({"type": "CMD_DRIVE", "v_left": vl, "v_right": vr})
                last_drive = time.monotonic(); moving = (vl, vr) != (0, 0)
        elif t == "start":
            if state == "STANDBY": to("SEARCH", "모의 탐색 중 (5초 뒤 실패)")
            elif state == "MANUAL": note("수동 모드를 해제한 뒤 시작하세요")
            else: note(f"{state}에서는 시작할 수 없음")
        elif t == "confirm":
            if state in ("FAIL", "DONE"): to("STANDBY")

    now = time.monotonic()
    if state == "MANUAL" and moving and now - last_drive > DRIVE_TIMEOUT_S:   # 입력 끊김 -> 0
        ctrl({"type": "CMD_DRIVE", "v_left": 0, "v_right": 0}); moving = False
    if state == "SEARCH" and now - entered > 5:
        to("FAIL", "모의: 주차 공간 못 찾음")
    if now - last_pub > 0.5:
        publish()
