"""manual_node: 웹 조작 서버 (수동 주행, 자동주차 시작, 정지)

관련 요구사항: DEC-F-07, DEC-F-08, C-NF-07

두 가지 모드 (환경변수 MANUAL_MODE)

  direct (기본): mcu_bridge에 TCP로 직접 붙는다
    브라우저 ─WebSocket─> manual_node ─TCP 5000, JSON 한 줄─> mcu_bridge ─USB─> Mega
    - 수동 모드 켜기/끄기는 manual_node가 관리 (STANDBY <-> MANUAL), 수동 주행은 drive 명령
    - 자동주차 시작: manual_node가 브리지 연결을 내려놓고 판단 파트의 run_hw(parking_nav)를 실행해
      조종을 넘긴다. run_hw가 끝나면 다시 브리지에 붙는다 (DONE/FAIL 표시 -> 확인 -> STANDBY)
    - mcu_bridge는 처음 붙은 연결만 조종자로 받는다. rc_console(조종 모드)과 같이 띄우지 말 것

  core: 판단 core_node와 ZeroMQ(ui/cmd, decision/status)로 주고받는다 (예전 구조, 지금은 안 씀)

실행 (라즈베리파이):
    pip install -r requirements.txt
    uvicorn manual_node:app --host 0.0.0.0 --port 8000
접속: 같은 네트워크의 폰/노트북에서 http://<파이 IP>:8000

환경변수: BRIDGE_HOST, BRIDGE_PORT, PARKING_NAV_DIR (판단 코드 폴더, 기본 ~/rccar/parking_nav)
          PERCEPTION_DIR (인지 코드 폴더, 기본 ~/rccar/perception) — 목표를 '카메라 인지'로 시작할 때 사용
          USE_LIDAR (기본 1) — 인지 폴더에 lidar.py가 있으면 자동주차에 상단 라이다도 씀 (0이면 초음파만)
          MANUAL_MODE=core 일 때 UI_CMD_ADDR, STATUS_ADDR
"""
from __future__ import annotations

import asyncio
import json
import math
import os
import signal
import sys
import time
from collections import deque
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse

# ---- 설정 (임시 값: 팀 합의 후 확정) ----
MODE = os.environ.get("MANUAL_MODE", "direct").strip().lower()
UI_CMD_ADDR = os.environ.get("UI_CMD_ADDR", "tcp://127.0.0.1:5601")   # ui/cmd          manual_node PUSH → core_node PULL
STATUS_ADDR = os.environ.get("STATUS_ADDR", "tcp://127.0.0.1:5602")   # decision/status core_node PUB  → manual_node SUB
BRIDGE_HOST = os.environ.get("BRIDGE_HOST", "127.0.0.1")              # direct 모드: mcu_bridge 주소
BRIDGE_PORT = int(os.environ.get("BRIDGE_PORT", "5000"))
PARKING_NAV_DIR = Path(os.environ.get("PARKING_NAV_DIR", str(Path.home() / "rccar" / "parking_nav"))).expanduser()
PERCEPTION_DIR = Path(os.environ.get("PERCEPTION_DIR", str(Path.home() / "rccar" / "perception"))).expanduser()
USE_LIDAR = os.environ.get("USE_LIDAR", "1").strip() not in ("0", "false", "no", "")
TARGET_LIMIT_M = 2.0                   # 판단 설계: 목표는 시작점 반경 2 m 이내
VMAX_MM_S = 300                        # C-NF-07 수동 최고 속도 0.3 m/s
TURN_GAIN = 0.6                        # 조이스틱 좌우 입력이 회전에 주는 비중
INPUT_TIMEOUT_S = 0.2                  # 브라우저 입력이 끊기면 0 속도를 한 번 보냄 (C-F-18 보조)

STATIC = Path(__file__).parent / "static"
ALLOWED = {"drive", "start", "stop", "manual_on", "manual_off", "confirm"}

clients: set[WebSocket] = set()        # 상태를 받는 모든 화면
controller: WebSocket | None = None    # 조작 권한을 가진 화면 1개
last_status: dict = {"state": "UNKNOWN", "reason": "", "mode": MODE, "auto_ok": False}


def mix(x: float, y: float) -> tuple[int, int]:
    """조이스틱 (x: 오른쪽 +, y: 앞 +, 범위 -1~1) → 좌/우 바퀴 속도 mm/s."""
    if not (math.isfinite(x) and math.isfinite(y)):
        return 0, 0
    x = max(-1.0, min(1.0, x))
    y = max(-1.0, min(1.0, y))
    left = y + TURN_GAIN * x
    right = y - TURN_GAIN * x
    m = max(1.0, abs(left), abs(right))
    return round(VMAX_MM_S * left / m), round(VMAX_MM_S * right / m)


async def broadcast(status: dict):
    """상태를 모든 화면에 보낸다."""
    global last_status
    last_status = {**status, "mode": MODE, "auto_ok": backend.auto_ok(),
                   "cam_ok": (PERCEPTION_DIR / "perceive.py").is_file()}
    for ws in list(clients):
        try:
            await ws.send_json({"type": "status", **last_status, "controller": ws is controller})
        except Exception:
            clients.discard(ws)


# =====================================================================
# core 모드: 판단(core_node)과 ZeroMQ로 주고받음
# =====================================================================
class CoreBackend:
    def __init__(self):
        import zmq
        import zmq.asyncio
        self.zmq = zmq
        self.ctx = zmq.asyncio.Context()
        self.push = self.ctx.socket(zmq.PUSH)
        self.push.setsockopt(zmq.SNDHWM, 10)
        self.push.setsockopt(zmq.LINGER, 0)
        self.push.connect(UI_CMD_ADDR)
        self.sub = self.ctx.socket(zmq.SUB)
        self.sub.setsockopt_string(zmq.SUBSCRIBE, "")
        self.sub.connect(STATUS_ADDR)

    def auto_ok(self) -> bool:
        return True

    def send(self, msg: dict) -> bool:
        msg["ts"] = time.time()
        try:
            self.push.send_json(msg, flags=self.zmq.NOBLOCK)
            return True
        except self.zmq.Again:
            return False

    async def run(self):
        while True:
            frames = await self.sub.recv_multipart()
            try:
                status = json.loads(frames[-1])          # 토픽 이름이 앞에 붙어 와도 마지막 덩어리가 JSON
            except ValueError:
                print("decision/status 형식 오류:", frames)
                continue
            if isinstance(status, dict):
                await broadcast(status)

    def close(self):
        self.ctx.destroy(linger=0)


# =====================================================================
# direct 모드: mcu_bridge에 TCP로 바로 붙음. 자동주차는 판단 run_hw에 조종을 넘김
# =====================================================================
class DirectBackend:
    PING_S = 0.15            # mcu_bridge는 500 ms 동안 조용하면 BRAKE → 그보다 자주 ping
    TEL_STALE_S = 1.0        # 이 시간 동안 tel이 없으면 Mega 없음으로 표시
    STATUS_S = 0.2           # 화면 갱신 주기

    def __init__(self):
        self.writer: asyncio.StreamWriter | None = None
        self.local = "STANDBY"          # manual_node가 관리하는 수동 모드 상태
        self.reason = ""
        self.reason_t = 0.0
        self.tel: dict = {}
        self.tel_t = 0.0
        self.bridge_note = ""
        self.pause_link = False         # 자동주차 중에는 브리지에 다시 붙지 않음 (조종을 run_hw에 넘김)
        self.proc: asyncio.subprocess.Process | None = None
        self.auto_state: str | None = None   # None / "AUTO" / "DONE" / "FAIL"
        self.auto_lines: deque[str] = deque(maxlen=50)
        self.user_stopped = False

    def auto_ok(self) -> bool:
        return (PARKING_NAV_DIR / "src" / "parking_nav" / "run_hw.py").is_file()

    # ---- 보내기 ----
    def _write(self, obj: dict) -> bool:
        if self.writer is None or self.writer.is_closing():
            return False
        self.writer.write((json.dumps(obj, ensure_ascii=False) + "\n").encode())
        return True

    def _note(self, text: str, force: bool = False):
        if self.auto_state in ("DONE", "FAIL") and not force:
            return                                       # 자동주차 결과는 확인 누를 때까지 그대로 보여줌
        self.reason, self.reason_t = text, time.monotonic()

    def send(self, msg: dict) -> bool:
        """화면에서 온 명령(type)을 mcu_bridge 명령(cmd)으로 바꾼다."""
        t = msg.get("type")
        state = self.state()
        if state == "AUTO":                               # 자동주차 중: 정지만 받음
            if t == "stop":
                asyncio.get_running_loop().create_task(self._stop_auto())
            return True
        if t == "confirm" and state in ("DONE", "FAIL"):
            self.auto_state = None
            self._note("")
            return True
        if self.writer is None:
            return False
        if t == "stop":                                   # 정지: 언제나
            self._write({"cmd": "brake"})
            self._note("정지")
        elif t == "manual_on":
            if state == "STANDBY":
                self.local = "MANUAL"
                self._note("")
            else:
                self._note(f"{state}에서는 수동 모드로 갈 수 없음")
        elif t == "manual_off":
            if self.local == "MANUAL":
                self._write({"cmd": "brake"})
                self.local = "STANDBY"
                self._note("")
        elif t == "drive":
            if state == "MANUAL":
                self._write({"cmd": "drive", "v_left": int(msg["v_left"]), "v_right": int(msg["v_right"])})
        elif t == "start":
            if state != "STANDBY":
                self._note("수동 모드를 해제한 뒤 시작하세요" if state == "MANUAL" else f"{state}에서는 시작할 수 없음")
            elif not self.auto_ok():
                self._note(f"판단 코드가 없음: {PARKING_NAV_DIR}")
            elif msg.get("source") == "camera":
                if not (PERCEPTION_DIR / "perceive.py").is_file():
                    self._note(f"인지 코드가 없음: {PERCEPTION_DIR}")
                else:
                    asyncio.get_running_loop().create_task(self._start_auto(None))
            else:
                try:
                    x, y, phi = float(msg.get("x")), float(msg.get("y")), float(msg.get("phi", 0))
                except (TypeError, ValueError):
                    self._note("목표 X, Y, 각도를 숫자로 넣으세요")
                    return True
                if not all(map(math.isfinite, (x, y, phi))) or math.hypot(x, y) > TARGET_LIMIT_M:
                    self._note(f"목표는 시작점에서 {TARGET_LIMIT_M} m 이내여야 함")
                    return True
                asyncio.get_running_loop().create_task(self._start_auto((x, y, phi)))
        elif t == "confirm":
            if state == "ESTOP":
                self._write({"cmd": "clear_estop"})
                self.local = "STANDBY"
                self._note("비상 정지 해제 요청")
        return True

    # ---- 상태 ----
    def state(self) -> str:
        if self.auto_state is not None:
            return self.auto_state
        if self.writer is None:
            return "NO_BRIDGE"
        if time.monotonic() - self.tel_t > self.TEL_STALE_S:
            return "NO_MEGA"
        if self.tel.get("estop"):
            return "ESTOP"
        return self.local

    def info(self) -> str:
        if not self.tel:
            return self.bridge_note

        def dist(v):
            return "없음" if v in (9999, None) else ("측정 전" if v == -1 else f"{v} mm")

        parts = [f"Mega {self.tel.get('mode', '?')}",
                 f"전방 {dist(self.tel.get('front_mm'))}",
                 f"후방 {dist(self.tel.get('rear_mm'))}"]
        if "batt_v" in self.tel:
            parts.append(f"배터리 {self.tel['batt_v']} V")
        return " · ".join(parts)

    def status(self) -> dict:
        if self.reason and self.auto_state is None and time.monotonic() - self.reason_t > 5:   # 안내 글은 5초 뒤 지움
            self.reason = ""
        st = self.state()
        if self.local == "MANUAL" and st in ("ESTOP", "NO_MEGA", "NO_BRIDGE"):
            self.local = "STANDBY"                                  # 비상 정지나 연결 끊김이면 수동 모드 해제
        info = "판단(run_hw)이 조종 중" if st == "AUTO" else self.info()
        return {"state": st, "reason": self.reason, "info": info}

    # ---- 자동주차: 판단 run_hw에 조종 넘기기 ----
    async def _start_auto(self, target: tuple[float, float, float] | None):
        """target=None이면 판단이 카메라 인지로 목표를 찾는다 (run_hw --perception)."""
        self._write({"cmd": "brake"})
        self.local = "STANDBY"
        self.auto_state = "AUTO"
        self.auto_lines.clear()
        self.user_stopped = False
        self._note("자동주차 시작: 브리지 조종권을 판단에 넘기는 중")
        self.pause_link = True
        if self.writer is not None:
            self.writer.close()                          # mcu_bridge 조종 자리 비우기
        await asyncio.sleep(0.5)
        env = dict(os.environ)
        env["PYTHONPATH"] = str(PARKING_NAV_DIR / "src") + os.pathsep + env.get("PYTHONPATH", "")
        cmd = [sys.executable, "-u", "-m", "parking_nav.run_hw",
               "--host", BRIDGE_HOST, "--port", str(BRIDGE_PORT)]
        if target is None:
            cmd += ["--perception", "--perception-dir", str(PERCEPTION_DIR)]
        else:
            x, y, phi = target
            cmd += ["--target", f"{x:.3f}", f"{y:.3f}", "--phi", f"{phi:.1f}"]
        if USE_LIDAR and (PERCEPTION_DIR / "lidar.py").is_file():
            # 라이다를 못 열면 run_hw가 알리고 초음파만으로 진행한다
            cmd += ["--lidar"]
            if target is not None:
                cmd += ["--perception-dir", str(PERCEPTION_DIR)]
        print("[auto] 실행:", " ".join(cmd))
        try:
            self.proc = await asyncio.create_subprocess_exec(
                *cmd, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
                env=env, cwd=str(PARKING_NAV_DIR), start_new_session=True)
        except Exception as e:                           # noqa: BLE001
            self.auto_state = "FAIL"
            self._note(f"판단 실행 실패: {e}", force=True)
            self.pause_link = False
            return
        assert self.proc.stdout is not None
        async for raw in self.proc.stdout:
            line = raw.decode("utf-8", errors="replace").rstrip()
            print("[run_hw]", line)
            if line:
                self.auto_lines.append(line)
                self._note(line[:140])
        rc = await self.proc.wait()
        self.proc = None
        result = next((l for l in reversed(self.auto_lines) if l.startswith(("성공", "실패", "오류"))), "")
        self.auto_state = "DONE" if rc == 0 else "FAIL"
        if self.user_stopped:
            result = "사용자 정지 (Mega가 비상 정지 상태면 '비상 정지 해제' 필요)"
        self._note(result or f"판단 종료 (코드 {rc})", force=True)
        print(f"[auto] 끝: {self.auto_state} {result}")
        self.pause_link = False                          # 다시 브리지에 붙음 (조종 복귀)

    async def _stop_auto(self):
        p = self.proc
        if p is None or p.returncode is not None:
            return
        self.user_stopped = True
        self._note("정지: 판단 중단 중")
        try:
            p.send_signal(signal.SIGINT)                 # run_hw의 finally에서 brake 후 종료
        except ProcessLookupError:
            return
        try:
            await asyncio.wait_for(p.wait(), 1.0)
        except asyncio.TimeoutError:
            p.kill()                                     # 연결이 끊기면 mcu_bridge가 BRAKE를 보냄

    # ---- 받기 ----
    def _on_line(self, m: dict):
        t = m.get("type")
        if t == "tel":
            self.tel, self.tel_t = m, time.monotonic()
        elif t == "event":
            ev = m.get("event", "")
            extra = f" {m.get('sensor', '')} {m.get('dist_mm', '')}mm" if ev == "AEB" else ""
            self._note(f"이벤트: {ev}{extra}")
        elif t == "bridge":
            self.bridge_note = f"브리지: {m.get('event', '')}"
            if m.get("event") in ("mega_lost", "mega_silent", "client_timeout", "brake"):
                self._note(self.bridge_note)
        elif t == "boot":
            self._note(f"Mega 켜짐 (fw {m.get('fw', '?')})")
        elif t == "ack" and not m.get("ok", True):
            self._note(f"{m.get('cmd', '')} 거부: {m.get('code', '')}")
        elif t == "error":
            self._note(f"브리지 오류: {m.get('text') or m.get('msg') or m}")

    async def _pinger(self):
        while True:
            await asyncio.sleep(self.PING_S)
            if not self._write({"cmd": "ping"}):
                return

    async def _status_pusher(self):
        while True:
            await asyncio.sleep(self.STATUS_S)
            await broadcast(self.status())

    async def run(self):
        pusher = asyncio.create_task(self._status_pusher())
        try:
            while True:
                if self.pause_link:
                    await asyncio.sleep(0.2)
                    continue
                try:
                    reader, writer = await asyncio.open_connection(BRIDGE_HOST, BRIDGE_PORT)
                except OSError:
                    self.bridge_note = f"mcu_bridge({BRIDGE_HOST}:{BRIDGE_PORT})에 연결 못 함 - 1초 뒤 다시"
                    await asyncio.sleep(1)
                    continue
                self.writer, self.bridge_note = writer, "mcu_bridge 연결됨"
                print(f"[direct] mcu_bridge {BRIDGE_HOST}:{BRIDGE_PORT} 연결")
                pinger = asyncio.create_task(self._pinger())
                try:
                    while True:
                        line = await reader.readline()
                        if not line:
                            break
                        try:
                            m = json.loads(line)
                        except ValueError:
                            continue
                        if isinstance(m, dict):
                            self._on_line(m)
                except (ConnectionError, OSError):
                    pass
                finally:
                    pinger.cancel()
                    self.writer = None
                    self.local = "STANDBY"
                    if not self.pause_link:
                        self.bridge_note = "mcu_bridge 연결 끊김 - 다시 연결 중"
                        print("[direct] mcu_bridge 연결 끊김")
                    try:
                        writer.close()
                    except Exception:
                        pass
                if not self.pause_link:
                    await asyncio.sleep(1)
        finally:
            pusher.cancel()

    def close(self):
        if self.proc is not None and self.proc.returncode is None:
            try:
                self.proc.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass
        if self.writer is not None:
            try:
                self._write({"cmd": "brake"})
                self.writer.close()
            except Exception:
                pass


backend = DirectBackend() if MODE == "direct" else CoreBackend()


@asynccontextmanager
async def lifespan(_app):
    print(f"[manual_node] 모드: {MODE}")
    task = asyncio.create_task(backend.run())
    yield
    task.cancel()
    backend.close()


app = FastAPI(lifespan=lifespan)


@app.get("/")
async def index():
    return FileResponse(STATIC / "index.html")


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    global controller
    await ws.accept()
    clients.add(ws)
    if controller is None:
        controller = ws                # 먼저 접속한 화면만 조작 가능
    await ws.send_json({"type": "status", **last_status, "controller": ws is controller})

    last_drive = 0.0
    moving = False

    async def watchdog():
        nonlocal moving
        while True:
            await asyncio.sleep(0.05)
            if moving and time.monotonic() - last_drive > INPUT_TIMEOUT_S:
                backend.send({"type": "drive", "v_left": 0, "v_right": 0})
                moving = False

    wd = asyncio.create_task(watchdog())
    try:
        while True:
            try:
                msg = json.loads(await ws.receive_text())
            except ValueError:
                continue
            if not isinstance(msg, dict):
                continue
            t = msg.get("type")
            if t == "take_control" and ws is not controller:   # 이 화면으로 조작 권한 가져오기
                old, controller = controller, ws
                backend.send({"type": "drive", "v_left": 0, "v_right": 0})   # 넘기는 순간 멈춤
                print("[manual_node] 조작 권한이 다른 화면으로 넘어감")
                await broadcast(last_status)
                continue
            if ws is not controller or t not in ALLOWED:
                continue
            if t == "drive":
                try:
                    vl, vr = mix(float(msg.get("x", 0)), float(msg.get("y", 0)))
                except (TypeError, ValueError):
                    vl, vr = 0, 0
                ok = backend.send({"type": "drive", "v_left": vl, "v_right": vr})
                last_drive = time.monotonic()
                moving = (vl, vr) != (0, 0)
            else:
                extra = {k: msg[k] for k in ("x", "y", "phi", "source") if k in msg} if t == "start" else {}
                ok = backend.send({"type": t, **extra})
            if not ok:
                await ws.send_json({"type": "error",
                                    "text": "mcu_bridge 연결 없음" if MODE == "direct" else "core_node 연결 없음"})
            elif MODE == "direct" and t != "drive":
                await broadcast(backend.status())      # 버튼 반응을 바로 보여줌
    except WebSocketDisconnect:
        pass
    finally:
        wd.cancel()
        clients.discard(ws)
        if ws is controller:
            backend.send({"type": "drive", "v_left": 0, "v_right": 0})   # 화면이 닫히면 즉시 정지
            controller = next(iter(clients), None)                       # 조작 권한을 다음 화면에 넘김
