#!/usr/bin/env python3
"""끝에서 끝까지 시험: 판단 모듈(이 스크립트) -> TCP -> 진짜 mcu_bridge -> 가상 시리얼(PTY) -> 시뮬레이션 Mega
사용: bash run_e2e.sh   (리눅스·라즈베리 파이. mcu_bridge와 megapty를 만들고 이 시험을 돌림)"""
import json, os, socket, subprocess, sys, threading, time

BRIDGE = sys.argv[1] if len(sys.argv) > 1 else "../../pi/mcu_bridge"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 5055
LINK = "/tmp/megapty"
fails = 0
def check(ok, what):
    global fails
    print(f"  [{'OK' if ok else 'FAIL'}] {what}")
    if not ok: fails += 1

mega = subprocess.Popen(["./megapty", LINK, "1900"], stderr=open("/tmp/megapty.log", "w"))
time.sleep(0.2)
br = subprocess.Popen([BRIDGE, "--serial", LINK, "--port", str(PORT), "--client-timeout", "500", "--verbose"],
                      stdout=open("/tmp/bridge.log", "w"), stderr=subprocess.STDOUT)

class Client:
    def __init__(self):
        for _ in range(100):
            try:
                self.s = socket.create_connection(("127.0.0.1", PORT)); break
            except OSError: time.sleep(0.02)
        self.msgs = []; self.bad = []; self.lock = threading.Lock(); self.ping = True; self.alive = True
        threading.Thread(target=self.rx, daemon=True).start()
        threading.Thread(target=self.pinger, daemon=True).start()
    def rx(self):
        f = self.s.makefile("rb")
        for raw in f:
            try:
                m = json.loads(raw.decode("utf-8"))
            except Exception as e:
                self.bad.append(raw); continue
            m["_t"] = time.time()
            with self.lock: self.msgs.append(m)
        self.alive = False
    def pinger(self):
        while self.alive:
            if self.ping:
                try: self.send({"cmd": "ping"})
                except OSError: return
            time.sleep(0.1)
    def send(self, o):
        self.s.sendall((json.dumps(o, ensure_ascii=False) + "\n").encode())
    def sendraw(self, b):
        self.s.sendall(b)
    def mark(self):
        with self.lock: return len(self.msgs)
    def find(self, start, pred):
        with self.lock: return [m for m in self.msgs[start:] if pred(m)]
    def wait(self, start, pred, timeout):
        end = time.time() + timeout
        while time.time() < end:
            r = self.find(start, pred)
            if r: return r[0]
            time.sleep(0.02)
        return None

c = Client()
print("== 1) 브리지와 Mega를 켜자마자 판단 모듈이 붙음 (부트로더 시간에 HEARTBEAT가 가면 안 됨)")
m0 = 0
boot = c.wait(m0, lambda m: m["type"] == "boot", 9)
print("  boot:", boot and {k: boot[k] for k in ("fw", "driver_ok", "imu")})
check(boot is not None, "BOOT를 받음 (Mega 펌웨어가 시작됨)")
if boot is None:
    print(open("/tmp/megapty.log").read()); br.terminate(); mega.terminate(); sys.exit(1)
time.sleep(0.5)

print("== 2) move / rotate / brake")
k = c.mark(); c.send({"cmd": "move", "dist_mm": 300, "speed_mmps": 200, "id": 1})
a = c.wait(k, lambda m: m["type"] == "ack" and m.get("id") == 1, 2)
d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == 1, 8)
print("  ack:", a and (a["ok"], a["code"], a.get("latency_us")), "| done:", d and (d["result"], d["actual_mm"]))
check(a and a["ok"] and d and d["result"] == "OK" and abs(d["actual_mm"] - 300) < 15, "move 300 mm 완료, id 그대로")
k = c.mark(); c.send({"cmd": "rotate", "angle_deg": 90, "rate_dps": 45, "id": "r1"})
d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == "r1", 8)
check(d and d["result"] == "OK" and abs(d["actual_deg"] - 90) < 3, f"rotate 90도 완료 (문자열 id) {d and d['actual_deg']}")
k = c.mark(); c.send({"cmd": "brake", "id": 3})
d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == 3, 3)
check(d is not None and d["result"] == "OK", "서 있을 때 brake도 done을 받음")
k = c.mark(); c.send({"cmd": "rotate", "angle_deg": -90, "rate_dps": 45, "id": "r2"})
d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == "r2", 8)
check(d and d["result"] == "OK", "rotate -90도로 되돌림")
print("== 2b) AEB (벽 앞)")
k = c.mark(); c.send({"cmd": "move", "dist_mm": 3000, "speed_mmps": 300, "id": 71})
d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == 71, 15)
ev = c.wait(k, lambda m: m["type"] == "event" and m["event"] == "AEB", 1)   # AEB 알림은 done 바로 뒤에 옴
print("  done:", d and (d["result"], d["reason"], d["actual_mm"]), "| AEB:", ev and ev.get("dist_mm"),
      "| done -> AEB 알림", d and ev and round((ev["_t"] - d["_t"]) * 1000), "ms")
check(d and d["reason"] == "AEB" and ev, "벽 앞에서 AEB로 멈춤")
k = c.mark(); c.send({"cmd": "move", "dist_mm": 100, "id": 72})
a = c.wait(k, lambda m: m["type"] == "ack" and m.get("id") == 72, 2)
check(a and a["code"] == "OBSTACLE", f"AEB 뒤 벽 쪽 move는 OBSTACLE (1.6: AEB 뒤에는 ESTOP 대신 명령 검사) {a and a['code']}")
# 뒤 시험(8·9)이 앞으로 갈 자리를 남기려고 1 m 물러남 (AEB 거리가 짧으면 벽에 더 붙어 섬)
k = c.mark(); c.send({"cmd": "clear_estop", "id": 73}); c.send({"cmd": "move", "dist_mm": -1000, "id": 74})
d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == 74, 8)
check(d and d["result"] == "OK", "clear_estop 뒤 후진 완료")


print("== 3) 상태 보고 주기")
k = c.mark(); time.sleep(2.0)
tels = c.find(k, lambda m: m["type"] == "tel")
ts = [m["t_ms"] for m in tels]
gaps = [b - a for a, b in zip(ts, ts[1:])]
print(f"  tel {len(tels)}개 / 2 s, Mega 시각 간격 최대 {max(gaps) if gaps else -1} ms")
check(len(tels) >= 90 and gaps and max(gaps) <= 30, "tel 20 ms마다, 빠짐 없음")

print("== 4) set / status / calibrate / test")
k = c.mark()
c.send({"cmd": "set", "param": "tel_ms", "value": 0, "id": 41})
c.send({"cmd": "set", "param": "aeb_mm", "value": 300, "id": 42})
c.send({"cmd": "status", "id": 43})
a41 = c.wait(k, lambda m: m["type"] == "ack" and m.get("id") == 41, 2)
a42 = c.wait(k, lambda m: m["type"] == "ack" and m.get("id") == 42, 2)
st = c.wait(k, lambda m: m["type"] == "status", 2)
check(a41 and a41["code"] == "RANGE" and a42 and a42["ok"], "set tel_ms 0은 RANGE, aeb_mm 300은 OK")
check(st is not None and st.get("rot_lag_ms", -1) >= 0, f"status 받음 (rot_lag_ms {st and st.get('rot_lag_ms')})")
k = c.mark(); c.send({"cmd": "calibrate", "id": 44})
ev = c.wait(k, lambda m: m["type"] == "event" and m["event"] == "CAL_DONE", 4)
check(ev is not None and ev["ok"], "calibrate -> CAL_DONE")
k = c.mark(); c.send({"cmd": "test", "kind": "wheel", "id": 45})
a = c.wait(k, lambda m: m["type"] == "ack" and m.get("id") == 45, 2)
time.sleep(6)
logs = c.find(k, lambda m: m["type"] == "log")
print("  log:", [l["text"] for l in logs][:6])
check(a and a["ok"] and len(logs) >= 4, "바퀴 점검 로그가 옴 (한글 UTF-8)")

print("== 5) 잘못된 입력")
k = c.mark()
c.sendraw(b'{"cmd":"move"\n')
c.send({"cmd": "fly", "id": 51})
c.send({"cmd": "move", "id": "x" * 200, "dist_mm": 10})
c.send({"cmd": "set", "param": "aeb_mm", "value": 1e300, "id": 52})
c.sendraw(b'{"cmd":"brake","pad":"' + b"a" * 9000 + b'"}\n')
c.send({"cmd": "move", "dist_mm": 9999, "id": 53})
time.sleep(1.0)
errs = c.find(k, lambda m: m["type"] == "error")
a53 = c.find(k, lambda m: m["type"] == "ack" and m.get("id") == 53)
a52 = c.find(k, lambda m: m["type"] == "ack" and m.get("id") == 52) + [e for e in errs if e.get("id") == 52]
print("  errors:", [e["msg"] for e in errs])
check(len(errs) >= 4, "형식 오류·모르는 cmd·긴 id·긴 줄을 error로 답함")
check(len(a52) == 1 and (a52[0]["type"] == "error" or a52[0]["code"] == "RANGE"), f"터무니없는 값은 거부 {a52}")
check(a53 and a53[0]["code"] == "RANGE", "범위 밖 move는 RANGE")
check(not c.bad, f"받은 줄이 모두 올바른 JSON ({len(c.bad)}개 오류)")

print("== 6) 보기 전용 연결")
mon = Client(); mon.ping = False
time.sleep(0.3)
km = mon.mark(); mon.send({"cmd": "move", "dist_mm": 100, "id": 61})
e = mon.wait(km, lambda m: m["type"] == "error", 1)
check(mon.find(0, lambda m: m["type"] == "bridge" and m.get("role") == "monitor") and e, "두 번째 연결은 monitor, 명령은 error")

print("== 7) 수동 주행 drive (ACK 없음, 50 ms마다, 200 ms 끊기면 Mega가 스스로 섬)")
def drive_for(l, r, sec):
    t0 = time.time()
    while time.time() - t0 < sec:
        c.send({"cmd": "drive", "v_left": l, "v_right": r}); time.sleep(0.05)
k = c.mark()
drive_for(500, 500, 1.0)                              # 300 mm/s로 잘려야 함 (브리지·Mega 둘 다)
tel = c.find(k, lambda m: m["type"] == "tel")[-1]
print("  tel:", tel["mode"], tel["v_mmps"], "mm/s")
check(tel["mode"] == "MANUAL" and 280 <= tel["v_mmps"] <= 310, "drive 500을 보내면 MANUAL로 300 mm/s (±300 제한)")
check(not c.find(k, lambda m: m["type"] in ("ack", "done") and m.get("cmd") == "drive"), "drive에는 ack·done이 없음")
import re, statistics                                 # 판단 파트 시험(연동 문서 9장)은 브리지 --verbose 화면으로 drive를 확인함
dl = [l for l in open("/tmp/bridge.log", encoding="utf-8") if " drive " in l]
gaps = [int(g) for l in dl for g in re.findall(r"앞 drive 뒤 (\d+) ms", l)]
print("  브리지 --verbose:", len(dl), "줄, 간격 중앙값", gaps and statistics.median(gaps), "ms |", dl and dl[-1].strip())
check(len(dl) >= 15 and all("drive +300 +300" in l and "받은 값 500 500" in l for l in dl) and 40 <= statistics.median(gaps) <= 70,
      "브리지 --verbose가 받은 drive의 값·간격(약 50 ms)·±300 자름을 찍음")
c.send({"cmd": "move", "dist_mm": 100, "id": 77})
a = c.wait(k, lambda m: m["type"] == "ack" and m.get("id") == 77, 1)
check(a and a["code"] == "BUSY", f"MANUAL 중 move는 BUSY {a and a['code']}")
drive_for(-500, -500, 1.0)                            # 제자리로 돌아옴
k = c.mark(); t_stop = time.time()                    # 이제 drive를 보내지 않음 (ping은 계속)
st = c.wait(k, lambda m: m["type"] == "tel" and m["mode"] == "IDLE" and abs(m["v_mmps"]) < 5, 2)
seen = [m["mode"] for m in c.find(k, lambda m: m["type"] == "tel")]
print("  입력 끊김 -> IDLE·정지", st and round(st["_t"] - t_stop, 2), "s, 거친 상태", sorted(set(seen), key=seen.index))
check(st and st["_t"] - t_stop < 1.0 and "BRAKE" in seen, "drive가 끊기면 Mega가 제동으로 서고 IDLE")
check(not c.find(k, lambda m: m["type"] == "done"), "데드맨 제동에는 done이 없음")

print("== 8) 판단 모듈 무응답 500 ms")
k = c.mark(); c.send({"cmd": "move", "dist_mm": 2000, "speed_mmps": 200, "id": 81}); time.sleep(0.8)
c.ping = False; t_stop = time.time()
to = c.wait(k, lambda m: m["type"] == "bridge" and m["event"] == "client_timeout", 2)
d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == 81, 4)
print("  client_timeout 뒤", to and round(to["_t"] - t_stop, 2), "s | done:", d and (d["result"], d["reason"]))
check(to and d and d["result"] == "ABORT", "무응답이면 브리지가 BRAKE, move는 ABORT")
c.ping = True; time.sleep(0.5)
k = c.mark(); c.send({"cmd": "clear_estop"}); time.sleep(0.3)

print("== 9) Mega USB가 빠짐 (실행 중 명령)")
k = c.mark(); c.send({"cmd": "move", "dist_mm": 2000, "speed_mmps": 150, "id": 91}); time.sleep(0.6)
mega.kill(); mega.wait()
lost = c.wait(k, lambda m: m["type"] == "bridge" and m["event"] == "mega_lost", 3)
d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == 91, 3)
print("  done:", d)
check(lost and d and d["reason"] == "MEGA_LOST", "실행 중이던 move에 done ABORT MEGA_LOST")
k = c.mark(); c.send({"cmd": "move", "dist_mm": 100, "id": 92})
a = c.wait(k, lambda m: m["type"] == "ack" and m.get("id") == 92, 2)
check(a and a["code"] == "NO_MEGA", "Mega가 없으면 NO_MEGA")

print("== 10) Mega를 다시 꽂음 (판단 모듈은 계속 연결된 채)")
k = c.mark()
mega = subprocess.Popen(["./megapty", LINK, "-1"], stderr=open("/tmp/megapty2.log", "w"))
boot = c.wait(k, lambda m: m["type"] == "boot", 12)
print("  boot 뒤", boot and round(boot["_t"] - c.find(k, lambda m: True)[0]["_t"], 1) if boot else None, "s")
check(boot is not None, "다시 꽂으면 Mega가 시작되어 BOOT가 옴")
if boot:
    time.sleep(0.3)
    k = c.mark(); c.send({"cmd": "move", "dist_mm": 200, "id": 101})
    d = c.wait(k, lambda m: m["type"] == "done" and m.get("id") == 101, 6)
    check(d and d["result"] == "OK", "다시 꽂은 뒤 move 완료")
check(not c.bad, "받은 줄이 모두 올바른 JSON")
print(f"\n결과: 실패 {fails}")
br.terminate(); mega.terminate()
time.sleep(0.3)
sys.exit(1 if fails else 0)
