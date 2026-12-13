"""고장 시험: Mega -> 파이 방향에서 ACK만 사라짐. 브리지가 TIMEOUT을 알리고 BRAKE로 차를 세워야 함"""
import json, socket, subprocess, sys, time, threading
BR, PORT = sys.argv[1], int(sys.argv[2])
mega = subprocess.Popen(["./megapty", "/tmp/megapty", "-1", "dropack"], stderr=subprocess.DEVNULL)
time.sleep(0.2)
br = subprocess.Popen([BR, "--serial", "/tmp/megapty", "--port", str(PORT)], stdout=open("/tmp/bridge_da.log", "w"), stderr=subprocess.STDOUT)
time.sleep(3.5)
s = socket.create_connection(("127.0.0.1", PORT)); msgs = []
def rx():
    for l in s.makefile("rb"): msgs.append(json.loads(l))
threading.Thread(target=rx, daemon=True).start()
def ping():
    while True:
        s.sendall(b'{"cmd":"ping"}\n'); time.sleep(0.1)
threading.Thread(target=ping, daemon=True).start()
time.sleep(0.5)
s.sendall(b'{"cmd":"move","dist_mm":2000,"speed_mmps":200,"id":1}\n')
time.sleep(3)
for m in msgs:
    if m["type"] in ("ack", "done", "bridge"): print("  ", m)
tels = [m for m in msgs if m["type"] == "tel"]
print("   마지막 tel 속도", tels[-1]["v_mmps"], "mode", tels[-1]["mode"])
ok = any(m["type"] == "ack" and m.get("id") == 1 and m["code"] == "TIMEOUT" for m in msgs) and tels[-1]["v_mmps"] == 0
print("  [%s] ACK가 끝내 안 오면 TIMEOUT을 알리고 BRAKE로 차를 세움" % ("OK" if ok else "FAIL"))
br.terminate(); mega.terminate()
sys.exit(0 if ok else 1)
