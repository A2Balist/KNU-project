"""fake_bridge: bridge_node(McuBridge) 대신 control/cmd를 받아 화면에 찍는 모의 노드

판단 담당이 core_node를 고친 뒤, Mega 없이 CMD_DRIVE / CMD_BRAKE가 제대로 나가는지 볼 때 쓴다.
core_node가 control/cmd에 connect하는 구조라면 이 노드가 bind한다.

실행: python fake_bridge.py tcp://127.0.0.1:<control/cmd 포트>
"""
import sys
import time

import zmq

addr = sys.argv[1] if len(sys.argv) > 1 else "tcp://127.0.0.1:5600"
ctx = zmq.Context()
pull = ctx.socket(zmq.PULL)
pull.bind(addr)
print(f"fake_bridge: {addr} 에서 control/cmd 대기")

last = None
while True:
    msg = pull.recv_json()
    now = time.monotonic()
    gap = "" if last is None else f"  (+{(now - last) * 1000:.0f} ms)"
    last = now
    print(f"{time.strftime('%H:%M:%S')} {msg}{gap}")
