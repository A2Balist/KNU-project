"""[통합 담당] bridge_node(I-01 McuBridge)에 넣을 부분: CMD_DRIVE 인코딩

control/cmd로 들어온 {"type": "CMD_DRIVE", "v_left": mm/s, "v_right": mm/s}를
Mega 프레임으로 바꿔 보낸다. 기존 build_frame()/send_frame() 이름은 실제 코드에 맞게 바꿔.
"""
import struct

MSG_CMD_DRIVE = 0x13          # 제어 설계서 메시지 표에서 비어 있는 번호 (임시, 제어 담당과 합의)
VMAX_MM_S = 300               # C-NF-07. 브리지에서도 한 번 더 제한


def encode_cmd_drive(v_left: int, v_right: int) -> bytes:
    """페이로드 4 B: 좌 int16 mm/s, 우 int16 mm/s (리틀엔디언)."""
    vl = max(-VMAX_MM_S, min(VMAX_MM_S, int(v_left)))
    vr = max(-VMAX_MM_S, min(VMAX_MM_S, int(v_right)))
    return struct.pack("<hh", vl, vr)


# 기존 control/cmd 처리 분기에 추가:
#
#   elif msg["type"] == "CMD_DRIVE":
#       payload = encode_cmd_drive(msg["v_left"], msg["v_right"])
#       send_frame(MSG_CMD_DRIVE, payload, need_ack=False)
#
# need_ack=False 이유: 50 ms마다 계속 오는 명령이라 ACK를 매번 받으면 Mega 송신 버퍼(64 B)가 찬다.
# 하나가 빠져도 다음 프레임이 50 ms 뒤에 오고, 200 ms 동안 안 오면 Mega가 스스로 선다 (C-F-18).
# 그래서 재전송 큐에도 넣지 않는다. HEARTBEAT와 같은 취급.
