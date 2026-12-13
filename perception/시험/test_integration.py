"""인지 통합 시험 (카메라 없이 가상 어안 화면).

    python 시험/test_integration.py            # 인지 폴더에서 실행

가상 카메라: config.yaml의 높이·각도·장착 위치를 '실제 카메라'로 보고, 바닥에 A4 주차칸
(안쪽 26 x 17.3 cm, 검은 테두리 1.85 cm)을 그려 어안 렌즈 화면을 만든다.
확인: 중심·각도(차량 좌표, Y 왼쪽 +, CCW)·크기, 빈 바닥에서 오검출 없음, 판단 연결 형식.
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
import perceive  # noqa: E402
import yaml  # noqa: E402

cfg = yaml.safe_load(open(HERE / "config.yaml", encoding="utf-8"))["camera"]["front_camera"]
H_CM, P = cfg["position"]["z"], math.radians(cfg["rotation"]["pitch"])
CAMX, CAMY = cfg["position"].get("x", 13.0), cfg["position"].get("y", 0.0)
ROLL = math.radians(cfg["rotation"].get("roll", 0.0) or 0.0)
prm = np.load(HERE / "fisheye_params.npz"); K, D = prm["K"], prm["D"]
W, Hh = 1280, 720

uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(Hh, dtype=np.float64))
und = cv2.fisheye.undistortPoints(np.stack([uu, vv], -1).reshape(-1, 1, 2), K, D).reshape(Hh, W, 2)
A_r, B_r = und[..., 0], und[..., 1]
A = math.cos(ROLL) * A_r - math.sin(ROLL) * B_r          # 옆으로 기운 카메라 → 기울기 되돌리기
B = math.sin(ROLL) * A_r + math.cos(ROLL) * B_r
den = math.sin(P) + B * math.cos(P)
ok = den > 1e-6
FWD = np.where(ok, H_CM * (math.cos(P) - B * math.sin(P)) / np.where(ok, den, 1), np.nan)
RIGHT = np.where(ok, H_CM * A / np.where(ok, den, 1), np.nan)
GX, GY = CAMX + FWD, CAMY - RIGHT                         # 차량 좌표 (X 전방, Y 왼쪽)


def render(cx, cy, ang, L=26.0, Wd=17.3, tape=1.85, floor=150, paper=235, ink=30, slot=True):
    img = np.full((Hh, W), floor, np.uint8)
    img[~ok] = 10
    if slot:
        a = math.radians(ang)
        ex, ey = math.cos(a), math.sin(a)            # 긴 축
        dx, dy = GX - cx, GY - cy
        s, t = dx * ex + dy * ey, -dx * ey + dy * ex
        inner = (np.abs(s) <= L / 2) & (np.abs(t) <= Wd / 2)
        outer = (np.abs(s) <= L / 2 + tape) & (np.abs(t) <= Wd / 2 + tape)
        img[outer & ok] = ink
        img[inner & ok] = paper
    img = cv2.GaussianBlur(img, (3, 3), 0)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


class FakeCap:
    frame = None
    def __init__(self, *a, **k): pass
    def isOpened(self): return True
    def set(self, *a): return True
    def grab(self): return True
    def read(self): return True, FakeCap.frame.copy()
    def release(self): pass


perceive.cv2.VideoCapture = FakeCap
FakeCap.frame = render(0, 0, 0, slot=False)
cx = perceive.initPerceive()

fails = 0
def axis_err(a, b):
    d = abs((a - b) % 180.0); return min(d, 180 - d)

CASES = [(61, 0, 90), (57, -1, 95.7), (69, 5, 92.7), (60, 8, 30), (65, -6, 150), (70, 0, 0), (55, 4, 60)]
for (x, y, a) in CASES:
    FakeCap.frame = render(x, y, a)
    t = perceive.detectParkingTarget(cx)
    if t is None:
        print(f"FAIL ({x},{y},{a}°): 못 찾음"); fails += 1; continue
    e = math.hypot(t.center_cm[0] - x, t.center_cm[1] - y)
    ae = axis_err(t.angle_deg, a)
    good = e <= 1.5 and ae <= 1.5 and abs(t.width_cm - 26) <= 2.0 and abs(t.height_cm - 17.3) <= 2.0
    fails += not good
    print(f"{'OK  ' if good else 'FAIL'} 정답 ({x},{y}) {a}° → ({t.center_cm[0]:.1f},{t.center_cm[1]:.1f}) "
          f"{t.angle_deg:.1f}° {t.width_cm:.1f}x{t.height_cm:.1f} (중심 오차 {e:.1f} cm, 각도 {ae:.1f}°)")

FakeCap.frame = render(0, 0, 0, slot=False)
t = perceive.detectParkingTarget(cx)
print(("OK  " if t is None else "FAIL") + " 빈 바닥: " + ("검출 없음" if t is None else f"오검출 {t.center_cm}"))
fails += t is not None

# 좌우 반전 카메라: 반전된 화면은 '좌우가 뒤집힌 바닥'과 같다 → mirror=True면 원래 값이 나와야 함
cx.mirror = True
for (x, y, a) in [(62, 5, 90), (60, -8, 30)]:
    FakeCap.frame = render(x, -y, (180 - a) % 180)
    t = perceive.detectParkingTarget(cx)
    good = t is not None and math.hypot(t.center_cm[0] - x, t.center_cm[1] - y) <= 1.5 and axis_err(t.angle_deg, a) <= 1.5
    fails += not good
    print(("OK  " if good else "FAIL") + f" 반전 카메라 ({x},{y}) {a}° → " +
          ("없음" if t is None else f"({t.center_cm[0]:.1f},{t.center_cm[1]:.1f}) {t.angle_deg:.1f}°"))
cx.mirror = False

rects, bev = perceive.detectParkingSpace(cx)   # 인지 원래 반환 형식 (rectangles, bev) 유지 확인
print("OK   detectParkingSpace 반환 (rectangles, bev)")
print("실패", fails)
sys.exit(1 if fails else 0)
