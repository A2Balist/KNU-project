"""주차칸 검출 진단: 몇 번 중 몇 번 잡는지, 밝기 기준값별로 잡히는지, 화면을 이미지로 저장.

    cd ~/rccar/perception
    python diag_cam.py            # 20장 찍어 검출률 + 기준값별 결과 + 이미지 저장 (diag_*.jpg)

웹 서버가 자동주차 중이 아닐 때 실행 (카메라를 같이 못 씀).
"""

from __future__ import annotations

import sys

import cv2
import numpy as np

import perceive
from contour import detect_parking_rectangles, draw_parking_rectangles_bev

N = int(sys.argv[1]) if len(sys.argv) > 1 else 20
OUT = perceive.HERE            # 이미지는 항상 인지 폴더에 저장 (실행 위치와 상관없이)


def save(name, img):
    path = OUT / name
    ok = cv2.imwrite(str(path), img)
    print(f"  {'저장' if ok else '저장 실패'}: {path}")
THRESHOLDS = (90, 110, 130, 150, 170, 190, 210)   # contour.py 기본은 150


def detect_with(cx, bev, thr):
    rects = detect_parking_rectangles(bev=bev, x_range=perceive.BEV_X_RANGE, y_range=perceive.BEV_Y_RANGE,
                                      scale=perceive.BEV_SCALE, x=cx.cam_x_cm, y=-cx.cam_y_cm,
                                      threshold=thr, valid_mask=cx.valid_mask)
    return perceive.filterRectangles(cx, rects)


def main() -> int:
    cx = perceive.initPerceive()
    try:
        hits = 0
        per_thr = {t: 0 for t in THRESHOLDS}
        last = None
        for i in range(N):
            res = perceive.detectParkingSpace(cx)
            if res is None:
                print(f"{i + 1:2d}: 화면 못 읽음")
                continue
            rects, bev = res
            hits += bool(rects)
            for t in THRESHOLDS:
                per_thr[t] += bool(detect_with(cx, bev, t))
            best = max(rects, key=lambda r: r.score) if rects else None
            vt = perceive.toVehicleTarget(cx, best) if best is not None else None
            print(f"{i + 1:2d}: " + ("없음" if vt is None else
                  f"중심 ({vt.center_cm[0]:.1f}, {vt.center_cm[1]:.1f}) cm (X 앞, Y 왼쪽), "
                  f"{vt.width_cm:.1f}x{vt.height_cm:.1f}, 축 {vt.angle_deg:.1f}° (CCW)"))
            last = (rects, bev)

        print(f"\n기본 설정 검출률: {hits}/{N}")
        print("밝기 기준값별 검출률 (기본 150):  " +
              "  ".join(f"{t}: {per_thr[t]}/{N}" for t in THRESHOLDS))

        if last is not None:
            rects, bev = last
            ok, raw = cx.cap.read()
            print()
            if ok:
                save("diag_raw.jpg", raw)
            gray = cv2.GaussianBlur(cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY), (3, 3), 0)
            vis = gray[cx.valid_mask > 0] if cx.valid_mask is not None else gray[gray > 0]
            otsu, _ = cv2.threshold(vis.reshape(-1, 1), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            _, m150 = cv2.threshold(gray, 150, 255, cv2.THRESH_BINARY)
            save("diag_bev.jpg", draw_parking_rectangles_bev(bev, rects) if rects else bev)
            save("diag_mask150.jpg", m150)
            v = gray[cx.valid_mask > 0] if cx.valid_mask is not None else gray[gray > 0]
            print(f"\nBEV 밝기 분포 (0~255): 하위10% {np.percentile(v, 10):.0f}, 중간 {np.percentile(v, 50):.0f}, "
                  f"상위10% {np.percentile(v, 90):.0f}, 상위1% {np.percentile(v, 99):.0f}  | 자동 기준값(Otsu) {otsu:.0f}")
            print("diag_raw = 카메라 원본, diag_bev = 위에서 본 화면 + 검출, diag_mask150 = 밝기 150 넘는 곳만 흰색")
        return 0
    finally:
        perceive.destroyPerceive(cx)


if __name__ == "__main__":
    sys.exit(main())
