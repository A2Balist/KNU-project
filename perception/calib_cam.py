"""카메라 높이·하향 각도 보정 (config.yaml의 position.z, rotation.pitch).

인지가 재는 주차칸 크기·거리는 카메라 높이(z)와 하향 각도(pitch)로 계산한다. 특히 각도에 민감해서
2~3도만 틀려도 칸 크기가 30% 작게, 거리가 6 cm 넘게 가깝게 나온다 (2026-12-02 실차: 실제 26x17.3 cm → 23x12 cm).
실제로 잰 칸 크기(와 중심 위치)에 맞는 z, pitch를 찾아 준다.
2026-12-03: 인지 개선본(BEV를 실제 높이·각도로 직접 만듦)에 맞춤. 검출된 BEV 꼭짓점을 지금 값으로
카메라 광선 방향으로 되돌린 뒤, 후보 (z, pitch)마다 다시 바닥에 내려 실제 크기·위치와 비교한다.
--x를 주면 크기보다 중심 거리를 4배 무겁게 본다 (검출이 테두리 안쪽을 1~2 cm 작게 잡는 경향이 있어서).

사용 (차를 세우고, 칸 전체가 카메라에 보이게, 앞 50~70 cm):
    cd ~/rccar/perception
    python calib_cam.py --len 26 --wid 17.3                 # 칸 안쪽 긴 변/짧은 변 (cm)
    python calib_cam.py --len 26 --wid 17.3 --x 64 --y 0    # 차량 중심 → 칸 중심도 재서 넣으면 더 정확
    python calib_cam.py --len 26 --wid 17.3 --x 65 --y 0 --angle 90   # 칸을 범퍼와 평행하게 놓았으면 옆 기울기도 찾음
    python calib_cam.py ... --write                          # 결과를 config.yaml에 저장 (config.yaml.bak.<시각> 백업)

--x: 차량 중심에서 칸 중심까지 전방 거리(cm), --y: 왼쪽 + (cm). 차량 중심 = 앞뒤 바퀴 축 사이 가운데.
카메라 장착 위치 x(차량 중심 → 카메라 렌즈, 전방 cm)도 다르면 --cam-x로 같이 넣는다.
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import time

import numpy as np

import perceive

H_RANGE = (5.0, 25.0)       # 카메라 높이 탐색 범위 (cm)
P_RANGE = (8.0, 45.0)       # 하향 각도 탐색 범위 (deg)


def ground(rays: np.ndarray, h, p, r, cam_x: float, cam_y: float, mir: float = 1.0):
    """카메라 광선(옆으로 기운 카메라의 정규화 좌표 a, b) → 바닥 (X 전방, Y 왼쪽) cm.

    rays: (..., 2). h, p, r(롤, rad): 같은 모양 배열(격자). mir: 좌우 반전 카메라면 -1.
    perceive.create_bev_map과 같은 식 (롤 회전을 되돌린 뒤 바닥과 만나는 점).
    """
    a_r, b_r = rays[..., 0], rays[..., 1]
    cr, sr = np.cos(r), np.sin(r)
    a = cr * a_r - sr * b_r
    b = sr * a_r + cr * b_r
    s, c = np.sin(p), np.cos(p)
    den = s + b * c
    ok = den > 1e-6
    den = np.where(ok, den, np.nan)
    fwd = h * (c - b * s) / den
    right = h * a / den
    return cam_x + fwd, cam_y - mir * right, ok


def measure(rays_list, h, p, r, cam_x, cam_y, mir=1.0):
    """프레임마다 (긴 변, 짧은 변, 중심 X, 중심 Y, 긴 축 각도°) 평균."""
    L, W, X, Y, A = [], [], [], [], []
    nd = np.ndim(h)
    for q in rays_list:                                  # q: (4, 2)
        qq = q.reshape((4,) + (1,) * nd + (2,))
        gx, gy, ok = ground(qq, h, p, r, cam_x, cam_y, mir)
        ex = np.roll(gx, -1, axis=0) - gx
        ey = np.roll(gy, -1, axis=0) - gy
        ln = np.hypot(ex, ey)
        s02 = (ln[0] + ln[2]) / 2.0
        s13 = (ln[1] + ln[3]) / 2.0
        long02 = s02 >= s13
        dx = np.where(long02, ex[0] - ex[2], ex[1] - ex[3])
        dy = np.where(long02, ey[0] - ey[2], ey[1] - ey[3])
        L.append(np.maximum(s02, s13))
        W.append(np.minimum(s02, s13))
        X.append(gx.mean(axis=0))
        Y.append(gy.mean(axis=0))
        A.append(np.degrees(np.arctan2(dy, dx)) % 180.0)
    # 각도는 180° 주기라 2배각으로 평균
    A = np.asarray(A)
    ang = (np.degrees(np.arctan2(np.mean(np.sin(np.radians(2 * A)), axis=0),
                                 np.mean(np.cos(np.radians(2 * A)), axis=0))) / 2.0) % 180.0
    return (np.mean(L, axis=0), np.mean(W, axis=0), np.mean(X, axis=0), np.mean(Y, axis=0), ang)


def axis_diff(a, b):
    d = np.abs((np.asarray(a) - b) % 180.0)
    return np.minimum(d, 180.0 - d)


def cost(args, rays, h, p, r, cam_x, cam_y, mir):
    L, W, X, Y, A = measure(rays, h, p, r, cam_x, cam_y, mir)
    e = (L - args.len) ** 2 + (W - args.wid) ** 2
    if args.x is not None:
        e = e + 4.0 * (X - args.x) ** 2
    if args.angle is not None:
        e = e + axis_diff(A, args.angle) ** 2          # 1° 오차 ≈ 1 cm 오차로 봄
    return np.where(np.isfinite(e), e, np.inf)


def fit_hp(args, rays, r, cam_x, cam_y, mir):
    """롤 r을 고정하고 높이·하향 각도 격자 탐색 (거칠게 → 촘촘히)."""
    hs = np.arange(*H_RANGE, 0.25)
    ps = np.radians(np.arange(*P_RANGE, 0.25))
    for half_h, step_h, half_p, step_p in ((0.5, 0.02, 0.5, 0.02), (0.05, 0.005, 0.05, 0.005)):
        hh, pp = np.meshgrid(hs, ps, indexing="ij")
        e = cost(args, rays, hh, pp, r, cam_x, cam_y, mir)
        i, j = np.unravel_index(np.argmin(e), e.shape)
        h0, p0 = hs[i], ps[j]
        hs = np.arange(h0 - half_h, h0 + half_h, step_h)
        ps = np.arange(p0 - math.radians(half_p), p0 + math.radians(half_p), math.radians(step_p))
    hh, pp = np.meshgrid(hs, ps, indexing="ij")
    e = cost(args, rays, hh, pp, r, cam_x, cam_y, mir)
    i, j = np.unravel_index(np.argmin(e), e.shape)
    return float(hs[i]), float(ps[j]), float(e[i, j])


def fit(args, rays, cam_x, cam_y, mir, roll0):
    """--angle이 있으면 롤도 찾는다 (거칠게 ±10°, 그다음 ±0.5° 안 0.1° 단위). 없으면 롤은 지금 값 그대로."""
    if args.angle is None:
        h, p, e = fit_hp(args, rays, roll0, cam_x, cam_y, mir)
        return h, p, roll0, e
    best = None
    for rolls in (np.radians(np.arange(-10.0, 10.01, 0.5)), None):
        if rolls is None:
            rolls = best[2] + np.radians(np.arange(-0.5, 0.51, 0.1))
        for r in rolls:
            h, p, e = fit_hp(args, rays, float(r), cam_x, cam_y, mir)
            if best is None or e < best[3]:
                best = (h, p, float(r), e)
    return best


def write_config(h: float, pitch_deg: float, cam_x: float | None, roll_deg: float | None = None) -> None:
    path = perceive.CONFIG_PATH
    text = path.read_text(encoding="utf-8")
    # 저장할 때마다 시각을 붙인 백업을 따로 남긴다 (두 번 저장해도 처음 값이 남음)
    bak = path.with_name(f"config.yaml.bak.{time.strftime('%Y%m%d_%H%M%S')}")
    bak.write_text(text, encoding="utf-8")
    if bak.stat().st_size != len(text.encode("utf-8")):
        sys.exit(f"백업 실패: {bak} — 저장하지 않음")

    def sub(key, val, text):
        new, n = re.subn(rf"^(\s*{key}:\s*)([-0-9.eE+]+)", rf"\g<1>{val}", text, count=1, flags=re.M)
        if n != 1:
            sys.exit(f"config.yaml에서 {key}를 못 찾음 — 직접 고치세요")
        return new

    # position 블록 안의 z/x, rotation 블록의 pitch (camera 섹션이 bev보다 먼저 나옴)
    text = sub("z", f"{h:.3f}", text)
    text = sub("pitch", f"{pitch_deg:.3f}", text)
    if cam_x is not None:
        text = sub("x", f"{cam_x:.1f}", text)
    if roll_deg is not None:
        if re.search(r"^\s*roll:", text, flags=re.M):
            text = sub("roll", f"{roll_deg:.2f}", text)
        else:   # pitch 줄 바로 아래에 같은 들여쓰기로 추가
            text, n = re.subn(r"^(\s*)(pitch:[^\n]*\n)", rf"\g<1>\g<2>\g<1>roll: {roll_deg:.2f}             # 옆 기울기 (deg) [calib_cam.py --angle]\n",
                              text, count=1, flags=re.M)
            if n != 1:
                sys.exit("config.yaml에 roll을 넣을 자리(pitch 줄)를 못 찾음")
    path.write_text(text, encoding="utf-8")
    print(f"저장: {path} (예전 값은 {bak.name})")


def bev_corners_to_rays(cx, corners_px: np.ndarray) -> np.ndarray:
    """BEV 꼭짓점 → 실제 카메라 광선 (옆으로 기운 카메라의 정규화 좌표 a = x/z, b = y/z).

    지금 config의 높이·하향 각도·롤로 만든 BEV 기준 (perceive.create_bev_map과 같은 식).
    """
    q = np.asarray(corners_px, np.float64).reshape(-1, 2)
    fwd = perceive.BEV_Y_RANGE[1] - q[:, 1] / perceive.BEV_SCALE      # 카메라 아래 지면에서 앞 (cm)
    right = perceive.BEV_X_RANGE[0] + q[:, 0] / perceive.BEV_SCALE
    h0, p0, r0 = cx.h, cx.p, getattr(cx, "roll", 0.0)
    z = fwd * math.cos(p0) + h0 * math.sin(p0)
    yc = h0 * math.cos(p0) - fwd * math.sin(p0)
    xr = math.cos(r0) * right + math.sin(r0) * yc
    yr = -math.sin(r0) * right + math.cos(r0) * yc
    return np.stack([xr / z, yr / z], axis=1)


def main() -> int:
    ap = argparse.ArgumentParser(description="카메라 높이·하향 각도(·옆 기울기) 보정")
    ap.add_argument("--len", type=float, required=True, help="칸 안쪽 긴 변 (cm)")
    ap.add_argument("--wid", type=float, required=True, help="칸 안쪽 짧은 변 (cm)")
    ap.add_argument("--x", type=float, help="차량 중심 → 칸 중심 전방 거리 (cm)")
    ap.add_argument("--y", type=float, help="차량 중심 → 칸 중심 왼쪽 거리 (cm, 확인용)")
    ap.add_argument("--angle", type=float,
                    help="칸 긴 변의 실제 방향 (deg, 차 정면 기준 반시계). 범퍼와 평행하게 놓았으면 90. "
                         "주면 카메라 옆 기울기(roll)도 찾는다")
    ap.add_argument("--cam-x", type=float, help="차량 중심 → 카메라 렌즈 전방 거리 (cm), 기본 config 값")
    ap.add_argument("--frames", type=int, default=10, help="찍을 장 수")
    ap.add_argument("--write", action="store_true", help="결과를 config.yaml에 저장")
    args = ap.parse_args()

    cx = perceive.initPerceive()
    try:
        cam_x = args.cam_x if args.cam_x is not None else cx.cam_x_cm
        cam_y = cx.cam_y_cm
        mir = -1.0 if getattr(cx, "mirror", False) else 1.0
        corners = []
        for i in range(args.frames):
            res = perceive.detectParkingSpace(cx)
            rects = res[0] if res else []
            targets = [t for t in (perceive.toVehicleTarget(cx, r) for r in rects) if t is not None]
            if not targets:
                print(f"{i + 1}/{args.frames}: 칸 없음")
                continue
            if args.x is not None:   # 잰 위치에 가장 가까운 칸
                t = min(targets, key=lambda t: math.hypot(t.center_cm[0] - args.x,
                                                           t.center_cm[1] - (args.y or 0.0)))
            else:
                t = max(targets, key=lambda t: t.score)
            corners.append(bev_corners_to_rays(cx, t.rect.corners_px))
            print(f"{i + 1}/{args.frames}: 지금 값으로 {t.width_cm:.1f}x{t.height_cm:.1f} cm, "
                  f"중심 ({t.center_cm[0]:.1f}, {t.center_cm[1]:.1f}), 축 {t.angle_deg:.1f}°")
        if len(corners) < 3:
            print("칸을 3장 이상 못 찾음. 조명·거리·테이프 대비를 바꿔 다시 하세요.")
            return 1
        if len(corners) > 6:   # 계산 시간 줄이기 (검출이 거의 같아서 6장이면 충분)
            corners = [corners[k] for k in np.linspace(0, len(corners) - 1, 6).round().astype(int)]

        h_old, p_old, r_old = cx.h, cx.p, getattr(cx, "roll", 0.0)
        L0, W0, X0, Y0, A0 = measure(corners, np.float64(h_old), np.float64(p_old), np.float64(r_old), cam_x, cam_y, mir)
        if args.angle is not None:
            print("\n옆 기울기까지 찾는 중 (몇 초 걸림)...")
        h, p, r, e = fit(args, corners, cam_x, cam_y, mir, r_old)
        L1, W1, X1, Y1, A1 = measure(corners, np.float64(h), np.float64(p), np.float64(r), cam_x, cam_y, mir)
        print()
        print(f"            높이 z     각도 pitch  옆기울기 roll   칸 크기 (cm)      칸 중심 (cm)     축")
        print(f"지금 값    {h_old:6.2f} cm  {math.degrees(p_old):6.2f}°   {math.degrees(r_old):6.2f}°     "
              f"{float(L0):5.1f} x {float(W0):5.1f}   ({float(X0):5.1f}, {float(Y0):5.1f})   {float(A0):5.1f}°")
        print(f"보정 값    {h:6.2f} cm  {math.degrees(p):6.2f}°   {math.degrees(r):6.2f}°     "
              f"{float(L1):5.1f} x {float(W1):5.1f}   ({float(X1):5.1f}, {float(Y1):5.1f})   {float(A1):5.1f}°")
        print(f"실제(입력)                                        {args.len:5.1f} x {args.wid:5.1f}   "
              f"({'?' if args.x is None else f'{args.x:5.1f}'}, {'?' if args.y is None else f'{args.y:5.1f}'})   "
              f"{'?' if args.angle is None else f'{args.angle:5.1f}°'}")
        if math.sqrt(e) > 2.5:
            print(f"\n주의: 잘 안 맞음 (오차 {math.sqrt(e):.1f}). 다른 물체를 잡았거나, 칸 크기·위치·각도 입력이 틀렸을 수 있음.")
        if args.x is None:
            print("\n칸 중심 X가 실제와 맞는지 줄자로 확인하세요. 다르면 --x로 넣어 다시 실행.")
        if args.y is not None and abs(float(Y1) - args.y) > 2.0:
            print(f"\n좌우가 {float(Y1) - args.y:+.1f} cm 어긋남: 카메라가 옆으로 돌아가 있거나 중앙이 아님 (position.y 확인).")
        if args.angle is None and axis_diff(A1, 90.0) > 4.0:
            print(f"\n참고: 축이 {float(A1):.1f}°. 칸을 범퍼와 평행하게 놓았다면 카메라가 옆으로 기운 것 → --angle 90 으로 다시 실행.")
        if args.write:
            write_config(h, math.degrees(p), args.cam_x, math.degrees(r) if args.angle is not None else None)
        else:
            print("\n저장하려면 같은 명령에 --write를 붙이세요.")
        return 0
    finally:
        perceive.destroyPerceive(cx)


if __name__ == "__main__":
    sys.exit(main())
