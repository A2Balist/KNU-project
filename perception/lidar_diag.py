"""상단 라이다 점검·방향 보정.

    cd ~/rccar/perception
    python lidar_diag.py                 # 연결·회전 속도·점 개수 확인 + 위에서 본 그림(lidar_scan.png) 저장
    python lidar_diag.py --find-yaw      # 차 바로 앞 30~60 cm에 상자 하나 두고 실행 → 라이다 방향(yaw) 계산
    python lidar_diag.py --find-yaw --write   # 그 값을 lidar.yaml에 저장 (lidar.yaml.bak.<시각> 백업)
    python lidar_diag.py --watch         # 가장 가까운 물체의 차량 기준 위치를 계속 출력 (Ctrl+C로 끝)
    python lidar_diag.py --calib --write # (추천) 상자를 앞 → 왼쪽 두 번 재서 회전 방향(clockwise)과 yaw를 자동으로 정해 저장

자동주차(run_hw)가 돌고 있지 않을 때 실행 (라이다 포트를 같이 못 씀).
차량 좌표: X 전방 +, Y 왼쪽 +, 각도는 전방에서 반시계 + (판단과 같음).
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import time

import cv2
import numpy as np

import lidar as L

OUT = L.HERE


def ok_points(s: L.Scan, cfg: L.LidarConfig):
    d = s.dists / 1000.0
    ok = (d >= cfg.min_range_m) & (d <= 10.0)
    if cfg.drop_flags:
        ok &= ~np.isin(s.flags, cfg.drop_flags)
    return s.angles[ok], d[ok]


def collect(lid: L.Lidar, n: int) -> list[L.Scan]:
    scans = lid.scans_after(time.monotonic(), n, timeout=0.5 * n + 2.0)
    if not scans:
        sys.exit("새 바퀴를 하나도 못 받음 (회전이 멈췄거나 데이터가 끊김)")
    return scans


def summary(lid: L.Lidar, scans: list[L.Scan]) -> None:
    freq = [s.freq_hz for s in scans if s.freq_hz]
    dt = [b.t_start - a.t_start for a, b in zip(scans, scans[1:])]
    n_pts = [len(s.dists) for s in scans]
    flags = np.concatenate([s.flags for s in scans])
    valid = np.concatenate([s.dists for s in scans]) > 0
    print(f"포트 {lid.port} | 패킷 정상 {lid.parser.ok}, 깨짐 {lid.parser.bad}")
    print(f"바퀴 {len(scans)}개 | 회전 {np.mean(freq):.1f} Hz (패킷 값)" if freq else f"바퀴 {len(scans)}개", end="")
    if dt:
        print(f" | 바퀴 간격 {np.mean(dt) * 1000:.0f} ms", end="")
    print(f" | 한 바퀴 점 {np.mean(n_pts):.0f}개, 거리 있는 점 {valid.mean() * 100:.0f}%")
    print("간섭 표시 비율: " + "  ".join(f"{k}: {np.mean(flags == k) * 100:.0f}%" for k in range(4))
          + "   (2·3은 버림)")


def nearest_cluster(scans, cfg, dmin, dmax):
    """여러 바퀴에서 dmin~dmax 안 가장 가까운 물체의 (가운데 방향 라이다 각도 deg, 거리 m, 점 수).

    가장 가까운 점에서 양옆으로 거리가 이어지는(4 cm 안) 점들을 같은 물체로 묶고, 그 각도 폭의 가운데를 쓴다.
    (가장 가까운 점 = 물체 가운데가 아님: 라이다가 차 중심에서 옆으로 비켜 있으면 한쪽으로 쏠림)
    """
    angs, dists = [], []
    for s in scans:
        a, d = ok_points(s, cfg)
        m = (d >= dmin) & (d <= dmax)
        angs.append(a[m])
        dists.append(d[m])
    a = np.concatenate(angs)
    d = np.concatenate(dists)
    if len(d) == 0:
        return None
    i0 = int(np.argmin(d))
    rel = (a - a[i0] + 180.0) % 360.0 - 180.0            # 가장 가까운 점 기준 각도
    order = np.argsort(rel)
    rel, d = rel[order], d[order]
    k = int(np.searchsorted(rel, 0.0))
    k = min(max(k, 0), len(rel) - 1)
    lo = hi = k
    # 각도 틈은 12°까지 이어 봄: 차 앞 카메라 막대 같은 가까운 물체(dmin 안쪽)가 상자 가운데를 가려도 한 물체로
    while lo > 0 and rel[lo] - rel[lo - 1] < 12.0 and abs(d[lo] - d[lo - 1]) < 0.04:
        lo -= 1
    while hi < len(rel) - 1 and rel[hi + 1] - rel[hi] < 12.0 and abs(d[hi + 1] - d[hi]) < 0.04:
        hi += 1
    mid = (rel[lo] + rel[hi]) / 2.0
    near_mid = np.abs(rel[lo:hi + 1] - mid) <= 1.0
    dm = float(np.median(d[lo:hi + 1][near_mid])) if near_mid.any() else float(np.median(d[lo:hi + 1]))
    return (a[i0] + mid) % 360.0, dm, hi - lo + 1


def write_yaw(yaw: float, clockwise: bool | None = None) -> None:
    path = L.LIDAR_CONFIG_PATH
    text = path.read_text(encoding="utf-8")
    bak = path.with_name(f"lidar.yaml.bak.{time.strftime('%Y%m%d_%H%M%S')}")
    bak.write_text(text, encoding="utf-8")
    new, n = re.subn(r"^(\s*yaw_deg:\s*)(\S+)", rf"\g<1>{yaw:.1f}", text, count=1, flags=re.M)
    if n != 1:
        sys.exit("lidar.yaml에서 yaw_deg를 못 찾음 — 직접 고치세요")
    if clockwise is not None:
        new, n = re.subn(r"^(clockwise:\s*)(\S+)", rf"\g<1>{'true' if clockwise else 'false'}", new,
                         count=1, flags=re.M)
        if n != 1:
            sys.exit("lidar.yaml에서 clockwise를 못 찾음 — 직접 고치세요")
    path.write_text(new, encoding="utf-8")
    extra = "" if clockwise is None else f", clockwise {'true' if clockwise else 'false'}"
    print(f"저장: {path} (yaw_deg {yaw:.1f}{extra}, 예전 값은 {bak.name})")


def find_yaw(scans, cfg, args) -> float | None:
    got = nearest_cluster(scans, cfg, args.dmin, args.dmax)
    if got is None:
        print(f"{args.dmin:.2f}~{args.dmax:.2f} m 안에 물체가 없음. 상자를 차 바로 앞 30~60 cm에 두세요.")
        return None
    a0, d0, k = got
    # 상자는 차량 중심의 바로 앞 (bx, 0). 라이다가 (mx, my)에 있으면 라이다에서 본 차량 기준 방향
    mx, my = cfg.mount_x_m, cfg.mount_y_m
    bx = mx + math.sqrt(max(d0 * d0 - my * my, 0.0))
    v_dir = math.degrees(math.atan2(-my, bx - mx))
    yaw = (v_dir + a0) % 360.0 if cfg.clockwise else (v_dir - a0) % 360.0
    yaw = (yaw + 180.0) % 360.0 - 180.0
    print(f"\n가장 가까운 물체: 라이다 각도 {a0:.1f}°, 거리 {d0 * 100:.1f} cm (점 {k}개)")
    print(f"→ 차량 중심에서 앞 {bx * 100:.1f} cm (라이다 위치 x {mx * 100:.1f} cm, y {my * 100:.1f} cm 기준)")
    print(f"→ 라이다 방향 yaw_deg = {yaw:.1f}°   (지금 설정: {cfg.yaw_deg})")
    if abs(d0 - args.dmin) < 0.02:
        print("주의: 가장 가까운 점이 찾는 범위 끝에 걸림. 차체 일부(막대·전선)를 잡았을 수 있음 → --dmin을 올려 다시")
    return yaw


def calib(lid, cfg, args, ask=input):
    """상자를 차 바로 앞 → 바로 왼쪽으로 옮겨 두 번 재고, 회전 방향과 yaw를 자동으로 정한다.

    사람이 '왼쪽이 +인지' 판단하지 않아도 되게: 왼쪽(반시계 +90°)으로 옮겼을 때 라이다 각도가
    +90° 바뀌면 반시계(clockwise: false), −90° 바뀌면 시계(clockwise: true).
    반환 (yaw_deg, clockwise) 또는 None.
    """
    ask("\n[1/2] 상자를 차 '바로 앞' 30~60 cm에 두고(80 cm 안엔 다른 것 없이, 사람도 1 m 밖) Enter: ")
    got_f = nearest_cluster(collect(lid, args.scans), cfg, args.dmin, args.dmax)
    if got_f is None:
        print("앞에서 상자를 못 찾음 (거리 범위 확인)")
        return None
    a_f, d_f, k_f = got_f
    print(f"  앞: 라이다 각도 {a_f:.1f}°, 거리 {d_f * 100:.1f} cm (점 {k_f}개)")
    ask("[2/2] 상자를 차 '바로 왼쪽'(카메라가 보는 방향 기준 왼쪽) 30~60 cm로 옮기고 Enter: ")
    got_l = nearest_cluster(collect(lid, args.scans), cfg, args.dmin, args.dmax)
    if got_l is None:
        print("왼쪽에서 상자를 못 찾음 (거리 범위 확인)")
        return None
    a_l, d_l, k_l = got_l
    print(f"  왼쪽: 라이다 각도 {a_l:.1f}°, 거리 {d_l * 100:.1f} cm (점 {k_l}개)")
    diff = (a_l - a_f + 540.0) % 360.0 - 180.0
    if abs(abs(diff) - 90.0) > 35.0:
        print(f"앞→왼쪽 각도 차이가 {diff:+.1f}° (±90°여야 함). 상자를 정확히 앞/왼쪽에 두고 다시 하세요.")
        return None
    clockwise = diff < 0          # 반시계(왼쪽)로 옮겼는데 라이다 각도가 줄면 = 라이다 각도는 시계방향으로 증가
    mx, my = cfg.mount_x_m, cfg.mount_y_m
    bx = mx + math.sqrt(max(d_f * d_f - my * my, 0.0))
    v_dir = math.degrees(math.atan2(-my, bx - mx))
    yaw = (v_dir + a_f) if clockwise else (v_dir - a_f)
    yaw = (yaw + 180.0) % 360.0 - 180.0
    print(f"\n→ 앞→왼쪽 라이다 각도 변화 {diff:+.1f}° → clockwise: {'true' if clockwise else 'false'}")
    print(f"→ yaw_deg = {yaw:.1f}°   (지금 설정: yaw {cfg.yaw_deg}, clockwise {cfg.clockwise})")
    return yaw, clockwise


def draw(scans, cfg, path):
    """위에서 본 그림: 1 px = 0.5 cm, 차 중심이 가운데, 위쪽이 차 전방."""
    S, R = 800, 2.0                                       # 800 px = ±2 m
    k = S / (2 * R)
    img = np.full((S, S, 3), 255, np.uint8)
    for r in np.arange(0.5, R + 0.01, 0.5):               # 50 cm 간격 원
        cv2.circle(img, (S // 2, S // 2), int(r * k), (225, 225, 225), 1)
        cv2.putText(img, f"{r:.1f}m", (S // 2 + 3, S // 2 - int(r * k) - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)

    def px(x, y):
        return int(S / 2 - y * k), int(S / 2 - x * k)

    x0, x1, y0, y1 = cfg.self_box_m
    cv2.rectangle(img, px(x1, y1), px(x0, y0), (0, 160, 255), 1)          # 버리는 차체 영역
    cv2.rectangle(img, px(0.10, 0.075), px(-0.10, -0.075), (80, 80, 80), 2)  # 차 (20x15 cm)
    cv2.arrowedLine(img, px(0.0, 0.0), px(0.2, 0.0), (80, 80, 80), 2)
    for s in scans:
        allp = L.scan_to_vehicle(s, cfg, keep_self=True)
        kept = L.scan_to_vehicle(s, cfg)
        for x, y in allp:
            cv2.circle(img, px(x, y), 1, (0, 160, 255), -1)              # 차체 영역 안 (주황)
        for x, y in kept:
            cv2.circle(img, px(x, y), 1, (200, 0, 0), -1)                # 지도에 들어가는 점 (파랑)
    cv2.putText(img, "front ^   blue = map points, orange = dropped (self box)", (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    ok = cv2.imwrite(str(path), img)
    print(f"  {'저장' if ok else '저장 실패'}: {path}")


def sectors(scans, cfg):
    pts = np.concatenate([L.scan_to_vehicle(s, cfg) for s in scans]) if scans else np.zeros((0, 2))
    names = ["앞", "왼앞", "왼쪽", "왼뒤", "뒤", "오른뒤", "오른쪽", "오른앞"]
    out = []
    if len(pts):
        ang = (np.degrees(np.arctan2(pts[:, 1], pts[:, 0])) + 22.5) % 360.0
        r = np.hypot(pts[:, 0], pts[:, 1])
        for i, nm in enumerate(names):
            m = (ang >= i * 45) & (ang < (i + 1) * 45)
            out.append(f"{nm} {r[m].min() * 100:.0f}cm" if m.any() else f"{nm} -")
    print("방향별 가장 가까운 점 (차량 중심 기준, 차체 영역 제외): " + ", ".join(out))


def watch(lid, cfg):
    print("가장 가까운 물체 (차량 기준). 상자를 앞/왼쪽/오른쪽으로 옮겨 방향이 맞는지 보세요. Ctrl+C로 끝")
    try:
        while True:
            sc = lid.scans_after(time.monotonic(), 1, 1.0)
            if not sc:
                print("새 바퀴 없음")
                continue
            p = L.scan_to_vehicle(sc[0], cfg)
            if not len(p):
                print("점 없음")
                continue
            r = np.hypot(p[:, 0], p[:, 1])
            i = int(np.argmin(r))
            x, y = p[i]
            side = "왼쪽" if y > 0.03 else ("오른쪽" if y < -0.03 else "가운데")
            front = "앞" if x > 0 else "뒤"
            print(f"x {x * 100:6.1f} cm, y {y * 100:6.1f} cm  (거리 {r[i] * 100:.0f} cm, {front}·{side}, "
                  f"방향 {math.degrees(math.atan2(y, x)):6.1f}°)")
    except KeyboardInterrupt:
        print()


def main() -> int:
    ap = argparse.ArgumentParser(description="상단 라이다 점검·방향 보정")
    ap.add_argument("--find-yaw", action="store_true", help="차 바로 앞 상자로 라이다 방향(yaw) 구하기")
    ap.add_argument("--write", action="store_true", help="--find-yaw 결과를 lidar.yaml에 저장")
    ap.add_argument("--watch", action="store_true", help="가장 가까운 물체 위치 계속 출력")
    ap.add_argument("--calib", action="store_true", help="상자를 앞 → 왼쪽 두 번 재서 clockwise와 yaw 자동 결정")
    ap.add_argument("--dmin", type=float, default=0.25, help="--find-yaw: 찾을 거리 최소 (m, 차체 점 제외용)")
    ap.add_argument("--dmax", type=float, default=0.8, help="--find-yaw: 찾을 거리 최대 (m)")
    ap.add_argument("--scans", type=int, default=10, help="모을 바퀴 수")
    args = ap.parse_args()

    cfg = L.load_config()
    lid = L.Lidar(cfg)
    lid.start()
    try:
        if args.calib:
            res = calib(lid, cfg, args)
            if res is None:
                return 1
            cfg.yaw_deg, cfg.clockwise = res
            if args.write:
                write_yaw(res[0], res[1])
            else:
                print("저장하려면 같은 명령에 --write를 붙이세요.")
            print("확인: 상자가 지금 왼쪽에 있으니 아래 '방향별 가장 가까운 점'에서 '왼쪽'이 상자 거리로 나와야 함")
        scans = collect(lid, args.scans)
        summary(lid, scans)
        if args.find_yaw:
            yaw = find_yaw(scans, cfg, args)
            if yaw is None:
                return 1
            if args.write:
                write_yaw(yaw)
            else:
                print("저장하려면 같은 명령에 --write를 붙이세요.")
            cfg.yaw_deg = yaw                              # 아래 그림·방향별 거리는 새 값으로
        if cfg.yaw_deg is None:
            print("\n라이다 방향(yaw_deg)이 아직 없음 → 차 바로 앞 30~60 cm에 상자를 두고: python lidar_diag.py --find-yaw --write")
            return 0
        sectors(scans, cfg)
        draw(scans[-3:], cfg, OUT / "lidar_scan.png")
        if args.watch:
            watch(lid, cfg)
        return 0
    finally:
        lid.close()


if __name__ == "__main__":
    sys.exit(main())
