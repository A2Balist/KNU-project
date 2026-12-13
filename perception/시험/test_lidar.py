"""상단 라이다 시험 (라이다 없이 가상 X4 PRO 패킷).

    cd ~/rccar/perception
    python 시험/test_lidar.py          # (pytest 시험/test_lidar.py 도 됨)

확인: 패킷 해석(검사합·각도 보간·거리 보정·간섭 표시), 깨진 바이트 뒤 다시 맞추기, 한 바퀴 묶기,
차량 좌표 변환(장착 위치·방향·시계방향), 차체 영역 제거, 정지 후 새 바퀴만 쓰기, 통신 속도 자동 전환,
방향 보정(lidar_diag --find-yaw).
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import lidar as L  # noqa: E402
from fake_lidar import FakeSerial, FakeX4Pro, corr, encode_packet  # noqa: E402


def box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


# 차량 좌표: 앞 50 cm에 상자(앞면 x=0.50, y -0.10~0.10), 왼쪽 40 cm에 벽, 차체 앞 카메라 막대(x 0.16, 차체 영역 안)
SCENE = box(0.50, -0.10, 0.60, 0.10) + [((-0.5, 0.40), (0.8, 0.40))] + box(0.155, -0.005, 0.17, 0.005)


def cfg(**kw):
    c = L.LidarConfig(port="fake", mount_x_m=0.03, mount_y_m=0.0, yaw_deg=180.0, clockwise=True,
                      max_range_m=1.5, scans=2, min_scans=2, timeout_s=1.5)
    for k, v in kw.items():
        setattr(c, k, v)
    return c


def test_decode_single_packet():
    s = [(1000 << 2) | 0, (155 << 2) | 0, (0 << 2), (500 << 2) | 3]
    pkt = L.decode_packet(encode_packet(False, 10.0, 13.0, s))
    assert pkt is not None and not pkt.start
    assert list(pkt.dists) == [1000, 155, 0, 500]
    assert list(pkt.flags) == [0, 0, 0, 3]
    # 보간 10, 11, 12, 13° + 보정각
    for i, d in enumerate([1000, 155, 0, 500]):
        assert abs(pkt.angles[i] - (10.0 + i + corr(d)) % 360) < 1e-6
    assert abs(corr(155.3)) < 1e-9 and corr(1000) < 0 < corr(130)


def test_wraparound_and_start_packet():
    pkt = L.decode_packet(encode_packet(False, 358.0, 2.0, [0, 0, 0]))
    assert np.allclose(pkt.angles, [358.0, 0.0, 2.0])
    st = L.decode_packet(encode_packet(True, 0.0, 0.0, [0], freq_hz=7.5))
    assert st.start and abs(st.freq_hz - 7.5) < 1e-9


def test_parser_resync_after_garbage_and_bad_checksum():
    good = encode_packet(False, 20.0, 21.0, [400 << 2, 401 << 2])
    bad = bytearray(good)
    bad[-1] ^= 0xFF                                   # 검사합 틀림
    p = L.PacketParser()
    out = []
    stream = b"\x12\xaa\x00\x55" + bytes(bad) + b"\xaa" + good + good
    for i in range(0, len(stream), 7):                # 조각나서 들어와도
        out += p.feed(stream[i:i + 7])
    assert len(out) == 2 and p.bad >= 1
    assert list(out[0].dists) == [400, 401]


def test_assembler_splits_revolutions():
    dev = FakeX4Pro(SCENE, freq_hz=8.0)
    asm = L.ScanAssembler()
    p = L.PacketParser()
    scans = []
    for k in range(3):
        for b in dev.revolution():
            for pkt in p.feed(b):
                s = asm.add(pkt, float(k))
                if s is not None:
                    scans.append(s)
    assert len(scans) == 2                            # 세 번째 바퀴는 다음 시작 패킷이 와야 끝남
    assert all(len(s.dists) == dev.n + 1 for s in scans)
    assert abs(scans[0].freq_hz - 8.0) < 1e-9


def _vehicle_points(c, dev):
    p = L.PacketParser()
    asm = L.ScanAssembler()
    scans = []
    for _ in range(2):
        for b in dev.revolution():
            for pkt in p.feed(b):
                s = asm.add(pkt, 0.0)
                if s is not None:
                    scans.append(s)
    for b in dev.revolution()[:1]:
        for pkt in p.feed(b):
            s = asm.add(pkt, 0.0)
            if s is not None:
                scans.append(s)
    return L.scan_to_vehicle(scans[-1], c), L.scan_to_vehicle(scans[-1], c, keep_self=True)


def check_scene_points(pts):
    front = pts[(np.abs(pts[:, 1]) < 0.08) & (pts[:, 0] > 0.3) & (pts[:, 0] < 0.7)]
    wall = pts[(pts[:, 1] > 0.3) & (np.abs(pts[:, 0]) < 0.4)]
    assert len(front) >= 5, "앞 상자 점이 없음 (카메라 막대가 가운데를 가림)"
    assert np.all(np.abs(front[:, 0] - 0.50) < 0.012), f"상자 앞면 x 오차: {front[:, 0].min():.3f}~{front[:, 0].max():.3f}"
    assert len(wall) >= 10 and np.all(np.abs(wall[:, 1] - 0.40) < 0.012), "왼쪽 벽이 y=+0.40에 안 찍힘 (좌우 뒤집힘?)"
    assert not np.any(pts[:, 1] < -0.3), "오른쪽엔 아무것도 없어야 함"


def test_vehicle_frame_mount_yaw_clockwise():
    for yaw, cw, mount in ((180.0, True, (0.03, 0.0)), (37.0, True, (-0.02, 0.01)), (-90.0, False, (0.0, 0.0))):
        c = cfg(yaw_deg=yaw, clockwise=cw, mount_x_m=mount[0], mount_y_m=mount[1])
        dev = FakeX4Pro(SCENE, mount=mount, yaw_deg=yaw, clockwise=cw)
        pts, allp = _vehicle_points(c, dev)
        check_scene_points(pts)
        stick = allp[(np.abs(allp[:, 0] - 0.16) < 0.02) & (np.abs(allp[:, 1]) < 0.02)]
        assert len(stick) > 0, "카메라 막대가 원본에는 있어야 함"
        assert not np.any((np.abs(pts[:, 0] - 0.16) < 0.02) & (np.abs(pts[:, 1]) < 0.02)), "차체 영역 점이 안 지워짐"


def test_flags_dropped():
    c = cfg()
    dev = FakeX4Pro(SCENE, mount=(0.03, 0.0), yaw_deg=180.0, flags_fn=lambda a: 3 if 150 < a < 210 else 0)
    pts, _ = _vehicle_points(c, dev)
    # 라이다 각도 150~210° = 차 앞쪽(yaw 180) → 앞 상자 점이 모두 버려짐
    assert not np.any((np.abs(pts[:, 1]) < 0.08) & (pts[:, 0] > 0.3) & (pts[:, 0] < 0.7))


def test_lidar_device_fresh_scans_and_obstacle_points():
    c = cfg()
    dev = FakeX4Pro(SCENE, mount=(0.03, 0.0), yaw_deg=180.0, freq_hz=8.0)
    lid = L.Lidar(c, log=lambda s: None, serial_factory=lambda port, baud: FakeSerial(dev))
    lid.start()
    try:
        t0 = time.monotonic()
        scans = lid.read_obstacle_scans()
        took = time.monotonic() - t0
        assert len(scans) == 2 and took < 1.0, (len(scans), took)
        check_scene_points(np.array(scans[0]))
        assert all(s.t_start >= t0 for s in lid.scans_after(t0, 2, 0.0))
        assert lid.parser.bad >= 1                    # 섞어 둔 깨진 패킷을 버림
    finally:
        lid.close()


def test_baud_fallback():
    dev = FakeX4Pro(SCENE, mount=(0.03, 0.0), yaw_deg=180.0)
    msgs = []
    lid = L.Lidar(cfg(), log=msgs.append,
                  serial_factory=lambda port, baud: FakeSerial(dev, garbage=(baud != 115200)))
    lid.start()
    lid.close()
    assert any("115200" in m for m in msgs)


def test_no_data_raises_and_tries_dtr():
    made = []

    def fac(port, baud):
        made.append(FakeSerial(None, silent=True))
        return made[-1]

    lid = L.Lidar(cfg(), log=lambda s: None, serial_factory=fac)
    try:
        lid.start()
        raise AssertionError("데이터 없는데 열림")
    except RuntimeError as e:
        assert "데이터 없음" in str(e)
    assert len(made) == 1 and made[0].written.startswith(b"\xa5\x60")


def test_yaw_missing_refused(tmp=None):
    import tempfile

    with tempfile.TemporaryDirectory() as d:
        p = Path(d) / "lidar.yaml"
        p.write_text((HERE.parent / "lidar.yaml").read_text(encoding="utf-8"), encoding="utf-8")
        try:
            L.open_lidar(p, log=lambda s: None)
            raise AssertionError("yaw 없는데 열림")
        except RuntimeError as e:
            assert "yaw_deg" in str(e)
        c = L.load_config(p)
        assert c.yaw_deg is None and c.baud == 128000 and c.self_box_m == (-0.15, 0.18, -0.11, 0.11)


def test_find_yaw_from_box_ahead():
    import lidar_diag

    plain = box(0.45, -0.06, 0.55, 0.06)              # 앞 45 cm 상자
    stick = box(0.35, -0.06, 0.45, 0.06) + box(0.155, -0.005, 0.17, 0.005)  # 카메라 막대가 상자 가운데를 가림
    for seg, true_yaw, mount in ((plain, 37.0, (0.03, 0.0)), (plain, -120.0, (0.0, 0.02)), (stick, 172.0, (0.03, 0.0))):
        c = cfg(yaw_deg=None, mount_x_m=mount[0], mount_y_m=mount[1])
        dev = FakeX4Pro(seg, mount=mount, yaw_deg=true_yaw)
        p, asm, scans = L.PacketParser(), L.ScanAssembler(), []
        for _ in range(3):
            for b in dev.revolution():
                for pkt in p.feed(b):
                    s = asm.add(pkt, 0.0)
                    if s is not None:
                        scans.append(s)
        yaw = lidar_diag.find_yaw(scans, c, SimpleNamespace(dmin=0.25, dmax=0.8))
        assert abs((yaw - true_yaw + 180) % 360 - 180) < 1.0, (yaw, true_yaw)


def test_calib_two_positions_sets_clockwise_and_yaw():
    """상자를 앞 → 왼쪽으로 옮겨 두 번 재면 회전 방향과 yaw를 자동으로 맞춤 (12-04 실차 좌우 뒤집힘)."""
    import lidar_diag

    for true_cw, true_yaw in ((True, 176.6), (False, -173.9), (False, 37.0), (True, -60.0)):
        c = cfg(yaw_deg=None, clockwise=not true_cw, mount_x_m=0.07, mount_y_m=0.0)   # 일부러 반대로 시작
        scenes = [box(0.40, -0.06, 0.50, 0.06), box(-0.06 + 0.07, 0.40, 0.06 + 0.07, 0.50)]
        state = {"i": 0}

        class StepLid:
            def scans_after(self, t, n, timeout):
                dev = FakeX4Pro(scenes[state["i"]], mount=(0.07, 0.0), yaw_deg=true_yaw, clockwise=true_cw)
                p, asm, out = L.PacketParser(), L.ScanAssembler(), []
                for _ in range(n + 1):
                    for b in dev.revolution():
                        for pkt in p.feed(b):
                            s = asm.add(pkt, 0.0)
                            if s is not None:
                                out.append(s)
                return out[:n]

        def ask(_msg):
            pass

        lid = StepLid()
        args = SimpleNamespace(scans=2, dmin=0.25, dmax=0.8)

        def ask_and_move(msg, _s=state):
            if msg.strip().startswith("[2/2]"):
                _s["i"] = 1

        res = lidar_diag.calib(lid, c, args, ask=ask_and_move)
        assert res is not None
        yaw, cw = res
        assert cw == true_cw, (true_cw, true_yaw, res)
        assert abs((yaw - true_yaw + 180) % 360 - 180) < 1.5, (true_yaw, yaw)


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"통과  {name}")
            except Exception as e:  # noqa: BLE001
                fails += 1
                print(f"실패  {name}: {type(e).__name__}: {e}")
    print(f"\n실패 {fails}")
    sys.exit(1 if fails else 0)
