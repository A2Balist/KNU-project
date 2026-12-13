"""인지 연결부 테스트 (카메라 없이 가짜 인지 모듈 사용).

- ParkingPerceptor: None(못 찾음) 재시도 / TargetNotFound, 각도 규약, 여러 검출 합치기
- open_camera_detector: 인지 폴더의 perceive.py 불러오기
- run_hw --perception: 못 찾으면 브리지에 붙지 않고 실패(1)로 끝남, 찾으면 목표로 사용
"""

import sys
import textwrap
from types import SimpleNamespace

import numpy as np
import pytest

from parking_nav import run_hw
from parking_nav.perception import (
    ParkingPerceptor,
    StubPerceptor,
    TargetNotFound,
    open_camera_detector,
)


def rect(x_cm, y_cm, ang, w=30.0, h=20.0):
    return SimpleNamespace(center_cm=np.array([x_cm, y_cm]), angle_deg=ang, width_cm=w, height_cm=h)


def seq(*items):
    it = iter(items)
    return lambda: next(it, None)


def test_none_then_found_retries():
    p = ParkingPerceptor(seq(None, None, rect(60, 8, 30)), angle_convention="robot", tries=5)
    t = p.detect_target()
    assert (t.x_m, t.y_m, t.phi_deg) == pytest.approx((0.60, 0.08, 30.0))
    assert (t.slot_len_m, t.slot_wid_m) == pytest.approx((0.30, 0.20))


def test_never_found_raises():
    p = ParkingPerceptor(lambda: None, angle_convention="robot", tries=4)
    with pytest.raises(TargetNotFound):
        p.detect_target()


def test_nan_angle_is_not_a_detection():
    p = ParkingPerceptor(seq(rect(60, 0, float("nan"))), angle_convention="robot", tries=1)
    with pytest.raises(TargetNotFound):
        p.detect_target()


def test_angle_conventions():
    assert ParkingPerceptor(seq(rect(60, 0, 30)), angle_convention="robot").detect_target().phi_deg == 30
    assert ParkingPerceptor(seq(rect(60, 0, 30)), angle_convention="image").detect_target().phi_deg == -30


def test_merge_axis_wraps_at_180():
    # 179°와 1°는 같은 축(0°/180°) → 90°가 되면 안 됨
    p = ParkingPerceptor(seq(rect(60, 0, 179.0), rect(61, 1, 1.0), rect(59, 0, 0.0)),
                         angle_convention="robot", samples=3, tries=3)
    t = p.detect_target()
    assert min(t.phi_deg % 180, 180 - t.phi_deg % 180) < 1.0
    assert (t.x_m, t.y_m) == pytest.approx((0.60, 0.0))


@pytest.fixture
def fake_perception_dir(tmp_path, monkeypatch):
    """detectParkingTarget가 RESULTS 목록을 차례로 돌려주는 가짜 인지 폴더."""
    (tmp_path / "perceive.py").write_text(textwrap.dedent("""
        RESULTS = []
        CLOSED = []
        def initPerceive():
            return "cx"
        def detectParkingTarget(cx, choose="score"):
            return RESULTS.pop(0) if RESULTS else None
        def destroyPerceive(cx):
            CLOSED.append(cx)
    """), encoding="utf-8")
    sys.modules.pop("perceive", None)
    monkeypatch.setattr(sys, "path", list(sys.path))
    yield tmp_path
    sys.modules.pop("perceive", None)


def test_open_camera_detector(fake_perception_dir):
    detect, close = open_camera_detector(fake_perception_dir)
    mod = sys.modules["perceive"]
    mod.RESULTS.append(rect(50, -5, 90))
    assert detect().center_cm[1] == -5
    assert detect() is None
    close()
    assert mod.CLOSED == ["cx"]


def test_open_camera_detector_missing_dir(tmp_path):
    with pytest.raises(FileNotFoundError):
        open_camera_detector(tmp_path / "없음")


def test_run_hw_not_found_does_not_connect(fake_perception_dir, monkeypatch, capsys):
    def no_bridge(*a, **k):
        raise AssertionError("주차칸을 못 찾았는데 브리지에 연결함")

    monkeypatch.setattr(run_hw, "McuBridgeCar", no_bridge)
    rc = run_hw.main(["--perception", "--perception-dir", str(fake_perception_dir), "--tries", "3"])
    out = capsys.readouterr().out
    assert rc == 1
    assert "실패 (주차칸을 찾지 못함" in out
    assert sys.modules["perceive"].CLOSED == ["cx"]   # 카메라는 닫혀야 함


def test_run_hw_uses_detected_target(fake_perception_dir, monkeypatch, capsys):
    seen = {}

    class FakeNav:
        def __init__(self, car, perceptor, params):
            seen["target"] = perceptor.detect_target()
            self.trace, self.pose, self.fail_reason = [], None, None

        def run(self):
            return True

    class FakeCar:
        mode = "IDLE"
        last_feedback = None
        pose_report = None

        def __init__(self, *a, **k):
            pass

        def close(self):
            seen["closed"] = True

    monkeypatch.setattr(run_hw, "McuBridgeCar", FakeCar)
    monkeypatch.setattr(run_hw, "Navigator", FakeNav)
    detect, close = open_camera_detector(fake_perception_dir)   # 모듈 미리 불러와 결과 넣기
    close()
    sys_mod = sys.modules["perceive"]
    sys_mod.CLOSED.clear()
    sys_mod.RESULTS[:] = [None, rect(62, 8, 30), rect(62, 8, 30), rect(62, 8, 30)]
    rc = run_hw.main(["--perception", "--perception-dir", str(fake_perception_dir)])
    assert rc == 0, capsys.readouterr().out
    t = seen["target"]
    assert (t.x_m, t.y_m, t.phi_deg) == pytest.approx((0.62, 0.08, 30.0))
    assert seen["closed"] and sys_mod.CLOSED == ["cx"]


def test_run_hw_target_out_of_range(fake_perception_dir, monkeypatch, capsys):
    monkeypatch.setattr(run_hw, "McuBridgeCar", lambda *a, **k: pytest.fail("연결하면 안 됨"))
    detect, close = open_camera_detector(fake_perception_dir)
    close()
    sys.modules["perceive"].RESULTS[:] = [rect(250, 0, 0)] * 3
    rc = run_hw.main(["--perception", "--perception-dir", str(fake_perception_dir)])
    assert rc == 1
    assert "2.0 m 밖" in capsys.readouterr().out


def test_run_hw_requires_source():
    with pytest.raises(SystemExit):
        run_hw.main([])


def test_stub_still_works():
    assert StubPerceptor(0.4, 0.3, 30).detect_target().x_m == 0.4
