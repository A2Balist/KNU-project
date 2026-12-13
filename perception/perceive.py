from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional
import math

import cv2
import numpy as np
import yaml


from contour import detect_parking_rectangles, ParkingRectangle

# --- 통합 수정 (2026-12-03) -------------------------------------------------
# config.yaml / fisheye_params.npz는 실행 위치가 아니라 이 파일이 있는 폴더에서 찾는다
# (판단 run_hw는 다른 폴더에서 이 모듈을 import 한다).
HERE = Path(__file__).resolve().parent
CONFIG_PATH = HERE / "config.yaml"
FISHEYE_PATH = HERE / "fisheye_params.npz"

# BEV 범위·해상도 (인지 코드에 있던 값 그대로, 한곳에 모음)
BEV_X_RANGE = (-80, 80)   # 좌우 (cm, 오른쪽 +)
BEV_Y_RANGE = (0, 150)    # 카메라 바로 아래 지면에서 앞쪽 (cm)
BEV_SCALE = 6.0           # px/cm

DEFAULT_CAM_X_CM = 13.0   # 차량 중심 → 카메라 (전방 +). config의 position.x가 우선
DEFAULT_CAM_Y_CM = 0.0    # 차량 중심 → 카메라 (왼쪽 +). config의 position.y가 우선
FLUSH_FRAMES = 4          # 읽기 전에 버리는 프레임 수 (버퍼에 쌓인 예전 화면 제거)

# 판단에 넘길 주차칸 크기 허용 범위 (cm). 엉뚱한 밝은 사각형(종이·상자 등)을 거른다.
# config.yaml의 target 섹션이 있으면 그 값을 쓴다.
DEFAULT_TARGET_LIMITS = {"min_long_cm": 15.0, "max_long_cm": 60.0,
                         "min_short_cm": 8.0, "max_short_cm": 45.0}


@dataclass
class PerceiveContext:
    cap: cv2.VideoCapture
    map1: np.ndarray
    map2: np.ndarray
    h: float
    p: float
    cam_x_cm: float = DEFAULT_CAM_X_CM
    cam_y_cm: float = DEFAULT_CAM_Y_CM
    valid_mask: Optional[np.ndarray] = None   # BEV에서 실제 카메라 화면이 있는 곳 (1)
    mirror: bool = False   # 카메라 화면이 좌우 반전돼 들어오면 True (config camera.front_camera.mirror)
    roll: float = 0.0      # 카메라 옆 기울기 (rad, config rotation.roll, 도 단위로 적음)
    target_limits: dict = field(default_factory=lambda: dict(DEFAULT_TARGET_LIMITS))


@dataclass
class VehicleTarget:
    """판단(parking_nav)에 넘기는 주차칸 하나. 차량 좌표계: X 전방 +, Y 왼쪽 +, 각도 CCW.

    center_cm: 칸 중심 (X, Y) cm
    angle_deg: 칸 긴 축 방향, 전방(+X)에서 반시계 +, 0~180 (축이라 0과 180은 같음)
    width_cm / height_cm: 긴 변 / 짧은 변
    corners_cm: 꼭짓점 4개 (X, Y) cm
    rect: 인지 원래 결과 (ParkingRectangle, center_cm은 (전방, 오른쪽))
    """
    center_cm: np.ndarray
    angle_deg: float
    width_cm: float
    height_cm: float
    corners_cm: np.ndarray
    score: float
    rect: ParkingRectangle


def filter_rectangular_shapes(
    rectangles: list[ParkingRectangle],
    max_angle_error: float = 20.0,
    max_parallel_error: float = 15.0,
    max_opposite_side_ratio: float = 2.4,
    max_diagonal_ratio: float = 2.3,
    debug: bool = False,
) -> list[ParkingRectangle]:
    """
    직사각형 형태에 가까운 ParkingRectangle만 반환한다.

    Args:
        max_angle_error:
            각 내각과 90도 사이의 최대 허용 오차.

        max_parallel_error:
            마주 보는 변의 평행 오차 (degree).

        max_opposite_side_ratio:
            마주 보는 변 길이의 최대 비율.

        max_diagonal_ratio:
            두 대각선 길이의 최대 비율.
    """

    def angle_between(a, b):
        denom = np.linalg.norm(a) * np.linalg.norm(b)

        if denom < 1e-6:
            return 180.0

        cosine = np.clip(np.dot(a, b) / denom, -1.0, 1.0)

        return np.degrees(np.arccos(cosine))

    def parallel_error(a, b):
        denom = np.linalg.norm(a) * np.linalg.norm(b)

        if denom < 1e-6:
            return 180.0

        cosine = abs(np.dot(a, b) / denom)

        return np.degrees(np.arccos(np.clip(cosine, 0.0, 1.0)))

    filtered = []

    for rect in rectangles:
        points = np.asarray(rect.corners_px, dtype=np.float32).reshape(4, 2)

        if not np.isfinite(points).all():
            continue

        # 중심 기준으로 꼭짓점 정렬
        center = points.mean(axis=0)

        angles = np.arctan2(
            points[:, 1] - center[1],
            points[:, 0] - center[0],
        )

        points = points[np.argsort(angles)]

        # 볼록 사각형인지 검사
        contour = points.reshape(-1, 1, 2)

        if not cv2.isContourConvex(contour.astype(np.float32)):
            continue

        # 네 변의 벡터와 길이
        edges = np.roll(points, -1, axis=0) - points

        lengths = np.linalg.norm(edges, axis=1)

        if np.min(lengths) < 1e-6:
            continue

        # 1. 내각 검사
        interior_angles = []

        for i in range(4):
            a = points[(i - 1) % 4] - points[i]
            b = points[(i + 1) % 4] - points[i]

            interior_angles.append(angle_between(a, b))

        angle_error = max(abs(angle - 90.0) for angle in interior_angles)

        if angle_error > max_angle_error:
            if debug:
                print(f"Reject: angle error {angle_error:.1f}")
            continue

        # 2. 마주 보는 변의 평행성 검사
        parallel_errors = [
            parallel_error(edges[0], edges[2]),
            parallel_error(edges[1], edges[3]),
        ]

        max_parallel = max(parallel_errors)

        if max_parallel > max_parallel_error:
            if debug:
                print(f"Reject: parallel error {max_parallel:.1f}")
            continue

        # 3. 마주 보는 변의 길이 비교
        opposite_ratios = [
            max(lengths[0], lengths[2]) / min(lengths[0], lengths[2]),
            max(lengths[1], lengths[3]) / min(lengths[1], lengths[3]),
        ]

        max_side_ratio = max(opposite_ratios)

        if max_side_ratio > max_opposite_side_ratio:
            if debug:
                print(f"Reject: side ratio {max_side_ratio:.2f}")
            continue

        # 4. 대각선 길이 비교
        diagonal_1 = np.linalg.norm(points[2] - points[0])
        diagonal_2 = np.linalg.norm(points[3] - points[1])

        diagonal_ratio = max(diagonal_1, diagonal_2) / min(diagonal_1, diagonal_2)

        if diagonal_ratio > max_diagonal_ratio:
            if debug:
                print(f"Reject: diagonal ratio {diagonal_ratio:.2f}")
            continue

        filtered.append(rect)

    if debug:
        print(f"[Rectangle Filter] {len(rectangles)} -> {len(filtered)}")

    return filtered


def create_bev_map(
    K,
    D,
    h,
    p,
    x_range=(-100, 100),
    y_range=(0, 150),
    scale=6.0,
    roll=0.0,
):
    # h: cm
    # p: rad, downward positive

    x_min, x_max = x_range
    y_min, y_max = y_range

    out_w = int(round((x_max - x_min) * scale))
    out_h = int(round((y_max - y_min) * scale))

    u, v = np.meshgrid(
        np.arange(out_w, dtype=np.float64),
        np.arange(out_h, dtype=np.float64),
    )

    # BEV pixel -> Ground coordinates (cm)
    X = x_min + u / scale
    Y = y_max - v / scale

    # Ground -> Camera coordinates
    Xc = X
    Yc = h * np.cos(p) - Y * np.sin(p)
    Zc = Y * np.cos(p) + h * np.sin(p)

    # 통합 추가: 카메라가 렌즈 축을 중심으로 옆으로 기운 각 (rad). 0이면 인지 원래 계산과 같음
    if roll:
        Xc, Yc = (np.cos(roll) * Xc + np.sin(roll) * Yc,
                  -np.sin(roll) * Xc + np.cos(roll) * Yc)

    points = np.stack([Xc, Yc, Zc], axis=-1).reshape(-1, 1, 3)

    # Camera coordinates -> Fisheye image
    projected, _ = cv2.fisheye.projectPoints(
        points,
        np.zeros((3, 1)),
        np.zeros((3, 1)),
        K,
        D,
    )

    projected = projected.reshape(out_h, out_w, 2)

    map_x = projected[:, :, 0].astype(np.float32)
    map_y = projected[:, :, 1].astype(np.float32)

    # 카메라 뒤쪽 영역 제거
    invalid = Zc <= 0

    map_x[invalid] = -1
    map_y[invalid] = -1

    return map_x, map_y


def initPerceive():
    with open(CONFIG_PATH, "r") as f:
        config = yaml.safe_load(f)

    cam_cfg = config["camera"]["front_camera"]
    cap = cv2.VideoCapture(cam_cfg["dev_path"], cv2.CAP_V4L2)
    # 카메라가 안 열렸으면 설정·읽기 전에 알린다 (판단이 잡아서 "인지 실행 실패"로 보고)
    if not cap.isOpened():
        raise RuntimeError(f"카메라를 열 수 없음: {cam_cfg['dev_path']}")

    settings = {
        cv2.CAP_PROP_FOURCC: cv2.VideoWriter_fourcc(*"MJPG"),  # ty:ignore[unresolved-attribute]
        cv2.CAP_PROP_FRAME_WIDTH: 1280,
        cv2.CAP_PROP_FRAME_HEIGHT: 720,
        cv2.CAP_PROP_FPS: 60,
        # TODO(인지 확인): 실행 로그에 success=False. V4L2 UVC 카메라는 보통 1이 수동 노출이라
        #   지금은 자동 노출로 돌고 있음 (값은 인지 코드 그대로 둠)
        cv2.CAP_PROP_AUTO_EXPOSURE: 0,  # Manual
        cv2.CAP_PROP_EXPOSURE: 80,
        cv2.CAP_PROP_AUTO_WB: 1,
        # cv2.CAP_PROP_WB_TEMPERATURE: 4600,
        cv2.CAP_PROP_GAIN: 5,
        cv2.CAP_PROP_BRIGHTNESS: 0,
        cv2.CAP_PROP_CONTRAST: 32,
        cv2.CAP_PROP_SATURATION: 60,
        cv2.CAP_PROP_GAMMA: 100,
        cv2.CAP_PROP_SHARPNESS: 2,
    }

    for prop, value in settings.items():
        success = cap.set(prop, value)
        print(f"{prop}: {value}, success={success}")

    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 쌓인 예전 프레임 최소화

    ret, frame = cap.read()
    if not ret or frame is None:
        cap.release()
        raise RuntimeError("카메라에서 첫 화면을 읽지 못함")
    img_h, img_w = frame.shape[:2]   # (인지 원본은 h, w였는데 아래에서 h를 카메라 높이로 다시 써서 이름 분리)
    print(f"Width: {img_w}, Height: {img_h}")

    params = np.load(FISHEYE_PATH)
    K, D = params["K"], params["D"]
    if "image_size" in params:
        cw, ch = (int(v) for v in np.asarray(params["image_size"]).ravel()[:2])
        if (img_w, img_h) != (cw, ch):
            cap.release()
            raise RuntimeError(f"카메라 해상도 {img_w}x{img_h}가 보정 해상도 {cw}x{ch}와 다름")

    pos = cam_cfg["position"]
    h = pos["z"]  # cm
    p = np.deg2rad(cam_cfg["rotation"]["pitch"])
    roll = float(np.deg2rad(cam_cfg["rotation"].get("roll", 0.0) or 0.0))

    map1, map2 = create_bev_map(
        K,
        D,
        h=h,
        p=p,
        x_range=BEV_X_RANGE,
        y_range=BEV_Y_RANGE,
        scale=BEV_SCALE,
        roll=roll,
    )
    # BEV 중 실제 카메라 화면이 비치는 곳. 화면 밖(검은색)과 보이는 바닥의 경계가 사각형으로
    # 잘못 잡히는 것을 막는다 (contour.detect_parking_rectangles의 valid_mask로 전달).
    valid = (map1 >= 0) & (map1 <= img_w - 1) & (map2 >= 0) & (map2 <= img_h - 1)

    limits = dict(DEFAULT_TARGET_LIMITS)
    limits.update(config.get("target") or {})

    return PerceiveContext(
        cap, map1, map2, h, p,
        cam_x_cm=float(pos.get("x", DEFAULT_CAM_X_CM)),
        cam_y_cm=float(pos.get("y", DEFAULT_CAM_Y_CM)),
        valid_mask=valid.astype(np.uint8),
        target_limits=limits,
        mirror=bool(cam_cfg.get("mirror", False)),
        roll=roll,
    )


def filterRectangles(cx, rectangles):
    # rectangles= list(filter(lambda x: x.width_cm > 20.0 and x.height_cm > 10.0, rectangles))
    # rectangles = filter_rectangular_shapes(rectangles, debug=True)
    return rectangles


def detectParkingSpace(cx, flush: int = FLUSH_FRAMES):
    # 버퍼에 쌓인 예전 화면을 버린다 (차가 움직인 직후 움직이기 전 화면으로 판단하지 않게)
    for _ in range(max(0, int(flush))):
        cx.cap.grab()

    # Read a single frame from the camera
    ret, frame = cx.cap.read()

    if not ret:
        print("Error: Can't receive frame. Exiting...")
        return None

    bev = cv2.remap(
        frame,
        cx.map1,
        cx.map2,
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
    )

    rectangles = detect_parking_rectangles(
        bev=bev,
        x_range=BEV_X_RANGE,
        y_range=BEV_Y_RANGE,
        scale=BEV_SCALE,
        x=cx.cam_x_cm,
        # contour의 y는 '오른쪽 +' 오프셋. config의 position.y는 '왼쪽 +'라서 부호를 바꿔 넘긴다
        y=-cx.cam_y_cm,
        valid_mask=cx.valid_mask,
    )
    rectangles = filterRectangles(cx, rectangles)

    return rectangles, bev


def _bev_px_to_vehicle_left(cx, pts_px: np.ndarray) -> np.ndarray:
    """BEV 픽셀 (u, v) → 차량 좌표 (X 전방, Y 왼쪽) cm."""
    pts = np.asarray(pts_px, dtype=np.float64).reshape(-1, 2)
    fwd = cx.cam_x_cm + BEV_Y_RANGE[1] - pts[:, 1] / BEV_SCALE
    right = BEV_X_RANGE[0] + pts[:, 0] / BEV_SCALE
    if cx.mirror:          # 화면이 좌우 반전이면 BEV의 오른쪽이 실제 왼쪽
        right = -right
    left = cx.cam_y_cm - right
    return np.stack([fwd, left], axis=1)


def toVehicleTarget(cx, rect: ParkingRectangle) -> Optional[VehicleTarget]:
    """인지 결과(BEV 픽셀 기준)를 판단용 차량 좌표계로 바꾼다. 값이 이상하면 None."""
    if rect is None or rect.width_cm is None or rect.height_cm is None:
        return None
    corners = _bev_px_to_vehicle_left(cx, rect.corners_px)
    center = _bev_px_to_vehicle_left(cx, rect.center_px)[0]
    # BEV 각도(u축=오른쪽, v축=뒤쪽 기준) → 차량 각도(전방 기준 CCW): 90 - a
    angle = (90.0 - float(rect.angle_deg)) % 180.0
    if cx.mirror:          # 좌우 반전이면 각도 부호도 반대
        angle = (-angle) % 180.0
    vals = [*corners.ravel(), *center, angle, rect.width_cm, rect.height_cm]
    if not np.isfinite(vals).all():
        return None
    return VehicleTarget(center_cm=center.astype(np.float32), angle_deg=angle,
                         width_cm=float(rect.width_cm), height_cm=float(rect.height_cm),
                         corners_cm=corners.astype(np.float32), score=float(rect.score), rect=rect)


def detectParkingTarget(cx, choose: str = "score") -> Optional[VehicleTarget]:
    """판단 연결용: 주차칸 하나를 차량 좌표계로 돌려준다. 못 찾으면 None.

    choose: "score"   = 테두리 점수가 가장 높은 칸 (기본)
            "nearest" = 차량 중심에서 가장 가까운 칸
    크기가 config target 범위(기본 긴 변 15~60, 짧은 변 8~45 cm) 밖인 사각형은 버린다.
    """
    res = detectParkingSpace(cx)
    if res is None:
        return None
    rectangles, _bev = res
    lim = cx.target_limits
    targets = []
    for r in rectangles:
        t = toVehicleTarget(cx, r)
        if t is None:
            continue
        if not (lim["min_long_cm"] <= t.width_cm <= lim["max_long_cm"]
                and lim["min_short_cm"] <= t.height_cm <= lim["max_short_cm"]):
            continue
        targets.append(t)
    if not targets:
        return None
    if choose == "nearest":
        return min(targets, key=lambda t: math.hypot(t.center_cm[0], t.center_cm[1]))
    return max(targets, key=lambda t: t.score)


def destroyPerceive(cx):
    cx.cap.release()
    pass
