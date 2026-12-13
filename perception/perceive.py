from dataclasses import dataclass
import cv2
import numpy as np
import yaml


from contour import detect_parking_rectangles, ParkingRectangle


@dataclass
class PerceiveContext:
    cap: cv2.VideoCapture
    map1: np.ndarray
    map2: np.ndarray
    h: float
    p: float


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
    with open("config.yaml", "r") as f:
        config = yaml.safe_load(f)

    cap = cv2.VideoCapture(config["camera"]["front_camera"]["dev_path"], cv2.CAP_V4L2)

    settings = {
        cv2.CAP_PROP_FOURCC: cv2.VideoWriter_fourcc(*"MJPG"),  # ty:ignore[unresolved-attribute]
        cv2.CAP_PROP_FRAME_WIDTH: 1280,
        cv2.CAP_PROP_FRAME_HEIGHT: 720,
        cv2.CAP_PROP_FPS: 60,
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

    if not cap.isOpened():
        print("Error: Could not open camera.")
        exit()

    _ret, frame = cap.read()
    h, w = frame.shape[:2]
    print(f"Width: {w}, Height: {h}")

    params = np.load("fisheye_params.npz")
    K, D = params["K"], params["D"]

    h = config["camera"]["front_camera"]["position"]["z"]  # cm
    p = np.deg2rad(config["camera"]["front_camera"]["rotation"]["pitch"])

    map1, map2 = create_bev_map(
        K,
        D,
        h=h,
        p=p,
        x_range=(-80, 80),
        y_range=(0, 150),
        scale=6.0,
    )
    return PerceiveContext(cap, map1, map2, h, p)


def filterRectangles(cx, rectangles):
    # rectangles= list(filter(lambda x: x.width_cm > 20.0 and x.height_cm > 10.0, rectangles))
    # rectangles = filter_rectangular_shapes(rectangles, debug=True)
    return rectangles


def detectParkingSpace(cx):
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
        x_range=(-80, 80),
        y_range=(0, 150),
        scale=6.0,
        x=13.0,
        y=0.0,
    )
    rectangles = filterRectangles(cx, rectangles)

    return rectangles, bev


def destroyPerceive(cx):
    cx.cap.release()
    pass
