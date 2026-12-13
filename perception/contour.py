from dataclasses import dataclass
from typing import Optional
import math

import cv2
import numpy as np


@dataclass
class ParkingRectangle:
    """A detected quadrilateral, ordered clockwise in BEV pixel coordinates.

    width_px is the longer side; height_px is the shorter side.
    angle_deg is the direction of width_px relative to the BEV +u axis.
    center_cm is (vehicle forward, vehicle right), in centimeters.
    Dimensions are approximate because this is a fitted rectangle
    in BEV pixel coordinates.
    """

    corners_px: np.ndarray
    center_px: np.ndarray
    width_px: float
    height_px: float
    angle_deg: float
    score: float
    width_cm: Optional[float] = None
    height_cm: Optional[float] = None
    center_cm: Optional[np.ndarray] = None

    @property
    def area_px2(self) -> float:
        return float(self.width_px * self.height_px)

    def as_dict(self) -> dict:
        return {
            "corners_px": self.corners_px.copy(),
            "center_px": self.center_px.copy(),
            "center_cm": (None if self.center_cm is None else self.center_cm.copy()),
            "width_px": self.width_px,
            "height_px": self.height_px,
            "angle_deg": self.angle_deg,
            "score": self.score,
            "width_cm": self.width_cm,
            "height_cm": self.height_cm,
        }


def _order_quad(points: np.ndarray) -> np.ndarray:
    """시계 방향으로 꼭짓점 정렬."""

    points = np.asarray(points, dtype=np.float32).reshape(4, 2)

    center = points.mean(axis=0)

    angles = np.arctan2(
        points[:, 1] - center[1],
        points[:, 0] - center[0],
    )

    points = points[np.argsort(angles)]

    start = np.argmin(points[:, 0] + points[:, 1])

    return np.roll(points, -start, axis=0)


def _line_intersection(points: np.ndarray) -> np.ndarray:
    """두 대각선의 교점."""

    p0, p1, p2, p3 = points

    r = p2 - p0
    s = p3 - p1

    cross = r[0] * s[1] - r[1] * s[0]

    if abs(cross) < 1e-8:
        return points.mean(axis=0)

    diff = p1 - p0

    t = (diff[0] * s[1] - diff[1] * s[0]) / cross

    return p0 + t * r

def _check_black_border(
    gray: np.ndarray,
    corners: np.ndarray,
    min_contrast: float = 30.0,
    max_border_brightness: float = 115.0,
    min_valid_edges: int = 3,
    valid_mask: Optional[np.ndarray] = None,
) -> tuple[bool, float]:

    corners = _order_quad(corners)

    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)

    if lengths.min() < 1e-6:
        return False, 0.0

    short_side = min(
        (lengths[0] + lengths[2]) / 2,
        (lengths[1] + lengths[3]) / 2,
    )

    H, W = gray.shape

    valid_edges = 0
    contrasts = []

    distances = np.maximum(
        2.0,
        short_side * np.array([0.025, 0.045, 0.065]),
    )

    for i in range(4):

        edge = edges[i]

        # 사각형 내부를 향하는 법선 벡터
        normal = np.array([
            -edge[1],
            edge[0],
        ]) / lengths[i]

        # 꼭짓점 주변은 제외하고 각 변에서 샘플링
        positions = (
            corners[i]
            + np.linspace(0.15, 0.85, 24)[:, None]
            * edge
        )

        inside_points = (
            positions[:, None, :]
            + distances[None, :, None] * normal
        )

        outside_points = (
            positions[:, None, :]
            - distances[None, :, None] * normal
        )

        def sample(points: np.ndarray):
            pts = np.rint(points).astype(np.int32)
            px, py = pts.reshape(-1, 2).T

            if np.any(
                (px < 0) | (px >= W)
                | (py < 0) | (py >= H)
            ):
                return None

            if valid_mask is not None and not np.all(valid_mask[py, px]):
                return None

            return gray[py, px].astype(np.float32)

        inside = sample(inside_points)
        outside = sample(outside_points)

        if inside is None or outside is None:
            if valid_mask is not None:
                return False, 0.0
            continue

        differences = inside - outside

        contrast = float(np.median(differences))
        border_brightness = float(np.median(outside))

        coverage = float(
            np.mean(differences > min_contrast)
        )

        if (
            contrast >= min_contrast
            and border_brightness <= max_border_brightness
            and coverage >= 0.55
        ):
            valid_edges += 1
            contrasts.append(contrast)

    score = (
        float(np.mean(contrasts))
        if contrasts else 0.0
    )

    return valid_edges >= min_valid_edges, score

def _bev_to_vehicle_cm(
    point: np.ndarray,
    x_range: tuple[float, float],
    y_range: tuple[float, float],
    scale: float,
    x: float,
    y: float,
) -> np.ndarray:
    """BEV (u, v) -> vehicle (forward, right), centimeters."""
    u, v = point
    return np.array([
        x + y_range[1] - v / scale,
        y + x_range[0] + u / scale,
    ], dtype=np.float32)


def _detect_quads(
    frame: np.ndarray,
    threshold: int = 150,
    roi=None,
    debug: bool = False,
    min_area: float = 300.0,
    min_rectangularity: float = 0.65,
    min_contrast: float = 30.0,
    max_border_brightness: float = 115.0,
    min_valid_edges: int = 3,
    nms_iou: float = 0.6,
    valid_mask: Optional[np.ndarray] = None,
) -> list[dict]:

    if frame is None or frame.size == 0:
        return []

    H, W = frame.shape[:2]

    if roi is None:
        x0, y0, x1, y1 = 0, 0, W, H
    else:
        rx, ry, rw, rh = map(int, roi)

        x0 = max(0, rx)
        y0 = max(0, ry)
        x1 = min(W, rx + rw)
        y1 = min(H, ry + rh)

    if x1 <= x0 or y1 <= y0:
        return []

    image = frame[y0:y1, x0:x1]

    if valid_mask is not None:
        if valid_mask.shape != (H, W):
            raise ValueError("valid_mask must match BEV dimensions")
        valid_mask = (valid_mask[y0:y1, x0:x1] != 0).astype(np.uint8)
        # Exclude interpolation and morphology artifacts near invalid pixels.
        valid_mask = cv2.erode(
            valid_mask, np.ones((5, 5), np.uint8),
            borderType=cv2.BORDER_CONSTANT, borderValue=0,
        )

    if image.ndim == 2:
        gray = image.copy()
    elif image.shape[2] == 4:
        gray = cv2.cvtColor(image, cv2.COLOR_BGRA2GRAY)
    else:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    gray = cv2.GaussianBlur(gray, (3, 3), 0)

    _, mask = cv2.threshold(
        gray,
        threshold,
        255,
        cv2.THRESH_BINARY,
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_CLOSE,
        np.ones((5, 5), dtype=np.uint8),
    )

    if valid_mask is not None:
        mask[valid_mask == 0] = 0

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_LIST,
        cv2.CHAIN_APPROX_SIMPLE,
    )

    candidates = []

    max_area = gray.size * 0.65

    for contour in contours:

        area = abs(cv2.contourArea(contour))

        if not min_area <= area <= max_area:
            continue

        perimeter = cv2.arcLength(contour, True)

        if perimeter <= 0:
            continue

        quad = None

        for epsilon in (
            0.01, 0.015, 0.02, 0.03,
            0.04, 0.05, 0.06,
        ):
            approx = cv2.approxPolyDP(
                contour,
                epsilon * perimeter,
                True,
            )

            if (
                len(approx) == 4
                and cv2.isContourConvex(approx)
            ):
                quad = _order_quad(
                    approx.reshape(4, 2)
                )
                break

        if quad is None:
            continue

        edges = np.roll(quad, -1, axis=0) - quad
        lengths = np.linalg.norm(edges, axis=1)

        if lengths.min() < 8:
            continue

        sides = np.array([
            (lengths[0] + lengths[2]) / 2,
            (lengths[1] + lengths[3]) / 2,
        ])

        aspect = sides.min() / max(sides.max(), 1e-6)

        if aspect < 0.15:
            continue

        quad_area = abs(
            cv2.contourArea(
                quad.astype(np.float32)
            )
        )

        rectangularity = (
            min(area, quad_area)
            / max(area, quad_area, 1e-6)
        )

        if rectangularity < min_rectangularity:
            continue

        if valid_mask is not None:
            # Reject a quadrilateral crossing an unobserved region.
            q = np.rint(quad).astype(np.int32)
            bx, by, bw, bh = cv2.boundingRect(q)
            region = np.zeros((bh, bw), dtype=np.uint8)
            cv2.fillConvexPoly(region, q - [bx, by], 1)
            if np.any((region != 0) & (valid_mask[by:by+bh, bx:bx+bw] == 0)):
                continue

        # 검은 테두리 검사
        valid_border, border_score = _check_black_border(
            gray,
            quad,
            min_contrast=min_contrast,
            max_border_brightness=max_border_brightness,
            min_valid_edges=min_valid_edges,
            valid_mask=valid_mask,
        )

        if not valid_border:
            continue

        corners = quad + np.array(
            [x0, y0],
            dtype=np.float32,
        )

        score = (
            np.sqrt(area)
            * rectangularity
            * border_score
        )

        candidates.append({
            "corners": corners,
            "score": float(score),
        })

    # 중복 검출 제거
    candidates.sort(
        key=lambda c: c["score"],
        reverse=True,
    )

    results = []

    for candidate in candidates:

        a = candidate["corners"].astype(np.float32)
        area_a = abs(cv2.contourArea(a))

        duplicate = False

        for existing in results:

            b = existing["corners"].astype(np.float32)
            area_b = abs(cv2.contourArea(b))

            intersection, _ = cv2.intersectConvexConvex(
                a, b
            )

            union = area_a + area_b - intersection
            iou = intersection / max(union, 1e-6)

            if iou > nms_iou:
                duplicate = True
                break

        if not duplicate:
            results.append(candidate)

    if debug:

        output = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        for candidate in results:

            corners = candidate["corners"] - np.array(
                [x0, y0]
            )

            cv2.polylines(
                output,
                [corners.astype(np.int32)],
                True,
                (0, 255, 0),
                3,
            )

        cv2.imshow("Parking Mask", mask)
        cv2.imshow("Parking Candidates", output)

        print(
            f"[Parking] contours={len(contours)}, "
            f"candidates={len(candidates)}, "
            f"results={len(results)}"
        )

    return results


def _create_parking_rectangle(
    detection: dict,
    x_range: tuple[float, float],
    y_range: tuple[float, float],
    scale: float,
    x: float,
    y: float,
) -> ParkingRectangle:
    corners = _order_quad(detection["corners"])
    center_px = _line_intersection(corners)

    edges_px = np.roll(corners, -1, axis=0) - corners
    lengths_px = np.linalg.norm(edges_px, axis=1)
    pair_px = np.array([
        (lengths_px[0] + lengths_px[2]) / 2,
        (lengths_px[1] + lengths_px[3]) / 2,
    ])

    # width is always the longer side.
    width_idx = int(np.argmax(pair_px))
    width_px = float(pair_px[width_idx])
    height_px = float(pair_px[1 - width_idx])
    direction = (edges_px[width_idx] - edges_px[width_idx + 2]) / 2
    angle_deg = math.degrees(math.atan2(direction[1], direction[0])) % 180.0

    return ParkingRectangle(
        corners_px=corners,
        center_px=center_px,
        width_px=width_px,
        height_px=height_px,
        angle_deg=angle_deg,
        score=float(detection["score"]),
        width_cm=width_px / scale,
        height_cm=height_px / scale,
        center_cm=_bev_to_vehicle_cm(center_px, x_range, y_range, scale, x, y),
    )


def detect_parking_rectangles(
    bev: np.ndarray,
    *,
    x_range: tuple[float, float],
    y_range: tuple[float, float],
    scale: float,
    x: float = 0.0,
    y: float = 0.0,
    threshold: int = 150,
    roi=None,
    debug: bool = False,
    valid_mask: Optional[np.ndarray] = None,
) -> list[ParkingRectangle]:
    if bev is None or bev.size == 0:
        return []

    if not np.isfinite([*x_range, *y_range, scale, x, y]).all():
        raise ValueError("BEV parameters must be finite")
    if scale <= 0 or x_range[1] <= x_range[0] or y_range[1] <= y_range[0]:
        raise ValueError("Invalid BEV ranges or scale")
    expected = (
        int(round((y_range[1] - y_range[0]) * scale)),
        int(round((x_range[1] - x_range[0]) * scale)),
    )
    if bev.shape[:2] != expected:
        raise ValueError(f"BEV shape {bev.shape[:2]} != expected {expected}")

    candidates = _detect_quads(
        bev, threshold=threshold, roi=roi, debug=debug, valid_mask=valid_mask,
    )
    return [
        _create_parking_rectangle(candidate, x_range, y_range, scale, x, y)
        for candidate in candidates
    ]


def draw_parking_rectangles_bev(
    bev: np.ndarray,
    rectangles: list[ParkingRectangle],
) -> np.ndarray:

    output = bev.copy()
    if output.ndim == 2:
        output = cv2.cvtColor(output, cv2.COLOR_GRAY2BGR)
    elif output.shape[2] == 4:
        output = cv2.cvtColor(output, cv2.COLOR_BGRA2BGR)
    H, W = output.shape[:2]

    # BGR colors
    CYAN = (255, 255, 0)
    ORANGE = (0, 140, 255)
    GREEN = (0, 255, 0)
    YELLOW = (0, 255, 255)
    MAGENTA = (255, 0, 255)
    BLACK = (0, 0, 0)
    WHITE = (255, 255, 255)

    for i, rect in enumerate(rectangles):

        if not np.isfinite(rect.corners_px).all() or not np.isfinite(rect.center_px).all():
            continue
        corners = np.rint(rect.corners_px).astype(np.int32)
        cx, cy = np.rint(rect.center_px).astype(int)

        # ------------------------------------
        # 1. Rectangle outline
        # ------------------------------------

        cv2.polylines(
            output,
            [corners],
            True,
            BLACK,
            7,
            cv2.LINE_AA,
        )

        cv2.polylines(
            output,
            [corners],
            True,
            CYAN,
            3,
            cv2.LINE_AA,
        )

        # ------------------------------------
        # 2. Corners
        # ------------------------------------

        for j, (px, py) in enumerate(corners):

            cv2.circle(
                output,
                (int(px), int(py)),
                7,
                BLACK,
                -1,
                cv2.LINE_AA,
            )

            cv2.circle(
                output,
                (int(px), int(py)),
                4,
                ORANGE,
                -1,
                cv2.LINE_AA,
            )

            cv2.putText(
                output,
                str(j),
                (int(px) + 7, int(py) - 7),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                BLACK,
                3,
                cv2.LINE_AA,
            )

            cv2.putText(
                output,
                str(j),
                (int(px) + 7, int(py) - 7),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                WHITE,
                1,
                cv2.LINE_AA,
            )

        # Use the same long-side direction as the stored BEV angle.
        angle_deg = rect.angle_deg
        angle_rad = math.radians(angle_deg)
        direction = np.array([math.cos(angle_rad), math.sin(angle_rad)])

        # ------------------------------------
        # 4. Direction arrow
        # ------------------------------------

        direction /= max(
            np.linalg.norm(direction),
            1e-6,
        )

        arrow_length = min(
            50.0,
            rect.width_px * 0.3,
        )

        end = (
            int(cx + direction[0] * arrow_length),
            int(cy + direction[1] * arrow_length),
        )

        cv2.arrowedLine(
            output,
            (cx, cy),
            end,
            BLACK,
            6,
            cv2.LINE_AA,
            tipLength=0.25,
        )

        cv2.arrowedLine(
            output,
            (cx, cy),
            end,
            GREEN,
            3,
            cv2.LINE_AA,
            tipLength=0.25,
        )

        # ------------------------------------
        # 5. Center marker
        # ------------------------------------

        cv2.circle(
            output,
            (cx, cy),
            9,
            BLACK,
            -1,
            cv2.LINE_AA,
        )

        cv2.drawMarker(
            output,
            (cx, cy),
            GREEN,
            cv2.MARKER_CROSS,
            18,
            3,
            cv2.LINE_AA,
        )

        cv2.circle(
            output,
            (cx, cy),
            3,
            WHITE,
            -1,
            cv2.LINE_AA,
        )

        # ------------------------------------
        # 6. Information labels
        # ------------------------------------

        width = (
            f"{rect.width_cm:.1f} cm"
            if rect.width_cm is not None
            else f"{rect.width_px:.1f} px"
        )

        height = (
            f"{rect.height_cm:.1f} cm"
            if rect.height_cm is not None
            else f"{rect.height_px:.1f} px"
        )

        labels = [
            f"Rectangle #{i}",
            f"Width: {width}",
            f"Height: {height}",
            f"BEV Center: ({cx}, {cy})",
            f"BEV Angle: {angle_deg:.1f} deg",
        ]

        if rect.center_cm is not None:
            x_cm, y_cm = rect.center_cm

            labels.append(
                f"Vehicle Center: ({x_cm:.1f}, {y_cm:.1f}) cm"
            )

        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.48
        thickness = 1
        line_height = 22
        padding = 9

        text_sizes = [
            cv2.getTextSize(
                text,
                font,
                font_scale,
                thickness,
            )[0]
            for text in labels
        ]

        panel_width = max(
            size[0] for size in text_sizes
        ) + padding * 2

        panel_height = (
            len(labels) * line_height + padding * 2
        )

        # 패널을 중심점 오른쪽 또는 왼쪽에 배치
        tx = (
            cx + 20
            if cx + 20 + panel_width < W
            else max(4, cx - panel_width - 20)
        )

        ty = cy - panel_height - 12

        if ty < 4:
            ty = min(cy + 20, H - panel_height - 4)

        ty = max(4, ty)

        # Background
        cv2.rectangle(
            output,
            (tx, ty),
            (tx + panel_width, ty + panel_height),
            BLACK,
            -1,
        )

        # Border
        cv2.rectangle(
            output,
            (tx, ty),
            (tx + panel_width, ty + panel_height),
            CYAN,
            2,
        )

        for j, label in enumerate(labels):

            text_y = ty + padding + (j + 1) * line_height - 4

            color = YELLOW if j == 0 else WHITE

            cv2.putText(
                output,
                label,
                (tx + padding, text_y),
                font,
                font_scale,
                color,
                thickness,
                cv2.LINE_AA,
            )

    return output

