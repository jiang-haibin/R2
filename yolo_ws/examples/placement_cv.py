"""首块建塔处的离线 OpenCV 原型。用 --demo 回放合成场景，或传入图片、录像。"""

import argparse
import json
import sys
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np


# H 用 OpenCV 的 0～179 标度，S、V 为 0～255。以下都是待实拍调整的初值。
GREEN_HSV = (38, 55, 30, 88, 255, 255)
SITE_SIDE_M = 0.50
SIDE_TOL_M = 0.05
MIN_GREEN = 0.95
MIN_LOCAL_GREEN = 0.85
PATCH_CORNERS = np.float32([[0, 0], [81, 0], [81, 81], [0, 81]])


def plane_calibration(image_size, image_px, base_xy_m):
    """由同一台面上四个实测点建立 像素→车体平面 变换，两组点按同一圈顺序。"""
    size = tuple(image_size)
    if len(size) != 2 or any(not isinstance(v, int) or v <= 0 for v in size):
        raise ValueError("image_size 应为正整数 [宽, 高]")
    px = np.asarray(image_px, dtype=np.float32)
    xy = np.asarray(base_xy_m, dtype=np.float32)
    for points in (px, xy):
        if (points.shape != (4, 2) or not np.isfinite(points).all()
                or not cv2.isContourConvex(points) or cv2.contourArea(points) <= 1e-8):
            raise ValueError("标定需要四个有限、互异的凸四边形顶点，按边界依次填写")
    matrix = cv2.getPerspectiveTransform(px, xy)
    if np.linalg.matrix_rank(matrix) != 3:
        raise ValueError("台面标定退化，请检查控制点")
    return size, matrix


def fit_site_edges(contour, width, height):
    """只从可见轮廓拟合四条边，裁切、凹缺或近乎退化的边界留待重新观察。"""
    rough = cv2.approxPolyDP(contour, 0.02 * cv2.arcLength(contour, True), True)
    if len(rough) != 4 or not cv2.isContourConvex(rough):
        return None
    x, y, w, h = cv2.boundingRect(contour)
    if x <= 1 or y <= 1 or x + w >= width - 1 or y + h >= height - 1:
        return None
    corners = rough.reshape(4, 2).astype(np.float32)
    points = contour.reshape(-1, 2)
    lines = []
    for a, b in zip(corners, np.roll(corners, -1, axis=0)):
        length = np.linalg.norm(b - a)
        if length < 12:
            return None
        unit = (b - a) / length
        normal = np.array([-unit[1], unit[0]])
        along = (points - a) @ unit
        distance = np.abs((points - a) @ normal)
        supported = (along > length * 0.05) & (along < length * 0.95) & (distance < 2.5)
        if supported.sum() < 8 or np.ptp(along[supported]) < 0.65 * length:
            return None
        vx, vy, ox, oy = cv2.fitLine(points[supported], cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        lines.append([-vy, vx, vy * ox - vx * oy])
    intersections = np.cross(np.roll(lines, 1, axis=0), lines)
    if np.min(np.abs(intersections[:, 2])) < 0.1:
        return None
    refined = intersections[:, :2] / intersections[:, 2:]
    if np.max(np.linalg.norm(refined - corners, axis=1)) > max(4, 0.02 * min(w, h)):
        return None
    return refined.astype(np.float32)


def square_on_plane(corners, matrix):
    """在独立标定的台面上核对 0.50 m 方区，返回中心与边线方向（以 90° 为周期）。"""
    homogeneous = np.column_stack((corners, np.ones(4))) @ matrix.T
    scale = homogeneous[:, 2]
    if np.min(np.abs(scale)) < 1e-8 or np.any(np.sign(scale) != np.sign(scale[0])):
        return None
    xy = homogeneous[:, :2] / scale[:, None]
    edges = np.roll(xy, -1, axis=0) - xy
    lengths = np.linalg.norm(edges, axis=1)
    if np.any(np.abs(lengths - SITE_SIDE_M) > SIDE_TOL_M):
        return None
    unit = edges / lengths[:, None]
    if np.max(np.abs(np.sum(unit * np.roll(unit, 1, axis=0), axis=1))) > 0.20:
        return None
    angles = np.arctan2(unit[:, 1], unit[:, 0])
    yaw = np.arctan2(np.sin(4 * angles).sum(), np.cos(4 * angles).sum()) / 4
    return xy.mean(axis=0), float(yaw)


def detect_site(image, roi=None, hsv=GREEN_HSV, plane=None, drop=None):
    """在任务指定的搜索窗口观测一帧。像素基于完整输入图，车体系 X 向前、Y 向左。"""
    height, width = image.shape[:2]
    if plane is not None and plane[0] != (width, height):
        raise ValueError("图像分辨率与台面标定不一致")
    x, y, w, h = roi if roi is not None else (0, 0, width, height)
    if min(x, y) < 0 or min(w, h) <= 0 or x + w > width or y + h > height:
        raise ValueError("ROI 必须位于图像内，格式为 X Y 宽 高")
    region = image[y:y+h, x:x+w]
    raw = cv2.inRange(cv2.cvtColor(region, cv2.COLOR_BGR2HSV), tuple(hsv[:3]), tuple(hsv[3:]))
    contours, _ = cv2.findContours(cv2.medianBlur(raw, 3), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    candidates = []
    rejected_size = False
    for contour in contours:
        if cv2.contourArea(contour) < max(150, 0.001 * w * h):
            continue
        quad = fit_site_edges(contour, w, h)
        if quad is None:
            continue
        full_quad = quad + np.float32([x, y])
        metric = square_on_plane(full_quad, plane[1]) if plane is not None else None
        if plane is not None and metric is None:
            rejected_size = True
            continue
        candidates.append((quad, full_quad, metric))
    if not candidates:
        reason = "plane_shape_mismatch" if rejected_size else "no_complete_boundary"
        return {"state": "UNKNOWN", "reason": reason, "candidates": 0}
    if len(candidates) > 1:
        return {"state": "UNKNOWN", "reason": "multiple_sites", "candidates": len(candidates)}

    quad, full_quad, metric = candidates[0]
    # 这次透视展开只用于检查绿面和求对角线交点，不提供车体尺度。
    to_image = cv2.getPerspectiveTransform(PATCH_CORNERS, quad)
    patch = cv2.warpPerspective(raw, to_image, (82, 82),
                                flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST)
    surface = patch[1:-1, 1:-1] != 0
    green = float(surface.mean())
    # 积分图统计每一个 20×20 窗口，避免遮挡跨过分格时被摊薄。
    integral = cv2.integral(surface.astype(np.uint8))
    window = 20
    counts = (integral[window:, window:] - integral[:-window, window:]
              - integral[window:, :-window] + integral[:-window, :-window])
    local_min = float(counts.min()) / window**2
    center = cv2.perspectiveTransform(np.float32([[[40.5, 40.5]]]), to_image)[0, 0] + [x, y]
    result = {
        "corners_px": full_quad.astype(float).round(2).tolist(), "center_px": center.round(2).tolist(),
        "green_fraction": round(green, 4), "min_window_green": round(local_min, 4),
    }
    if green < MIN_GREEN or local_min < MIN_LOCAL_GREEN:
        return dict(result, state="NOT_CLEAR", reason="surface_interrupted")
    if metric is None:
        return dict(result, state="CANDIDATE", reason="scale_unverified")
    center_m, yaw = metric
    result.update(state="CLEAR_CANDIDATE", reason="visible_green_square",
                  center_base_m=center_m.tolist(), edge_yaw_rad_mod90=yaw)
    if drop is not None:
        # 当前观测时刻，方区中心减去待放底面中心。此偏差不是底盘运动指令。
        result["offset_xy_m"] = (center_m - drop[:2]).tolist()
        result["offset_yaw_rad_mod90"] = float((yaw - drop[2] + np.pi / 4) % (np.pi / 2) - np.pi / 4)
    return result


def demo_frames(plane):
    """用独立的模拟标定生成透视画面；距离单位为米。"""
    to_image = np.linalg.inv(plane[1])

    def polygon(x0, y0, side):
        box = np.float32([[x0, y0], [x0 + side, y0], [x0 + side, y0 + side], [x0, y0 + side]])
        return np.rint(cv2.perspectiveTransform(box[None], to_image)[0]).astype(np.int32)

    empty = np.full((480, 640, 3), 172, np.uint8)
    site = polygon(0.56, -0.25, SITE_SIDE_M)
    cv2.fillConvexPoly(empty, site, (50, 100, 40))
    yield "empty", empty
    covered = empty.copy()
    cv2.fillConvexPoly(covered, polygon(0.635, -0.175, 0.35), (40, 40, 210))
    yield "obstructed", covered
    small = empty.copy()
    cv2.rectangle(small, (309, 213), (332, 239), (120, 120, 120), -1)
    yield "small_occlusion", small
    partial = empty.copy()
    cv2.rectangle(partial, (0, 0), (318, 479), (130, 130, 130), -1)
    yield "half_hidden", partial
    two = np.full_like(empty, 172)
    for y0 in (-0.53, 0.03):
        cv2.fillConvexPoly(two, polygon(0.56, y0, SITE_SIDE_M), (50, 100, 40))
    yield "two_sites", two


def file_frames(path):
    if not path.is_file():
        raise ValueError(f"找不到输入文件 {path}")
    image_suffixes = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff", ".webp"}
    if path.suffix.lower() in image_suffixes or cv2.haveImageReader(str(path)):
        # imdecode 配合 fromfile 也能读取 Windows 的中文路径。
        frame = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError(f"图像解码失败 {path}")
        yield "image", frame
        return
    capture = cv2.VideoCapture(str(path))
    try:
        ok, frame = capture.read()
        if not ok:
            raise ValueError(f"视频打开失败或没有可解码的帧 {path}")
        while ok:
            yield "video", frame
            ok, frame = capture.read()
    finally:
        capture.release()


def preview(image, result, roi, wait):
    view = image.copy()
    if roi is not None:
        x, y, w, h = roi
        cv2.rectangle(view, (x, y), (x + w - 1, y + h - 1), (200, 200, 100), 1)
    if "corners_px" in result:
        quad = np.rint(result["corners_px"]).astype(np.int32)
        cv2.polylines(view, [quad], True, (0, 200, 255), 2)
        cv2.drawMarker(view, tuple(np.rint(result["center_px"]).astype(int)), (255, 255, 255))
    cv2.putText(view, result["state"] + " / " + result["reason"], (8, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (20, 20, 255), 2)
    cv2.imshow("R2 placement CV", view)
    return cv2.waitKey(wait) & 0xFF


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, nargs="?", help="图片或录像路径")
    parser.add_argument("--demo", action="store_true", help="使用自带合成画面与模拟标定")
    parser.add_argument("--roi", type=int, nargs=4, metavar=("X", "Y", "W", "H"), help="指定塔位搜索窗口，边界四周留白")
    parser.add_argument("--hsv", type=int, nargs=6, default=GREEN_HSV, help="绿区阈值 H低 S低 V低 H高 S高 V高")
    parser.add_argument("--plane", type=Path, help="当前机位、分辨率及台面对应的独立标定 JSON，输入使用去畸变图")
    parser.add_argument("--drop", type=float, nargs=3, metavar=("X_M", "Y_M", "YAW_RAD"), help="夹持地石预计落点，车体系")
    parser.add_argument("--show", action="store_true", help="显示叠加结果，静态图按键继续，Q 退出")
    args = parser.parse_args()
    if args.demo == (args.source is not None) or (args.demo and args.plane):
        parser.error("请选择一个图片/录像或 --demo，示例自带模拟标定")
    if any(not 0 <= low <= high <= limit for low, high, limit in zip(args.hsv[:3], args.hsv[3:], (179, 255, 255))):
        parser.error("HSV 范围无效，H 为 0～179，S/V 为 0～255，各下限应不大于上限")
    if args.drop and (not (args.plane or args.demo) or not np.isfinite(args.drop).all()):
        parser.error("--drop 需要台面标定与三个有限数值")
    plane = None
    if args.demo:
        plane = plane_calibration([640, 480], [[90, 420], [550, 420], [475, 105], [165, 105]],
                                  [[0.3, 0.55], [0.3, -0.55], [1.3, -0.55], [1.3, 0.55]])
        frames = demo_frames(plane)
    else:
        if args.plane:
            values = json.loads(args.plane.read_text(encoding="utf-8-sig"))
            plane = plane_calibration(values["image_size"], values["image_px"], values["base_xy_m"])
        frames = file_frames(args.source)
    try:
        for index, (sample, frame) in enumerate(frames):
            start = perf_counter()
            result = detect_site(frame, args.roi, args.hsv, plane, args.drop)
            elapsed_ms = (perf_counter() - start) * 1000
            print(json.dumps(dict(frame=index, sample=sample, cv_ms=round(elapsed_ms, 2), **result),
                             ensure_ascii=False, allow_nan=False))
            if args.show and preview(frame, result, args.roi, 1 if sample == "video" else 0) in (27, ord("q")):
                break
    finally:
        frames.close()
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, TypeError, KeyError, OSError, cv2.error) as error:
        sys.exit(f"输入或处理失败：{error}")
