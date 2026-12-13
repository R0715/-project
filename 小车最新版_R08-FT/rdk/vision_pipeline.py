#!/usr/bin/env python3
"""RDK X5 视觉辅助：320x240 高速处理 + 连通域丝带拼接 + 双侧独立白边校验 + 边缘霍夫起/终点横线检测。"""

import argparse
import math
import os
import time
import threading
from typing import List, Optional, Tuple

import cv2
import numpy as np

from mjpeg_server import MjpegStreamServer
from navigation import Navigator
from run_archive import RunArchive
from uart_proto import (
    OBS_CENTER,
    OBS_LEFT,
    OBS_NONE,
    OBS_RIGHT,
    OFFSET_INVALID,
    VisionDecision,
    VisionUartSender,
)


def detect_obstacle_box(
    hsv_roi: np.ndarray,
    hsv_low: Tuple[int, int, int],
    hsv_high: Tuple[int, int, int],
    min_area: int = 200,
) -> Optional[Tuple[int, int, int, int]]:
    """在 320x240 的 HSV 区域中查找金色/棕黄色 3D 障碍物最大外接框 (x, y, w, h)。"""
    mask = cv2.inRange(hsv_roi, np.array(hsv_low, dtype=np.uint8), np.array(hsv_high, dtype=np.uint8))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    best_box = None
    best_area = 0.0
    roi_w = hsv_roi.shape[1]
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        if bw > int(roi_w * 0.42):
            continue
        # 过滤地面扁平黄标（未贴近视野上沿且高宽比偏扁的小色块），保留立柱/3D 障碍物
        if y > 4 and bh < int(bw * 0.85) and area < 450:
            continue
        if area > best_area:
            best_area = area
            best_box = (x, y, bw, bh)
    return best_box


def map_obstacle_box(hsv):
    """Full-height contact region for the display only. Leave steering ROI untouched."""
    mask = cv2.inRange(hsv,(0,55,25),(32,255,255)) | cv2.inRange(hsv,(170,95,55),(179,255,255))
    mask = cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    contours,_ = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        x,y,w,h = cv2.boundingRect(contour)
        area = cv2.contourArea(contour)
        # Reject sparse print, horizon fragments and tiny coloured landmarks.
        if min(w,h)>=20 and h>=34 and y+h>=50 and area>=max(550,.32*w*h):
            candidates.append((area,(x,y,w,h)))
    return max(candidates)[1] if candidates else None


def build_warm_brown_mask(small_bgr: np.ndarray, hsv: np.ndarray) -> np.ndarray:
    """在 320x240 下识别深棕色骆驼标识与暖色暗块，向外膨胀 6px（原图 12px）屏蔽阴影边。"""
    h_ch, s_ch, v_ch = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    b_ch, _, r_ch = small_bgr[:, :, 0], small_bgr[:, :, 1], small_bgr[:, :, 2]

    warm = (
        (h_ch >= 4)
        & (h_ch <= 28)
        & (s_ch >= 38)
        & (v_ch >= 15)
        & (v_ch <= 165)
        & (cv2.subtract(r_ch, b_ch) >= 12)
    )
    raw = np.where(warm, 255, 0).astype(np.uint8)
    raw = cv2.morphologyEx(raw, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(raw, connectivity=8)
    filtered = np.zeros_like(raw)
    for lbl in range(1, num_labels):
        if stats[lbl, cv2.CC_STAT_AREA] >= 70:
            filtered[labels == lbl] = 255

    return cv2.dilate(filtered, np.ones((13, 13), np.uint8))


def build_line_mask(
    small_bgr: np.ndarray,
    gray: np.ndarray,
    hsv: np.ndarray,
    black_thresh: int,
    obs_box: Optional[Tuple[int, int, int, int]],
) -> np.ndarray:
    """结合局部相对暗度、低饱和度与暖棕/金色障碍屏蔽生成黑线掩码（320x240）。"""
    sat = hsv[:, :, 1]
    bg = cv2.blur(gray, (27, 27))
    # A close 20 mm stripe can exceed the 27 px window and split into
    # parallel edges. Fill its dark core only with wider-scale contrast.
    wide = cv2.blur(gray, (65, 65))
    rel_dark = ((cv2.subtract(bg, gray) >= 22) |
                ((gray <= min(108, black_thresh+20)) & (cv2.subtract(wide,gray)>=25)))
    abs_dark = gray <= max(black_thresh + 55, 135)
    low_sat = sat <= 95

    mask = np.where(rel_dark & abs_dark & low_sat, 255, 0).astype(np.uint8)

    brown_mask = build_warm_brown_mask(small_bgr, hsv)
    mask[brown_mask > 0] = 0

    if obs_box is not None:
        ox, oy, ow, oh = obs_box
        h, w = mask.shape
        pad = 4
        mask[max(0, oy - pad) : min(h, oy + oh + pad), max(0, ox - pad) : min(w, ox + ow + pad)] = 0

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    return mask


def has_both_sides_white(
    roi_mask: np.ndarray,
    roi_gray: np.ndarray,
    sample_pts: List[Tuple[int, int]],
    dist_map: Optional[np.ndarray] = None,
) -> Tuple[bool, float]:
    """校验黑带两侧均为白布（紧贴左右画面边时放行单侧亮白），过滤赛道边缘与大插图。"""
    rh, rw = roi_gray.shape
    if not sample_pts:
        return False, 0.0

    side_a_vals: List[int] = []
    side_b_vals: List[int] = []
    clipped_a = clipped_b = 0

    for i, (cx, cy) in enumerate(sample_pts):
        if i + 1 < len(sample_pts):
            tx = sample_pts[i + 1][0] - cx
            ty = sample_pts[i + 1][1] - cy
        elif i > 0:
            tx = cx - sample_pts[i - 1][0]
            ty = cy - sample_pts[i - 1][1]
        else:
            tx, ty = 0, -1

        norm = math.hypot(tx, ty)
        if norm < 1e-3:
            nx, ny = 1.0, 0.0
        else:
            nx, ny = -ty / norm, tx / norm

        offset = 14
        if dist_map is not None and 0 <= cx < rw and 0 <= cy < rh:
            offset = max(13, min(27, int(round(float(dist_map[cy, cx]) + 8.0))))

        ax, ay = int(round(cx + nx * offset)), int(round(cy + ny * offset))
        bx, by = int(round(cx - nx * offset)), int(round(cy - ny * offset))
        if 0 <= ax < rw and 0 <= ay < rh and roi_mask[ay, ax] == 0:
            side_a_vals.append(int(roi_gray[ay, ax]))
        elif not 0 <= ax < rw and 0 <= ay < rh:
            clipped_a += 1
        if 0 <= bx < rw and 0 <= by < rh and roi_mask[by, bx] == 0:
            side_b_vals.append(int(roi_gray[by, bx]))
        elif not 0 <= bx < rw and 0 <= by < rh:
            clipped_b += 1

    if len(side_a_vals) >= 2 and len(side_b_vals) >= 2:
        med_a = float(np.median(side_a_vals))
        med_b = float(np.median(side_b_vals))
        min_side = min(med_a, med_b)
        diff_side = abs(med_a - med_b)
        ok = (min_side >= 118.0) and (diff_side <= 60.0)
        return ok, min_side

    # 只有采样点实际落到画面左右边界外时才允许单侧白边。
    if (len(side_a_vals) < 2 and clipped_a < 2) or (len(side_b_vals) < 2 and clipped_b < 2):
        return False, 0.0
    in_vals = side_a_vals if len(side_a_vals) >= len(side_b_vals) else side_b_vals
    if len(in_vals) >= 2:
        med_in = float(np.median(in_vals))
        return med_in >= 135.0, med_in
    return False, 0.0


def extract_centerline_from_mask(
    comp_mask: np.ndarray, y_offset: int, prefer_upward: bool = True
) -> List[Tuple[int, int]]:
    """同时沿水平和垂直扫描提取中心点，并优先沿向上方向连续追踪（避免 T 字口左右乱跳）。"""
    h, w = comp_mask.shape
    pts: List[Tuple[int, int]] = []

    for y in range(h - 3, 2, -8):
        xs = np.flatnonzero(comp_mask[y])
        if xs.size >= 2:
            splits = np.where(np.diff(xs) > 5)[0] + 1
            for seg in np.split(xs, splits):
                if 2 <= seg.size <= 45:
                    pts.append((int(seg.mean()), y))

    for x in range(4, w - 4, 11):
        ys = np.flatnonzero(comp_mask[:, x])
        if ys.size >= 2:
            splits = np.where(np.diff(ys) > 5)[0] + 1
            for seg in np.split(ys, splits):
                if 2 <= seg.size <= 24:
                    pts.append((x, int(seg.mean())))

    if len(pts) < 2:
        return [(p[0], p[1] + y_offset) for p in pts]

    pts_arr = np.array(pts, dtype=np.int32)
    start_idx = int(np.argmax(pts_arr[:, 1]))
    used = np.zeros(len(pts_arr), dtype=bool)
    ordered_local = [(int(pts_arr[start_idx, 0]), int(pts_arr[start_idx, 1]))]
    used[start_idx] = True

    while True:
        cur_x, cur_y = ordered_local[-1]
        rem_idx = np.flatnonzero(~used)
        if rem_idx.size == 0:
            break
        dx = pts_arr[rem_idx, 0] - cur_x
        dy = pts_arr[rem_idx, 1] - cur_y
        d2 = dx * dx + dy * dy
        if prefer_upward:
            cost = d2 + np.where(dy > 6, 400, 0)
        else:
            cost = d2
        best_local = int(np.argmin(cost))
        if int(d2[best_local]) > 32 * 32:
            break
        nxt = int(rem_idx[best_local])
        used[nxt] = True
        if int(d2[best_local]) >= 5 * 5:
            ordered_local.append((int(pts_arr[nxt, 0]), int(pts_arr[nxt, 1])))

    return [(x, y + y_offset) for (x, y) in ordered_local]


def detect_finish_line_hough(
    line_mask: np.ndarray, gray: np.ndarray, y_top: int, y_bot: int
) -> Optional[Tuple[int, int, int, int]]:
    """在 y: 50%~99% 使用边缘霍夫直线检测水平或斜向 500mm 起/终点横线，并校验法向双侧白布。"""
    roi_mask = line_mask[y_top:y_bot, :]
    roi_gray = gray[y_top:y_bot, :]
    rh, rw = roi_mask.shape
    if rh == 0 or rw == 0:
        return None

    if float(np.median(roi_gray)) < 125.0:
        return None

    # 对粗黑带提取边缘后再做霍夫直线，避免近景斜向粗黑带票数分散导致漏检
    edges = cv2.morphologyEx(roi_mask, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
    lines = cv2.HoughLinesP(
        edges,
        rho=1,
        theta=np.pi / 180.0,
        threshold=44,
        minLineLength=int(rw * 0.42),
        maxLineGap=16,
    )
    if lines is None:
        return None

    best_seg = None
    best_len = 0.0
    for ln in lines.reshape(-1, 4):
        x1, y1, x2, y2 = int(ln[0]), int(ln[1]), int(ln[2]), int(ln[3])
        dx = abs(x2 - x1)
        dy = abs(y2 - y1)
        length = math.hypot(dx, dy)
        if dx < int(rw * 0.42):
            continue
        angle = math.degrees(math.atan2(dy, max(1, dx)))
        if angle > 18.0:
            continue

        # 沿法向向外偏移 14px（避开近景粗黑带本体）校验上下双侧均为白布
        nx = -(y2 - y1) / max(1.0, length)
        ny = (x2 - x1) / max(1.0, length)
        above_vals, below_vals = [], []
        for t in (0.2, 0.4, 0.6, 0.8):
            sx = x1 + (x2 - x1) * t
            sy = y1 + (y2 - y1) * t
            ax, ay = int(round(sx + nx * 14.0)), int(round(sy + ny * 14.0))
            bx, by = int(round(sx - nx * 14.0)), int(round(sy - ny * 14.0))
            if 0 <= ax < rw and 0 <= ay < rh and roi_mask[ay, ax] == 0:
                above_vals.append(int(roi_gray[ay, ax]))
            if 0 <= bx < rw and 0 <= by < rh and roi_mask[by, bx] == 0:
                below_vals.append(int(roi_gray[by, bx]))

        if len(above_vals) < 1 or len(below_vals) < 1:
            continue
        med_a = float(np.median(above_vals))
        med_b = float(np.median(below_vals))
        if min(med_a, med_b) < 118.0 or abs(med_a - med_b) > 58.0:
            continue

        if length > best_len:
            best_len = length
            best_seg = (x1, y1 + y_top, x2, y2 + y_top)

    return best_seg


def _scanline_multi_ratios(mask_2d: np.ndarray) -> Tuple[float, float]:
    """统计连通域在行/列扫描线上出现多段分离前景（>=2 段 / >=3 段）的比例，用于识别汉字笔画。"""
    if mask_2d.shape[0] == 0 or mask_2d.shape[1] == 0:
        return 0.0, 0.0
    padded = cv2.copyMakeBorder(mask_2d, 0, 0, 2, 2, cv2.BORDER_CONSTANT, value=0)
    closed = cv2.morphologyEx(padded, cv2.MORPH_CLOSE, np.ones((1, 3), np.uint8))
    runs = np.sum(closed[:, 1:] > closed[:, :-1], axis=1)
    active = runs >= 1
    total = int(np.count_nonzero(active))
    if total == 0:
        return 0.0, 0.0
    multi2 = int(np.count_nonzero(runs[active] >= 2)) / float(total)
    multi3 = int(np.count_nonzero(runs[active] >= 3)) / float(total)
    return multi2, multi3


def is_calligraphy_component(sub_comp: np.ndarray, pts: List[Tuple[int, int]]) -> bool:
    """过滤地图上的大号汉字/复杂符号（如“陆”），避免多笔画交叉被误认为连续黑带。"""
    if len(pts) < 2:
        return False

    path_len = 0.0
    for i in range(len(pts) - 1):
        path_len += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
    end_dist = max(1.0, math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1]))
    tortuosity = path_len / end_dist
    if tortuosity > 2.55:
        return True

    comp_u8 = sub_comp.astype(np.uint8)
    h_m2, h_m3 = _scanline_multi_ratios(comp_u8)
    v_m2, v_m3 = _scanline_multi_ratios(comp_u8.T)

    # 岔线或交叉笔画，中心点追踪可能只沿其中一支向前走。
    if h_m2 >= 0.25:
        return True
    if (h_m3 >= 0.12 or v_m3 >= 0.12) and min(comp_u8.shape) >= 14:
        return True
    if tortuosity >= 1.58 and max(h_m2, v_m2) >= 0.42 and min(h_m2, v_m2) >= 0.12:
        return True
    if tortuosity > 1.85 and h_m2 >= 0.22 and v_m2 >= 0.22:
        return True
    return False


NEAR_ROW_MIN = 158  # 320×240 下约为图像高度的 2/3


def _ribbon_anchors(pts: List[Tuple[int, int]]) -> Optional[Tuple[int, int]]:
    """320×240 下按纵向距离取近、远两个局部中心，避免斜线首尾相抵。"""
    if len(pts) < 5:
        return None
    bottom = pts[0][1]
    top = min(y for _, y in pts)
    # 靠近画面下部且有纵向延伸。横杠、远处孤立笔画不能给出方向。
    if bottom < NEAR_ROW_MIN or bottom - top < 40:
        return None
    near_y = bottom - 8
    far_y = max(top + 6, near_y - 60)
    anchors = []
    for target in (near_y, far_y):
        xs = [x for x, y in pts if abs(y - target) <= 8]
        if not xs:
            return None
        anchors.append(int(round(float(np.median(xs)))))
    near_x, far_x = anchors
    # 斜入允许明显的横向变化，但拒绝接近水平的线及明显折返的路径。
    if abs(near_x - far_x) > 2.6 * (near_y - far_y):
        return None
    highest = bottom
    for _, y in pts:
        if y > highest + 18:
            return None
        highest = min(highest, y)
    return near_x, far_x


def _track_ribbon_line_with_status(
    line_mask: np.ndarray,
    gray: np.ndarray,
    y_top: int,
    y_bottom: int,
    prev_anchor_x: Optional[int] = None,
    finish_seg: Optional[Tuple[int, int, int, int]] = None,
) -> Tuple[List[Tuple[int, int]], bool]:
    """连通域法向线宽 + 双侧各自白布校验 + 跨反光断点续接（320x240），附带多分支冲突标志。"""
    roi_mask = line_mask[y_top:y_bottom, :].copy()
    roi_gray = gray[y_top:y_bottom, :]
    rh, rw = roi_mask.shape

    if finish_seg is not None:
        fx1, fy1, fx2, fy2 = finish_seg
        cv2.line(roi_mask, (fx1, fy1 - y_top), (fx2, fy2 - y_top), 0, 14)

    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(roi_mask, connectivity=8)
    if num_labels <= 1:
        return [], False

    dist_map = cv2.distanceTransform(roi_mask, cv2.DIST_L2, 3)

    valid_comps = []
    for lbl in range(1, num_labels):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area < 90:
            continue
        x = int(stats[lbl, cv2.CC_STAT_LEFT])
        y = int(stats[lbl, cv2.CC_STAT_TOP])
        bw = int(stats[lbl, cv2.CC_STAT_WIDTH])
        bh = int(stats[lbl, cv2.CC_STAT_HEIGHT])
        span = bw + bh
        if span < 46:
            continue

        sub_comp = (labels[y : y + bh, x : x + bw] == lbl)
        sub_dist = dist_map[y : y + bh, x : x + bw][sub_comp]
        if sub_dist.size == 0:
            continue
        p90_half_w = float(np.percentile(sub_dist, 90))
        if p90_half_w < 1.0 or p90_half_w > 17.5:
            continue

        full_comp = (labels == lbl).astype(np.uint8) * 255
        local_pts_full = extract_centerline_from_mask(full_comp, y_offset=0, prefer_upward=True)
        if len(local_pts_full) < 4:
            continue
        p0, p1 = local_pts_full[0], local_pts_full[-1]
        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 24.0:
            continue
        if is_calligraphy_component(sub_comp, local_pts_full):
            continue

        ok_white, min_white = has_both_sides_white(roi_mask, roi_gray, local_pts_full, dist_map)
        if not ok_white:
            continue

        bottom_y = y + bh
        bottom_bonus = (bottom_y / float(rh)) * 120.0
        white_bonus = min(40.0, (min_white - 118.0) * 0.9)
        temporal_bonus = 0.0
        if prev_anchor_x is not None:
            cx = local_pts_full[0][0]
            temporal_bonus = max(-100.0, 75.0 - abs(cx - prev_anchor_x) * 0.85)

        score = span * 1.8 + bottom_bonus + white_bonus + temporal_bonus
        pts_abs = [(px, py + y_top) for (px, py) in local_pts_full]
        if p0[1] - p1[1] >= 20:
            valid_comps.append((score, pts_abs))

    if not valid_comps:
        return [], False

    # 从最近的片段出发。切忌让远处一条较长的笔画抢占近处断线。
    valid_comps.sort(key=lambda item: (item[1][0][1], item[0]), reverse=True)
    main_pts = list(valid_comps[0][1])

    for _, cand_pts in valid_comps[1:]:
        top_x, top_y = main_pts[-1]
        c_bot_x, c_bot_y = cand_pts[0]
        # 两条均有近端、纵向重叠的候选，不能依靠上一帧或长度盲选一条。
        if c_bot_y <= top_y + 8 and math.hypot(c_bot_x - top_x, c_bot_y - top_y) <= 26.0:
            main_pts.extend(cand_pts)
        elif c_bot_y >= NEAR_ROW_MIN:
            return [], True

    return main_pts, False


def track_ribbon_line(
    line_mask: np.ndarray,
    gray: np.ndarray,
    y_top: int,
    y_bottom: int,
    prev_anchor_x: Optional[int] = None,
    finish_seg: Optional[Tuple[int, int, int, int]] = None,
) -> List[Tuple[int, int]]:
    """连通域法向线宽 + 双侧各自白布校验 + 跨反光断点续接（320x240）。"""
    pts, _ = _track_ribbon_line_with_status(
        line_mask, gray, y_top, y_bottom, prev_anchor_x=prev_anchor_x, finish_seg=finish_seg
    )
    return pts


class VisionTracker:
    def __init__(self, black_thresh: int = 80, curve_delta_px: int = 55) -> None:
        self.black_thresh = black_thresh
        self.curve_delta_small = max(18, curve_delta_px // 2)
        self.prev_anchor_x: Optional[int] = None
        self.miss_count = 0
        self.fin_hold = 0
        self.near_offset = OFFSET_INVALID
        self.far_offset = OFFSET_INVALID
        self.ambiguous = False
        self.hard_ambiguous = False

    def process(self, frame: np.ndarray) -> Tuple[VisionDecision, np.ndarray]:
        orig_h, orig_w = frame.shape[:2]
        small_w, small_h = 320, 240
        sx = orig_w / float(small_w)
        sy = orig_h / float(small_h)

        small = cv2.resize(frame, (small_w, small_h), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        vis = frame.copy()

        y_obs_0, y_obs_1 = int(small_h * 0.15), int(small_h * 0.72)
        y_track_top = int(small_h * 0.26)
        y_track_bot = int(small_h * 0.96)
        y_fin_0, y_fin_1 = int(small_h * 0.50), int(small_h * 0.99)

        obs_box_roi = detect_obstacle_box(
            hsv[y_obs_0:y_obs_1, :],
            hsv_low=(14, 110, 95),
            hsv_high=(22, 255, 255),
            min_area=240,
        )
        obs_box_small = None
        if obs_box_roi is not None:
            ox, oy, ow, oh = obs_box_roi
            obs_box_small = (ox, y_obs_0 + oy, ow, oh)

        line_mask = build_line_mask(small, gray, hsv, self.black_thresh, obs_box_small)
        finish_seg = detect_finish_line_hough(line_mask, gray, y_fin_0, y_fin_1)

        if finish_seg is not None:
            self.fin_hold = 4
        elif self.fin_hold > 0:
            self.fin_hold -= 1
        finish_line = self.fin_hold > 0

        pts_small, branch_conflict = _track_ribbon_line_with_status(
            line_mask,
            gray,
            y_top=y_track_top,
            y_bottom=y_track_bot,
            prev_anchor_x=self.prev_anchor_x,
            finish_seg=finish_seg,
        )

        # Tiny isolated red print dots are tentative landmark observations.
        red = cv2.bitwise_or(cv2.inRange(hsv,(0,130,80),(8,255,255)),
                            cv2.inRange(hsv,(172,130,80),(179,255,255)))
        _, _, stats, centers = cv2.connectedComponentsWithStats(red)
        self.dots = [center for center,st in zip(centers[1:],stats[1:])
                     if 10<=st[4]<=360 and .6<=st[2]/st[3]<=1.6 and center[1]>92]
        self.finish_seg = finish_seg
        self.ribbon = pts_small
        self.obstacle = obs_box_small
        self.map_box = map_obstacle_box(hsv)
        self.ahead = "unknown"
        anchors = _ribbon_anchors(pts_small)
        line_valid = anchors is not None
        # 区分空白/短暂遮挡与无法判别的黑色图案。文字/远端横线仅拒作实时线，不清空既有记忆或阻断救援。
        self.ambiguous = not line_valid and (
            finish_seg is not None or cv2.countNonZero(line_mask[y_track_top:y_track_bot]) >= 180
        )
        self.hard_ambiguous = bool(finish_line or branch_conflict)
        ref_x = small_w // 2
        curve_ahead = False
        if anchors is not None:
            near_x, far_x = anchors
            self.near_offset = int(round((near_x - ref_x) * 100.0 / ref_x))
            self.far_offset = int(round((far_x - ref_x) * 100.0 / ref_x))
            ref_x = int(round((3 * near_x + far_x) / 4))
            self.prev_anchor_x = near_x
            self.miss_count = 0
            line_offset = int(round((3 * self.near_offset + self.far_offset) / 4))

            bot_x, bot_y = pts_small[0]
            top_x, top_y = pts_small[-1]
            if bot_y - top_y >= 40 and not finish_line:
                delta = top_x - bot_x
                self.ahead = "left" if delta < -18 else "right" if delta > 18 else "straight"
            dx = abs(top_x - bot_x)
            dy = max(1, abs(bot_y - top_y))
            if dx >= self.curve_delta_small or (len(pts_small) >= 3 and (dx / float(dy)) >= 0.60):
                curve_ahead = True
        else:
            self.near_offset = self.far_offset = OFFSET_INVALID
            self.miss_count += 1
            if self.ambiguous or self.miss_count > 10:
                self.prev_anchor_x = None
            line_offset = OFFSET_INVALID

        obs_side = OBS_NONE
        if obs_box_small is not None:
            ox, oy, ow, oh = obs_box_small
            obs_cx = ox + ow // 2
            diff = obs_cx - ref_x
            if abs(diff) < int(small_w * 0.06):
                obs_side = OBS_CENTER
            elif diff < 0:
                obs_side = OBS_LEFT
            else:
                obs_side = OBS_RIGHT
            cv2.rectangle(
                vis,
                (int(ox * sx), int(oy * sy)),
                (int((ox + ow) * sx), int((oy + oh) * sy)),
                (0, 200, 255),
                2,
            )

        if finish_line:
            speed_hint = 20
        elif obs_side != OBS_NONE:
            speed_hint = 28
        elif curve_ahead:
            speed_hint = 32
        else:
            speed_hint = 45

        for y_s in (y_track_top, y_fin_0, y_track_bot):
            y_o = int(y_s * sy)
            cv2.line(vis, (0, y_o), (orig_w, y_o), (120, 120, 120), 1)
        if finish_seg is not None:
            fx1, fy1, fx2, fy2 = finish_seg
            cv2.line(vis, (int(fx1 * sx), int(fy1 * sy)), (int(fx2 * sx), int(fy2 * sy)), (0, 60, 255), 4)
        if len(pts_small) >= 2:
            poly = np.array([(int(px * sx), int(py * sy)) for (px, py) in pts_small], dtype=np.int32)
            cv2.polylines(vis, [poly], False, (0, 255, 120) if line_valid else (0, 120, 255), 2)
        for idx_pt, (px, py) in enumerate(pts_small):
            color = (0, 0, 255) if idx_pt == 0 else ((255, 160, 0) if idx_pt == len(pts_small) - 1 else (0, 255, 0))
            cv2.circle(vis, (int(px * sx), int(py * sy)), 4, color, -1)

        label = "LINE" if line_valid else ("AMBIG" if self.ambiguous else "NO LINE")
        offsets = f"near={self.near_offset:+d} far={self.far_offset:+d} off={line_offset:+d}" if line_valid else ""
        hud = f"CAM {label} {offsets} obs={obs_side} fin={int(finish_line)}"
        cv2.putText(vis, hud, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 180), 2)

        decision = VisionDecision(
            speed_hint=speed_hint,
            obs_side=obs_side,
            line_offset=line_offset,
            finish_line=finish_line,
            curve_ahead=curve_ahead,
            line_valid=line_valid,
        )
        return decision, vis


def _open_live_camera(device: int) -> Optional[cv2.VideoCapture]:
    """尝试以 MJPG 640x480@60 打开实时摄像头；未接摄像头时返回 None。"""
    if not os.path.exists(f"/dev/video{device}"):
        return None
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 60)
    return cap


def _make_no_camera_frame(width: int = 640, height: int = 480) -> np.ndarray:
    """生成无摄像头待机占位画面，标明仅接收 STM32 日志且不发送视觉引导帧。"""
    canvas = np.full((height, width, 3), 18, dtype=np.uint8)
    cv2.putText(canvas, "NO CAMERA - LOG ONLY MODE", (58, 195), cv2.FONT_HERSHEY_SIMPLEX, 1.05, (0, 200, 255), 2)
    cv2.putText(canvas, "Vision UART TX paused -> STM32 VIS=TIMEOUT", (62, 245), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (200, 220, 240), 2)
    cv2.putText(canvas, "Streaming STM32 logs on /telemetry", (105, 290), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (140, 240, 160), 2)
    return canvas


def main() -> None:
    parser = argparse.ArgumentParser(description="RDK X5 视觉辅助高速丝带追踪原型")
    parser.add_argument("--video", type=str, default="", help="离线测试视频路径；留空则使用摄像头")
    parser.add_argument("--device", type=int, default=0, help="摄像头设备号，默认 0")
    parser.add_argument("--serial", type=str, default="none", help="串口设备如 /dev/ttyS3，默认 none(不发送)")
    parser.add_argument("--baud", type=int, default=115200, help="串口波特率，默认 115200")
    parser.add_argument("--black-thresh", type=int, default=80, help="黑线基础暗度参考阈值，默认 80")
    parser.add_argument("--curve-delta", type=int, default=55, help="首尾横向位移判定弯道像素阈值，默认 55")
    parser.add_argument("--max-frames", type=int, default=0, help="最多处理帧数（0 为不限制）")
    parser.add_argument("--save-debug", type=str, default="", help="保存带标注调试帧的目录")
    parser.add_argument("--save-video", type=str, default="", help="保存完整带标注视频路径，如 car_complete_annotated_v3.mp4")
    parser.add_argument("--preview-port", type=int, default=0, help="开启标注画面 MJPEG 预览端口（如 8080）")
    parser.add_argument("--print-stm32", action="store_true", help="将从串口收到的 STM32 回传日志同步打印到终端")
    parser.add_argument('--mode',choices=['observe','live','full'],default='live')
    parser.add_argument('--calibration', help="ground projection JSON")
    parser.add_argument('--disable',nargs='*',choices=['memory','map','sweep','spin'],default=[])
    parser.add_argument('--archive',default='runs',help="自动按趟保存，none 关闭")
    parser.add_argument('--archive-mb',type=int,default=512)
    args = parser.parse_args()
    nav = Navigator(args.mode,args.calibration,args.disable)
    if args.mode=='full' and not nav.geo.calibrated:
        parser.error('完整模式需要已在场地验证的标定文件，请先使用 observe 或 live')
    if args.video and args.serial.lower() not in ("", "none"):
        parser.error("离线视频禁止发送到小车串口")

    cap: Optional[cv2.VideoCapture] = None
    if args.video:
        cap = cv2.VideoCapture(args.video)
        if not cap.isOpened():
            raise RuntimeError("无法打开视频文件")
    else:
        cap = _open_live_camera(args.device)
        if cap is None:
            print("[WARN] 未检测到摄像头，进入仅日志回传模式（停止发送视觉帧，等待热插拔恢复）", flush=True)

    if args.save_debug:
        os.makedirs(args.save_debug, exist_ok=True)

    writer = None
    if args.save_video:
        in_fps = cap.get(cv2.CAP_PROP_FPS) if cap is not None else 30.0
        out_fps = in_fps if in_fps and in_fps > 1.0 else 30.0
        out_w = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) if cap is not None else 640) or 640
        out_h = (int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) if cap is not None else 480) or 480
        writer = cv2.VideoWriter(args.save_video, cv2.VideoWriter_fourcc(*"mp4v"), out_fps, (out_w, out_h))

    archive = RunArchive(args.archive,args.archive_mb) if (
        args.archive.lower()!='none' and not args.video and args.serial.lower() not in ('none','')) else None
    streamer = None
    if args.preview_port > 0:
        streamer = MjpegStreamServer(port=args.preview_port)
        streamer.navigator, streamer.archive = nav, archive
        streamer.start()
        print(f"[OK] 标注画面预览已开启: http://<开发板IP>:{args.preview_port}/", flush=True)

    tracker = VisionTracker(black_thresh=args.black_thresh, curve_delta_px=args.curve_delta)
    tracker_epoch = nav.epoch
    sender = VisionUartSender(args.serial, args.baud)
    nav.web_modes = sender.ser is not None and not args.video

    stdout_lock = threading.Lock()

    def log_line(message):
        with stdout_lock:
            print(message,flush=True)

    def _on_stm32_line(line: str) -> None:
        if not nav.accept_log(line):
            return
        nav.receive(line)
        if streamer is not None:
            streamer.push_stm32_line(line)
        if args.print_stm32:
            log_line(f"[STM32] {line}")

    sender.start_rx_listener(_on_stm32_line)
    no_cam_frame = _make_no_camera_frame()
    last_reopen_ms = 0.0
    last_nocam_log = 0.0
    idx = 0
    signature, same = None, 0
    fps_ema = 0.0
    try:
        while True:
            if cap is None:
                if archive:
                    archive.push(time.monotonic(),b'',nav.snapshot())
                if streamer is not None:
                    streamer.update(no_cam_frame)
                    streamer.update_vision_status({
                        "fps": 0.0,
                        "dt_ms": 0.0,
                        "valid": 0, "tx": False, "camera": False,
                        "off": OFFSET_INVALID,
                        "obs": OBS_NONE,
                        "curve": 0,
                        "fin": 0,
                    })
                now_s = time.time()
                if not nav.fault_stop and now_s - last_nocam_log >= 5.0:
                    last_nocam_log = now_s
                    print("[NO-CAM] 仅接收 STM32 日志模式（未发视觉引导帧）", flush=True)
                if now_s - last_reopen_ms >= 1.5:
                    last_reopen_ms = now_s
                    cap = _open_live_camera(args.device)
                    if cap is not None:
                        nav.camera_lost()
                        tracker_epoch = None
                        print("[OK] 已重连，按当前模式重建视觉跟踪", flush=True)
                        fps_ema = 0.0
                        continue
                time.sleep(0.2)
                continue

            t0 = time.time()
            ok, frame = cap.read()
            if not ok or frame is None:
                if args.video:
                    break
                cap.release()
                cap = None
                fps_ema = 0.0
                nav.camera_lost()
                signature, same = None, 0
                nav.transmit(sender,VisionDecision(speed_hint=0),tracker_epoch)
                tracker_epoch = None
                last_reopen_ms = time.time()
                print("[WARN] 摄像头已断开，切换为仅日志回传模式（停止发送视觉帧）", flush=True)
                continue

            stamp = time.monotonic()
            if tracker_epoch != nav.epoch:
                tracker_epoch = nav.epoch
                tracker = VisionTracker(black_thresh=args.black_thresh, curve_delta_px=args.curve_delta)
                signature, same = None, 0
            # Freeze the most recent telemetry at camera delivery, before
            # variable-cost image processing and any new UART arrivals.
            snap = nav.snapshot(stamp)
            decision, vis = tracker.process(frame)
            sig = frame[::16,::16].tobytes()
            same = same+1 if sig==signature else 0
            signature = sig
            healthy = same<4 and time.time()-t0<.20 and frame[::8,::8].std()>4
            cmd = nav.decide(decision,tracker.ribbon,tracker.obstacle,tracker.dots,
                             tracker.ambiguous,healthy,map_box=tracker.map_box,
                             hard_ambiguous=tracker.hard_ambiguous)
            frame_bytes,transmitting = nav.transmit(sender,cmd,tracker_epoch)
            if tracker_epoch != nav.epoch:
                continue
            snap.update(raw_frame=True, ribbon=tracker.ribbon, box=tracker.obstacle, map_box=tracker.map_box,
                        bar=tracker.finish_seg, fin=bool(decision.finish_line),
                        ambiguous=bool(tracker.ambiguous), proposal=nav.proposal,
                        block_reason=nav.block_reason,
                        strategy={k:dict(v) for k,v in nav.strategy.items()},
                        candidate=nav.candidate, processing_ms=round(1000*(time.monotonic()-stamp),1))
            snap.update(tx=transmitting,seq=frame_bytes[6],offset=decision.line_offset,valid=int(decision.line_valid),
                        ahead=tracker.ahead,obs=decision.obs_side,healthy=bool(healthy))
            if nav.projected and decision.line_valid and tracker.ribbon:
                r,f=nav.geo.project([tracker.ribbon[0]])[0]
                if 65<f<650 and abs(r)<500:
                    snap['ground']=[round(float(r)),round(float(f))]
            label = (f"{snap['phase']} G={snap['mask']} {snap['source']} "
                     f"PWM={snap['pwm']}  {snap['ms']} ms")
            sensor = f"US={snap['ranges']}   {snap['proposal']}   scan={snap['angle']:.0f}"
            for k,label_text in enumerate((label,sensor)):
                origin = (8,vis.shape[0]-28+20*k)
                cv2.putText(vis,label_text,origin,0,.48,(0,0,0),3)
                cv2.putText(vis,label_text,origin,0,.48,(240,255,255),1)
            dt_ms = (time.time() - t0) * 1000.0
            inst_fps = 1000.0 / dt_ms if dt_ms > 0.1 else 0.0
            fps_ema = inst_fps if fps_ema == 0.0 else (0.85 * fps_ema + 0.15 * inst_fps)

            if writer is not None:
                writer.write(vis)
            if streamer is not None:
                streamer.update(vis,raw=frame)
                streamer.update_vision_status({
                    "fps": fps_ema,
                    "dt_ms": dt_ms,
                    "valid": int(decision.line_valid), "camera": True,
                    "tx": transmitting, "seq": frame_bytes[6],
                    "ground":snap.get("ground"), "ahead": tracker.ahead, "speed": cmd.speed_hint, "healthy":bool(healthy),
                    "off": int(decision.line_offset),
                    "obs": int(decision.obs_side),
                    "curve": int(decision.curve_ahead),
                    "fin": int(decision.finish_line),
                })

            if archive:
                archive.push(stamp,frame,snap)
            if not nav.fault_stop and (idx % 10 == 0 or decision.finish_line or decision.obs_side != OBS_NONE):
                log_line(
                    f"[{idx:04d}] {dt_ms:5.1f}ms | valid={int(decision.line_valid)} "
                    f"off={decision.line_offset:+4d} curve={int(decision.curve_ahead)} "
                    f"obs={decision.obs_side} fin={int(decision.finish_line)} "
                    f"spd={cmd.speed_hint}% | tx={frame_bytes.hex() if transmitting else 'OFF'}"
                )

            if args.save_debug and idx % 15 == 0:
                cv2.imwrite(os.path.join(args.save_debug, f"frame_{idx:04d}.jpg"), vis)

            idx += 1
            if args.max_frames > 0 and idx >= args.max_frames:
                break
    finally:
        if writer is not None:
            writer.release()
            print(f"[OK] 已保存完整标注视频: {args.save_video} ({idx} 帧)")
        if streamer is not None:
            streamer.stop()
        sender.close()
        if archive:
            archive.close()
        if cap is not None:
            cap.release()


if __name__ == "__main__":
    main()
