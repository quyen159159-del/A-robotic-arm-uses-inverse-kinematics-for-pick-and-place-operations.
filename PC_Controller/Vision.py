"""
Hiệu chuẩn 5 điểm (Homography), phát hiện vật theo màu HSV, chế độ chỉnh màu (tune) và vẽ giao diện.
"""
import json
import math
import os
import cv2
import numpy as np

import Config_ck
from State import S

KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


# ================= HIỆU CHUẨN 5 ĐIỂM =================
def to_mm(pts):
    p = np.float32(pts).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(p, S["H"]).reshape(-1, 2)


def to_pixel(pts):
    p = np.float32(pts).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(p, S["H_inv"]).reshape(-1, 2)


def apply_calibration(pts, save):
    px = np.float32(pts)
    H, _ = cv2.findHomography(px, Config_ck.CALIB_MM, 0)
    if H is None:
        print("Hiệu chuẩn thất bại, hãy bấm lại.")
        return False
    S["H"], S["H_inv"] = H, np.linalg.inv(H)
    S["roi"] = np.int32(px[:4])
    S["mask"] = None
    S["calibrating"] = False

    err = np.linalg.norm(to_mm(px) - Config_ck.CALIB_MM, axis=1)
    print(f"Hiệu chuẩn xong. Sai số: mean={err.mean():.2f} mm, max={err.max():.2f} mm")
    if save:
        with open(Config_ck.CALIB_FILE, "w", encoding="utf-8") as f:
            json.dump({"pts": [[float(u), float(v)] for u, v in pts]}, f)
        print(f"Đã lưu {Config_ck.CALIB_FILE}")
    return True


def load_calibration():
    if os.path.exists(Config_ck.CALIB_FILE):
        try:
            with open(Config_ck.CALIB_FILE, encoding="utf-8") as f:
                pts = json.load(f)["pts"]
            if len(pts) == 5 and apply_calibration(pts, save=False):
                print(f"Đã nạp {Config_ck.CALIB_FILE}. Nhấn 'c' để hiệu chuẩn lại.")
                return
        except Exception as e:
            print("Không đọc được file hiệu chuẩn:", e)
    print("Chưa có hiệu chuẩn: bấm 5 điểm theo hướng dẫn trên màn hình.")


def mouse_cb(event, u, v, *_):
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    if S["calibrating"]:
        if len(S["pts"]) < 5:
            S["pts"].append((u, v))
            if len(S["pts"]) == 5 and not apply_calibration(S["pts"], save=True):
                S["pts"] = []
    else:
        if S["tune"]:
            sample_hsv(u, v)
            return
        x, y = to_mm([[u, v]])[0]
        S["click"] = f"click: X={x:.1f} Y={y:.1f} mm"
        print(S["click"])


# ================= CHẾ ĐỘ CHỈNH MÀU (TUNE) =================
def sample_hsv(u, v):
    """Lấy HSV (trung vị vùng 5x5) tại điểm bấm và gợi ý khoảng ngưỡng."""
    hsv = S.get("hsv_full")
    if hsv is None:
        return
    hh, ww = hsv.shape[:2]
    patch = hsv[max(0, v - 2):min(hh, v + 3), max(0, u - 2):min(ww, u + 3)].reshape(-1, 3)
    if len(patch) == 0:
        return
    h, sat, val = (int(x) for x in np.median(patch, axis=0))
    S["samples"].append((h, sat, val))
    arr = np.array(S["samples"])
    hmin, smin, vmin = (int(x) for x in arr.min(axis=0))
    hmax = int(arr[:, 0].max())
    S["tune_txt"] = f"HSV=({h},{sat},{val}) - {len(arr)} diem"
    print(f"[TUNE] diem ({u},{v}): H={h} S={sat} V={val}")
    note = ""
    if hmax - hmin > 90:
        note = " (H trải qua 0/179: màu đỏ nằm ở hai đầu, cần tách thành hai khoảng)"
    print(
        f"[TUNE] gợi ý từ {len(arr)} điểm: H {max(0, hmin - 5)}-{min(179, hmax + 5)}, "
        f"S >= {max(0, smin - 25)}, V >= {max(0, vmin - 25)}{note}"
    )


def build_masks(hsv):
    out = {}
    for name, (ranges, draw_color) in Config_ck.COLORS.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
        out[name] = (mask, draw_color)
    return out


def show_tune_view(hsv):
    view = np.zeros(hsv.shape, np.uint8)
    for mask, color in build_masks(hsv).values():
        view[mask > 0] = color
    if S["roi"] is not None:
        cv2.polylines(view, [S["roi"]], True, (255, 255, 0), 1)
    cv2.imshow(Config_ck.TUNE_WINDOW, view)


# ================= PHÁT HIỆN VẬT =================
def tilt_angle(rect):
    """Góc nghiêng trục dài của vật trong hệ toạ độ mm (độ), khoảng [-90, 90)."""
    (cx, cy), (w, h), a = rect
    a = a if w >= h else a + 90
    dx, dy = math.cos(math.radians(a)), math.sin(math.radians(a))
    p0, p1 = to_mm([[cx, cy], [cx + 20 * dx, cy + 20 * dy]])
    ang = math.degrees(math.atan2(p1[1] - p0[1], p1[0] - p0[0]))
    return (ang + 90) % 180 - 90


def detect(frame):
    if S["mask"] is None:
        S["mask"] = np.zeros(frame.shape[:2], np.uint8)
        cv2.fillPoly(S["mask"], [S["roi"]], 255)

    max_area = Config_ck.MAX_AREA_FRAC * cv2.contourArea(S["roi"]) if Config_ck.MAX_AREA_FRAC > 0 else float("inf")
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    results = []
    for name, (ranges, draw_color) in Config_ck.COLORS.items():
        mask = np.zeros(frame.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.bitwise_and(mask, S["mask"])
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < Config_ck.MIN_AREA or area > max_area:
                continue
            rect = cv2.minAreaRect(c)
            x, y = to_mm([rect[0]])[0]
            results.append((name, draw_color, rect, x, y, tilt_angle(rect)))
    return results


# ================= VẼ GIAO DIỆN =================
def draw_calibration(frame):
    n = len(S["pts"])
    for i, (u, v) in enumerate(S["pts"]):
        cv2.circle(frame, (u, v), 5, (255, 255, 0), -1)
        cv2.putText(
            frame, Config_ck.CALIB_NAMES[i].split()[0], (u + 8, v - 8),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1,
        )
    if n >= 2:
        cv2.polylines(frame, [np.int32(S["pts"][:4])], False, (255, 255, 0), 1)
    if n < 5:
        cv2.putText(
            frame, f"Bam diem {n + 1}/5: {Config_ck.CALIB_NAMES[n]}",
            (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2,
        )
        cv2.putText(frame, "z = huy diem vua bam", (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)


def draw_roi_and_axes(frame):
    cv2.polylines(frame, [S["roi"]], True, (255, 255, 0), 2)
    for i, (u, v) in enumerate(S["roi"]):
        x, y = Config_ck.CALIB_MM[i]
        cv2.putText(
            frame, f"P{i + 1}({x:.0f},{y:.0f})", (int(u) - 30, int(v) - 10),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1,
        )

    lx, ly = Config_ck.ROI_H_MM * 0.4, Config_ck.ROI_W_MM * 0.4
    o, xp, yp = to_pixel([[0, 0], [lx, 0], [0, ly]]).astype(int)
    o, xp, yp = tuple(o), tuple(xp), tuple(yp)
    cv2.arrowedLine(frame, o, xp, (0, 0, 255), 2, tipLength=0.15)
    cv2.arrowedLine(frame, o, yp, (0, 255, 0), 2, tipLength=0.15)
    cv2.putText(frame, "+X", (xp[0] + 5, xp[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
    cv2.putText(frame, "+Y", (yp[0] - 10, yp[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    cv2.circle(frame, o, 5, (255, 255, 255), -1)

    cv2.putText(
        frame,
        "c: calib | a: AUTO | m: gap | b: BANG TAI | [ ]: tre | SPACE: goc | x: DUNG | t: MAU",
        (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1,
    )
    if S["click"]:
        cv2.putText(frame, S["click"], (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)


def draw_plan(frame, now):
    """Vẽ điểm 'trên vật' và điểm gặp đã tính trong PLAN_MARK_S giây."""
    px = S["plan_px"]
    if px is None or now - S["plan_t"] > Config_ck.PLAN_MARK_S:
        return
    (u1, v1), (u2, v2) = px
    cv2.line(frame, (u1, v1), (u2, v2), (255, 0, 255), 1)
    cv2.circle(frame, (u1, v1), 6, (255, 0, 255), 1)
    cv2.drawMarker(frame, (u2, v2), (255, 0, 255), cv2.MARKER_CROSS, 18, 2)
