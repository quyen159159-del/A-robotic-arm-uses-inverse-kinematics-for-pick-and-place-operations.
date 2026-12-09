"""
Theo dõi nhiều vật trên băng chuyền, ước lượng vận tốc băng chuyền và quản lý nhật ký gắp.
"""
import math
from collections import deque
import numpy as np

import Config_ck
from State import S


# ================= HƯỚNG & TỐC ĐỘ BĂNG CHUYỀN =================
def dir_unit():
    dx, dy = Config_ck.CONVEYOR_DIR_VISION
    n = math.hypot(dx, dy) or 1.0
    return dx / n, dy / n


def belt_vec():
    """Vận tốc băng chuyền trong hệ vision (mm/s)."""
    dx, dy = dir_unit()
    s = S["belt_speed"]
    return s * dx, s * dy


def along_belt(x_mm, y_mm):
    """Toạ độ dọc băng chuyền so với điểm gần tâm đế robot nhất (mm). > 0 là phía hạ lưu."""
    bx, by = Config_ck.ROBOT_BASE_IN_VISION_MM
    dx, dy = dir_unit()
    return (x_mm - bx) * dx + (y_mm - by) * dy


def in_roi_mm(x, y, margin):
    return abs(x) <= Config_ck.ROI_H_MM / 2 - margin and abs(y) <= Config_ck.ROI_W_MM / 2 - margin


def fit_velocity(hist):
    """Hồi quy tuyến tính vị trí theo thời gian -> (vx, vy) mm/s."""
    if len(hist) < 3:
        return 0.0, 0.0
    t = np.array([h[0] for h in hist])
    x = np.array([h[1] for h in hist])
    y = np.array([h[2] for h in hist])
    dt = t - t.mean()
    den = float(np.dot(dt, dt))
    if den < 1e-9:
        return 0.0, 0.0
    return float(np.dot(dt, x - x.mean()) / den), float(np.dot(dt, y - y.mean()) / den)


def track_motion(tr):
    """Tốc độ riêng của vật, tách thành (dọc băng, ngang băng) mm/s."""
    vx, vy = fit_velocity(tr["hist"])
    dx, dy = dir_unit()
    return vx * dx + vy * dy, -vx * dy + vy * dx


def track_position(tr, vx, vy):
    """Vị trí tốt nhất của vật tại lần quan sát cuối (quy các điểm gần đây về cùng thời điểm)."""
    h = tr["hist"]
    t_last = h[-1][0]
    xs, ys = [], []
    for t, x, y in h:
        if t_last - t <= Config_ck.POS_AVG_S:
            xs.append(x - vx * (t - t_last))
            ys.append(y - vy * (t - t_last))
    return float(np.mean(xs)), float(np.mean(ys)), t_last


def update_belt(now):
    """Đo tốc độ băng chuyền từ chuyển động của các vật đang thấy (trung vị)."""
    dx, dy = dir_unit()
    speeds, raw = [], []
    for tr in S["tracks"]:
        h = tr["hist"]
        if len(h) < Config_ck.TRACK_MIN_FRAMES or h[-1][0] - h[0][0] < Config_ck.TRACK_MIN_SPAN_S:
            continue
        if now - tr["last_seen"] > Config_ck.TRACK_FRESH_S:
            continue
        vx, vy = fit_velocity(h)
        raw.append((vx, vy))
        if abs(-vx * dy + vy * dx) <= Config_ck.BELT_LATERAL_TOL_MM_S:
            speeds.append(vx * dx + vy * dy)

    if speeds:
        s = float(np.median(speeds))
        if not S["belt_valid"]:
            S["belt_speed"], S["belt_valid"] = s, True
        else:
            S["belt_speed"] += Config_ck.BELT_SPEED_ALPHA * (s - S["belt_speed"])
    elif raw and now - S["hint_t"] > 3.0:
        mvx, mvy = np.median(np.array(raw), axis=0)
        if math.hypot(mvx, mvy) > 10.0:
            S["hint_t"] = now
            print(
                f"[BĂNG CHUYỀN] Vật đang chạy v=({mvx:.0f},{mvy:.0f}) mm/s nhưng lệch khỏi hướng "
                f"CONVEYOR_DIR_VISION={Config_ck.CONVEYOR_DIR_VISION} -> kiểm tra lại hướng băng chuyền."
            )


def track_ready(tr, now):
    """Vật đã theo dõi đủ lâu, vừa được thấy, và chuyển động đúng như băng chuyền."""
    h = tr["hist"]
    if len(h) < Config_ck.TRACK_MIN_FRAMES or h[-1][0] - h[0][0] < Config_ck.TRACK_MIN_SPAN_S:
        return False
    if now - tr["last_seen"] > Config_ck.TRACK_FRESH_S:
        return False
    s, lat = track_motion(tr)
    return abs(s - S["belt_speed"]) <= Config_ck.BELT_SPEED_TOL_MM_S and abs(lat) <= Config_ck.BELT_LATERAL_TOL_MM_S


# ================= THEO DÕI ĐA VẬT =================
def update_tracks(dets, t_obs, now):
    """Ghép các vật phát hiện được với các vật đang theo dõi (có bù quãng trôi băng chuyền)."""
    tracks = S["tracks"]
    bx, by = belt_vec()

    pairs = []
    for di, (name, _c, _r, x, y, _a) in enumerate(dets):
        for ti, tr in enumerate(tracks):
            if tr["name"] != name:
                continue
            dt = t_obs - tr["last_seen"]
            d = math.hypot(x - (tr["x"] + bx * dt), y - (tr["y"] + by * dt))
            if d < Config_ck.TRACK_MATCH_MM:
                pairs.append((d, di, ti))
    pairs.sort()

    used_d, used_t = set(), set()
    for _d, di, ti in pairs:
        if di in used_d or ti in used_t:
            continue
        used_d.add(di)
        used_t.add(ti)
        name, color, rect, x, y, ang = dets[di]
        tr = tracks[ti]
        tr.update(x=x, y=y, ang=ang, rect=rect, color=color, last_seen=t_obs)
        tr["hist"].append((t_obs, x, y))
        while tr["hist"] and t_obs - tr["hist"][0][0] > Config_ck.HISTORY_S:
            tr["hist"].popleft()

    for di, (name, color, rect, x, y, ang) in enumerate(dets):
        if di in used_d:
            continue
        tracks.append({
            "id": S["next_id"],
            "name": name,
            "color": color,
            "rect": rect,
            "x": x,
            "y": y,
            "ang": ang,
            "hist": deque([(t_obs, x, y)]),
            "last_seen": t_obs,
            "bad": False,
            "retry_at": 0.0,
        })
        S["next_id"] += 1

    S["tracks"] = [tr for tr in tracks if now - tr["last_seen"] <= Config_ck.TRACK_EXPIRE_S]
    return S["tracks"]


def track_by_id(tid):
    for tr in S["tracks"]:
        if tr["id"] == tid:
            return tr
    return None


# ================= NHẬT KÝ GẮP =================
def log_find(name, x, y, t, vx, vy):
    """Tìm trong nhật ký gắp một vật 'cùng chỗ' (đã đẩy vị trí cũ theo vận tốc băng)."""
    for e in S["pick_log"]:
        if e["name"] != name:
            continue
        ex = e["x"] + vx * (t - e["t"])
        ey = e["y"] + vy * (t - e["t"])
        if math.hypot(x - ex, y - ey) <= Config_ck.LOG_MATCH_MM:
            return e
    return None


def log_attempt(snap, bad=False):
    e = log_find(snap["name"], snap["x0"], snap["y0"], snap["t_obs"], snap["vx"], snap["vy"])
    if e is None:
        e = {"name": snap["name"], "attempts": 0, "bad": False}
        S["pick_log"].append(e)
    e["x"], e["y"], e["t"] = snap["x0"], snap["y0"], snap["t_obs"]
    if bad:
        e["bad"] = True
    else:
        e["attempts"] += 1
    return e


def prune_pick_log(now):
    S["pick_log"][:] = [e for e in S["pick_log"] if now - e["t"] <= Config_ck.PICK_LOG_TTL_S]
