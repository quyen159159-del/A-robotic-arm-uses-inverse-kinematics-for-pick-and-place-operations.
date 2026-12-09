"""
Lập kế hoạch gắp đón đầu (intercept planning), tạo chuỗi lệnh J và điều phối luồng gắp - thả.
"""
import math
import threading
import time
import numpy as np

import Config_ck
from State import S
from Kinematics import vision_to_robot_cm, in_place_zone, ik_point, get_place_poses
from Tracker import (
    dir_unit,
    belt_vec,
    along_belt,
    in_roi_mm,
    track_ready,
    track_position,
    track_by_id,
    log_find,
    log_attempt,
)
from Vision import to_pixel
from Serial_comm import send_chain, query_pose


# ================= TÍNH THỜI GIAN & XÂY CHUỖI LỆNH J =================
def seg_min_time_s(qa, qb):
    """Thời gian tối thiểu (giây) ESP32 cần để đi từ qa tới qb (khớp với ESP32/motion.py)."""
    t_max = 0.0
    for i in range(6):
        d = abs(qb[i] - qa[i])
        if d < 0.05:
            continue
        sp = Config_ck.SPEED_GRIP_DEG_S if i == 5 else Config_ck.SPEED_ARM_DEG_S
        acc = Config_ck.GRIP_MAX_ACCEL if i == 5 else Config_ck.ARM_MAX_ACCEL
        t_max = max(t_max, d / sp, math.sqrt(5.7735 * d / acc))
    return t_max


def build_chain(q0, segs):
    """segs = [(6 góc đích, thời gian yêu cầu giây), ...] -> (các dòng lệnh J, thời gian thật)."""
    lines, durs = [], []
    prev = [round(float(v), 2) for v in q0]
    for tgt, req in segs:
        tgt = [round(float(v), 2) for v in tgt]
        dur = max(seg_min_time_s(prev, tgt), req, Config_ck.MIN_SEG_S)
        dur_ms = int(math.ceil(dur * 1000.0 - 1e-6)) + 1
        durs.append(dur_ms / 1000.0)
        lines.append("J," + ",".join(f"{v:.1f}" for v in tgt) + f",{dur_ms}")
        prev = tgt
    return lines, durs


# ================= LẬP KẾ HOẠCH GẶP VẬT =================
def plan_intercept(snap, t_send, q0):
    """Tính chuỗi chuyển động để tay gặp đúng vật đang trôi trên băng chuyền."""
    vx, vy = snap["vx"], snap["vy"]
    x0, y0, t_obs = snap["x0"], snap["y0"], snap["t_obs"]
    dx, dy = dir_unit()
    speed = vx * dx + vy * dy
    static = abs(speed) < Config_ck.STATIC_SPEED_MM_S
    sgn = 1.0 if speed >= 0 else -1.0
    base = (t_send - t_obs) + S["latency"]

    def pos(d):
        tt = base + d
        return x0 + vx * tt, y0 + vy * tt

    def miss(p, why):
        if static:
            return None, "late", why
        return None, ("early" if along_belt(p[0], p[1]) * sgn < 0 else "late"), why

    A = Config_ck.GRIP_APPROACH_DEG
    t_close = seg_min_time_s([0] * 5 + [A], [0] * 5 + [Config_ck.GRIP_CLOSE_DEG])
    lead = Config_ck.PICK_LEAD_FRAC * t_close
    z_up = Config_ck.Z_PICK_CM + Config_ck.LIFT_CM
    q0 = [float(v) for v in q0]

    D1, D2 = 0.6, 0.5
    converged = False
    p_pre = p_pick = q_pre = q_pick = None
    for _ in range(Config_ck.PLAN_MAX_ITER):
        p_pre = pos(D1)
        p_pick = pos(D1 + D2 + lead)
        for p in (p_pre, p_pick):
            if not in_roi_mm(p[0], p[1], Config_ck.ROI_MARGIN_MM):
                return miss(p, f"điểm gặp dự đoán ({p[0]:.0f},{p[1]:.0f})mm nằm ngoài khung ROI")
        q_pre, why = ik_point("tren_vat", *vision_to_robot_cm(*p_pre), z_up, q0[:5])
        if q_pre is None:
            return miss(p_pre, why)
        q_pick, why = ik_point("gap", *vision_to_robot_cm(*p_pick), Config_ck.Z_PICK_CM, q_pre)
        if q_pick is None:
            return miss(p_pick, why)
        nD1 = max(seg_min_time_s(q0, q_pre + [A]), Config_ck.MIN_SEG_S)
        nD2 = max(seg_min_time_s(q_pre + [A], q_pick + [A]), Config_ck.MIN_SEG_S)
        converged = abs(nD1 - D1) + abs(nD2 - D2) < Config_ck.PLAN_CONVERGE_S
        D1, D2 = nD1, nD2
        if converged:
            break
    if not converged:
        return None, "early", "chưa giải được thời điểm gặp (không hội tụ)"

    q_lift, why = ik_point("nang_vat", *vision_to_robot_cm(*p_pick), z_up, q_pick)
    if q_lift is None:
        return None, "fail", why
    place, why = get_place_poses()
    if place is None:
        return None, "fail", why
    pa, pl, pa2 = place
    home = list(Config_ck.HOME_ANGLES)

    path = [
        ("tay_hien_tai", q0[:5]), ("tren_vat", q_pre), ("gap", q_pick), ("nang_vat", q_lift),
        ("tren_diem_tha", pa), ("tha", pl), ("len_sau_tha", pa2), ("home", home),
    ]
    for (n1, a1), (n2, a2) in zip(path, path[1:]):
        jump = float(np.max(np.abs(np.array(a2) - np.array(a1))))
        if jump > Config_ck.MAX_JUMP_DEG:
            return None, "fail", f"từ '{n1}' tới '{n2}' có khớp đổi {jump:.0f} độ (> {Config_ck.MAX_JUMP_DEG:.0f})"

    CL, OP = Config_ck.GRIP_CLOSE_DEG, Config_ck.GRIP_OPEN_DEG
    segs = [
        (q_pre + [A], D1),                   # 1. tới ngay trên vật
        (q_pick + [A], D2),                  # 2. hạ xuống gặp vật
        (q_pick + [CL], t_close),            # 3. đóng kẹp
        (q_pick + [CL], Config_ck.GRIP_WAIT_S), # 4. chờ kẹp siết
        (q_lift + [CL], 0.0),                # 5. nâng vật lên
        (pa + [CL], 0.0),                    # 6. tới trên điểm thả
        (pl + [CL], 0.0),                    # 7. hạ xuống điểm thả
        (pl + [A], 0.0),                     # 8. nhả kẹp
        (pl + [A], Config_ck.GRIP_WAIT_S),      # 9. chờ nhả
        (pa2 + [A], 0.0),                    # 10. nâng tay lên
        (home + [OP], 0.0),                  # 11. về HOME, mở kẹp hết
    ]
    lines, durs = build_chain(q0, segs)
    px = [(int(u), int(v)) for u, v in to_pixel([p_pre, p_pick])]
    return {
        "lines": lines,
        "durs": durs,
        "total": sum(durs),
        "t_send": t_send,
        "p_pre": p_pre,
        "p_pick": p_pick,
        "D1": durs[0],
        "D2": durs[1],
        "t_pick": durs[0] + durs[1] + lead,
        "px": px,
        "speed": speed,
    }, None, None


def plan_in_time(snap):
    """Đảm bảo việc tính toán xong trước thời điểm gửi đã giả định."""
    budget = Config_ck.PLAN_BUDGET_S
    for _ in range(3):
        t0 = time.perf_counter()
        plan, status, why = plan_intercept(snap, t0 + budget, S["arm_q"])
        spent = time.perf_counter() - t0
        if plan is None:
            return None, status, why
        if spent <= budget - 0.01:
            return plan, None, None
        budget = spent + 0.08
    return None, "early", "tính toán chậm hơn dự kiến, thử lại"


def mark_plan_failure(snap, status, why):
    tr = track_by_id(snap["id"])
    if status == "early":
        if tr is not None:
            tr["retry_at"] = time.perf_counter() + Config_ck.EARLY_RETRY_S
        return
    print(f"[AUTO] Bỏ qua {snap['name']}#{snap['id']}: {why}")
    if tr is not None:
        tr["bad"] = True
    log_attempt(snap, bad=True)


# ================= LUỒNG THỰC HIỆN GẮP - THẢ =================
def pick_worker(ser, cands):
    """Chạy trong thread riêng: thử từng ứng viên, lập được kế hoạch thì gửi chuỗi chạy."""
    S["busy"] = True
    launched = False
    had_error = False
    try:
        try:
            ser.write(
                f"V,{Config_ck.SPEED_ARM_DEG_S:.1f},{Config_ck.SPEED_GRIP_DEG_S:.1f}\n"
                f"L,{Config_ck.ARM_MAX_ACCEL:.1f},{Config_ck.GRIP_MAX_ACCEL:.1f}\n".encode()
            )
            time.sleep(0.02)
        except Exception as e:
            print(f"[LỖI SERIAL] {e}")
            had_error = True
            return

        if S["arm_q"] is None:
            q = query_pose(ser)
            if q is None:
                print("[LỖI] Không đọc được góc hiện tại của tay (lệnh '?').")
                had_error = True
                return
            S["arm_q"] = q

        for snap in cands:
            if S["abort"].is_set():
                return
            plan, status, why = plan_in_time(snap)
            if plan is None:
                mark_plan_failure(snap, status, why)
                continue

            tag = f"{snap['name']}#{snap['id']}"
            launched = True
            had_error = True
            log_attempt(snap)
            S["plan_px"], S["plan_t"] = plan["px"], time.perf_counter()
            S["arm_q"] = None
            print(
                f"[PLAN] {tag}: v={plan['speed']:.1f}mm/s | trên vật ({plan['p_pre'][0]:.0f},{plan['p_pre'][1]:.0f}) "
                f"-> gặp ({plan['p_pick'][0]:.0f},{plan['p_pick'][1]:.0f})mm sau {plan['t_pick']:.2f}s | "
                f"D1={plan['D1']:.2f}s D2={plan['D2']:.2f}s | cả chuỗi {plan['total']:.1f}s | "
                f"trễ={S['latency'] * 1000:.0f}ms"
            )

            ok = send_chain(ser, plan["lines"], plan["total"] + Config_ck.CHAIN_TIMEOUT_MARGIN_S, plan["t_send"])

            if not ok:
                if not S["abort"].is_set():
                    try:
                        ser.write(b"S\n")
                    except Exception:
                        pass
                    S["belt_on"] = False
                    print("Dừng chuỗi gắp - thả (tay giữ nguyên vị trí, băng chuyền dừng).")
                return
            S["arm_q"] = list(Config_ck.HOME_ANGLES) + [Config_ck.GRIP_OPEN_DEG]
            had_error = False
            S["fails"] = 0
            print(f"[{tag}] hoàn tất")
            return
    except Exception as e:
        print(f"[LỖI WORKER] {e!r}")
        had_error = True
    finally:
        if had_error:
            if S["abort"].is_set():
                S["fails"] = 0
            else:
                S["fails"] += 1
                if S["fails"] >= Config_ck.MAX_CONSEC_FAIL and S["auto"]:
                    S["auto"] = False
                    print(
                        f"[CẢNH BÁO] Lỗi {S['fails']} lần liên tiếp -> TẮT chế độ AUTO. "
                        "Kiểm tra nguồn/dây rồi bấm 'a' để bật lại."
                    )
            time.sleep(1.5)
        if launched or had_error:
            S["last_done"] = time.perf_counter()
        S["busy"] = False


def launch_worker(ser, cands):
    S["abort"].clear()
    S["busy"] = True
    threading.Thread(target=pick_worker, args=(ser, cands), daemon=True).start()


def collect_candidates(now):
    """Danh sách vật đủ điều kiện gắp, ưu tiên vật đã trôi xa nhất theo chiều băng chuyền."""
    vx, vy = belt_vec()
    dx, dy = dir_unit()
    out = []
    for tr in S["tracks"]:
        if tr["bad"] or tr["retry_at"] > now:
            continue
        if not track_ready(tr, now) or in_place_zone(tr["x"], tr["y"]):
            continue
        x0, y0, t_obs = track_position(tr, vx, vy)
        e = log_find(tr["name"], x0, y0, t_obs, vx, vy)
        if e is not None:
            if e["bad"]:
                tr["bad"] = True
                continue
            if e["attempts"] >= Config_ck.MAX_PICK_ATTEMPTS:
                print(f"[AUTO] Bỏ qua {tr['name']}#{tr['id']}: đã gắp {e['attempts']} lần mà vật vẫn còn đó.")
                e["bad"] = True
                tr["bad"] = True
                continue
        out.append({"id": tr["id"], "name": tr["name"], "x0": x0, "y0": y0, "t_obs": t_obs, "vx": vx, "vy": vy})
    sgn = 1.0 if S["belt_speed"] >= 0 else -1.0
    out.sort(key=lambda c: -sgn * (c["x0"] * dx + c["y0"] * dy))
    return out


def try_auto_pick(ser, now):
    if ser is None or not S["auto"] or S["busy"]:
        return
    if now - S["last_done"] < Config_ck.POST_PICK_COOLDOWN_S:
        return
    cands = collect_candidates(now)
    if cands:
        launch_worker(ser, cands)


def start_pick_and_place(ser):
    """Phím 'm': gắp thủ công một vật đủ điều kiện."""
    if ser is None:
        print("Chưa có kết nối serial (đặt SERIAL_PORT trong Config_ck.py).")
        return
    if S["busy"]:
        print("Robot đang bận.")
        return
    cands = collect_candidates(time.perf_counter())
    if not cands:
        print(
            f"Chưa có vật nào sẵn sàng (cần theo dõi ổn định ~{Config_ck.TRACK_MIN_SPAN_S:.1f}s "
            "và chuyển động đúng như băng chuyền)."
        )
        return
    launch_worker(ser, cands)
