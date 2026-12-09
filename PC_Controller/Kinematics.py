"""
Chuyển đổi hệ toạ độ Vision <-> Robot, động học thuận (FK) và động học nghịch (IK) 5 bậc tự do.
"""
import math
import numpy as np
from scipy.optimize import minimize

import Config_ck
from State import S


def vision_to_robot_cm(x_mm, y_mm):
    """Đổi (X, Y) mm của vision sang (X, Y) cm trong hệ toạ độ gốc robot."""
    dx = x_mm - Config_ck.ROBOT_BASE_IN_VISION_MM[0]
    dy = y_mm - Config_ck.ROBOT_BASE_IN_VISION_MM[1]
    t = math.radians(Config_ck.ROT_DEG)
    xr = math.cos(t) * dx - math.sin(t) * dy
    yr = math.sin(t) * dx + math.cos(t) * dy
    return xr / 10.0, yr / 10.0


def robot_cm_to_vision_mm(xr_cm, yr_cm):
    """Ngược lại của vision_to_robot_cm: (X, Y) cm hệ robot -> (X, Y) mm hệ vision."""
    t = math.radians(Config_ck.ROT_DEG)
    xr, yr = xr_cm * 10.0, yr_cm * 10.0
    dx = math.cos(t) * xr + math.sin(t) * yr
    dy = -math.sin(t) * xr + math.cos(t) * yr
    return dx + Config_ck.ROBOT_BASE_IN_VISION_MM[0], dy + Config_ck.ROBOT_BASE_IN_VISION_MM[1]


def in_place_zone(x_mm, y_mm):
    """True nếu vị trí (mm, hệ vision) nằm gần điểm thả -> tránh gắp lại vật vừa thả."""
    if Config_ck.PLACE_EXCLUDE_MM <= 0:
        return False
    px, py = robot_cm_to_vision_mm(Config_ck.PLACE_ROBOT_CM[0], Config_ck.PLACE_ROBOT_CM[1])
    return math.hypot(x_mm - px, y_mm - py) <= Config_ck.PLACE_EXCLUDE_MM


def forward_kinematics(s):
    """Động học thuận: 5 góc servo (độ) -> toạ độ mũi gắp (cm)."""
    theta1 = 90.0 - s[0]
    theta2 = s[1]
    theta3 = 180.0 - s[2]
    theta4 = s[3] + 90.0
    theta5 = s[4]

    dh_table = [  # [theta, d, a, alpha]
        [theta1, 13.5, 1.2, 90.0],
        [theta2, 0.0, 12.0, 0.0],
        [theta3, -1.0, 0.0, 90.0],
        [theta4, 12.0, 0.0, 90.0],
        [theta5, 1.5, 13.0, 0.0],
    ]

    T = np.eye(4)
    for th_deg, d, a, alf_deg in dh_table:
        th, alf = np.radians(th_deg), np.radians(alf_deg)
        ct, st, ca, sa = np.cos(th), np.sin(th), np.cos(alf), np.sin(alf)
        A = np.array([
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ])
        T = T @ A
    return np.array([T[0, 3], -T[1, 3], T[2, 3]])


def calc_ik_error(q, x_t, y_t, z_t):
    return float(np.linalg.norm(forward_kinematics(q) - np.array([x_t, y_t, z_t])))


def solve_ik(x_t, y_t, z_t, fix_roll_90=True, seed=None):
    """Trả về (5 góc servo, toạ độ đạt được, sai số cm)."""
    s1_guess = np.clip(90.0 - np.degrees(np.arctan2(-y_t, x_t)), 0.0, 180.0)
    initial_guesses = [
        [s1_guess, 120.0, 120.0, 90.0, 90.0],
        [s1_guess, 90.0, 90.0, 90.0, 90.0],
        [s1_guess, 150.0, 140.0, 90.0, 120.0],
    ]

    if seed is not None:
        initial_guesses.insert(0, [float(v) for v in seed])

    bounds = list(Config_ck.SERVO_BOUNDS)
    if fix_roll_90:
        bounds[3] = (90.0, 90.0)

    constraints = [{"type": "eq", "fun": lambda q: q[4] - (q[2] - q[1]) + 90}]

    best_angles, best_error = None, float("inf")
    for guess in initial_guesses:
        res = minimize(
            calc_ik_error,
            x0=guess,
            args=(x_t, y_t, z_t),
            method="SLSQP",
            bounds=bounds,
            constraints=constraints,
            options={"ftol": 1e-8, "maxiter": 500},
        )
        if res.fun < best_error:
            best_error, best_angles = res.fun, res.x
        if best_error < 1e-4 or (seed is not None and best_error < 0.05):
            break

    if best_angles is None:
        return np.array(initial_guesses[0], dtype=float), np.zeros(3), float("inf")

    best_angles = np.clip(best_angles, [b[0] for b in bounds], [b[1] for b in bounds])
    best_error = calc_ik_error(best_angles, x_t, y_t, z_t)
    return best_angles, forward_kinematics(best_angles), best_error


def ik_point(label, x, y, z, seed):
    """IK một điểm (cm, hệ robot). Trả về (5 góc, None) hoặc (None, lý do)."""
    a, _, err = solve_ik(x, y, z, Config_ck.LOCK_ROLL, seed)
    if not np.isfinite(err) or err > 0.5:
        return None, f"điểm '{label}' ({x:.1f},{y:.1f},{z:.1f})cm ngoài tầm với (sai số {err:.2f} cm)"
    a = [float(v) for v in a]
    if abs(a[4] - (a[2] - a[1]) + 90.0) > Config_ck.IK_CONSTRAINT_TOL_DEG:
        return None, f"điểm '{label}' không giữ được đầu kẹp thẳng (nghiệm IK không thoả ràng buộc)"
    return a, None


def get_place_poses():
    """IK của 3 điểm thả (trên điểm thả, thả, lên sau thả). Cố định nên chỉ tính một lần."""
    if S["place_cache"] is not None:
        return S["place_cache"], None
    px, py, pz = Config_ck.PLACE_ROBOT_CM
    seed, out = list(Config_ck.HOME_ANGLES), []
    for label, z in (("tren_diem_tha", pz + Config_ck.LIFT_CM), ("tha", pz), ("len_sau_tha", pz + Config_ck.LIFT_CM)):
        q, why = ik_point(label, px, py, z, seed)
        if q is None:
            return None, why
        out.append(q)
        seed = q
    S["place_cache"] = out
    return out, None


def report_servo_angles(dets):
    """Tính và in góc servo cho tất cả vật đang thấy trong ROI."""
    valid = []
    if not dets:
        print("Không có vật nào trong ROI.")
        return valid
    for name, _, _, x, y, ang in dets:
        xr, yr = vision_to_robot_cm(x, y)
        servo, _, err = solve_ik(xr, yr, Config_ck.Z_PICK_CM, Config_ck.LOCK_ROLL)
        angles = ", ".join(f"S{i}={int(round(a))}" for i, a in enumerate(servo, 1))
        ok = err <= 0.5
        print(
            f"{name}: vision({x:.1f},{y:.1f})mm, goc vat {ang:.0f} -> "
            f"robot({xr:.1f},{yr:.1f},{Config_ck.Z_PICK_CM:.1f})cm | {angles} | sai so IK {err:.3f}cm "
            f"[{'OK' if ok else 'NGOAI TAM VOI'}]"
        )
        if ok:
            valid.append((name, [float(a) for a in servo]))
    return valid
