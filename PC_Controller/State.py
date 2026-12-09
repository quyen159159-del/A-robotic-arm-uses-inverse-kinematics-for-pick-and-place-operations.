"""
Trạng thái dùng chung giữa các module trên PC (hiệu chuẩn, băng chuyền, theo dõi vật, worker gắp).
"""
import threading
import Config_ck

S = {
    "calibrating": True,
    "pts": [],
    "H": None,
    "H_inv": None,
    "roi": None,
    "mask": None,
    "click": "",
    "dets": [],
    "busy": False,
    "auto": Config_ck.AUTO_PICK_DEFAULT,
    "tracks": [],
    "last_done": 0.0,
    "abort": threading.Event(),
    "pick_log": [],
    "fails": 0,
    "tune": False,
    "samples": [],
    "hsv_full": None,
    "tune_txt": "",
    # băng chuyền & dự đoán
    "next_id": 1,
    "belt_on": False,
    "belt_speed": Config_ck.CONVEYOR_SPEED_MM_S,
    "belt_valid": False,
    "latency": Config_ck.LATENCY_S,
    "arm_q": None,
    "place_cache": None,
    "plan_px": None,
    "plan_t": 0.0,
    "hint_t": 0.0,
}
