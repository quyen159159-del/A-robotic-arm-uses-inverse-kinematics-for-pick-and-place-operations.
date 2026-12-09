"""
Toàn bộ cấu hình cho chương trình điều khiển trên PC (Vision, Robot, Băng chuyền, Kế hoạch gắp).
"""
import numpy as np

# ================= CAMERA & HIỆU CHUẨN =================
CAMERA_SOURCE = 2
MIN_AREA = 150          # pixel
CALIB_FILE = "calib.json"

# Kích thước thật của khung ROI (mm), đo bằng thước giữa các dấu trên bàn/băng chuyền
ROI_W_MM = 500.0        # chiều ngang trong ảnh (P1 -> P2)
ROI_H_MM = 500.0        # chiều dọc trong ảnh (P1 -> P4)

# Hệ toạ độ: gốc O ở TÂM khung ROI, +X hướng xuống ảnh, +Y hướng sang phải ảnh.
CALIB_MM = np.float32([
    [-ROI_H_MM / 2, -ROI_W_MM / 2],
    [-ROI_H_MM / 2, +ROI_W_MM / 2],
    [+ROI_H_MM / 2, +ROI_W_MM / 2],
    [+ROI_H_MM / 2, -ROI_W_MM / 2],
    [0.0, 0.0],
])
CALIB_NAMES = ["P1 tren-trai", "P2 tren-phai", "P3 duoi-phai", "P4 duoi-trai", "O tam khung"]

# ================= CHUYỂN HỆ TOẠ ĐỘ VISION (mm) -> ROBOT (cm) =================
ROBOT_BASE_IN_VISION_MM = (-250.0, 0.0)   # vị trí tâm đế robot trong hệ vision (mm)
ROT_DEG = 0.0                             # góc xoay hệ vision so với hệ robot (độ)
Z_PICK_CM = 0.0                           # độ cao điểm gắp trong hệ robot (cm)
SERVO_BOUNDS = [(0, 180)] * 5             # giới hạn góc 5 servo (độ)

# ================= SERIAL (ESP32 MicroPython) =================
SERIAL_PORT = "COM4"                      # None = chỉ tính góc, không gửi sang ESP32
SERIAL_BAUD = 115200
CHAIN_LINE_PACE_S = 0.005                 # giãn cách nhẹ giữa các dòng J2..J11 để tránh tràn RX buffer MicroPython

# ================= GẮP - THẢ & CHUYỂN ĐỘNG =================
LOCK_ROLL = True                          # True = khoá servo 4 (roll) ở 90 độ
LIFT_CM = 0.0                             # nâng cao hơn điểm gắp/thả (cm)
PLACE_ROBOT_CM = (17.0, 15.0, 2.0)         # vị trí thả (X, Y, Z cm) - nằm NGOÀI băng chuyền

# Thông số đồng bộ với ESP32 (PC gửi lệnh V và L trước mỗi lần gắp)
SPEED_ARM_DEG_S = 180.0
SPEED_GRIP_DEG_S = 300.0
ARM_MAX_ACCEL = 300.0
GRIP_MAX_ACCEL = 2000.0

GRIP_OPEN_DEG = 90.0                      # = GRIP_OPEN_ANGLE trong ESP32/config.py
GRIP_CLOSE_DEG = 5.0                      # = GRIP_CLOSE_ANGLE trong ESP32/config.py
GRIP_APPROACH_DEG = 60.0
HOME_ANGLES = (160.0, 65.0, 155.0, 90.0, 0.0)
GRIP_WAIT_S = 0.25
MIN_SEG_S = 0.1
MAX_JUMP_DEG = 180.0
CHAIN_TIMEOUT_MARGIN_S = 8.0

# ================= BĂNG CHUYỀN =================
CONVEYOR_PWM = 65                         # 0..255 gửi lệnh B
CONVEYOR_DIR_VISION = (0.0, -1.0)         # hướng chạy băng chuyền trong hệ vision
CONVEYOR_SPEED_MM_S = 40.0                # tốc độ danh định ban đầu (mm/s)
CONVEYOR_AUTOSTART = False
BELT_SPEED_ALPHA = 0.10
BELT_SPEED_TOL_MM_S = 15.0
BELT_LATERAL_TOL_MM_S = 12.0
STATIC_SPEED_MM_S = 3.0

# ================= DỰ ĐOÁN ĐIỂM GẶP (PHƯƠNG ÁN B) =================
LATENCY_S = 0.1                           # tổng độ trễ camera + serial (giây), chỉnh bằng [ và ]
LATENCY_STEP_S = 0.01
PICK_LEAD_FRAC = 0.5
PLAN_BUDGET_S = 0.15
PLAN_MAX_ITER = 6
PLAN_CONVERGE_S = 0.015
EARLY_RETRY_S = 0.3
ROI_MARGIN_MM = 20.0
PLAN_MARK_S = 4.0

# ================= THEO DÕI VẬT & AN TOÀN =================
TRACK_MATCH_MM = 25.0
TRACK_EXPIRE_S = 0.4
HISTORY_S = 1.0
POS_AVG_S = 0.5
TRACK_MIN_FRAMES = 6
TRACK_MIN_SPAN_S = 0.35
TRACK_FRESH_S = 0.15
POST_PICK_COOLDOWN_S = 0.3

AUTO_PICK_DEFAULT = False

MAX_PICK_ATTEMPTS = 2
LOG_MATCH_MM = 30.0
PICK_LOG_TTL_S = 20.0
PLACE_EXCLUDE_MM = 50.0
MAX_AREA_FRAC = 0.10
CAMERA_STALE_S = 1.0
MAX_CONSEC_FAIL = 2
IK_CONSTRAINT_TOL_DEG = 1.0

# ================= NGƯỠNG MÀU HSV =================
TUNE_WINDOW = "Mask (mau duoc nhan)"

# tên: (danh sách khoảng HSV, màu vẽ BGR)
COLORS = {
    "RED": ([((0, 80, 60), (12, 255, 255)), ((160, 80, 60), (179, 255, 255))], (0, 0, 255)),
    "GREEN": ([((40, 50, 60), (88, 255, 255))], (0, 255, 0)),
    "BLUE": ([((89, 60, 90), (144, 255, 255))], (255, 0, 0)),
}
