"""
Cấu hình phần cứng và thông số chuyển động cho ESP32 (MicroPython).
Chuyển đổi từ file .ino gốc để nạp bằng Thonny.
"""

# ================= CẤU HÌNH I2C & PCA9685 =================
I2C_ID = 0
I2C_SDA = 21
I2C_SCL = 22
I2C_FREQ = 100000
I2C_TIMEOUT_US = 50000        # 50 ms

PCA_ADDR = 0x40
PCA_OSC_FREQ = 25000000       # 25 MHz
PWM_FREQ = 50.0               # 50 Hz cho servo

# ================= CẤU HÌNH SERVO =================
NUM_SERVO = 6                 # 5 servo tay (S1..S5) + 1 servo kẹp
GRIP = 5                      # chỉ số của servo kẹp

SERVO_PINS = (0, 2, 4, 6, 8, 10)
SERVO_MIN_US = (550, 550, 550, 500, 500, 500)
SERVO_MAX_US = (2450, 2450, 2450, 2450, 2450, 2450)

GRIP_OPEN_ANGLE = 90.0
GRIP_CLOSE_ANGLE = 5.0

# Giới hạn góc an toàn cho từng servo (độ). Nên thu hẹp theo giới hạn cơ khí thật.
JOINT_MIN = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
JOINT_MAX = (180.0, 180.0, 180.0, 180.0, 180.0, 180.0)

# Tư thế HOME (gọn, né camera bên trái; đổi 20 -> 160 nếu muốn né bên phải)
HOME_ANGLES = (20.0, 65.0, 155.0, 90.0, 0.0, GRIP_OPEN_ANGLE)

# ================= CẤU HÌNH BĂNG CHUYỀN (L298N) =================
PIN_IN1 = 25
PIN_IN2 = 26
PIN_ENA = 27
BELT_PWM_FREQ = 1000          # Hz
BELT_BRAKE_MS = 100           # thời gian phanh hãm động cơ (ms)

# Đá khởi động thắng ma sát tĩnh khi chạy ở PWM thấp
BELT_KICK_PWM = 230           # PWM lúc đá (0..255)
BELT_KICK_MS = 300            # thời gian đá (ms)
BELT_KICK_BELOW = 150         # chỉ đá khi PWM yêu cầu thấp hơn mức này

# ================= CẤU HÌNH CHUYỂN ĐỘNG =================
DEFAULT_SPEED_ARM = 45.0      # độ/giây (trung bình) cho 5 servo tay
DEFAULT_SPEED_GRIP = 90.0     # độ/giây (trung bình) cho kẹp

DEFAULT_MAX_ACCEL_ARM = 90.0  # độ/giây^2, đổi được bằng lệnh L
DEFAULT_MAX_ACCEL_GRIP = 400.0

MIN_MOVE_MS = 180.0           # thời gian tối thiểu của một chuyển động A/O/C/H
UPDATE_MS = 20                # 20ms = khớp chu kỳ 50Hz của PCA9685
QMAX = 16                     # số đoạn J tối đa trong hàng đợi

# ================= GIAO TIẾP SERIAL & GIÁM SÁT =================
SERIAL_BUF_MAX = 80           # độ dài dòng lệnh tối đa
PCA_CHECK_INTERVAL_MS = 100   # chu kỳ kiểm tra thanh ghi MODE1 của PCA9685
