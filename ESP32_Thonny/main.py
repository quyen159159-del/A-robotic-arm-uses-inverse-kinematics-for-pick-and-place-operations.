"""
Chương trình chính cho ESP32 (MicroPython - nạp toàn bộ thư mục ESP32/ bằng Thonny).
Khi cấp nguồn hoặc reset ESP32, MicroPython sẽ tự động chạy file main.py này.
"""
import machine
from belt import BeltController
from pca9685 import PCA968
from motion import ArmMotion
from protocol import SerialProtocol


def print_reset_reason():
    cause = machine.reset_cause()
    reasons = {
        getattr(machine, "PWRON_RESET", -1): "POWERON (cap dien)",
        getattr(machine, "HARD_RESET", -2): "EXT (chan EN/RST)",
        getattr(machine, "SOFT_RESET", -3): "SW (reset mem)",
        getattr(machine, "WDT_RESET", -4): "WDT (watchdog)",
        getattr(machine, "DEEPSLEEP_RESET", -5): "DEEPSLEEP",
    }
    print("Reset reason:", reasons.get(cause, "khac ({})".format(cause)))


def main():
    print_reset_reason()

    belt = BeltController()       # băng chuyền luôn khởi động ở trạng thái DỪNG
    pca = PCA9685()
    pca.init()

    motion = ArmMotion(pca)
    motion.rewrite_all_servos()   # đưa tay về tư thế HOME khi khởi động

    proto = SerialProtocol(motion, belt)
    print("READY")

    try:
        while True:
            # Đợi tối đa 1ms nếu rảnh, có byte từ PC là đánh thức xử lý ngay lập tức
            proto.poll_serial(wait_ms=1)
            motion.update()
            belt.update()
            pca.check_health(motion)
    except KeyboardInterrupt:
        # Nhấn Stop (Ctrl+C) trong Thonny sẽ dừng an toàn băng chuyền để tiện nạp code mới
        belt.coast()
        print("STOPPED (Thonny interrupt)")


if __name__ == "__main__":
    main()
