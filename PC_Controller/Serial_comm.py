"""
Giao tiếp Serial giữa PC và ESP32 (MicroPython).
"""
import time

try:
    import serial          # pip install pyserial
except ImportError:
    serial = None

import Config_ck
from State import S


def open_serial():
    if not Config_ck.SERIAL_PORT:
        print("SERIAL_PORT = None: chỉ tính góc, không gửi sang ESP32.")
        return None
    if serial is None:
        print("Chưa cài pyserial: pip install pyserial")
        return None
    try:
        ser = serial.Serial(Config_ck.SERIAL_PORT, Config_ck.SERIAL_BAUD, timeout=0.5)
    except Exception as e:
        print("Không mở được cổng serial (nhớ đóng Thonny trước khi chạy PC):", e)
        return None
    time.sleep(2.0)        # ESP32 có thể tự reset khi mở cổng COM
    ser.reset_input_buffer()
    print(f"Đã mở {Config_ck.SERIAL_PORT}")
    return ser


def send_cmd(ser, cmd):
    if ser is None:
        print("Chưa có kết nối serial.")
        return
    try:
        ser.write((cmd + "\n").encode())
        time.sleep(0.05)
        while ser.in_waiting:
            print("ESP32:", ser.readline().decode(errors="ignore").strip())
    except Exception as e:
        print(f"[LỖI SERIAL] {e}")


def set_belt(ser, on):
    """Bật/tắt băng chuyền (lệnh B của ESP32) và đặt lại bộ ước lượng tốc độ."""
    S["belt_on"] = on
    S["belt_valid"] = not on
    S["belt_speed"] = Config_ck.CONVEYOR_SPEED_MM_S if on else 0.0
    if ser is None:
        print("Chưa có kết nối serial: không điều khiển được băng chuyền.")
        return
    send_cmd(ser, f"B,{Config_ck.CONVEYOR_PWM}" if on else "B,0")
    print(f"Băng chuyền: {'BẬT' if on else 'TẮT'}")


def emergency_stop(ser):
    """Dừng NGAY: huỷ chuỗi gắp - thả đang chạy, tắt AUTO, bảo ESP32 dừng tay và băng chuyền."""
    S["abort"].set()
    S["auto"] = False
    S["belt_on"] = False
    S["arm_q"] = None
    print("!!! DỪNG KHẨN CẤP - tay + băng chuyền dừng, AUTO đã TẮT (bấm 'a' để bật lại)")
    if ser is None:
        return
    try:
        ser.write(b"S\n")
    except Exception as e:
        print(f"[LỖI SERIAL] không gửi được lệnh dừng: {e}")


def _wait_done(ser, timeout):
    """Đọc phản hồi của ESP32 cho tới khi thấy DONE (True) hoặc lỗi / dừng / hết giờ (False)."""
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout:
        if not ser.is_open:
            return False
        if S["abort"].is_set():
            print("[DỪNG] chuỗi bị huỷ.")
            return False
        line = ser.readline().decode(errors="ignore").strip()
        if not line:
            continue
        print(f"[ESP -> PY] {line}")

        if line == "DONE":
            return True
        if line == "STOPPED":
            print("[ESP32] đã dừng theo lệnh.")
            return False
        if line.startswith("ERR"):
            print(f"[LỖI ESP32] {line}")
            return False
        if line == "READY" or "BROWNOUT" in line:
            print("[CẢNH BÁO] ESP32 vừa bị reset hoặc sụt áp!")
            return False

    print(f"[TIMEOUT] Quá {timeout:.0f}s không thấy DONE.")
    return False


def send_chain(ser, lines, timeout, t_send):
    """Gửi chuỗi lệnh J đúng thời điểm t_send, chờ ESP32 xác nhận OK từng dòng để không tràn RX buffer,
    sau đó chờ DONE ở cuối chuỗi."""
    if ser is None or not ser.is_open:
        return False
    try:
        if ser.timeout is None or ser.timeout > 0.5:
            ser.timeout = 0.5
        ser.reset_input_buffer()
        while True:
            if S["abort"].is_set():
                return False
            dt = t_send - time.perf_counter()
            if dt <= 0:
                break
            if dt > 0.005:
                time.sleep(min(dt - 0.003, 0.05))

        late = time.perf_counter() - t_send
        for idx, ln in enumerate(lines):
            if S["abort"].is_set():
                return False
            ser.write((ln + "\n").encode())
            ack_t0 = time.perf_counter()
            while time.perf_counter() - ack_t0 < 1.0:
                if S["abort"].is_set():
                    return False
                resp = ser.readline().decode(errors="ignore").strip()
                if not resp:
                    continue
                if resp == "OK":
                    break
                print(f"[ESP -> PY] {resp}")
                if resp.startswith("ERR") or resp == "STOPPED" or resp == "READY" or "BROWNOUT" in resp:
                    return False
            else:
                print(f"[TIMEOUT] ESP32 không phản hồi OK ở đoạn {idx + 1}/{len(lines)}")
                return False

        print(f"[PY -> ESP] chuỗi {len(lines)} đoạn J (gửi trễ {late * 1000:.0f} ms so với kế hoạch)")
        return _wait_done(ser, timeout)
    except Exception as e:
        print(f"[LỖI SERIAL] {e}")
        return False

def query_pose(ser):
    """Hỏi ESP32 góc hiện tại (lệnh '?'). Trả về list 6 số (5 tay + kẹp) hoặc None."""
    if ser is None or not ser.is_open:
        return None
    try:
        if ser.timeout is None or ser.timeout > 0.5:
            ser.timeout = 0.5
        ser.reset_input_buffer()
        ser.write(b"?\n")
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 1.0:
            parts = ser.readline().decode(errors="ignore").strip().split(",")
            if len(parts) == 6:
                try:
                    return [float(p) for p in parts]
                except ValueError:
                    pass
    except Exception as e:
        print(f"[LỖI SERIAL] {e}")
    return None
