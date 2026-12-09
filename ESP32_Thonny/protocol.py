"""
Xử lý giao thức Serial (USB REPL / UART0, 115200 baud) không chặn vòng lặp bằng select.poll().
Hỗ trợ đầy đủ các lệnh: A, J, O, C, H, B, V, L, S, ?
"""
import sys
import time
try:
    import uselect as select
except ImportError:
    import select

import config


class SerialProtocol:
    def __init__(self, motion, belt):
        self.motion = motion
        self.belt = belt
        self._poll = select.poll()
        self._poll.register(sys.stdin, select.POLLIN)
        self._buf = []
        self._overflow = False

    def poll_serial(self, wait_ms=0):
        """Đọc tất cả ký tự đang có trên Serial mà không làm treo vòng lặp chính."""
        if not self._poll.poll(wait_ms):
            return

        while self._poll.poll(0):
            ch = sys.stdin.read(1)
            if not ch:
                break
            if ch == "\n" or ch == "\r":
                if self._overflow:
                    print("ERR toolong")
                    self._overflow = False
                    self._buf = []
                elif self._buf:
                    line = "".join(self._buf)
                    self._buf = []
                    self.process_line(line)
            elif len(self._buf) < config.SERIAL_BUF_MAX - 1:
                self._buf.append(ch)
            else:
                self._overflow = True

    def process_line(self, line):
        cmd = line[0]
        m = self.motion

        # Đang di chuyển thì từ chối lệnh cũ A/O/C/H (tránh giật do đổi đích giữa chừng)
        if m.moving and cmd in ("A", "O", "C", "H"):
            print("ERR busy")
            return

        if cmd == "A":
            parts = line.split(",")
            if len(parts) != 6 or parts[0] != "A":
                print("ERR format")
                return
            try:
                vals = [float(parts[i]) for i in range(1, 6)]
            except ValueError:
                print("ERR format")
                return
            for i in range(5):
                if vals[i] < config.JOINT_MIN[i] or vals[i] > config.JOINT_MAX[i]:
                    print("ERR range")
                    return
            for i in range(5):
                m.tgt_angle[i] = vals[i]
            print("OK")
            m.start_move()

        elif cmd == "J":
            if m.moving and not m.q_active:
                print("ERR busy")
                return
            parts = line.split(",")
            if len(parts) != 8 or parts[0] != "J":
                print("ERR format")
                return
            try:
                vals = [float(parts[i]) for i in range(1, 8)]
            except ValueError:
                print("ERR format")
                return
            for i in range(config.NUM_SERVO):
                if vals[i] < config.JOINT_MIN[i] or vals[i] > config.JOINT_MAX[i]:
                    print("ERR range")
                    return
            dur_ms = vals[6]
            if dur_ms < 1.0 or dur_ms > 60000.0:
                print("ERR time")
                return
            if not m.enqueue_segment(vals[:6], dur_ms):
                print("ERR full")
                return
            print("OK")
            if not m.moving:
                m.start_next_seg(time.ticks_ms())

        elif cmd == "O":
            m.tgt_angle[config.GRIP] = config.GRIP_OPEN_ANGLE
            print("OK")
            m.start_move()

        elif cmd == "C":
            m.tgt_angle[config.GRIP] = config.GRIP_CLOSE_ANGLE
            print("OK")
            m.start_move()

        elif cmd == "H":
            for i in range(config.NUM_SERVO):
                m.tgt_angle[i] = config.HOME_ANGLES[i]
            print("OK")
            m.start_move()

        elif cmd == "B":
            parts = line.split(",")
            if len(parts) != 2 or parts[0] != "B":
                print("ERR belt")
                return
            try:
                pwm_val = int(parts[1])
            except ValueError:
                print("ERR belt")
                return
            if pwm_val < 0 or pwm_val > 255:
                print("ERR belt")
                return
            if pwm_val > 0:
                self.belt.run(pwm_val)
            else:
                self.belt.brake()
            print("OK")

        elif cmd == "V":
            parts = line.split(",")
            if len(parts) not in (2, 3) or parts[0] != "V":
                print("ERR speed")
                return
            try:
                a = float(parts[1])
                g = float(parts[2]) if len(parts) == 3 else None
            except ValueError:
                print("ERR speed")
                return
            if a <= 0.0 or a > 300.0:
                print("ERR speed")
                return
            if g is not None and (g <= 0.0 or g > 600.0):
                print("ERR speed")
                return
            m.speed_arm = a
            if g is not None:
                m.speed_grip = g
            print("OK")

        elif cmd == "L":
            parts = line.split(",")
            if len(parts) not in (2, 3) or parts[0] != "L":
                print("ERR accel")
                return
            try:
                a = float(parts[1])
                g = float(parts[2]) if len(parts) == 3 else None
            except ValueError:
                print("ERR accel")
                return
            if a < 10.0 or a > 5000.0:
                print("ERR accel")
                return
            if g is not None and (g < 10.0 or g > 20000.0):
                print("ERR accel")
                return
            m.max_accel_arm = a
            if g is not None:
                m.max_accel_grip = g
            print("OK")

        elif cmd == "S":
            m.emergency_stop()
            self.belt.brake()
            print("STOPPED")

        elif cmd == "?":
            print(m.get_angles_str())

        else:
            print("ERR unknown")
