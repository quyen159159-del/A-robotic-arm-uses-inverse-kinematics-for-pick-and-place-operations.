"""
Bộ lập quỹ đạo mượt (minimum-jerk) và hàng đợi 16 đoạn lệnh J cho 5 servo tay + 1 servo kẹp.
Công thức thời gian tối thiểu khớp hoàn toàn với PC (ckv3 / planner.py).
"""
import math
import time
import config


class ArmMotion:
    def __init__(self, pca):
        self.pca = pca
        self.speed_arm = config.DEFAULT_SPEED_ARM
        self.speed_grip = config.DEFAULT_SPEED_GRIP
        self.max_accel_arm = config.DEFAULT_MAX_ACCEL_ARM
        self.max_accel_grip = config.DEFAULT_MAX_ACCEL_GRIP

        self.cur_angle = list(config.HOME_ANGLES)
        self.tgt_angle = list(config.HOME_ANGLES)
        self.start_angle = list(config.HOME_ANGLES)

        self.moving = False
        self.move_dur = 0.0
        self.move_start = 0
        self.last_update = 0

        # Hàng đợi vòng (ring buffer) chứa tối đa QMAX đoạn lệnh J
        self.seg_q = [None] * config.QMAX
        self.q_head = 0
        self.q_count = 0
        self.q_active = False

    def angle_to_us(self, i, angle):
        if angle < 0.0:
            angle = 0.0
        elif angle > 180.0:
            angle = 180.0
        min_us = config.SERVO_MIN_US[i]
        max_us = config.SERVO_MAX_US[i]
        return int(min_us + (max_us - min_us) * angle / 180.0)

    def write_servo(self, i, angle):
        self.pca.write_microseconds(config.SERVO_PINS[i], self.angle_to_us(i, angle))

    def rewrite_all_servos(self):
        for i in range(config.NUM_SERVO):
            self.write_servo(i, self.cur_angle[i])

    def min_duration_ms(self, from_angles, to_angles):
        """Thời gian tối thiểu (ms) theo giới hạn tốc độ và gia tốc đỉnh minimum-jerk."""
        dur = 0.0
        for i in range(config.NUM_SERVO):
            d = abs(to_angles[i] - from_angles[i])
            if d < 0.05:
                continue
            sp = self.speed_grip if i == config.GRIP else self.speed_arm
            accel = self.max_accel_grip if i == config.GRIP else self.max_accel_arm

            t_vel = (d / sp) * 1000.0
            t_acc = math.sqrt((5.7735 * d) / accel) * 1000.0
            t = t_vel if t_vel > t_acc else t_acc
            if t > dur:
                dur = t
        return dur

    def begin_move(self, tgt, req_ms, floor_ms, start_at):
        for i in range(config.NUM_SERVO):
            self.start_angle[i] = self.cur_angle[i]
            self.tgt_angle[i] = tgt[i]

        dur = self.min_duration_ms(self.start_angle, self.tgt_angle)
        if dur < req_ms:
            dur = req_ms
        if dur < floor_ms:
            dur = floor_ms

        self.move_dur = dur
        self.move_start = start_at
        self.last_update = time.ticks_add(start_at, -config.UPDATE_MS)
        self.moving = True

    def start_move(self):
        """Dùng cho lệnh A/O/C/H sau khi đã cập nhật tgt_angle."""
        if self.min_duration_ms(self.cur_angle, self.tgt_angle) < 1.0:
            self.moving = False
            print("DONE")
            return
        self.begin_move(self.tgt_angle, 0.0, config.MIN_MOVE_MS, time.ticks_ms())

    def enqueue_segment(self, tgt_6, dur_ms):
        """Đưa một đoạn J vào hàng đợi. Trả về False nếu hàng đợi đầy."""
        if self.q_count >= config.QMAX:
            return False
        idx = (self.q_head + self.q_count) % config.QMAX
        self.seg_q[idx] = (list(tgt_6), dur_ms)
        self.q_count += 1
        self.q_active = True
        return True

    def start_next_seg(self, start_at):
        tgt, dur_ms = self.seg_q[self.q_head]
        self.seg_q[self.q_head] = None
        self.q_head = (self.q_head + 1) % config.QMAX
        self.q_count -= 1
        self.begin_move(tgt, dur_ms, 1.0, start_at)

    def emergency_stop(self):
        for i in range(config.NUM_SERVO):
            self.tgt_angle[i] = self.cur_angle[i]
        self.moving = False
        self.q_head = 0
        self.q_count = 0
        self.q_active = False

    def get_angles_str(self):
        return ",".join("{:.1f}".format(a) for a in self.cur_angle)

    def update(self):
        if not self.moving:
            return
        now = time.ticks_ms()
        if time.ticks_diff(now, self.last_update) < config.UPDATE_MS:
            return
        self.last_update = now

        elapsed = time.ticks_diff(now, self.move_start)
        t = elapsed / self.move_dur if self.move_dur > 0.0 else 1.0
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0

        # Đường cong minimum-jerk bậc 5: s(t) = 10t^3 - 15t^4 + 6t^5
        s = t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)

        for i in range(config.NUM_SERVO):
            a = self.start_angle[i] + (self.tgt_angle[i] - self.start_angle[i]) * s
            if abs(a - self.cur_angle[i]) > 0.001:
                self.cur_angle[i] = a
                self.write_servo(i, a)

        if t >= 1.0:
            if self.q_count > 0:
                next_start = time.ticks_add(self.move_start, int(self.move_dur + 0.5))
                self.start_next_seg(next_start)
                self.last_update = now
            else:
                self.moving = False
                self.q_active = False
                print("DONE")
