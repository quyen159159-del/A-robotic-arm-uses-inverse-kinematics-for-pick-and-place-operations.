"""
Driver PCA9685 cho MicroPython trên ESP32 kèm cơ chế tự phục hồi bus I2C (9 xung clock)
và tự khởi tạo lại chip khi phát hiện nhiễu/treo trên thanh ghi MODE1.
"""
import time
from machine import I2C, Pin
import config


_REG_MODE1 = 0x00
_REG_LED0_ON_L = 0x06
_REG_PRESCALE = 0xFE

_MODE1_RESTART = 0x80
_MODE1_AI = 0x20
_MODE1_SLEEP = 0x10


class PCA9685:
    def __init__(self):
        self.addr = config.PCA_ADDR
        self.osc_freq = config.PCA_OSC_FREQ
        self.freq = config.PWM_FREQ
        self.prescale = 121
        self._us_per_tick = 4.88
        self._buf1 = bytearray(1)
        self._buf4 = bytearray(4)
        self._last_check = time.ticks_ms()
        self._error_events = 0
        self.i2c = self._create_i2c()

    def _create_i2c(self):
        try:
            return I2C(
                config.I2C_ID,
                scl=Pin(config.I2C_SCL),
                sda=Pin(config.I2C_SDA),
                freq=config.I2C_FREQ,
                timeout=config.I2C_TIMEOUT_US,
            )
        except TypeError:
            # Một số bản firmware MicroPython không hỗ trợ tham số timeout
            return I2C(
                config.I2C_ID,
                scl=Pin(config.I2C_SCL),
                sda=Pin(config.I2C_SDA),
                freq=config.I2C_FREQ,
            )

    def _write_u8(self, reg, val):
        self._buf1[0] = val & 0xFF
        self.i2c.writeto_mem(self.addr, reg, self._buf1)

    def read_mode1(self):
        try:
            self.i2c.readfrom_mem_into(self.addr, _REG_MODE1, self._buf1)
            return self._buf1[0]
        except OSError:
            return -1

    def soft_reset(self):
        try:
            self.i2c.writeto(0x00, b"\x06")
        except OSError:
            pass
        time.sleep_ms(10)

    def recover_i2c_bus(self):
        """Phát 9 xung clock trên SCL để giải phóng PCA9685 nếu bị nhiễu kéo kẹt dây SDA."""
        sda = Pin(config.I2C_SDA, Pin.IN, Pin.PULL_UP)
        scl = Pin(config.I2C_SCL, Pin.OUT)

        for _ in range(9):
            scl.value(0)
            time.sleep_us(10)
            scl.value(1)
            time.sleep_us(10)

        # Tạo tín hiệu STOP chuẩn I2C
        sda = Pin(config.I2C_SDA, Pin.OUT)
        sda.value(0)
        time.sleep_us(10)
        scl.value(1)
        time.sleep_us(10)
        sda.value(1)
        time.sleep_us(10)

        # Khởi động lại bus I2C
        self.i2c = self._create_i2c()

    def init(self):
        """Khởi tạo PCA9685 với tần số 50Hz và bật Auto-Increment (tương đương Adafruit library)."""
        try:
            # Đưa chip về chế độ bình thường trước
            self._write_u8(_REG_MODE1, _MODE1_RESTART)
            time.sleep_ms(10)

            old_mode = self.read_mode1()
            if old_mode < 0:
                old_mode = 0x00

            prescale_val = int(round(self.osc_freq / (4096.0 * self.freq)) - 1)
            if prescale_val < 3:
                prescale_val = 3
            elif prescale_val > 255:
                prescale_val = 255
            self.prescale = prescale_val
            self._us_per_tick = (1000000.0 * (self.prescale + 1)) / float(self.osc_freq)

            # Vào SLEEP để ghi thanh ghi PRESCALE
            new_mode = (old_mode & ~_MODE1_RESTART) | _MODE1_SLEEP
            self._write_u8(_REG_MODE1, new_mode)
            self._write_u8(_REG_PRESCALE, self.prescale)
            self._write_u8(_REG_MODE1, old_mode & ~_MODE1_SLEEP)
            time.sleep_ms(5)
            # Bật RESTART + Auto-Increment (AI) để ghi 4 byte LED liên tiếp
            self._write_u8(_REG_MODE1, (old_mode & ~_MODE1_SLEEP) | _MODE1_RESTART | _MODE1_AI)
            time.sleep_ms(10)
        except OSError:
            pass

    def set_pwm(self, channel, on_val, off_val):
        buf = self._buf4
        buf[0] = on_val & 0xFF
        buf[1] = (on_val >> 8) & 0x0F
        buf[2] = off_val & 0xFF
        buf[3] = (off_val >> 8) & 0x0F
        try:
            self.i2c.writeto_mem(self.addr, _REG_LED0_ON_L + 4 * channel, buf)
        except OSError:
            pass

    def write_microseconds(self, channel, us):
        ticks = int(us / self._us_per_tick)
        if ticks < 0:
            ticks = 0
        elif ticks > 4095:
            ticks = 4095
        self.set_pwm(channel, 0, ticks)

    def check_health(self, motion):
        """Định kỳ 100ms kiểm tra MODE1; nếu lỗi bus hoặc chip bị reset/sleep thì tự phục hồi."""
        now = time.ticks_ms()
        if time.ticks_diff(now, self._last_check) < config.PCA_CHECK_INTERVAL_MS:
            return
        self._last_check = now

        m = self.read_mode1()
        bad = (m < 0) or bool(m & 0x50)
        if not bad:
            return

        self._error_events += 1
        goc_str = ",".join(str(int(round(a))) for a in motion.cur_angle)
        mode_hex = "{:X}".format(m) if m >= 0 else "-1"
        print(
            "CANH BAO #{} t={}ms MODE1={} dang_chay={} goc={}".format(
                self._error_events,
                now,
                mode_hex,
                1 if motion.moving else 0,
                goc_str,
            )
        )

        if m < 0:
            self.recover_i2c_bus()
        self.soft_reset()
        self.init()
        motion.rewrite_all_servos()

        m_after = self.read_mode1()
        print("Sau khi khoi tao lai MODE1={}".format("{:X}".format(m_after) if m_after >= 0 else "-1"))
