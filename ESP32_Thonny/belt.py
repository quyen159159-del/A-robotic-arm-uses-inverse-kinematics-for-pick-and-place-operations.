"""
Điều khiển băng chuyền DC qua mạch cầu H L298N (không chặn vòng lặp).
Hỗ trợ đá khởi động (kick-start) ở PWM thấp và phanh hãm động cơ chủ động.
"""
import time
from machine import Pin, PWM
import config


class BeltController:
    def __init__(self):
        self.in1 = Pin(config.PIN_IN1, Pin.OUT)
        self.in2 = Pin(config.PIN_IN2, Pin.OUT)
        self.ena = PWM(Pin(config.PIN_ENA), freq=config.BELT_PWM_FREQ)
        self._use_u16 = hasattr(self.ena, "duty_u16")

        self.running = False
        self.braking = False
        self.brake_until = 0

        self.target_duty = 0
        self.kicking = False
        self.kick_until = 0

        self.coast()

    def _write_duty(self, duty_8bit):
        if duty_8bit < 0:
            duty_8bit = 0
        elif duty_8bit > 255:
            duty_8bit = 255
        if self._use_u16:
            self.ena.duty_u16((duty_8bit * 65535) // 255)
        else:
            self.ena.duty((duty_8bit * 1023) // 255)

    def coast(self):
        """Ngắt lực hoàn toàn (trôi tự do)."""
        self.in1.value(0)
        self.in2.value(0)
        self._write_duty(0)
        self.running = False
        self.braking = False
        self.kicking = False

    def run(self, duty):
        """Chạy băng chuyền với PWM 1..255 (có đá khởi động nếu PWM thấp)."""
        self.in1.value(1)
        self.in2.value(0)
        was_running = self.running
        self.target_duty = duty

        if (not was_running) and (duty < config.BELT_KICK_BELOW):
            self._write_duty(config.BELT_KICK_PWM)
            self.kicking = True
            self.kick_until = time.ticks_add(time.ticks_ms(), config.BELT_KICK_MS)
        elif not self.kicking:
            self._write_duty(duty)

        self.running = True
        self.braking = False

    def brake(self):
        """Phanh hãm động cơ rồi tự nhả sau BELT_BRAKE_MS."""
        if not self.running:
            self.coast()
            return
        self.in1.value(1)
        self.in2.value(1)
        self._write_duty(255)
        self.running = False
        self.braking = True
        self.kicking = False
        self.brake_until = time.ticks_add(time.ticks_ms(), config.BELT_BRAKE_MS)

    def update(self):
        now = time.ticks_ms()
        if self.kicking and time.ticks_diff(now, self.kick_until) >= 0:
            self.kicking = False
            if self.running:
                self._write_duty(self.target_duty)
        if self.braking and time.ticks_diff(now, self.brake_until) >= 0:
            self.coast()
