"""장비 없이 시험하는 가상 신호. 크랭크가 일정 속도로 돌고, 판이 전진 끝 근처에서 시료를 누른다."""
import random
import time

from bs105 import BS105Indicator
from checks import slider_x


class World:
    def __init__(self, peak_N, contact_mm=2.0):
        self.peak, self.t0, self.rpm = peak_N, None, 0.0
        self.x0 = slider_x(0) - contact_mm * 1e-3

    def deg(self):
        """시작 위치 90도 (판이 물러난 쪽) 에서 누적한 실제 크랭크각."""
        return 90.0 + (0 if self.t0 is None else (time.perf_counter() - self.t0) * self.rpm * 6)

    def force(self):
        s = max(0.0, slider_x(self.deg()) - self.x0) / (slider_x(0) - self.x0)
        return self.peak * s ** 1.5


class FakeSerial:
    """BS-105 가 보내는 바이트를 50 Hz 로 만든다. bad: 프레임이 깨질 확률."""
    def __init__(self, world, scale, bad=0.0, hz=50.0):
        self.w, self.scale, self.bad, self.dt = world, scale, bad, 1 / hz
        self.next = time.perf_counter()

    def read_until(self, _):
        self.next += self.dt
        time.sleep(max(0.0, self.next - time.perf_counter()))
        if random.random() < self.bad:
            return b"\x020+ 1#.\x03"
        return f"\x020+{self.w.force() / self.scale + 3.0:6.1f}\x03".encode()     # 3.0 = 영점 어긋남

    def reset_input_buffer(self):
        self.next = time.perf_counter()

    def close(self):
        pass


class FakeDrive:
    """32 ms 폴링, 0.01도 위치 + 0.1 RPM. jump: 위치가 튈 확률 (실측에서 본 현상)."""
    def __init__(self, world, jump=0.05):
        self.w, self.jump, self.ser, self.enabled, self.disabled = world, jump, self, False, 0

    def feedback(self):
        time.sleep(0.016)                       # 요청 전송
        pos = (self.w.deg() - 90.0) % 655.36
        if random.random() < self.jump:
            pos = (pos + random.uniform(-60, 60)) % 655.36
        time.sleep(0.016)                       # 응답 수신
        return "CW", round(pos, 2), round(self.w.rpm, 1), 0.5

    def enable(self):
        self.enabled = True

    def run(self, rpm_x10, direction=1, reach_s=1.0):
        self.w.rpm, self.w.t0 = rpm_x10 / 10, time.perf_counter()

    def disable(self):
        self.enabled, self.disabled = False, self.disabled + 1

    def close(self):
        pass


def make_sim(peak_N=600.0, scale=1.0, bad=0.01, jump=0.05):
    w = World(peak_N)
    return BS105Indicator(ser=FakeSerial(w, scale, bad)), FakeDrive(w, jump)
