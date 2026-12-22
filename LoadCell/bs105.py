"""Bongshin BS-105 인디케이터 (CBFS-200k 로드셀) RS-485 스트림 읽기.

프레임: STX(0x02) + [ID] + "<부호><공백><값>" + ETX(0x03)   예) b'\\x020- 155.0\\x03'
A/D 는 최대 50회/초다. 들어온 프레임을 하나도 버리지 않고 시각과 함께 돌려준다.

인디케이터 설정 (50 Hz 로 받으려면)
  dU   (평균 횟수)  1      기본값 2. 크면 최대 힘이 깎이고 늦게 나온다
  Rc   (통신 모드)  OFF    스트림 모드
  Hd   (홀드)       OFF    피크 홀드가 켜져 있으면 힘 곡선이 안 나온다
"""
import time

STX, ETX = 0x02, 0x03


def parse_body(body):
    """STX 와 ETX 사이(ID + 부호 + 값) -> float. 깨진 프레임은 None."""
    try:
        return float(body[1:].decode("ascii").replace(" ", ""))
    except (UnicodeDecodeError, ValueError):
        return None


class BS105Indicator:
    def __init__(self, port=None, baudrate=9600, timeout=0.2, ser=None):
        if ser is None:
            import serial
            ser = serial.Serial(port=port, baudrate=baudrate, bytesize=8,
                                parity="N", stopbits=1, timeout=timeout)
        self.ser = ser
        self.tare_offset = 0.0
        self.bad_frames = 0
        self._buf = b""

    def close(self):
        self.ser.close()

    def read_frame(self):
        """다음 프레임 하나를 기다려 (시각, 영점 보정값) 을 돌려준다. 못 받으면 None."""
        self._buf += self.ser.read_until(bytes([ETX]))
        t = time.perf_counter()
        if not self._buf.endswith(bytes([ETX])):
            return None                       # timeout: 받은 조각은 다음 호출에서 잇는다
        frame, self._buf = self._buf, b""
        start = frame.rfind(bytes([STX]))
        value = parse_body(frame[start + 1:-1]) if start >= 0 else None
        if value is None:
            self.bad_frames += 1
            return None
        return t, value - self.tare_offset

    def tare(self, samples=25, timeout=5.0):
        """무부하 평균을 0점으로 잡는다."""
        self.tare_offset, vals, t0 = 0.0, [], time.perf_counter()
        self.ser.reset_input_buffer()
        self._buf = b""
        while len(vals) < samples:
            if time.perf_counter() - t0 > timeout:
                raise TimeoutError("인디케이터 응답 없음: 포트, 통신속도, 스트림 모드(Rc OFF)를 확인하세요")
            s = self.read_frame()
            if s:
                vals.append(s[1])
        self.tare_offset = sum(vals) / len(vals)
        return self.tare_offset
