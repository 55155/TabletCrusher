"""BS-105 실시간 반력 그래프. 50 Hz 로 들어온 값을 모두 읽고, 창을 닫으면 CSV 로 저장한다.

화면 갱신(100 ms)과 읽기(별도 스레드)를 나눠 그래프가 느려도 값을 버리지 않는다.
힘과 크랭크각을 함께 기록하려면 ../Experiment/crush_record.py 를 쓴다.
"""
import csv
import threading
import time
from datetime import datetime

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from bs105 import BS105Indicator

# ====== 사용자가 직접 맞춰야 할 변수들 ======
PORT = "/dev/tty.usbserial-A17QA5CA"    # 로드셀 인디케이터가 연결된 포트 (실측 확인됨)
BAUD_RATE = 9600                        # 실측 확인됨
REFRESH_INTERVAL_MS = 100               # 그래프 갱신 주기 (읽기 속도와 무관)
WINDOW_SEC = 20                         # 그래프에 보여줄 최근 구간 (초)


def main():
    ind = BS105Indicator(PORT, BAUD_RATE)
    print(f"[연결] {PORT} @ {BAUD_RATE}bps")
    print(f"[영점] offset={ind.tare():.2f}")

    samples, run = [], threading.Event()
    run.set()
    t0 = time.perf_counter()

    def reader():
        while run.is_set():
            s = ind.read_frame()
            if s:
                samples.append((s[0] - t0, s[1]))

    th = threading.Thread(target=reader, daemon=True)
    th.start()

    fig, ax = plt.subplots()
    line, = ax.plot([], [], "b-")
    ax.set(xlabel="Time (sec)", ylabel="Force / Weight", title="BS-105 Real-time Reading (RS-485)")
    ax.grid(True)

    def update(_):
        now = time.perf_counter() - t0
        ax.set_xlim(max(0, now - WINDOW_SEC), max(WINDOW_SEC, now))
        view = [s for s in samples[-WINDOW_SEC * 100:] if s[0] >= now - WINDOW_SEC]
        if view:
            x, y = zip(*view)
            line.set_data(x, y)
            ax.set_ylim(min(y) - 1, max(y) + 1)
        return (line,)

    ani = FuncAnimation(fig, update, interval=REFRESH_INTERVAL_MS, blit=False, save_count=100)
    try:
        plt.show()
    finally:
        run.clear()
        th.join(1.0)
        ind.close()
        path = f"loadcell_{datetime.now():%Y%m%d_%H%M%S}.csv"
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "value"])
            w.writerows((f"{t:.4f}", f"{v:.2f}") for t, v in samples)
        dur = samples[-1][0] - samples[0][0] if len(samples) > 1 else 0
        print(f"[저장] {path}  {len(samples)}개"
              + (f", {(len(samples) - 1) / dur:.1f} Hz" if dur else "") + f", 깨진 프레임 {ind.bad_frames}개")
    return ani


if __name__ == "__main__":
    main()
