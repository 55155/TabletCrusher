"""힘(BS-105)과 크랭크각(BLC-400R4E 엔코더)을 같은 시계로 기록하면서 타격마다 자동 판정한다.

  python crush_record.py --sim --unit N --target 600 --strokes 5 --rpm 30 --out demo
  python crush_record.py --lc-port COM4 --motor-port COM5 --unit kgf --target 600 --strokes 20 \\
                         --start-deg 0 --rpm 8 --out 20270105_E3_F600_N20_r2_b4

--rpm 을 빼면 모터를 움직이지 않고 기록만 한다. 넣으면 한 방향으로 계속 돌리고, 타격 수를
채우거나 힘 상한을 넘거나 Ctrl+C 를 누르면 제어를 끈다. 목표 힘에서 멈추는 제어는 아직 없다.

힘 상한 정지는 PC 를 거치므로 늦을 수 있다. 인디케이터 릴레이로 모터를 끊는 배선을 따로 둔다.
"""
import argparse
import csv
import json
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path += [str(ROOT / "LoadCell"), str(ROOT / "Motor")]
from checks import LIMITS, check_folder, check_record, check_stroke, find_strokes, report, stroke_summary

WRAP = 655.36          # 드라이버 위치 필드가 되감기는 각도
KGF = 9.80665


class AngleTracker:
    """엔코더 위치로 크랭크각을 누적하고, 튄 값은 RPM 적분으로 메운다.

    연속 회전 중 위치 필드가 가끔 수십 도 튄다 (BLDC_Encoder_control.py §10). 마지막으로 믿은 위치에서
    움직인 양이 같은 시간의 RPM 적분과 tol + 10 % 안에서 맞을 때만 위치를 쓴다. 믿은 위치에서 다시 이어
    붙이므로 RPM 적분 오차가 쌓이지 않는다. 계속 안 맞으면(좌표 리셋) 새 위치를 기준으로 다시 잡는다.

    회전 방향에 따라 좌표가 느는지 주는지는 확정되지 않아(같은 파일 '미확정'), 돌면서 방향별로 알아낸다.
    """
    def __init__(self, start_deg=0.0, forward="CW", gear=1.0, tol=1.5, rebase=5):
        self.start, self.forward, self.gear, self.tol, self.rebase = start_deg, forward, gear, tol, rebase
        self.out = 0.0                 # 모터 출력축 누적각
        self.good_pos = self.t = None
        self.good_out = self.rate = 0.0
        self.miss = self.jumps = self.rebases = 0
        self.votes = {}                # 회전 방향별 (좌표 증가 표 - 감소 표)

    def update(self, t, direction, pos, rpm):
        sign = 1.0 if direction == self.forward else -1.0
        rate = sign * rpm * 6.0
        if self.t is None:
            self.good_pos = pos
        else:
            self.out += 0.5 * (self.rate + rate) * (t - self.t)
            moved = self.out - self.good_out
            d = (pos - self.good_pos + WRAP / 2) % WRAP - WRAP / 2
            tol = self.tol + 0.1 * abs(moved)
            up, down = abs(d - moved) <= tol, abs(-d - moved) <= tol
            if up != down:                                 # 한쪽만 맞을 때만 배운다
                v = self.votes.get(direction, 0) + (1 if up else -1)
                self.votes[direction] = max(-20, min(20, v))
            pol = 1 if self.votes.get(direction, 0) >= 0 else -1
            if abs(pol * d - moved) <= tol:
                self.out = self.good_out + pol * d
                self.good_out, self.good_pos, self.miss = self.out, pos, 0
            else:
                self.miss += 1
                self.jumps += 1
                if self.miss >= self.rebase:
                    self.good_out, self.good_pos, self.miss = self.out, pos, 0
                    self.rebases += 1
        self.t, self.rate = t, rate
        return self.start + self.out / self.gear


class Recorder:
    def __init__(self, indicator, drive, tracker, scale=1.0, target_N=600.0, force_delay=0.0):
        self.ind, self.drive, self.trk = indicator, drive, tracker
        self.scale, self.target, self.delay = scale, target_N, force_delay
        self.force, self.crank = [], []
        self.lock, self.run, self.over = threading.Lock(), threading.Event(), threading.Event()
        self.error = None
        self.t0 = time.perf_counter()

    def _guard(self, loop):
        try:
            while self.run.is_set():
                loop()
        except Exception as e:                       # 선이 빠지면 조용히 멈추지 않고 전체를 세운다
            self.error = f"{loop.__name__}: {e!r}"
            self.run.clear()

    def force_loop(self):
        s = self.ind.read_frame()
        if s:
            F = s[1] * self.scale
            self.force.append((s[0] - self.t0 - self.delay, F))
            if F > LIMITS["force_max_N"]:
                self.over.set()
                self.run.clear()

    def crank_loop(self):
        with self.lock:
            t1 = time.perf_counter()
            fb = self.drive.feedback()
            t = 0.5 * (t1 + time.perf_counter()) - self.t0
        if fb:
            jumps = self.trk.jumps
            deg = self.trk.update(t, *fb[:3])
            self.crank.append((t, *fb, deg, int(self.trk.jumps > jumps)))
        else:
            time.sleep(0.005)

    def start(self):
        self.run.set()
        self.threads = [threading.Thread(target=self._guard, args=(f,), daemon=True)
                        for f in (self.force_loop, self.crank_loop)]
        for th in self.threads:
            th.start()

    def stop(self):
        self.run.clear()
        for th in self.threads:
            th.join(2.0)

    def arrays(self):
        f, c = np.array(self.force[:]), self.crank[:]
        return f[:, 0], f[:, 1], np.array([r[0] for r in c]), np.array([r[5] for r in c])


def record(rec, strokes, rpm=0.0, direction=1, timeout=600.0):
    """타격 수를 채울 때까지 기록. 새 타격이 끝날 때마다 판정을 출력한다. 멈춘 이유를 돌려준다."""
    rec.start()
    why, done = "사용자 중지", 0
    try:
        if rpm:
            with rec.lock:
                rec.drive.enable()
                rec.drive.run(round(rpm * 10), direction)
        while rec.run.is_set():
            time.sleep(0.05)
            if len(rec.force) > 2 and len(rec.crank) > 2:
                t, F, ta, deg = rec.arrays()
                spans = find_strokes(t, F)
                for sp in spans[done:]:
                    done += 1
                    items = check_stroke(stroke_summary(t, F, np.interp(t, ta, deg), sp), rec.target)
                    print(f"[타격 {done}/{strokes}] " + "  ".join(
                        f"{'통과' if c['ok'] else '실패'} {c['name']} {c['detail']}" for c in items), flush=True)
                if done >= strokes:
                    why = "타격 수 완료"
                    break
            if time.perf_counter() - rec.t0 > timeout:
                why = "시간 초과"
                break
        else:
            why = "힘 상한 초과" if rec.over.is_set() else f"통신 오류 ({rec.error})"
    except KeyboardInterrupt:
        pass
    finally:
        with rec.lock:
            rec.drive.disable()
        rec.stop()
    return why


def save(folder, rec, meta):
    t, F, ta, deg = rec.arrays()
    with open(folder / "force.csv", "w", newline="", encoding="utf-8") as f:
        f.write("# 로드셀 힘과 크랭크각 (같은 시계. 각도는 힘 시각으로 보간)\n")   # features.py 가 첫 줄을 건너뛴다
        w = csv.writer(f)
        w.writerow(["t_s", "crank_deg", "F_N"])
        w.writerows((f"{a:.4f}", f"{b:.3f}", f"{c:.2f}") for a, b, c in zip(t, np.interp(t, ta, deg), F))
    with open(folder / "crank.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "dir", "pos_deg", "rpm", "current_A", "crank_deg", "jump"])
        w.writerows((f"{r[0]:.4f}", r[1], f"{r[2]:.2f}", f"{r[3]:.1f}", f"{r[4]:.1f}", f"{r[5]:.3f}", r[6])
                    for r in rec.crank)
    (folder / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description="힘 + 크랭크각 동시 기록과 자동 판정")
    ap.add_argument("--lc-port")
    ap.add_argument("--lc-baud", type=int, default=9600)
    ap.add_argument("--motor-port")
    ap.add_argument("--motor-baud", type=int, default=9600)
    ap.add_argument("--unit", choices=("N", "kgf"), required=True, help="인디케이터에 표시되는 단위")
    ap.add_argument("--invert", action="store_true", help="압축이 음수로 표시될 때")
    ap.add_argument("--target", type=float, required=True, help="목표 최대 힘 [N]")
    ap.add_argument("--strokes", type=int, required=True)
    ap.add_argument("--start-deg", type=float, default=0.0, help="시작할 때의 크랭크각 (0 = 판이 가장 전진한 위치)")
    ap.add_argument("--gear", type=float, default=1.0, help="모터 출력축과 크랭크 사이의 추가 감속비")
    ap.add_argument("--ccw", action="store_true", help="CCW 를 전진 방향으로")
    ap.add_argument("--rpm", type=float, default=0.0, help="크랭크 속도. 0 이면 모터를 움직이지 않는다")
    ap.add_argument("--force-delay-ms", type=float, default=0.0, help="힘 값이 늦게 도착하는 시간 (README 의 측정법)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--sim", action="store_true", help="장비 없이 가상 신호로 실행")
    a = ap.parse_args()

    folder = Path(a.out)
    if (folder / "force.csv").exists():
        ap.error(f"{folder} 에 이미 기록이 있습니다. 덮어쓰지 않습니다")
    if a.sim:
        from sim import make_sim
        ind, drive = make_sim(peak_N=a.target, scale=KGF if a.unit == "kgf" else 1.0)
    else:
        if not (a.lc_port and a.motor_port):
            ap.error("--lc-port 와 --motor-port 가 필요합니다")
        from bs105 import BS105Indicator
        from BLDC_Encoder_control import BLC400R4E
        ind, drive = BS105Indicator(a.lc_port, a.lc_baud), BLC400R4E(a.motor_port, a.motor_baud)
        if not drive.alive():
            sys.exit("모터 드라이버 무응답: 24V 전원과 RS-485 결선을 확인하세요")

    try:
        print(f"[영점] 무부하 상태에서 offset = {ind.tare():.2f} {a.unit}")
        folder.mkdir(parents=True, exist_ok=True)
        scale = (KGF if a.unit == "kgf" else 1.0) * (-1 if a.invert else 1)
        trk = AngleTracker(a.start_deg, "CCW" if a.ccw else "CW", a.gear)
        rec = Recorder(ind, drive, trk, scale, a.target, a.force_delay_ms / 1e3)
        why = record(rec, a.strokes, a.rpm * a.gear, 0 if a.ccw else 1)
    finally:
        ind.close()
        drive.ser.close()              # drive.close() 는 시작 위치로 되돌리려고 모터를 움직이므로 쓰지 않는다

    print(f"[정지] {why}")
    if len(rec.force) < 3 or len(rec.crank) < 3:
        sys.exit("기록이 너무 적어 저장하지 않았습니다")
    old = folder / "meta.json"
    meta = json.loads(old.read_text(encoding="utf-8")) if old.exists() else {"weights_g": {}}
    meta.update(target_N=a.target, strokes=a.strokes, start_deg=a.start_deg, gear=a.gear, rpm=a.rpm, unit=a.unit,
                force_delay_ms=a.force_delay_ms,
                stopped_by=why, bad_frames=ind.bad_frames, encoder_jumps=trk.jumps, encoder_rebases=trk.rebases,
                simulated=a.sim)
    save(folder, rec, meta)
    strokes, items = check_record(*rec.arrays(), meta)
    items += check_folder(folder, meta)
    (folder / "check.json").write_text(json.dumps({"limits": LIMITS, "strokes": strokes, "checks": items},
                                                  ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[기록] {folder}  엔코더 튐 {trk.jumps}회, 깨진 힘 프레임 {ind.bad_frames}개")
    report(items)
    return 1 if any(c["ok"] is False for c in items) or why != "타격 수 완료" else 0


if __name__ == "__main__":
    sys.exit(main())
