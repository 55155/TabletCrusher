"""장비 없이 도는 시험:  python test_checks.py"""
import random
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from crush_record import AngleTracker, Recorder, record
from checks import check_folder, check_record, check_sieve, slider_x
from sim import make_sim

META = {"target_N": 600.0, "strokes": 5}


def signal(rpm=8.0, n=5, hz=50.0, peak=600.0):
    """전진 끝 2 mm 를 누르는 이상적인 기록."""
    T = (n + 0.5) * 60 / rpm
    t, ta = np.arange(0, T, 1 / hz), np.arange(0, T, 0.032)
    s = np.clip(slider_x(180 + t * rpm * 6) - slider_x(0) + 2e-3, 0, None) / 2e-3
    return t, peak * s ** 1.5, ta, 180 + ta * rpm * 6


def failed(items):
    return {c["name"] for c in items if c["ok"] is False}


def test_record():
    t, F, ta, deg = signal()
    strokes, it = check_record(t, F, ta, deg, META)
    assert not failed(it), it
    fine = check_record(*signal(hz=2000), META)[0]
    w, w0 = np.array([s["W_load_J"] for s in strokes]), fine[0]["W_load_J"]
    print(f"  8 RPM, 50 Hz: 타격당 {strokes[0]['points']}점, 전진 일 {w0:.3f} J 대비 오차 최대 {abs(w / w0 - 1).max():.1%}")
    for ms in (10, 30):                                                # 힘이 늦게 도착하면
        s = check_record(t + ms / 1e3, F, ta, deg, META)[0][1]
        print(f"  힘 지연 {ms} ms: 전진 일 {s['W_load_J'] / w0 - 1:+.1%}, 전진+후퇴 합 {s['W_net_J']:+.3f} J (탄성이면 0)")
    assert failed(check_record(t, F * 1.07, ta, deg, META)[1]) == {"타격별 힘·샘플 수"}
    G = F.copy(); G[(t > 7.5) & (t < 15)] *= 0.9                       # 한 번만 약하게
    r = check_record(t, G, ta, deg, META)[1]
    assert failed(r) == {"타격별 힘·샘플 수"} and "[2]" in r[1]["detail"], r
    assert "타격 횟수" in failed(check_record(t, F, ta, deg, {**META, "strokes": 6})[1])
    assert "힘 상한" in failed(check_record(t, F * 2.6, ta, deg, META)[1])
    k = (t < 1) | (t > 1.2)
    assert failed(check_record(t[k], F[k], ta, deg, META)[1]) == {"힘 기록 끊김"}
    k = (ta < 1) | (ta > 1.2)
    assert failed(check_record(t, F, ta[k], deg[k], META)[1]) == {"각도 기록 끊김"}
    assert "로드셀 속도" in failed(check_record(t[::5], F[::5], ta, deg, META)[1])    # 예전 10 Hz


def track(jump=0.0, reset_at=None, rpm_err=0.0, turns=40, up=1):
    """위치가 튀거나 리셋되고 RPM 이 조금 틀린 8 RPM 회전. 실제 각도와의 최대 오차."""
    tr, base, err = AngleTracker(), 0.0, 0.0
    for t in np.arange(0, turns * 7.5, 0.032):
        true = t * 48.0
        if reset_at and base == 0 and t > reset_at:
            base = true
        pos = up * (true - base) % 655.36
        if random.random() < jump:
            pos = (pos + random.uniform(-60, 60)) % 655.36
        err = max(err, abs(tr.update(t, "CW", round(pos, 2), 8.0 * (1 + rpm_err)) - true))
    return err, tr


def test_tracker():
    random.seed(1)
    e, _ = track()
    assert e < 0.1, e
    e, tr = track(jump=0.05, rpm_err=0.03)
    print(f"  40회전, 위치 5 % 튐 + RPM 3 % 오차: 각도 오차 최대 {e:.2f}도 (RPM 적분만 쓰면 {0.03 * 14400:.0f}도)")
    assert e < 2 and tr.rebases == 0, (e, tr.rebases)
    e, tr = track(jump=0.05, rpm_err=0.03, up=-1)                       # 좌표가 줄어드는 방향이어도
    assert e < 4, e
    e, tr = track(reset_at=100)
    assert tr.rebases == 1 and e < 1, (e, tr.rebases)
    tr, out = AngleTracker(gear=3.0), 0                                 # 후퇴와 감속비
    for t in np.arange(0, 2, 0.032):
        d = 48 * t if t < 1 else 96 - 48 * t
        out = tr.update(t, "CW" if t < 1 else "CCW", round(d % 655.36, 2), 8.0)
    assert abs(out - d / 3) < 1.0, (out, d / 3)


def test_folder(tmp):
    w = {"empty_bag": 1.2000, "filled": 1.8040, "after": 1.8030, "emptied": 1.2100}
    assert not failed(check_folder(tmp, {**META, "weights_g": w}))
    assert failed(check_folder(tmp, {**META, "weights_g": {**w, "filled": 1.8200}})) == {"충전량", "타격 중 누출"}
    assert check_folder(tmp, META)[0]["ok"] is None


def test_sieve():
    def rows(*runs):
        return [{"회차": k + 1, "체_um": s, "빈체_g": 100, "체+시료_g": 100 + m}
                for k, r in enumerate(runs) for s, m in r.items()]
    a, b = {"850": 2.0, "425": 1.0, "받침": 0.5}, {"850": 1.95, "425": 1.02, "받침": 0.53}
    assert not failed(check_sieve(rows(a, b), 3.6))
    assert failed(check_sieve(rows(a, {"850": 1.5, "425": 1.05, "받침": 0.95}), 3.6)) == {"체질 종료"}
    assert failed(check_sieve(rows(a, b), 4.0)) == {"질량 합계"}
    assert check_sieve(rows(a), 3.6)[1]["ok"] is None


def test_live():
    def go(ind, drive, strokes=2, target=600.0):
        rec = Recorder(ind, drive, AngleTracker(90), 1.0, target)
        ind.tare()
        return record(rec, strokes, 40.0), rec
    ind, dr = make_sim()
    why, rec = go(ind, dr)
    t, _, ta, deg = rec.arrays()
    true = 90 + (ta + rec.t0 - dr.w.t0) * 240
    k = ta + rec.t0 > dr.w.t0
    print(f"  실시간: {why}, 각도 오차 최대 {abs(deg - true)[k].max():.1f}도 (40 RPM)")
    assert why == "타격 수 완료" and dr.disabled and abs(deg - true)[k].max() < 8
    ind, dr = make_sim(peak_N=1700)
    why, rec = go(ind, dr)
    assert why == "힘 상한 초과" and dr.disabled
    ind, dr = make_sim()
    real, n = dr.feedback, [0]

    def dies():
        n[0] += 1
        if n[0] > 20:
            raise OSError("케이블 분리")
        return real()
    dr.feedback = dies
    why, rec = go(ind, dr)
    assert "통신 오류" in why and "케이블" in why and dr.disabled, why


if __name__ == "__main__":
    import tempfile
    for f in (test_record, test_tracker, test_sieve, test_live):
        print(f.__name__); f()
    with tempfile.TemporaryDirectory() as d:
        print("test_folder"); test_folder(d)
    print("모두 통과")
