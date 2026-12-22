"""실험 자동 판정. 기준은 LIMITS 한 곳에만 둔다 (본 실험 전에 확정하고 바꾸지 않는다).

  python checks.py <봉투 폴더>                       힘·타격·무게·사진 다시 판정
  python checks.py --sieve sieve.csv --input-g 3.6   체분석 판정
결과: True 통과 / False 실패 / None 자료가 없어 판정 못 함
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

LIMITS = {
    "force_tol": 0.05,        # 타격별 최대 힘: 목표의 ±5 %
    "force_max_N": 1500.0,    # 유리벽 설계 반력
    "min_rate_hz": 45.0,      # 로드셀 평균 수신 속도 (장비 최대 50)
    "max_gap_s": 0.10,        # 힘·각도 기록이 비어도 되는 최대 시간
    "min_points": 5,          # 타격 하나에 필요한 힘 샘플 수
    "fill_g": 0.60, "fill_tol_g": 0.01,
    "leak_g": 0.006,          # 타격 전후 무게 차이 (충전량의 1 %)
    "sieve_closure": 0.95,
}
CRANK_R, ROD_L = 0.020, 0.080   # pinn/features.py 와 같은 기구 치수 [m]


def slider_x(deg):
    th = np.radians(deg)
    return CRANK_R * np.cos(th) + np.sqrt(ROD_L ** 2 - (CRANK_R * np.sin(th)) ** 2)


def find_strokes(t, F, on_N=15.0, off_N=8.0):
    """힘이 on 을 넘어 off 아래로 내려올 때까지를 타격 하나로 본다. [(시작, 끝)] 끝은 미포함."""
    out, start = [], None
    for i, f in enumerate(F):
        if start is None and f > on_N:
            start = i
        elif start is not None and f < off_N:
            out.append((start, i))
            start = None
    return out


def stroke_summary(t, F, deg, span):
    i, j = max(span[0] - 1, 0), min(span[1] + 1, len(t))   # 앞뒤 무부하 점 하나씩 포함
    f, x = F[i:j], slider_x(deg[i:j])
    dx, fm = np.diff(x), 0.5 * (f[1:] + f[:-1])
    k = int(np.argmax(f))
    return {"t_s": round(float(t[span[0]]), 3), "points": span[1] - span[0],
            "peak_N": round(float(f[k]), 1), "peak_deg": round(float(deg[i:j][k]) % 360, 1),
            "W_load_J": round(float(np.sum(fm[dx > 0] * dx[dx > 0])), 4),
            "W_net_J": round(float(np.sum(fm * dx)), 4)}


def item(name, ok, detail):
    return {"name": name, "ok": None if ok is None else bool(ok), "detail": detail}


def check_stroke(s, target_N):
    tol = LIMITS["force_tol"]
    err = s["peak_N"] / target_N - 1
    return [item("최대 힘", abs(err) <= tol, f"{s['peak_N']:.0f} N (목표 {target_N:.0f}, {err:+.1%})"),
            item("샘플 수", s["points"] >= LIMITS["min_points"], f"{s['points']}점")]


def check_record(t, F, t_ang, deg, meta):
    """기록 전체 판정. (타격 요약, 판정 목록)"""
    deg_f = np.interp(t, t_ang, deg)
    strokes = [stroke_summary(t, F, deg_f, s) for s in find_strokes(t, F)]
    rate = (len(t) - 1) / (t[-1] - t[0])
    gap_f, gap_a = np.diff(t).max(), np.diff(t_ang).max()
    bad = [n + 1 for n, s in enumerate(strokes) if not all(c["ok"] for c in check_stroke(s, meta["target_N"]))]
    L = LIMITS
    return strokes, [
        item("타격 횟수", len(strokes) == meta["strokes"], f"{len(strokes)} / {meta['strokes']}회"),
        item("타격별 힘·샘플 수", bool(strokes) and not bad, f"벗어난 타격: {bad or '없음'}"),
        item("힘 상한", F.max() <= L["force_max_N"], f"최대 {F.max():.0f} N"),
        item("로드셀 속도", rate >= L["min_rate_hz"], f"{rate:.1f} Hz"),
        item("힘 기록 끊김", gap_f <= L["max_gap_s"], f"최대 {gap_f * 1e3:.0f} ms"),
        item("각도 기록 끊김", gap_a <= L["max_gap_s"], f"최대 {gap_a * 1e3:.0f} ms"),
    ]


def check_folder(folder, meta):
    """무게(meta.json weights_g)와 사진. 아직 안 넣은 항목은 None."""
    w, L, out = meta.get("weights_g", {}), LIMITS, []
    g = [w.get(k) for k in ("empty_bag", "filled", "after", "emptied")]
    fill = None if None in g[:2] else g[1] - g[0]
    out.append(item("충전량", None if fill is None else abs(fill - L["fill_g"]) <= L["fill_tol_g"] + 1e-9,
                    "무게 없음" if fill is None else f"{fill:.4f} g"))
    leak = None if None in g[1:3] else g[1] - g[2]
    out.append(item("타격 중 누출", None if leak is None else abs(leak) <= L["leak_g"] + 1e-9,
                    "무게 없음" if leak is None else f"{leak * 1e3:+.1f} mg"))
    if fill and g[3] is not None:
        out.append(item("회수율", None, f"{1 - (g[3] - g[0]) / fill:.1%} (합격 기준 미정, 기록만)"))
    n, want = len(list((Path(folder) / "img").glob("stroke_*"))), meta["strokes"] + 1
    out.append(item("사진 수", None if n == 0 else n == want, f"{n} / {want}장 (타격 전 1장 포함)"))
    return out


def check_sieve(rows, input_g):
    """rows: 회차, 체_um, 빈체_g, 체+시료_g. 마지막 회차의 합계와, 직전 회차 대비 변화(USP <786>, 76 mm 체)."""
    runs = {}
    for r in rows:
        runs.setdefault(int(r["회차"]), {})[r["체_um"]] = float(r["체+시료_g"]) - float(r["빈체_g"])
    ks = sorted(runs)
    last = runs[ks[-1]]
    total = sum(last.values())
    out = [item("질량 합계", LIMITS["sieve_closure"] <= total / input_g <= 1.01, f"{total:.3f} / {input_g:.3f} g ({total / input_g:.1%})")]
    if len(ks) < 2:
        return out + [item("체질 종료", None, "한 번 더 진동한 뒤 잰 값이 필요")]
    bad = []
    for s, m in last.items():
        if s == "받침":
            continue
        p = runs[ks[-2]].get(s)
        lim = 0.10 if p is not None and p >= 0.05 * input_g else 0.20
        if p is None or abs(m - p) > lim * p + 0.0005:      # 0.5 mg 은 저울 오차 여유
            bad.append(s)
    return out + [item("체질 종료", not bad, f"아직 변하는 체: {bad or '없음'}")]


def report(items):
    for c in items:
        print(f"  {({True: '[통과]', False: '[실패]', None: '[확인]'})[c['ok']]} {c['name']}: {c['detail']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", nargs="?")
    ap.add_argument("--sieve")
    ap.add_argument("--input-g", type=float)
    a = ap.parse_args()
    if a.sieve:
        if not a.input_g:
            ap.error("--sieve 에는 --input-g 가 필요합니다")
        with open(a.sieve, encoding="utf-8-sig", newline="") as f:
            items = check_sieve(list(csv.DictReader(f)), a.input_g)
    elif a.folder:
        d = Path(a.folder)
        meta = json.loads((d / "meta.json").read_text(encoding="utf-8"))
        fc = np.loadtxt(d / "force.csv", delimiter=",", skiprows=2)
        an = np.genfromtxt(d / "crank.csv", delimiter=",", skip_header=1, usecols=(0, 5))
        strokes, items = check_record(fc[:, 0], fc[:, 2], an[:, 0], an[:, 1], meta)
        items += check_folder(d, meta)
        (d / "check.json").write_text(json.dumps({"limits": LIMITS, "strokes": strokes, "checks": items},
                                                 ensure_ascii=False, indent=1), encoding="utf-8")
    else:
        ap.error("폴더나 --sieve 가 필요합니다")
    report(items)
    return 1 if any(c["ok"] is False for c in items) else 0


if __name__ == "__main__":
    sys.exit(main())
