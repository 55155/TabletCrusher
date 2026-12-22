# 힘·크랭크각 동시 기록과 자동 판정

로드셀(BS-105, 50 Hz)과 모터 엔코더(BLC-400R4E, 약 31 Hz)를 같은 시계로 기록하고, 타격이 끝날 때마다 기준과 비교한다.
**가상 신호로만 시험했다. 실물 장비에서는 아직 돌리지 않았다.**

필요: Python 3, `numpy`, `pyserial`

## 실행

```
python crush_record.py --sim --unit N --target 600 --strokes 5 --rpm 30 --start-deg 90 --out demo
python crush_record.py --lc-port COM4 --motor-port COM5 --unit kgf --target 600 --strokes 20 --start-deg 180 --out <봉투 폴더>
python checks.py <봉투 폴더>                         무게·사진을 넣은 뒤 다시 판정
python checks.py --sieve sieve.csv --input-g 3.6    체분석 판정
python test_checks.py                               장비 없이 시험
```

- `--rpm` 이 없으면 모터를 움직이지 않고 기록만 한다. 있으면 한 방향으로 계속 돌린다. 목표 힘에서 멈추는 제어는 없다.
- `--unit` 은 인디케이터 화면의 단위다. 틀리면 힘이 9.8배 달라지므로 기본값을 두지 않았다.
- `--start-deg` 는 시작 위치의 크랭크각이다. 0 이 판이 가장 전진한 위치, 180 이 가장 물러난 위치다. **180 에서 시작한다.**
- 드라이버 포트는 한 프로그램만 쓸 수 있으므로 `BLDC_Encoder_control.py` 와 동시에 실행하지 않는다.

## 첫 사용 전 확인

1. 인디케이터: 평균 횟수 `dU` 1, 통신 모드 `Rc` OFF, 홀드 `Hd` OFF.
2. 시료 없이 `--rpm` 을 빼고 기록해 로드셀 45 Hz 이상, 각도 끊김 없음을 본다.
3. 크랭크를 한 바퀴 돌려 `crank.csv` 의 각도가 360도 늘고 방향이 맞는지 본다.
4. **힘 지연 측정.** 탄성체(고무판 등)를 천천히(2 RPM)와 8 RPM 으로 눌러 F–x 곡선을 겹친다. 8 RPM 에서만 전진·후퇴 곡선이 벌어지면
   힘 값이 늦게 온 것이다. 겹치도록 `--force-delay-ms` 를 정한다. 계산으로는 10 ms 지연에 전진 일이 약 6 % 작게 나온다.
5. 힘 상한(1,500 N) 정지는 PC 를 거친다. 인디케이터 릴레이로 모터를 끊는 배선을 따로 둔다.

## 저장 파일

| 파일 | 내용 |
|---|---|
| `force.csv` | `t_s, crank_deg, F_N` (첫 줄은 설명) |
| `crank.csv` | 엔코더 원본 위치·RPM·전류, 보정한 각도, 튐 표시 |
| `meta.json` | 조건. `weights_g` 에 `empty_bag, filled, after, emptied` 를 넣는다 |
| `check.json` | 판정 기준과 결과, 타격별 최대 힘·일 |
| `img/stroke_000.png` … | 사진. 000 은 타격 전 |

`sieve.csv` 열: `회차, 체_um, 빈체_g, 체+시료_g` (진동하고 잴 때마다 회차를 1씩 올린다. 받침은 `받침`).

기준값은 `checks.py` 의 `LIMITS` 한 곳에 있다.
