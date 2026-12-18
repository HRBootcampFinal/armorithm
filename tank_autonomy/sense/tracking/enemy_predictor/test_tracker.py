"""
enemy_track.py 시험: 수집한 truth.csv 로 '인식 결과가 들어오는 상황'을 흉내 내어 C1.04 출력(snapshot)을 검사

  python test_tracker.py logs/run_...                      # 두 모델 모두, 보임 5초 / 안 보임 10초 반복
  python test_tracker.py logs/run_... --visible 3 --hidden 20 --model particle
  python test_tracker.py logs/run_... --sample             # snapshot JSON 예시 한 개 출력

흉내 내는 상황
  적이 visible 초 동안 보이고(영상 주기 0.69초마다 관측), hidden 초 동안 안 보이는 것을 반복.
  C1.04 판단 주기(0.5초)마다 snapshot 을 만들고 실제 위치와 비교.
검사 항목
  E01 현재 위치 오차와 95% 적중 (보이는 중 / 안 보이는 중 나눠서)
  E18 예측 경로 1·5·10초 뒤 오차와 95% 적중
  E04 속력 오차
  형식: null 규칙 (lost/NO_TRACK 이면 위치 null), predicted 표시
"""

import argparse
import json
import math

import numpy as np

from tank_autonomy.sense.tracking.enemy_predictor.common_eval import load_truth, truth_at
from tank_autonomy.sense.tracking.enemy_predictor.enemy_track import EnemyTracker

CAM_DT = 0.69
JUDGE_DT = 0.5


def run(segs, model, visible, hidden, sample=False):
    rec = {"now_vis": [], "now_hid": [], 1.0: [], 5.0: [], 10.0: [], "speed": []}
    checks = {"null_ok": 0, "null_bad": 0, "pred_flag_bad": 0}
    first_sample = None
    for seg in segs.values():
        ts = seg["sim_time"]
        trk = EnemyTracker(model=model, allow_truth=True)  # 평가용: 정답값 입력 허용
        t0, t_end = ts[0], ts[-1]
        next_cam, t = t0, t0
        while t <= t_end:
            # 이 판단 주기 사이에 찍힌 영상 → 관측
            while next_cam <= t:
                phase = (next_cam - t0) % (visible + hidden)
                if phase < visible:
                    i = min(int(np.searchsorted(ts, next_cam)), len(ts) - 1)
                    h = seg["enemy_heading"][i]
                    trk.observe(
                        float(ts[i]),
                        float(seg["enemy_x"][i]),
                        float(seg["enemy_z"][i]),
                        None if np.isnan(h) else float(h),
                        source="truth",
                    )
                next_cam += CAM_DT
            s = trk.snapshot(t)
            et = s["enemy_track"]
            if et is None or et["state"] == "lost":
                ok = s["enemy_path"] is None and (et is None or et["x"] is None)
                checks["null_ok" if ok else "null_bad"] += 1
            else:
                if sample and first_sample is None and et["predicted"] and et["age_s"] > 3:
                    first_sample = s
                tr = truth_at(seg, t)
                if tr:
                    C = np.array([[et["cov"][0], et["cov"][1]], [et["cov"][1], et["cov"][2]]])
                    r95 = math.sqrt(5.991 * float(np.linalg.eigvalsh(C).max()))
                    e = math.hypot(et["x"] - tr[0], et["z"] - tr[1])
                    rec["now_vis" if et["state"] == "observed" else "now_hid"].append(
                        (e, max(r95, 1.0))
                    )
                    if not et["predicted"] and et["age_s"] > 0.06:
                        checks["pred_flag_bad"] += 1
                for p in s["enemy_path"]["points"]:
                    if p["dt"] in (1.0, 5.0, 10.0):
                        tr2 = truth_at(seg, p["t"])
                        if tr2:
                            rec[p["dt"]].append(
                                (math.hypot(p["x"] - tr2[0], p["z"] - tr2[1]), p["radius95"])
                            )
                if tr and t - 1 >= ts[0]:
                    tp = truth_at(seg, t - 1)
                    if tp:
                        rec["speed"].append(
                            abs(
                                s["enemy_velocity"]["speed"]
                                - math.hypot(tr[0] - tp[0], tr[1] - tp[1])
                            )
                        )
            t += JUDGE_DT
    return rec, checks, first_sample


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--model", choices=["kalman", "particle", "both"], default="both")
    ap.add_argument("--visible", type=float, default=5.0)
    ap.add_argument("--hidden", type=float, default=10.0)
    ap.add_argument("--sample", action="store_true")
    a = ap.parse_args()
    segs = load_truth(a.run)
    models = ["kalman", "particle"] if a.model == "both" else [a.model]
    print(
        f"상황: 보임 {a.visible:.0f}초(영상 {CAM_DT}초마다) / 안 보임 {a.hidden:.0f}초 반복, 판단 주기 {JUDGE_DT}초"
    )
    for m in models:
        rec, chk, smp = run(segs, m, a.visible, a.hidden, a.sample)
        print(f"\n== {m} ==")
        print(f"{'항목':<22}{'표본':>6}{'평균오차(m)':>12}{'95%적중':>9}{'평균반경(m)':>12}")
        for k, name in [
            ("now_vis", "E01 현재 위치(보이는 중)"),
            ("now_hid", "E01 현재 위치(안 보임)"),
            (1.0, "E18 1초 뒤"),
            (5.0, "E18 5초 뒤"),
            (10.0, "E18 10초 뒤"),
        ]:
            r = np.array(rec[k])
            if len(r):
                print(
                    f"{name:<22}{len(r):6d}{r[:, 0].mean():12.1f}{np.mean(r[:, 0] <= r[:, 1]):9.2f}{r[:, 1].mean():12.1f}"
                )
        if rec["speed"]:
            print(f"E04 속력 평균 오차 {np.mean(rec['speed']):.1f} m/s")
        print(
            f"형식 검사: null 규칙 정상 {chk['null_ok']} / 위반 {chk['null_bad']}, predicted 표시 위반 {chk['pred_flag_bad']}"
        )
        if smp:
            print("\nsnapshot 예시 (안 보인 지 3초 넘음, 경로는 앞 3점만):")
            smp = dict(
                smp, enemy_path=dict(smp["enemy_path"], points=smp["enemy_path"]["points"][:3])
            )
            print(json.dumps(smp, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
