"""
가상 적 전차 주행 데이터 생성기 (enemy_server.py 의 적 행동을 그대로 흉내)

실제 시뮬레이터 로그가 없을 때 평가 파일들이 잘 돌아가는지 시험하는 용도 (compare_three.py --synthetic).
- 행동: patrol / wander / stop_go (enemy_server.py 와 같은 규칙, 40~90초마다 교체)
- 조향: 최근 1초 이동 방향 기준으로 목표 쪽으로 회전 (steer_to 와 같은 규칙)
- 차량: 전진 weight 0.6 → 약 11.5 m/s, 회전 weight 1.0 → TURN_RATE °/s, 1차 가감속
- 기록: 0.5초마다 (sim_time, enemy_x, enemy_z, enemy_heading, enemy_speed) = truth.csv 와 같은 열

※ 회전 속도·가감속 값은 실제 로그가 없어서, 20분 수집 결과(eval_summary)의
  정지가정 오차·등속/감쇠 KF 오차가 비슷하게 나오도록 맞춘 값입니다.

사용
  from synth_enemy import make_segments
  segs = make_segments(n_seg=6, minutes=10, bounds=(0,150,0,100), seed=1)
  # segs: evaluate.load_truth 와 같은 형식 {seg_id: {"sim_time": arr, "enemy_x": arr, ...}}
  python synth_enemy.py out_dir --bounds 0 150 0 100     # truth.csv 로 저장 (evaluate.py 에 바로 사용 가능)
"""

import argparse
import csv
import math
import os
import random

import numpy as np

SPEED_PER_W = 11.5 / 0.6  # 전진 weight 1 당 속력 (m/s)
TURN_RATE = 60.0  # 회전 weight 1.0 일 때 회전 속도 (°/s)
ACC_TAU = 0.8  # 속력 1차 응답 시간상수 (s)
ENEMY_SPEED = 0.6
TURN_GAIN_DEG = 90.0
BEHAVIOR_SEC = (40.0, 90.0)
CTRL_DT = 0.2  # 적 서버 /get_action 주기 (가정)
SIM_DT = 0.05
LOG_DT = 0.5  # /info 주기
MARGIN = 0.0  # 목표 지점을 경계에서 이만큼 안쪽에서 뽑음 (enemy_server 는 MAP_MIN/MAX 로 지정)


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def bearing(src, dst):
    return math.degrees(math.atan2(dst[0] - src[0], dst[1] - src[1]))


class EnemySim:
    def __init__(self, bounds, rng, turn_rate=TURN_RATE, acc_tau=ACC_TAU, margin=None):
        self.b = bounds
        self.rng = rng
        self.turn_rate = turn_rate
        self.acc_tau = acc_tau
        m = margin if margin is not None else MARGIN
        self.pick = (bounds[0] + m, bounds[1] - m, bounds[2] + m, bounds[3] - m)
        self.x = rng.uniform(self.pick[0], self.pick[1])
        self.z = rng.uniform(self.pick[2], self.pick[3])
        self.h = rng.uniform(-180, 180)
        self.v = 0.0
        self.t = 0.0
        self.hist = [(0.0, self.x, self.z)]
        self.ctrl = None
        self.cmd = (0.0, 0.0)  # (전진 weight, 부호 있는 회전 weight)

    def rand_point(self):
        p = self.pick
        return (self.rng.uniform(p[0], p[1]), self.rng.uniform(p[2], p[3]))

    def new_ctrl(self):
        b = self.rng.choice(["patrol", "wander", "stop_go"])
        c = {
            "behavior": b,
            "until": self.t + self.rng.uniform(*BEHAVIOR_SEC),
            "target": None,
            "target_t": self.t,
        }
        if b == "patrol":
            c["wps"] = [self.rand_point() for _ in range(4)]
            c["wp_i"] = 0
        if b == "stop_go":
            c["next_stop"] = self.t + self.rng.uniform(10, 20)
            c["stop_until"] = 0.0
        return c

    def motion_heading(self, window=1.0, min_move=0.4):
        h = self.hist
        if len(h) < 2:
            return None
        t_now = h[-1][0]
        old = (h[0][1], h[0][2])
        for t, x, z in reversed(h):
            if t_now - t >= window:
                old = (x, z)
                break
        if math.hypot(self.x - old[0], self.z - old[1]) < min_move:
            return None
        return bearing(old, (self.x, self.z))

    def steer_to(self, target, speed=ENEMY_SPEED):
        head = self.motion_heading()
        if head is None:
            return (speed, 0.0)
        err = wrap180(bearing((self.x, self.z), target) - head)
        if abs(err) < 6:
            return (speed, 0.0)
        w = speed if abs(err) < 60 else 0.3
        tw = min(max(abs(err) / TURN_GAIN_DEG, 0.1), 1.0)
        return (w, tw if err > 0 else -tw)

    def policy(self):
        if self.ctrl is None or self.t > self.ctrl["until"]:
            self.ctrl = self.new_ctrl()
        c = self.ctrl
        me = (self.x, self.z)
        if c["behavior"] == "patrol":
            wp = c["wps"][c["wp_i"]]
            if math.hypot(me[0] - wp[0], me[1] - wp[1]) < 8.0 or self.t - c["target_t"] > 60.0:
                c["wp_i"] = (c["wp_i"] + 1) % 4
                c["target_t"] = self.t
                wp = c["wps"][c["wp_i"]]
            return self.steer_to(wp)
        if c["behavior"] == "stop_go":
            if self.t < c["stop_until"]:
                return (0.0, 0.0)
            if self.t > c["next_stop"]:
                c["stop_until"] = self.t + self.rng.uniform(3, 8)
                c["next_stop"] = c["stop_until"] + self.rng.uniform(10, 20)
                return (0.0, 0.0)
        tg = c["target"]
        if (
            tg is None
            or math.hypot(me[0] - tg[0], me[1] - tg[1]) < 8.0
            or self.t - c["target_t"] > 40.0
        ):
            c["target"], c["target_t"] = self.rand_point(), self.t
        return self.steer_to(c["target"])

    def step(self, dt):
        w, tw = self.cmd
        v_cmd = SPEED_PER_W * w
        self.v += (v_cmd - self.v) * (1 - math.exp(-dt / self.acc_tau))
        if self.v > 0.3:  # 거의 멈춰 있으면 회전도 거의 안 됨 (차체 회전은 이동 중에만 의미)
            self.h = wrap180(self.h + self.turn_rate * tw * dt)
        r = math.radians(self.h)
        self.x += self.v * math.sin(r) * dt
        self.z += self.v * math.cos(r) * dt
        self.t += dt


def simulate(minutes, bounds, seed, **kw):
    rng = random.Random(seed)
    sim = EnemySim(bounds, rng, **kw)
    n_steps = int(minutes * 60 / SIM_DT)
    ctrl_every = round(CTRL_DT / SIM_DT)
    log_every = round(LOG_DT / SIM_DT)
    hist_every = round(0.1 / SIM_DT)
    rows = []
    for k in range(n_steps):
        if k % ctrl_every == 0:
            sim.cmd = sim.policy()
        sim.step(SIM_DT)
        if k % hist_every == 0:
            sim.hist.append((sim.t, sim.x, sim.z))
            if len(sim.hist) > 300:
                sim.hist = sim.hist[-300:]
        if k % log_every == 0:
            rows.append(
                (sim.t, sim.x, sim.z, sim.h, sim.v, sim.ctrl["behavior"] if sim.ctrl else "")
            )
    return rows


def make_segments(n_seg=6, minutes=10.0, bounds=(20, 280, 20, 280), seed=0, **kw):
    segs = {}
    for s in range(n_seg):
        rows = simulate(minutes, bounds, seed * 1000 + s, **kw)
        a = np.array([r[:5] for r in rows], dtype=float)
        segs[s + 1] = {
            "sim_time": a[:, 0],
            "enemy_x": a[:, 1],
            "enemy_z": a[:, 2],
            "enemy_heading": a[:, 3],
            "enemy_speed": a[:, 4],
            "behavior": np.array([r[5] for r in rows]),
        }
    return segs


def save_truth(segs, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "truth.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "segment",
                "sim_time",
                "enemy_x",
                "enemy_z",
                "enemy_heading",
                "enemy_speed",
                "behavior",
            ]
        )
        for s, d in segs.items():
            for i in range(len(d["sim_time"])):
                w.writerow(
                    [
                        s,
                        round(d["sim_time"][i], 3),
                        round(d["enemy_x"][i], 3),
                        round(d["enemy_z"][i], 3),
                        round(d["enemy_heading"][i], 2),
                        round(d["enemy_speed"][i], 3),
                        d["behavior"][i],
                    ]
                )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("out_dir")
    ap.add_argument(
        "--bounds",
        type=float,
        nargs=4,
        default=[0, 150, 0, 100],
        metavar=("XMIN", "XMAX", "ZMIN", "ZMAX"),
    )
    ap.add_argument("--segments", type=int, default=6)
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    save_truth(make_segments(a.segments, a.minutes, tuple(a.bounds), a.seed), a.out_dir)
    print(f"저장: {os.path.join(a.out_dir, 'truth.csv')}")
