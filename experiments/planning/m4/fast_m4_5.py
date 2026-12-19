# ============================================================
# 셀44-7: experiments/planning/m4/fast_m4_5.py  (M4-5 빠른 시험: 시뮬레이터 없이 시나리오 전체를 몇 초에)
#  - 실행: python -m experiments.planning.m4.fast_m4_5 [evade|baseline] [A1,A2,...] [지연초,지연초...]
#  - 우리 서버(sim_stage6)와 적 서버(enemy_m4 -> enemy_turret)의 '실제 코드'를 한 프로세스에서 번갈아 부름
#    HTTP 대신 직접 호출, time.time 대신 가상 시계 -> 실시간을 안 기다림. 시나리오마다 프로세스 하나 (동시에)
#  - 명령이 먹는 지연은 실측이 0 ~ 한 틱으로 퍼져 있음 -> 여러 지연으로 돌려 봄 (기본 0.1: 실제 A2 기록)
#  - 전차 움직임은 drive.Physics (M4-2 실측). 실제 시뮬레이터 결과를 대신하지는 못함
# ============================================================
import math
import os
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

LIMIT = 100.0  # 이 (가상) 초 안에 안 끝나면 '끝나지 않음'


class Clock:
    """time 모듈 대신 끼우는 가상 시계 (time() 만 가짜, 나머지는 진짜)"""

    def __init__(self):
        self.now = 1_000_000.0

    def time(self):
        return self.now

    def __getattr__(self, k):
        import time

        return getattr(time, k)


MUZZLE_H, DROP, SHELL_V = (
    2.2,
    0.00136,
    60.0,
)  # 셀44-18: 실제 포탄 8발(shells.csv)에 맞춘 값, 떨어진 높이 오차 0.4 m 안 (59 m 에서 4.7 m 처짐)


class Shell:
    """날아가는 포탄 하나. step(초, 우리) -> 어딘가 닿으면 시뮬레이터가 주는 것과 같은 모양, 아니면 None"""

    def __init__(self, T, S, en, yaw, pitch):
        self.T, self.S, self.en, self.yaw, self.tan = (
            T,
            S,
            en,
            math.radians(yaw),
            math.tan(math.radians(pitch)),
        )
        self.y0, self.r = T.height(*en) + MUZZLE_H, 2.0

    def step(self, sec, us):
        T, B = self.T, self.S.B
        for _ in range(max(1, round(SHELL_V * sec / 0.5))):
            self.r += 0.5
            r = self.r
            x, z, y = (
                self.en[0] + r * math.sin(self.yaw),
                self.en[1] + r * math.cos(self.yaw),
                self.y0 + r * self.tan - DROP * r * r,
            )
            if math.dist((x, z), (us.x, us.z)) < 3.5:
                a, dx, dz = math.radians(us.h), x - us.x, z - us.z
                if (
                    abs(dx * math.cos(a) - dz * math.sin(a)) < 1.8
                    and T.height(us.x, us.z) <= y <= T.height(us.x, us.z) + 2.4
                ):
                    return {"hit": "tank", "x": x, "y": y, "z": z}
            if y <= T.height(x, z):
                return {"hit": "terrain", "x": x, "y": y, "z": z}
            if (
                (B[:, 0] <= x) & (x <= B[:, 1]) & (B[:, 2] <= z) & (z <= B[:, 3]) & (y <= B[:, 4])
            ).any():
                return {"hit": "obstacle", "x": x, "y": y, "z": z}
        return {"hit": "none", "x": x, "y": y, "z": z} if self.r > 300 else None


def run(arg):
    name, mode, delay, out = arg
    os.environ["M4_FIRE"] = "1"
    import builtins

    import numpy as np

    log = open(Path(out) / f"{name}_{mode}_{delay}.txt", "w", encoding="utf-8")  # noqa: SIM115

    def say(*a, **k):
        return builtins.print(*a, file=log, flush=True)

    from experiments.planning.m4 import enemy_m4
    from experiments.planning.m4 import sim_stage5 as s5
    from experiments.planning.m4 import sim_stage6 as s6
    from tank_autonomy.decide.planning.m4 import drive as d

    enemy_m4.log_shell = lambda *a: None  # 가짜 포탄은 실제 포탄 기록(shells.csv)에 안 남김
    enemy_m4.print = lambda *a, **k: None
    et = enemy_m4.load_enemy(name)
    clock = Clock()
    et.time = s5.wall = clock
    et.print = s5.print = s6.print = say
    s6.plot = lambda *a, **k: None
    s6.Run6.save_live = lambda self, e: None  # 틱 기록은 실제 실행에서만
    s5.Run, s5.OUT = s6.Run6, Path(out)
    s6.setup(name, mode)
    et.st.update(et._fresh())
    R = s5.R
    R.map_ok = True
    rnd = None  # 셀44-21: M4_RAND=번호 -> 실제처럼 흔듦 (적 출발 시점, 달릴 때 포신 위아래), M4_SLOW=초 -> 길 계산이 그만큼 걸림
    if os.environ.get("M4_RAND"):
        rnd = np.random.default_rng(
            [int(os.environ["M4_RAND"]), sum(map(ord, name)), round(delay * 100)]
        )
        s5.SC = dict(s5.SC, trigger_m=max(1.0, s5.SC["trigger_m"] + rnd.uniform(-4, 4)))

    def shake(car):
        return float(rnd.normal(0, 3.0)) if rnd is not None and car.v > 1.0 else 0.0

    slow, computing = float(os.environ.get("M4_SLOW") or 0), [0]
    if slow:

        def slowly(f):
            def g(*a, **k):
                due = clock.now + slow
                computing[0] += 1
                try:
                    out = f(*a, **k)
                finally:
                    computing[0] -= 1
                while clock.now < due:
                    time.sleep(0.002)
                return out

            return g

        top = s6.EV.plan
        s6.EV.prepare, raw_prepare = slowly(s6.EV.prepare), s6.EV.prepare

        def plan(*a, **k):  # 안에서 부르는 준비까지 합쳐 한 번만 늦춤
            keep_p, s6.EV.prepare = s6.EV.prepare, raw_prepare
            try:
                return top(*a, **k)
            finally:
                s6.EV.prepare = keep_p

        s6.EV.plan = slowly(plan)
    ours, theirs = s5.app.test_client(), et.app.test_client()
    et.blue_state = lambda: ours.get("/state").get_json()
    s5.enemy_state = lambda: theirs.get("/state").get_json()
    P, spot = s5.START, s5.SC["spot"]
    us, en = d.Physics(P["x"], P["z"], 0.0), d.Physics(*spot, 180.0)
    tur, pit = 180.0, 0.0
    utur, upit = us.h, 0.0  # 우리 포탑 (차체에 얹혀 돌고, 명령으로도 돎)
    ua = ea = ("STOP", 1.0, "", 0.0)
    uq = eq = ("", 0.0, "", 0.0)
    solid = not os.environ.get(
        "M4_GHOST"
    )  # 셀45-7: 장애물에 닿으면 실제처럼 그 자리에서 섬 (전에는 뚫고 지나가서 충돌이 시험에 안 나옴)

    def two(r, a, b):
        return (r[a]["command"], r[a]["weight"], r[b]["command"], r[b]["weight"])

    result = {}
    keep = s6.json.dump
    s6.json = type(
        "J", (), {"dump": staticmethod(lambda r, fp, **k: (result.update(r), keep(r, fp, **k)))}
    )
    true_h, flying = [], []
    from tank_autonomy.decide.planning.common.terrain import HALF_LEN, HALF_WID
    from tank_autonomy.decide.planning.m4 import turret as tr

    side = np.array(
        [
            (a, b)
            for a in (-HALF_LEN, -1.75, 0.0, 1.75, HALF_LEN)
            for b in (-HALF_WID, 0.0, HALF_WID)
        ]
    )

    def hull():
        return (
            c - 4.0
            if (c := d.clearance_min(np.array([[us.x, us.z]]), s5.BOXES)) > 5.0
            else d.clearance_min(
                np.c_[
                    us.x
                    + side[:, 0] * math.sin(math.radians(us.h))
                    + side[:, 1] * math.cos(math.radians(us.h)),
                    us.z
                    + side[:, 0] * math.cos(math.radians(us.h))
                    - side[:, 1] * math.sin(math.radians(us.h)),
                ],
                s5.BOXES,
            )
        )

    gap, rub = 99.0, 0.0  # 차체 네모 ~ 장애물 최소, 닿은 시간
    barrel, scraped, close = (
        tr.Barrel(s5.BOXES, 0.3),
        0.0,
        99.0,
    )  # 포신이 장애물에 (여유 포함) 닿은 시간, 차체 최소 여유
    barrel.r = np.arange(1.5, 5.21, 0.37)  # 재는 것은 실제 포신 길이로
    for _ in range(int(LIMIT / d.TICK)):
        clock.now += d.TICK
        if slow:
            time.sleep(0.01)
        a = ours.post(
            "/get_action",
            json={
                "position": {"x": us.x, "y": 8, "z": us.z},
                "turret": {"x": utur, "y": upit + shake(us)},
            },
        ).get_json()
        e = theirs.post(
            "/get_action",
            json={
                "position": {"x": en.x, "y": 8, "z": en.z},
                "turret": {"x": tur, "y": pit + shake(en)},
            },
        ).get_json()
        if R.done:
            break
        true_h.append(abs(d.adiff(us.h, R.heading)))  # 포탑이 따로 돌아도 차체 방향을 제대로 아는지
        for job in (getattr(R, "job", None), getattr(R, "prep_job", None)):
            if slow:
                while job is not None and job.is_alive() and computing[0]:
                    time.sleep(0.002)
            elif job is not None:
                job.join(
                    d.TICK
                )  # 판단은 뒤에서 돎: 다음 틱까지 실제로 쓸 수 있는 시간만큼만 기다림
        nu, ne, nq = (
            two(a, "moveWS", "moveAD"),
            two(e, "moveWS", "moveAD"),
            two(e, "turretQE", "turretRF"),
        )
        nw = two(a, "turretQE", "turretRF")
        lag = (
            delay if rnd is None else float(rnd.choice([0.5, 1.0, 1.5, 2.0])) * delay
        )  # 셀45-7: 판단한 틱에는 계산한 만큼 답이 늦어져 명령이 늦게 먹음 (실제 43판: 0.10 -> 0.15 ~ 0.20초)
        if R.decision is not None and not result.get("told"):
            result["told"], lag = (
                True,
                min(0.5, lag + min(0.2, R.decision["ms"] / 1000)),
            )  # 여러 판을 한꺼번에 돌려 부푼 계산 시간은 실제 크기(0.07 ~ 0.19초)로
        for cu, ce, q, w, sec in ((ua, ea, eq, uq, lag), (nu, ne, nq, nw, d.TICK - lag)):
            if q is nq and e.get("fire"):  # 발사는 새 명령이 먹는 순간
                flying.append(Shell(s5.SIGHT.T, s5.SIGHT, (en.x, en.z), tur, pit))
            if sec <= 0:
                continue
            for _ in range(round(sec / 0.05)):
                h0, was, free = us.h, (us.x, us.z, us.h), solid and hull() > 0.0
                us.run(cu, 0.05)
                if free and hull() <= 0.0:
                    if us.v > 2.0:
                        result["bumps"] = result.get("bumps", 0) + 1
                        ours.post(
                            "/collision",
                            json={"objectName": "시험", "position": {"x": us.x, "y": 8, "z": us.z}},
                        )
                    us.x, us.z, us.v = (
                        was[0],
                        was[1],
                        0.0,
                    )  # 나아가지는 못하고, 도는 것은 벽에서 밀려나며 됨 (실제 R16 12-19)
                    for _ in range(20):
                        if hull() > 0.0:
                            break
                        o = min(s5.BOXES, key=lambda o: d.clearance((us.x, us.z), [o]))
                        ax, az = (
                            us.x - min(max(us.x, o.x_min), o.x_max),
                            us.z - min(max(us.z, o.z_min), o.z_max),
                        )
                        n = math.hypot(ax, az) or 1.0
                        us.x, us.z = us.x + 0.1 * ax / n, us.z + 0.1 * az / n
                    else:
                        us.x, us.z, us.h = was
                for sh in list(flying):
                    got = sh.step(0.05, us)
                    if got:
                        flying.remove(sh)
                        theirs.post("/update_bullet", json=got)
                utur = (
                    utur + d.adiff(us.h, h0) + 40 * w[1] * 0.05 * {"E": 1, "Q": -1}.get(w[0], 0)
                ) % 360
                if R.cp is not None:
                    scraped += 0.05 * bool(
                        barrel.touch([(us.x, us.z)], np.array([math.radians(utur)]))[0, 0]
                    )
                    close = min(close, d.clearance((us.x, us.z), s5.BOXES))
                    g = hull()
                    gap, rub = min(gap, g), rub + 0.05 * (g <= 0.0)
                    if g <= 0.0 and not result.get("hull_at"):
                        result["hull_at"] = [round(us.x), round(us.z), round(us.h), round(us.v, 1)]
            upit = min(10.0, max(-5.0, upit + w[3] * sec * {"R": 6.0, "F": -3.5}.get(w[2], 0)))
            h0 = en.h
            en.run(ce, sec)
            tur = (tur + d.adiff(en.h, h0) + 40 * q[1] * sec * {"E": 1, "Q": -1}.get(q[0], 0)) % 360
            pit += q[3] * sec * {"R": 6.0, "F": -3.5}.get(q[2], 0)
        ua, ea, eq, uq = nu, ne, nq, nw
    result["ours"] = R.ours
    result["barrel_s"], result["hull_clear"] = round(scraped, 1), round(close, 1)
    result["hull_gap"], result["hull_s"] = round(gap, 1), round(rub, 1)
    result["heading_err"] = round(max(true_h), 1)
    result["enemy_end"] = (en.x, en.z)
    return name, delay, result


def main(mode="evade", names=None, delays=(0.1,), out=None):
    from tank_autonomy.decide.planning.m4 import scenario as sn

    out = out or tempfile.mkdtemp(prefix="m45_")
    jobs = [(n, mode, dl, out) for dl in delays for n in (names or sorted(sn.load()))]
    with ProcessPoolExecutor(
        min(len(jobs), max(1, (os.cpu_count() or 4) - 4)), max_tasks_per_child=1
    ) as ex:  # 적 서버 모듈이 시나리오를 기억하므로 판마다 새 프로세스
        rs = list(ex.map(run, jobs))
    for n, dl, r in rs:
        if "success" not in r:
            print(n, dl, "!! 끝나지 않음")
            continue
        dc, f = r.get("decision") or {}, r["detection"] or {}
        c = dc.get("chosen") or {}
        print(
            f"{n} 지연 {dl} {'성공     ' if r['success'] else '실패 ' + r['outcome']:12s} 진지 {r['checkpoint']} 도착 {r['arrive_s']} (발견 {f.get('t')}) "
            f"예상 {c.get('t_arrive')} 등급 {c.get('tier')} 바꿈 {len(dc.get('switches') or [])} 판단 {dc.get('ms')} ms "
            f"멈춤 {r['stops_midway']} 쏨 {len(r['shots'])}발 맞음 {r['hit_s']}"
        )
    ok = sum(bool(r.get("success")) for *_, r in rs)
    print(f"== {mode}: {ok} / {len(rs)} 성공   (기록: {out})")
    return rs


if __name__ == "__main__":
    a = sys.argv[1:]
    main(
        a[0] if a else "evade",
        a[1].split(",") if len(a) > 1 and a[1] != "all" else None,
        tuple(float(x) for x in a[2].split(",")) if len(a) > 2 else (0.1,),
        a[3] if len(a) > 3 else None,
    )
