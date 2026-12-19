# ============================================================
# 셀44-5: experiments/planning/m4/sim_stage6.py  (M4-5 우리 서버: 발견하면 달리면서 진지로 피함)
#  - 실행: set M4_FIRE=1 후 python -m experiments.planning.m4.enemy_m4 A2   (창 1, 먼저. 적이 실제로 쏨)
#          python -m experiments.planning.m4.sim_stage6 A2                  (창 2)
#          안 피하는 기준선: python -m experiments.planning.m4.sim_stage6 A2 baseline   (같은 시나리오, 발견해도 계속 Finish 로)
#  - M4-4(sim_stage5)를 그대로 쓰고 act() 에서 '발견한 틱'에 판단을 끼워 넣음
#      발견 -> 인식 결과(적 위치, 포신 좌우·위아래: perception) + 우리 상태 -> evade.Evader.plan
#           -> 진지 하나 + 그쪽 경로 -> 멈추지 않고(달리던 채로) 새 경로로 갈아타서 진지 원 안에 섬
#      인식 결과 말고는 적 정보를 판단에 안 씀. 지금은 적 서버 /state 값을 인식 결과인 것처럼 넘김 (truth.enemy_state.from_enemy_state)
#  - 셀44-8: 판단은 뒤에서 (Thread): 전에는 판단 0.5 ~ 1.5초 동안 응답이 막혔음 -> 달리던 명령을 계속 내고, 끝나면 다음 틱에 갈아탐
#      첫 판단은 바로: 발견 전에 매 틱 '다음 틱의 우리'에서 갈 수 있는 길들을 뒤에서 준비(적 정보 없이) -> 발견한 틱에는 적 조준만 계산해서 그 틱 명령부터 꺾음
#      다시 판단: 적이 보이는 동안 계속. 적이 멈춘 게 보이면 위치 후보를 하나로 줄임
#      갈아타는 조건 = 지금 길의 등급이 안전(0, 1)이 아니고 더 나은 등급의 길이 있을 때만 (왔다갔다 방지)
#  - 성공 = 진지 원 안에 서고 + 안 맞고 + 서 있는 동안 적에게 안 보임 (HOLD 초 지켜봄)
#    실패 종류: hit(맞음) / seen(도착해서 보임) / unknown(포탄 결과가 안 옴) / not_arrived
#  - 셀44-9: 적이 쏴도 안 멈추고 진지까지 감 (첫 A2 실제 실행: 쏘는 순간 STOP 해서 진지에 못 감). 쏜 판은 도착해도 실패로 기록
#      맞았는지는 시뮬레이터가 주는 포탄 정보(enemy_bullets)를 그대로 저장해 두고 나중에 확인
#  - 셀44-10: 성공 기준 변경 (사용자 결정) = 쏴도 '안 맞고' 진지에 도착해서 안 보이면 성공
#      맞았는지: 시뮬레이터가 적 서버에 주는 포탄 결과(hit, x, y, z). 떨어진 곳이 그때 우리 자리에서 HIT_R 안이거나 hit 이 전차면 맞음
#      (실제로 맞았을 때 hit 값이 뭔지는 아직 본 적 없음 -> 그래서 거리도 봄). 포탄 결과가 안 온 발이 있으면 성공으로 안 침
#  - 셀44-11: 적 포탑이 우리 화면에 LOOK 틱 연속으로 보인 뒤에만 판단 (사용자: 이미지로 불리한지 알아야 하니 적이 무조건 보여야 함)
#      그동안은 원래 길로 계속 달림. 피하면서 적이 화면 밖으로 나가면 새 정보 없이 정한 길로 감
#      sim_stage5 의 SAVE_CAM 을 True 로 하면 (지금은 꺼 둠) 시뮬레이터가 보내는 카메라 사진을 logs/M4/cam_<시나리오>_<시각>/ 에 저장
#  - 셀44-15 (사용자 정정): 마주치면 무조건 피하는 게 아님
#      적을 본 즉시 포신(좌우·위아래)을 읽어 누가 먼저 겨누나 판정 (tank_autonomy/decide/planning/m4/aim.py) -> 적이 먼저면 불리 -> 진지로
#      M4-5 시나리오는 일부러 적 포신을 우리보다 유리하게 놓은 '불리한 상황' (scenario 의 gun)
#      주행과 시점은 따로: 적을 본 뒤로는 포탑(= 카메라)이 적을 계속 주시하고, 차체만 진지로 감. 가려지면 마지막 본 자리를 봄
#      성공은 진지 도착뿐. Finish 도착은 성공이 아님
#  - 왜 서 있는 동안 지켜보나: 도착 순간만 안 보이면 성공이라 하면, 적이 막 겨눈 직후 쏘는 걸 놓침
#  - 결과: logs/M4/m4_5_<시나리오>_<evade|baseline>_<시각>.json / .png
# ============================================================
import json
import logging
import math
import sys
import threading
import time as wall
from datetime import datetime

import numpy as np

from experiments.planning.m4 import explain
from experiments.planning.m4 import sim_stage5 as s5
from experiments.planning.truth.enemy_state import from_enemy_state
from tank_autonomy.decide.planning.m4 import aim
from tank_autonomy.decide.planning.m4 import drive as d
from tank_autonomy.decide.planning.m4 import evade as ev
from tank_autonomy.decide.planning.m4 import turret as tr

REPLAN_LEFT = 15.0  # 진지까지 이만큼 남으면 다시 판단 안 함 (m)
HIT_R = 5.0  # 포탄이 떨어진 곳이 우리에게서 이 안이면 맞은 것 (m, 차체 반 길이 3.5 + 여유)
BETTER = 4.0  # 가던 길보다 점수가 이만큼 넘게 좋아야 바꿈 (초). 작으면 이리저리 바꿈
PUSH = 3  # 가라고 했는데 이만큼(틱) 안 움직이면 막힌 것 (부딪힌 직후면 한 틱)
AGAIN = 2  # 같은 진지로 가는 길은 이만큼 잇달아 나아야 바꿈 (번)
OLD = 2.0  # 이만큼까지 지난 준비는 다시 씀 (초)
LOOK = 1  # 화면에 이만큼 연속으로 보여야 판단 (틱). 셀44-15: 본 즉시 (포탑이 계속 주시하므로 첫 장면 뒤에도 계속 보임)
HOLD = 2.5  # 진지에 서서 지켜보는 시간 (초)
EVADE = True
EV = None
STOP = ("STOP", 1.0, "", 0.0)


class Run6(s5.Run):
    def __init__(self):
        super().__init__()
        self.last_cmd = STOP
        self.route_now = s5.ROUTE
        self.decision = None
        self.job = self.box = self.obs_prev = None
        self.barrel, self.hits = (
            None,
            0,
        )  # 포신이 장애물에 닿는지 (turret.Barrel), 앞 틱까지의 충돌 수
        self.live = None  # 틱마다 쓰는 기록 파일
        self.verdict = None  # 포신 판정 (aim.judge): 처음 본 순간 한 번
        self.looks = 0  # 화면에 연속으로 보인 틱 수
        self.obs_last = None  # 마지막으로 본 적 (안 보일 때 길을 다시 만들 때 씀)
        self.stuck_at = 0  # 길을 새로 만들게 한 정지 횟수
        self.prep_job = self.prep = None  # 발견 전 준비 (적 정보 없음)
        self.pushing = self.bumped = 0  # 가라고 했는데 안 움직인 틱 수, 그때까지의 충돌 수
        self.again = 0  # 같은 진지로 가는 더 나은 길이 잇달아 나온 횟수
        self.ready = None  # 마지막으로 끝난 준비 (이번 준비가 늦을 때 씀)
        self.original_risk = None  # 불리로 판정한 때, 원래 길의 쏠 확률
        self.cp = None
        self.t_arrive = None
        self.visible_hold = False
        self.fire_t = None
        self.bullets = {}  # 포탄 결과 (시각 -> 기록)
        self.hit = None
        self.track = []  # 매 틱 기록 (실제 시뮬레이터와 모의 주행을 맞춰 보려고)

    # ---------------- 시점 (포탑) ----------------
    def look(self, cmd):
        """적을 본 뒤로는 포탑이 적(안 보이면 마지막 본 자리)을 주시. 다음 틱의 우리 자리·차체 회전을 미리 넣어 계산"""
        o, p = self.obs_last, self.pose
        if o is None or self.pos is None or p.view is None:
            return "", 0.0, "", 0.0
        turn = (
            d.YAW_FULL * cmd[3] * {"D": 1, "A": -1}.get(cmd[2], 0) * d.TICK
        )  # 차체가 돌면 포탑도 같이 돎
        h, v = math.radians(self.heading + turn / 2), max(0.0, self.speed) * d.TICK
        (self.pos[0] + v * math.sin(h), self.pos[1] + v * math.cos(h))
        if cmd[0] != "W":
            pass
        hits, self.hits = self.collisions - self.hits, self.collisions
        if hits:  # 어딘가 걸림: 포탑 명령이 안 먹으면 차체 방향을 잘못 알게 되므로 한 틱 안 돌림
            return "", 0.0, "", 0.0
        if self.barrel is None:
            self.barrel = tr.Barrel(s5.BOXES)
        pts, turns = self.f.ahead(self.pos, self.heading, self.speed, cmd, tr.HORIZON)
        goal = self.barrel.choose(pts, turns, p.view, [d.bearing(q, (o.x, o.z)) for q in pts])
        err = d.adiff(goal, p.view + turn)
        qw = min(1.0, abs(err) / (aim.YAW_RATE * d.TICK))
        T = s5.SIGHT.T
        lo, hi = T.pitch_limits(*self.pos, p.view)
        up = min(hi - 0.5, max(lo + 0.5, T.need_pitch(self.pos, (o.x, o.z)))) - p.gun_pitch
        rw = min(1.0, abs(up) / ((aim.UP_RATE if up > 0 else aim.DOWN_RATE) * d.TICK))
        return (("E" if err > 0 else "Q", round(qw, 3)) if abs(err) > 3 else ("", 0.0)) + (
            ("R" if up > 0 else "F", round(rw, 3)) if abs(up) > 1.5 else ("", 0.0)
        )

    # ---------------- 판단 (뒤에서 계산 -> 다음 틱에 적용) ----------------
    def get_ready(self, cmd):
        """아직 안 피하는 중: 다음 틱의 우리에서 출발하는 길들을 준비 (적 정보는 안 들어감)"""
        if self.prep_job is not None and self.prep_job.is_alive():
            return
        state = EV.ahead(
            {
                "pos": self.pos,
                "heading": self.heading,
                "speed": max(0.0, self.speed),
                "last": self.last_cmd,
            },
            cmd,
        )
        state = dict(
            {k: v for k, v in state.items() if k not in ("pre", "t0")}, late=ev.JUDGE_S
        )  # 다음 틱 = 시각 0
        box = {"state": state, "due": self.t + d.TICK}
        org = (s5.ROUTE, d.load_places()["finish"], self.f.i)

        def work():
            try:
                box["prep"] = EV.prepare(state, org)
            except Exception as ex:  # noqa: BLE001
                box["error"] = repr(ex)

        self.ready = (
            self.prep if self.prep is not None and "prep" in self.prep else self.ready
        )  # 끝난 준비는 남겨 둠
        self.prep = box
        self.prep_job = threading.Thread(target=work, daemon=True)
        self.prep_job.start()

    def quick(self, t, e):
        """준비해 둔 길로 바로 판정 -> 판정했으면 True (준비가 없거나 예상 자리와 다르면 False -> think 로)"""
        obs, box = from_enemy_state(e), self.prep
        if obs is None or box is None or self.cp is not None or self.job is not None:
            return False
        t0, prep = wall.perf_counter(), None
        if "prep" in box:
            p = box["state"]
            if (
                abs(self.t - box["due"]) <= 0.3
                and math.dist(p["pos"], self.pos) <= 3.0
                and abs(d.adiff(p["heading"], self.heading)) <= 12
            ):
                prep = box["prep"]
        else:
            box = self.ready
        if (
            prep is None
        ):  # 셀44-21: 계산이 늦어도 기다리지 않음 -> 조금 지난 준비로 먼저 피하고, 더 나은 길은 가면서 찾음
            if box is None or self.t - box["due"] > OLD:
                return False
            prep = EV.renew(
                box["prep"],
                {
                    "pos": self.pos,
                    "heading": self.heading,
                    "speed": max(0.0, self.speed),
                    "last": self.last_cmd,
                    "late": ev.JUDGE_S,
                },
                obs,
            )
            if not any(r.drives_ok or r.risky for r, *_ in prep["items"]):
                return False
        first = self.obs_prev is None
        still = not first and math.dist((obs.x, obs.z), self.obs_prev) < 0.3
        out = EV.decide(
            prep,
            obs,
            drift=(0.0,) if still else ev.ENEMY_DRIFT,
            e_delay=ev.E_DELAY if first else 0.0,
        )
        self.obs_prev = (obs.x, obs.z)
        self.apply(out, {"t": t, "obs": obs, "ms": (wall.perf_counter() - t0) * 1000})
        return True

    def think(self, t, e, cmd, stuck=False):
        """발견한 뒤, 적이 보이는 틱마다 부름. cmd = 이 틱에 보내는 명령 (계산하는 동안 이걸로 달림)"""
        obs = self.obs_last if stuck else from_enemy_state(e)  # 안 보이면 마지막으로 본 적
        if obs is None or self.job is not None:
            return
        first = self.obs_prev is None
        still = not first and math.dist((obs.x, obs.z), self.obs_prev) < 0.3
        self.obs_prev = (obs.x, obs.z)
        if (
            not stuck
            and self.cp is not None
            and (
                self.f.phase != "drive"
                or self.route_now.length - self.route_now.s[self.f.i] < REPLAN_LEFT
            )
        ):
            return
        state = EV.ahead(
            {
                "pos": self.pos,
                "heading": self.heading,
                "speed": max(0.0, self.speed),
                "last": self.last_cmd,
            },
            cmd,
        )
        cur = None if self.cp is None or stuck else (self.route_now, self.cp, self.f.i)
        org = (
            (s5.ROUTE, d.load_places()["finish"], self.f.i)
            if self.cp is None and not stuck
            else None
        )
        box = {"t": t, "obs": obs, "cmd": cmd, "stuck": stuck}

        def work():
            t0 = wall.perf_counter()
            try:
                box["out"] = EV.plan(
                    state,
                    obs,
                    current=cur,
                    original=org,
                    drift=(0.0,) if still else ev.ENEMY_DRIFT,
                    e_delay=ev.E_DELAY if first else 0.0,
                )
            except Exception as ex:  # 판단이 죽어도 주행은 계속  # noqa: BLE001
                box["error"] = repr(ex)
            box["ms"] = (wall.perf_counter() - t0) * 1000

        self.box = box
        self.job = threading.Thread(target=work, daemon=True)
        self.job.start()

    def take(self):
        """끝난 판단이 있으면 적용 -> 길을 바꿨으면 True"""
        if self.job is None or self.job.is_alive():
            return False
        box, self.job = self.box, None
        out, _t = box.get("out"), box["t"]
        if out is None:
            print(f"  [판단 오류] {box.get('error')}", flush=True)
            return False
        return self.apply(out, box)

    def apply(self, out, box):
        t = box["t"]
        b, stay = out["best"], out["stay"]
        if self.cp is None:
            self.original_risk, stay = None if stay is None else round(stay.risk, 2), None
        if b is None:
            if self.cp is None:
                print("  [판단] 갈 수 있는 진지가 없음 -> 그대로 감", flush=True)
            return False
        better = stay is not None and ev.worth_switching(
            b, stay, BETTER
        )  # 셀44-21: 훨씬 나은 길을 찾으면 바꿈
        if (
            stay is not None
            and not better
            and not (stay.arrived and not stay.end_hidden and b.rank <= 1)
            and (
                stay.tier <= 1
                or b.tier >= stay.tier
                or b.rank > stay.rank
                or (stay.rank == 0 and b.cost_s >= stay.cost_s)
            )
        ):  # 가던 곳이 서면 보이는 곳이면 숨을 곳으로 바꿈 (셀44-18)
            self.again = 0
            return False
        if (
            stay is not None
            and b.cp == stay.cp
            and stay.arrived
            and not stay.guard_stops
            and not stay.stops_mid
        ):
            self.again += 1  # 셀45-6: 같은 진지로 가는 길만 바꾸는 것은 두 번 잇달아 나을 때만 (실제 R16: 같은 1번으로 8번 바꾸며 좌우로 꺾임)
            if self.again < AGAIN:
                return False
        self.again = 0
        self.cp = next(c for c in d.load_places()["checkpoints"] if c["id"] == b.cp)
        self.route_now = out["route"]
        self.stuck_at = 0
        self.f = d.Follower(
            self.route_now,
            EV.boxes,
            finish=self.cp,
            start="align" if box.get("stuck") else "drive",
            last=self.last_cmd,
            brake_to_center=True,
        )
        o = box["obs"]
        rec = {
            "t": round(t, 1),
            "ms": round(box["ms"]),
            "obs": {
                "x": round(o.x, 1),
                "z": round(o.z, 1),
                "yaw": round(o.yaw, 1),
                "pitch": round(o.pitch, 1),
            },
            "chosen": b.brief(),
            "left_by": "stuck" if box.get("stuck") else "",
            "others": [r.brief() for r in out["results"][1:6]],
            "by_cp": explain.per_cp(out["results"] or [b]),
        }
        if self.decision is None:
            self.decision = dict(rec, switches=[])
        else:
            self.decision["switches"].append(dict(rec, left=stay.brief() if stay else None))
        print(
            f"  [{'판단' if stay is None else '바꿈'} {box['ms']:.0f} ms] {b.cp}번 진지로 (들어가는 쪽 {b.entry:+d}) 예상 {b.t_arrive:.1f}초 뒤 도착 / "
            f"적이 겨누는 시각 {'없음' if b.t_aimed is None else format(b.t_aimed, '.1f')} / 안 보이게 되는 시각 {b.t_hidden:.1f} / 안전 {'예' if b.safe else '아니오'}",
            flush=True,
        )
        try:  # 왜 이 진지인지 (experiments/planning/m4/explain.py). 출력이 실패해도 주행은 계속
            print(
                "\n".join(
                    explain.lines(
                        rec,
                        rec["by_cp"],
                        self.verdict,
                        math.dist(self.pos, (o.x, o.z)),
                        None if stay is None else explain.entry(stay),
                        bool(box.get("stuck")),
                    )
                ),
                flush=True,
            )
        except Exception as ex:  # noqa: BLE001
            print(f"  (판단 이유 출력 실패: {ex!r})", flush=True)
        return True

    def watch_bullets(self, t, e):
        for b in (e or {}).get("bullets") or []:
            if b["t"] in self.bullets:
                continue
            x = b.get("data") or {}
            try:
                away = min(
                    math.dist((float(x["x"]), float(x["z"])), p)
                    for p in [self.pos, *self.ours[-2:]]
                )
            except (KeyError, TypeError, ValueError):
                away = None
            name = str(x.get("hit", "")).lower()
            hit = any(k in name for k in ("tank", "player", "blue")) or (
                away is not None and away <= HIT_R
            )
            self.bullets[b["t"]] = {
                "t": round(t, 1),
                "data": x,
                "away_m": None if away is None else round(away, 1),
                "hit_us": hit,
            }
            print(
                f"  [{t:5.1f}초] 포탄: {x.get('hit')} / 우리와 {'?' if away is None else round(away)} m -> {'맞음!' if hit else '안 맞음'}",
                flush=True,
            )
            if hit and self.hit is None:
                self.hit = round(t, 1)

    def act(self):
        if self.done:
            return STOP
        if not self.map_ok:
            self.hint("맵 확인을 기다리는 중... (Load Map -> m4_near_map.map)")
            return STOP
        if self.t is None or self.pos is None:
            self.hint("우리 위치를 기다리는 중... (/get_action 에 position, turret 이 안 옴)")
            return STOP
        e = s5.enemy_state()
        if self.phase == "대기":
            P = s5.START
            if math.dist(self.pos, (P["x"], P["z"])) > 8:
                self.hint(
                    f"우리 전차가 Start 에 없음 ({self.pos[0]:.0f}, {self.pos[1]:.0f}) -> 시뮬레이터에서 Restart"
                )
                return STOP
            if e is None:
                self.hint(
                    f"적 서버가 안 보임 -> 다른 창에서: set M4_FIRE=1 후 python -m experiments.planning.m4.enemy_m4 {s5.NAME}"
                )
                return STOP
            if not e.get("ready"):
                self.hint(f"적이 준비하는 중... ({e.get('phase')})")
                return STOP
            if e.get("x") is None or math.dist((e["x"], e["z"]), s5.SC["spot"]) > 6:
                self.hint(
                    f"적이 시나리오 자리에 없음 -> 적 서버를 {s5.NAME} 로 켰는지 확인하고 Restart"
                )
                return STOP
            self.phase, self.t0 = "접근", self.t
            print("[출발] 적은 숨어서 대기 중", flush=True)
        t = self.t - self.t0
        self.take()
        cmd = self.f.step(self.pos, self.heading, self.speed)
        if self.phase == "접근" and s5.ROUTE.s[self.f.i] >= s5.SC["trigger_m"]:
            self.phase = "주행"
            print(f"  [{t:5.1f}초] 적에게 출발 신호", flush=True)
        self.sense(t, e)
        self.looks = self.looks + 1 if self.in_camera else 0
        if self.in_camera:
            self.obs_last = from_enemy_state(e) or self.obs_last
            o = self.obs_last
            if o is not None and (
                self.verdict is None or not self.verdict["unfavorable"]
            ):  # 처음 본 순간 + 불리해질 때까지 보이는 동안 계속
                first, self.verdict = (
                    self.verdict is None,
                    aim.judge(
                        s5.SIGHT.T,
                        self.pos,
                        (self.pose.view, self.pose.gun_pitch),
                        (o.x, o.z),
                        (o.yaw, o.pitch),
                    ),
                )
                j = self.verdict
                if first or j["unfavorable"]:
                    print(
                        f"  [판정] 적이 우리를 겨누기까지 {aim.said(j)} / 우리가 적을 겨누기까지 {j['t_ours']:.1f}초 -> "
                        + (
                            "불리 -> 진지로"
                            if j["unfavorable"]
                            else "아직 불리하지 않음 -> 계속 보면서 다시 판정"
                        ),
                        flush=True,
                    )
        danger = EVADE and self.verdict is not None and self.verdict["unfavorable"]
        # 셀45-7: 벽에 막혀 안 나아감 (가라는데 안 움직임) -> 길을 새로. 전에는 장애물 앞에서 '스스로 섰을 때'만 다시 찾아서, 부딪힌 뒤 벽을 밀며 서 있었음
        self.pushing = (
            self.pushing + 1
            if self.f.phase == "drive" and self.f.prev[0] == "W" and abs(self.speed) < 1.0
            else 0
        )
        if (
            self.cp is not None
            and self.job is None
            and self.pushing >= (1 if self.collisions > self.bumped else PUSH)
        ):
            self.f.guard_stops, self.f.phase = self.stuck_at + 1, "align"
            self.pushing, self.bumped = 0, self.collisions
        if (
            EVADE and self.cp is not None and self.f.guard_stops > self.stuck_at
        ):  # 셀45-7: 서기로 한 그 틱에 바로 (전에는 다 선 뒤에만 -> 그사이 다시 출발해 벽을 밀며 3초를 잃음)
            if self.job is None:  # 장애물 앞에서 섬 -> 이 자리에서 길을 새로
                self.think(t, e, STOP, stuck=True)
            cmd = STOP
        elif danger and self.in_camera and self.looks < LOOK and self.cp is None:
            o = from_enemy_state(
                e
            )  # 보기 시작: 위치만 기억해 두고 (멈췄는지 알려고) 판단은 다음 틱
            self.obs_prev = None if o is None else (o.x, o.z)
        elif danger and self.in_camera:
            if self.quick(t, e):
                if self.cp is not None:
                    cmd = self.f.step(self.pos, self.heading, self.speed)  # 새 길의 첫 명령
            else:
                self.think(t, e, cmd)
        if (
            EVADE and self.cp is None and self.job is None and self.phase == "주행"
        ):  # 셀44-21: 불리하지 않다고 본 뒤에도 계속 준비, 판단과 겹쳐 돌리지는 않음
            self.get_ready(cmd)
        shots = (e or {}).get("shots") or []
        if shots and self.fire_t is None:
            self.fire_t = round(t, 1)
            print(f"  [{t:5.1f}초] 적이 쏨! -> 멈추지 않고 계속 감", flush=True)
        self.watch_bullets(t, e)
        v = abs(self.speed)
        if self.f.phase == "drive":
            if self.moving and v < 1.0:
                self.stops += 1
                self.moving = False
            elif 5 < v < 40:
                self.moving = True
        self.ours.append(self.pos)
        if t - self.last_print >= 2.0:
            self.last_print = t
            seen = ("보임" if self.visible else "가려짐") if self.found else "적 안 보임"
            print(
                f"[{t:5.1f}초] ({self.pos[0]:5.1f}, {self.pos[1]:5.1f}) 속도 {v:4.1f} / {seen}",
                flush=True,
            )
        if self.f.phase == "done":
            if self.t_arrive is None:
                self.t_arrive = t
                print(f"  [{t:5.1f}초] 도착 -> {HOLD}초 지켜봄", flush=True)
            self.visible_hold = self.visible_hold or self.visible
            if t - self.t_arrive >= HOLD:
                where = "Finish" if self.cp is None else f"{self.cp['id']}번 진지"
                dodged = f", 적이 {len(shots)}발 쐈지만 안 맞음" if shots else ""
                if self.hit is not None:
                    self.finish(t, False, "hit", f"{where} 도착, 가는 길에 맞음 ({self.hit:.1f}초)")
                elif len(self.bullets) < len(shots):
                    self.finish(
                        t,
                        False,
                        "unknown",
                        f"{where} 도착, 맞았는지 확인 안 됨 (쏜 {len(shots)}발 중 결과 {len(self.bullets)}발)",
                    )
                elif self.cp is None:
                    why = (
                        "기준선"
                        if not EVADE
                        else "적을 발견하지 못함"
                        if self.verdict is None
                        else "불리하지 않다고 판정"
                        if not danger
                        else "갈 수 있는 진지를 못 찾음"
                    )
                    self.finish(t, False, "finish", f"진지로 안 가고 Finish 도착 ({why})" + dodged)
                elif self.visible_hold:
                    self.finish(t, False, "seen", "진지에 섰지만 적에게 보임")
                else:
                    self.finish(t, True, "success", f"{where} 도착, 안 보임{dodged or ', 안 쏨'}")
            return STOP
        if t > s5.TIME_LIMIT:
            self.finish(
                t,
                False,
                "hit" if self.hit is not None else "not_arrived",
                f"{s5.TIME_LIMIT:.0f}초 안에 도착 못 함"
                + ("" if self.hit is None else f", 맞음 ({self.hit:.1f}초)"),
            )
            return STOP
        self.last_cmd = cmd
        self.save_live(e)
        self.track.append(
            [
                round(t, 2),
                *(round(v, 2) for v in (*self.pos, self.heading, self.speed)),
                *cmd,
                *(
                    None if (e or {}).get(k) is None else round(e[k], 1)
                    for k in ("x", "z", "turret_yaw", "turret_pitch")
                ),
                self.visible,
                self.in_camera,
                round(self.pose.view, 1),
                round(self.pose.gun_pitch, 1),
            ]
        )
        return cmd

    def save_live(self, e):
        """틱마다 한 줄씩 저장: 판이 도중에 끝나도 (우리 전차 파괴, 창 닫음) 기록이 남게. 정상으로 끝나면 finish 가 지움"""
        try:
            if self.live is None:
                s5.OUT.mkdir(parents=True, exist_ok=True)
                self.live = s5.OUT / f"live_{s5.NAME}_{datetime.now():%m%d_%H%M%S}.jsonl"
            row = {
                "t": round(self.t - self.t0, 2),
                "us": [round(v, 1) for v in self.pos],
                "heading": round(self.heading, 1),
                "speed": round(self.speed, 1),
                "view": round(self.pose.view, 1),
                "in_camera": self.in_camera,
                "visible": self.visible,
                "cp": None if self.cp is None else self.cp["id"],
                "enemy": {
                    k: (e or {}).get(k)
                    for k in ("x", "z", "turret_yaw", "turret_pitch", "phase", "shots", "bullets")
                },
                "verdict": self.verdict,
                "collided": self.collided,
            }
            with open(self.live, "a", encoding="utf-8") as fp:
                fp.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
        except OSError as ex:
            print(f"  (틱 기록 실패: {ex})", flush=True)

    def finish(self, t, ok, outcome, why):
        self.done = True
        self.phase = "끝"
        e = self.enemy or {}
        shots = e.get("shots") or []
        inside = (
            self.cp is not None
            and self.pos is not None
            and ((self.pos[0] - self.cp["x"]) / (self.cp["w"] / 2)) ** 2
            + ((self.pos[1] - self.cp["z"]) / (self.cp["h"] / 2)) ** 2
            <= 1
        )
        res = {
            "scenario": s5.NAME,
            "kind": s5.SC["kind"],
            "mode": "evade" if EVADE else "baseline",
            "success": ok,
            "outcome": outcome,
            "reason": why,
            "time_s": round(t, 1),
            "arrive_s": None if self.t_arrive is None else round(self.t_arrive, 1),
            "checkpoint": None if self.cp is None else self.cp["id"],
            "inside_circle": bool(inside),
            "stops_midway": self.stops,
            "collisions": self.collisions,
            "collided": self.collided,
            "detection": self.found,
            "verdict": None
            if self.verdict is None
            else {
                k: (v if isinstance(v, bool) else None if math.isinf(v) else round(v, 2))
                for k, v in self.verdict.items()
            },
            "exposed_s": round(
                sum(r[13] for r in self.track if self.found and r[0] >= self.found["t"] - 0.05)
                * d.TICK,
                1,
            ),
            "watched_s": round(sum(r[14] for r in self.track) * d.TICK, 1),
            "original_risk": self.original_risk,
            "decision": self.decision,
            "shots": shots,
            "bullets": list(self.bullets.values()),
            "hit_s": self.hit,
            "shot_after_seen_s": shots[0]["t_after_seen"] if shots else None,
            "enemy_aimed_s": (e["t_yaw_aimed"] - e["t_seen"])
            if e.get("t_seen") and e.get("t_yaw_aimed")
            else None,
        }
        s5.OUT.mkdir(parents=True, exist_ok=True)
        base = s5.OUT / f"{stage()}_{s5.NAME}_{res['mode']}_{datetime.now():%m%d_%H%M%S}"
        with open(f"{base}.json", "w", encoding="utf-8") as fp:
            json.dump(res, fp, ensure_ascii=False, indent=2)
        with open(f"{base}_track.csv", "w", encoding="utf-8-sig") as fp:
            fp.write(
                "t,x,z,heading,speed,ws,ws_w,ad,ad_w,enemy_x,enemy_z,enemy_yaw,enemy_pitch,visible,in_camera,view,gun_pitch\n"
            )
            fp.writelines(
                ",".join("" if v is None else str(v) for v in row) + "\n" for row in self.track
            )
        if self.live is not None:
            self.live.unlink(missing_ok=True)
        try:
            plot(res, self.ours, self.theirs, self.route_now, f"{base}.png")
        except Exception as ex:  # noqa: BLE001
            print(f"  (그림 저장 실패: {ex})")
        f, dc = self.found, self.decision
        print(
            f"\n===== {s5.NAME} [{res['mode']}]: {'성공' if ok else '실패'} - {why} ({t:.1f}초) / 멈춤 {self.stops} / 충돌 {self.collisions}"
        )
        if f:
            print(f"      발견: {f['t']}초, 거리 {f['dist_m']} m, 정면에서 {f['off_deg']}°")
        if dc:
            c = dc["chosen"]
            print(
                f"      판단: {dc['ms']} ms, {c['cp']}번 진지, 예상 도착 {c['t_arrive']}초 -> 실제 도착 {res['arrive_s']}초, 진지 원 안 {'예' if inside else '아니오'}"
            )
        if shots:
            print(f"      적이 발견 후 {shots[0]['t_after_seen']}초에 쏨")
        print(f"[저장] {base}.json / .png\n  Ctrl+C 로 두 서버를 끄면 됩니다", flush=True)


def stage():
    """기록 파일 이름 앞부분: 무작위 시작(R)은 m4_6, 나머지는 m4_5"""
    return "m4_6" if s5.SC["kind"] == "R" else "m4_5"


def plot(res, ours, theirs, route, path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Ellipse, Rectangle

    plt.rcParams["font.family"] = "Malgun Gothic"
    fig, ax = plt.subplots(figsize=(8, 8), dpi=100)
    for o in s5.BOXES:
        ax.add_patch(
            Rectangle((o.x_min, o.z_min), o.x_max - o.x_min, o.z_max - o.z_min, color="#6b7280")
        )
    for c in d.load_places()["checkpoints"]:
        ax.add_patch(Ellipse((c["x"], c["z"]), c["w"], c["h"], fill=False, ec="red", lw=1.2))
        ax.text(c["x"], c["z"], str(c["id"]), color="red", ha="center", va="center", fontsize=9)
    ax.plot(*s5.ROUTE.pts.T, ls="--", color="#9ca3af", lw=1, label="원래 경로")
    if route is not s5.ROUTE:
        ax.plot(*route.pts.T, ls=":", color="#16a34a", lw=1.4, label="피하는 경로 (계획)")
    ax.plot(*np.array(ours).T, color="#1d4ed8", lw=1.8, label="우리")
    if theirs:
        ax.plot(*np.array(theirs).T, color="#dc2626", lw=1.8, label="적")
    f = res["detection"]
    if f:
        ax.plot(
            [f["us"][0], f["enemy"][0]],
            [f["us"][1], f["enemy"][1]],
            color="#dc2626",
            ls=":",
            lw=1.2,
        )
        ax.plot(*f["us"], "s", color="#1d4ed8", ms=8)
        ax.plot(*f["enemy"], "o", color="#dc2626", ms=8, label=f"발견 ({f['dist_m']} m)")
    ax.set(
        xlim=(0, 300),
        ylim=(0, 300),
        aspect="equal",
        title=f"{'M4-6' if res['kind'] == 'R' else 'M4-5'} {res['scenario']} [{res['mode']}]: {'성공' if res['success'] else '실패'} - {res['reason']}",
    )
    ax.legend(loc="lower left")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def setup(name, mode):
    global EVADE, EV
    s5.setup(name)
    EVADE = mode != "baseline"
    if EVADE:
        EV = ev.Evader(s5.SIGHT, s5.BOXES)
        EV.warm()
    s5.R = Run6()


if __name__ == "__main__":
    logging.getLogger("werkzeug").setLevel(logging.ERROR)
    s5.Run = Run6  # /init 이 새 Run 을 만들 때도 이 클래스를 쓰게
    setup(sys.argv[1] if len(sys.argv) > 1 else "", sys.argv[2] if len(sys.argv) > 2 else "evade")
    print(
        f"[M4-5 우리 서버: {s5.NAME} / {'발견하면 진지로 피함' if EVADE else '기준선: 안 피함'}] port {s5.PORT}\n"
        f"  시뮬레이터에서 Load Map -> m4_near_map.map -> Start"
    )
    s5.app.run(host="0.0.0.0", port=s5.PORT, threaded=True)
