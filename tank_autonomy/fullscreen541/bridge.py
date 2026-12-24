"""기존 TankChallenge 상대 시나리오와 C1.04 수동 기록기 연결."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
import time
from datetime import datetime
from collections import Counter
from flask import request, jsonify
import recorder as rec

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
PRESETS={'close_aim':'NEAR','close_noaim':'NEAR','far':'FAR'}


class Linked(rec.Session):
    def __init__(self,folder,engine,demo,interval,version,mapfile=None):
        self.engine=engine
        self.scenario=engine.SCENARIO
        self.expected=PRESETS[self.scenario]
        self.last_reply=None
        self.replies=0
        self.recent_state=None
        super().__init__(folder,demo,'Simulation',interval,version,mapfile)
        self.meta.update(planned_scenario=self.scenario,enemy_server=True,scenario=self.scenario,expected_band=self.expected,
                         engine_sha256=rec.digest(engine.__file__),
                         bridge_sha256=rec.digest(__file__),ports={'manual':5000,'scenario':5100})
        self.save()
        self.frames=csv.writer(self.open('scenario_check.csv','utf-8-sig'))
        self.frames.writerow(['episode','sim_time','scenario','demo','expected_band','d_h','d_3',
                             'band_h','band_3','range_check','link_5100','n_replies','quality','review','status'])
        self.redlog=self.open('red_requests.jsonl')
        self.last_report=None

    def reset(self):
        super().reset()
        self.last_reply=None
        self.replies=0
        self.last_report=None
        self.recent_state=None
        e=self.engine
        st=e.S
        with st.lock:
            st.drv=e.Driver()
            st.player_xz=st.enemy_xz=st.last_sim_t=None
            st.enemy_body=st.enemy_turret_raw=None
            st.ctrl=st.cover_t=st.plan=st.tchk=st.trigger_t=None
            st.triggered=st.fallen=st.edge_warned=False
            st.plan_i=st.e_flips=st.n_enemy=0
            st.e_sign=st.turret_world_mode=None
            if hasattr(st,'positions'):
                st.positions.reset()

    def connection(self,r):
        if self.last_reply is None:
            return 'NO_ACTION'
        return 'ACTIVE' if r-self.last_reply<=3*self.interval else 'STALE'

    def record_frame(self,d,r,t,reason,q,p,e,dh,d3,flags):
        st=self.engine.S
        with st.lock:
            st.segment=self.clock.n
            st.last_sim_t=t
            st.player_xz=tuple(p[::2]) if rec.valid_pos(p) else None
            st.enemy_xz=tuple(e[::2]) if rec.valid_pos(e) else None
            if rec.num(d.get('enemyBodyX')):
                st.enemy_body=d['enemyBodyX']%360
            if rec.num(d.get('enemyTurretX')):
                st.enemy_turret_raw=d['enemyTurretX']
        self.recent_state=r
        h,b=rec.band(dh),rec.band(d3)
        link=self.connection(r)
        check=('UNKNOWN' if not h or not b else 'METRIC_CONFLICT' if h!=b else
               'MATCH' if h==self.expected else 'MISMATCH')
        if not self.seen_init:
            flags=flags+['NO_INIT']
        status=('CHECK_INPUT' if q!='Q_OK' or flags else 'CHECK_LINK' if link!='ACTIVE'
                else 'RANGE_ONLY_OK' if check=='MATCH' else 'CHECK_RANGE')
        self.frames.writerow([self.clock.n,t,self.scenario,self.demo,self.expected,dh,d3,h,b,
                              check,link,self.replies,q,'|'.join(flags),status])
        key=(link,check,status)
        if key!=self.last_report or self.count%20==0:
            print(f"[{self.scenario}] XZ={dh}m XYZ={d3}m 5100={link} 응답={self.replies} 거리={h}/{b} {check} {status}",flush=True)
            self.last_report=key

    def red_app(self):
        engine=self.engine
        app=engine.enemy
        original=app.view_functions['enemy_action']
        def wrapped():
            with self.lock:
                d=request.get_json(silent=True,force=True) or {}
                p=rec.xyz(d.get('position')) if isinstance(d,dict) else [None]*3
                now=time.perf_counter()
                if not self.seen_init or not self.current or self.clock.pending:
                    status='WAIT_INIT_INFO'
                elif now-self.recent_state>3*self.interval:
                    status='WAIT_FRESH_INFO'
                elif engine.S.player_xz is None or not rec.valid_pos(p):
                    status='INVALID_POSITION'
                else:
                    status='OK'
                response=None
                if status=='OK':
                    try:
                        response=app.make_response(original())
                        if response.status_code==200:
                            self.last_reply=time.perf_counter()
                            self.replies+=1
                        else:
                            status='HTTP_ERROR'
                    except Exception as err:
                        status='ENGINE_ERROR'
                        self.note(now,repr(err))
                if response is None:
                    response=jsonify(engine.stop_cmd())
                print(json.dumps(dict(episode=self.clock.n,t_recv=now,scenario=self.scenario,
                     status=status,http=response.status_code,position=p),ensure_ascii=False),file=self.redlog)
                if status!='OK' or self.replies==1:
                    print('[5100 /get_action]',status,flush=True)
                return response
        app.view_functions['enemy_action']=wrapped
        return app


def summarize(folder):
    rec.review(folder)
    with (folder/'scenario_check.csv').open(encoding='utf-8-sig') as f:
        rows=list(csv.DictReader(f))
    with (folder/'review.csv').open(encoding='utf-8-sig') as f:
        reviews={r['episode']:r for r in csv.DictReader(f)}
    with (folder/'summary.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['episode','scenario','demo','frames','active_frames','near','far','range_only_ok',
                    'n_reports','review_reason','result'])
        for ep in dict.fromkeys(r['episode'] for r in rows):
            a=[r for r in rows if r['episode']==ep]
            bands=Counter(r['band_h'] for r in a if r['band_h']==r['band_3'])
            v=reviews.get(ep,{})
            w.writerow([ep,a[0]['scenario'],a[0]['demo'],len(a),sum(r['link_5100']=='ACTIVE' for r in a),
                        bands['NEAR'],bands['FAR'],sum(r['status']=='RANGE_ONLY_OK' for r in a),
                        v.get('n_reports'),v.get('reason'),'INCONCLUSIVE'])


def main(scenario):
    parser=argparse.ArgumentParser()
    parser.add_argument('--demo',choices=['DEMO-SF','DEMO-SR','DEMO-L','UNASSIGNED'],
                        default='DEMO-L' if scenario=='far' else 'UNASSIGNED')
    parser.add_argument('--interval',type=float,default=.5)
    parser.add_argument('--version',default='unknown')
    args=parser.parse_args()
    if not .1<=args.interval<math.inf:
        parser.error('Interval 값을 확인하세요.')
    if args.demo!='UNASSIGNED' and ((scenario=='far') != (args.demo=='DEMO-L')):
        parser.error('근거리와 원거리 시연 구분이 맞지 않습니다.')
    if not (ROOT/'enemy_scenarios.py').exists():
        raise SystemExit('fullscreen541 폴더를 기존 enemy_scenarios.py 옆에 넣으세요. 현재 상위 경로: '+str(ROOT))
    os.chdir(ROOT)
    sys.path.insert(1,str(ROOT))
    os.environ['TANK_SCENARIO']=scenario
    import enemy_scenarios as engine
    if engine.SCENARIO!=scenario:
        raise RuntimeError('선택한 시나리오와 실제 엔진이 다릅니다.')
    with engine.player.test_request_context('/init'):
        config=engine.init().get_json()
    rec.INIT_CONFIG.update(config)
    rec.INIT_CONFIG.update(trackingMode=False,enemyTracking=True,logMode=True)
    # 원래 엔진의 <= 비교를 부동소수점에서 < 150과 동일하게 맞춘다.
    engine.TRIGGER_DIST=math.nextafter(rec.SCENARIO_SPLIT_M,-math.inf)
    mapfile=Path(engine.MAP_FILE if scenario=='far' else engine.CLOSE_MAP_FILE)
    folder=ROOT/'sim5000'/'logs'/datetime.now().strftime('run_%Y%m%d_%H%M%S_%f_'+scenario)
    s=Linked(folder,engine,args.demo,args.interval,args.version,mapfile if mapfile.is_file() else None)
    print('선택',scenario,'시연',args.demo,'아군 수동 5000 / 상대 시나리오 5100')
    try:
        rec.run(s)
    finally:
        s.close()
        summarize(folder)
        print('종료',folder.resolve()/'summary.csv')
        import zone
        from collections import Counter
        print('이번 실행 표시',len(zone.read(folder/'marks.csv')),'결과',dict(Counter(r['association'] for r in zone.read(folder/'events.csv'))))
        try:
            zone.scan(True)
            checked=[r for r in zone.read(zone.REVIEW) if r['run']==folder.name] if zone.REVIEW.exists() else []
            marks=zone.read(folder/'marks.csv')
            events=zone.read(folder/'events.csv')
            report={'실행':folder.name,'Space 표시 수':len(marks),'결과 수':len(events),
                    '시간상 연결 후보':sum(r['association']=='CANDIDATE_ONLY' for r in events),
                    '중복 보류':sum(r['association']=='AMBIGUOUS' for r in events),
                    '검토표 중거리 MARK':sum(r['source']=='MARK' for r in checked),
                    '검토표 중거리 PROXY':sum(r['source']=='PROXY' for r in checked)}
            text='\n'.join(f'{k} = {v}' for k,v in report.items())
            (folder/'capture_summary.txt').write_text(text,encoding='utf-8-sig')
            (HERE/'latest.txt').write_text(text,encoding='utf-8-sig')
            print(text)
        except (OSError,ValueError,KeyError,SystemExit) as exc:
            print('원본 보존. 검토표 생성 실패',exc,'Excel을 닫고 python fullscreen541/zone.py scan 실행')
