"""C1.04 v3.2 수동 시험 기록기. Python 3.9+, Flask. 무기 제어·예측 기능 없음."""
import argparse, csv, hashlib, json, math, os, sys, threading, time
from pathlib import Path
from datetime import datetime


# 이전 close_aim 실행에서 확인한 초기화 값. 다른 맵의 지면 높이는 다를 수 있다.
INIT_CONFIG = dict(startMode='start',
                   blStartX=200.0,blStartY=8.0,blStartZ=100.0,
                   rdStartX=61.0,rdStartY=20.5,rdStartZ=190.0,
                   trackingMode=False,enemyTracking=False,logMode=True,
                   detectMode=False,stereoCameraMode=False,saveSnapshot=False,
                   saveLog=False,saveLidarData=False,saveStereoCamera=False,lux=30000)
SCENARIO_SPLIT_M = 150.0
ANGLES = ('playerBodyX','playerBodyY','playerBodyZ','playerTurretX','playerTurretY')
COLS = ['episode','reason','sim_time','t_recv','quality','x','y','z',*ANGLES,'playerSpeed']
GT = ['episode','sim_time','t_recv','source','ex','ey','ez','distance_reported','d_h','d_3','band_h','band_3','review']
MARK = ['episode','demo','t_mark','snapshot_time','snapshot_recv','recv_gap_s','snapshot_quality','input_review','scenario_review']
EVENT = ['episode','event_index','t_recv','last_info_time','x','y','z','hit','association','mark_recv','review']
def num(x):
    return type(x) in (float,int) and math.isfinite(x)
def valid_pos(p):
    return all(num(i) for i in p) and all(0<=p[i]<=300 for i in (0,2))
def xyz(p):
    return [p.get(k) for k in 'xyz'] if isinstance(p,dict) else [None]*3
def band(d):
    return None if not num(d) else ('NEAR' if d<SCENARIO_SPLIT_M else 'FAR')
def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest() if p else None

class Timeline:
    def __init__(self):
        self.n=0
        self.pending=False
        self.last=None
        self.back=[]
    def step(self,t):
        reason=None
        if self.pending:
            reason='init'
        elif self.last is None:
            reason='receiver_start'
        elif t==self.last:
            self.back=[]
            return False,'Q_DUPLICATE'
        elif t<self.last:
            if self.back and t>self.back[-1]:
                self.back.append(t)
            else:
                self.back=[t] if t<2 else []
            if len(self.back)<3:
                return False,'Q_OUT_OF_ORDER'
            reason='time_reset_without_init'
        if reason:
            self.n+=1
        self.pending=False
        self.last=t
        self.back=[]
        return True,reason

class Session:
    def __init__(self,folder,demo,mode,interval,version,mapfile=None):
        self.folder=Path(folder)
        self.folder.mkdir(parents=True,exist_ok=False)
        self.lock=threading.RLock()
        self.clock=Timeline()
        self.demo=demo
        self.mode=mode
        self.interval=interval
        self.files=[]
        self.sound=lambda code:None
        from watch import Watch
        src=Path(__file__).resolve().parent/'output/mid.json'
        if not src.exists():src=src.parents[2]/'space541/output/mid.json'
        if not src.exists():src=src.parents[2]/'circle541/output/mid.json'
        self.watch=Watch(json.loads(src.read_text(encoding='utf8')) if src.exists() else [])
        self.journal=self.open('circle_results.jsonl')
        print('중거리 실측 표본',len(self.watch.pool),'http://127.0.0.1:5000/circle')
        self.reset()
        self.raw=self.open('received.jsonl')
        self.errors=self.open('errors.jsonl')
        for name,header in [('inputs',COLS),('evaluation_gt',GT),('marks',MARK),('events',EVENT)]:
            out=csv.writer(self.open(name+'.csv','utf-8-sig'))
            out.writerow(header)
            setattr(self,name,out)
        self.meta=dict(rule_version='C1.04 v3.2',scope='manual evidence only',init_response=INIT_CONFIG,demo=demo,
            declared_mode=mode,declared_version=version,request_interval_s=interval,
            split_distance_m=SCENARIO_SPLIT_M,rule='near_lt_far_ge',risk_range=None,
            length_unit='simulator unit',map_sha256=digest(mapfile),code_sha256=digest(__file__),
            start=datetime.now().astimezone().isoformat(),gt_source='gt_dev',seed=None)
        self.meta['config_sha256']=hashlib.sha256(json.dumps([mode,demo,interval,version,SCENARIO_SPLIT_M,INIT_CONFIG,self.meta['map_sha256']]).encode()).hexdigest()
        self.save()
    def open(self,name,enc='utf-8'):
        f=(self.folder/name).open('w',encoding=enc,newline='',buffering=1)
        self.files.append(f)
        return f
    def save(self):
        (self.folder/'run_meta.json').write_text(json.dumps(self.meta,indent=2,ensure_ascii=False),encoding='utf-8')
    def close(self):
        self.meta['end']=datetime.now().astimezone().isoformat()
        self.save()
        for f in self.files:
            f.close()
    def reset(self):
        self.watch.reset()
        self.ambiguous_until=0
        self.current=None
        self.marked=None
        self.count=0
        self.hits=0
        self.origin=None
        self.changed=False
        self.seen_init=False
        self.warned=set()
    def note(self,r,msg):
        print(msg,flush=True)
        print(json.dumps(dict(t_recv=r,episode=self.clock.n,reason=msg),ensure_ascii=False),file=self.errors)
    def info(self,d,r):
        t=d.get('time')
        if not num(t) or t<0:
            self.current=None
            self.clock.back=[]
            self.note(r,'Q_INVALID time')
            return
        ok,reason=self.clock.step(t)
        if not ok:
            self.note(r,reason)
            return
        if reason:
            self.reset()
            self.seen_init=reason=='init'
        ep=self.clock.n
        self.count+=1
        p=xyz(d.get('playerPos'))
        e=xyz(d.get('enemyPos'))
        if self.count<=3 or self.count%20==0:
            print(f"[/info] t={t:.2f} 아군 XYZ={p} 상대 XYZ={e}",flush=True)
        for who,coords in (("아군",p),("상대",e)):
            why = None
            if not valid_pos(coords):
                why="좌표 누락 또는 범위 확인"
            elif coords[1]<0:
                why="Y 음수 · 지형 아래인지 확인"
            elif coords==[0,0,0]:
                why="원점 좌표 확인"
            if why and (who,why) not in self.warned:
                self.note(r,f"{who} {why} {coords}")
                self.warned.add((who,why))
        angles=[d.get(k) for k in ANGLES]
        q='Q_OK'
        if None in p+angles:
            q='Q_MISSING'
        elif not valid_pos(p) or not all(num(a) and -360<=a<=360 for a in angles):
            q='Q_INVALID'
        elif self.count==1:
            q='Q_INIT_PENDING'
        if valid_pos(p):
            if self.origin is None:
                self.origin=p[::2]
            self.changed |= p[::2]!=self.origin
        self.inputs.writerow([ep,reason,t,r,q,*p,*angles,d.get('playerSpeed')])
        dh=d3=None
        reported=d.get('distance')
        review=[]
        if valid_pos(p) and valid_pos(e):
            dh=math.dist(p[::2],e[::2])
            d3=math.dist(p,e)
            if not num(reported) or abs(reported-d3)>0.01:
                review.append('CHECK_DISTANCE')
            if band(dh)!=band(d3):
                review.append('METRIC_DISAGREES')
            if e[1]<0:
                review.append('CHECK_NEGATIVE_Y')
        else:
            review.append('INVALID_POSITION')
        if not self.changed:
            review.append('NO_XZ_CHANGE_SEEN')
        if self.mode=='Versus':
            review.append('VERSUS_UNVERIFIED')
        self.evaluation_gt.writerow([ep,t,r,'gt_dev',*e,reported,dh,d3,band(dh),band(d3),'|'.join(review)])
        self.watch.frame=None
        if q=='Q_OK' and valid_pos(e):
            self.watch.update(r,p+angles[-2:],e)
        self.current=(t,r,q,band(dh),band(d3),review)
        self.record_frame(d,r,t,reason,q,p,e,dh,d3,review)
        if self.count==1 or self.count%10==0:
            print(f"[구간 {ep}] t={t:.2f} XZ={p[::2]} 좌표변화={self.changed} {q} GT 검토={review}",flush=True)
    def mark(self):
        with self.lock:
            r=time.perf_counter()
            if not self.current or self.clock.pending:
                self.note(r,'[SPACE] 최신 관측 대기 중. 표시 생략')
                return False
            t,tr,q,h,b,review=self.current
            overlap=(self.marked is not None and r-self.marked<=6) or r<=self.ambiguous_until
            flags=list(review)
            if overlap:
                self.ambiguous_until=r+6
                self.marked=None
                self.watch.locked=None
                flags.append('AMBIGUOUS')
            flags.append('SPACE')
            if not self.seen_init:
                flags.append('INIT_UNCONFIRMED')
            if q!='Q_OK':
                flags.append(q)
            if r-tr>3*self.interval:
                flags.append('CHECK_RECV_GAP')
            if r<tr:
                flags.append('CLOCK_ERROR')
            expect=self.expected
            if self.connection(r)!='ACTIVE':
                flags.append('LINK_UNVERIFIED')
            if h!=expect or b!=expect:
                flags.append('CHECK_SCENARIO')
            self.marks.writerow([self.clock.n,self.demo,r,t,tr,r-tr,q,'|'.join(flags) or 'REVIEW_REQUIRED',h if h==b else None])
            if overlap:
                self.sound("warn")
                print('[SPACE] 결과 전 연속 입력. 표시 보존, 6초간 자동 연결 보류',flush=True)
                return False
            self.marked=r
            self.sound("mark" if q=="Q_OK" and 0<=r-tr<=.85 else "warn")
            print(json.dumps(self.watch.mark(r),ensure_ascii=False),file=self.journal)
            print(f"[SPACE] MARK 구간 {self.clock.n} 참조 시각 {t:.3f} 검토 {flags}",flush=True)
            return True
    def impact(self,d,r):
        pending=self.clock.pending or not self.clock.n
        if not pending:
            self.hits+=1
        blocked=not pending and r<=self.ambiguous_until
        possible=not pending and not blocked and self.marked is not None and 0<=r-self.marked<=6
        self.events.writerow([None if pending else self.clock.n,None if pending else self.hits,r,
            None if pending else self.clock.last,*xyz(d),d.get('hit'),
            'CANDIDATE_ONLY' if possible else 'AMBIGUOUS' if blocked else 'UNLINKED',self.marked if possible else None,'INCONCLUSIVE'])
        self.sound('linked' if possible else 'warn')
        if possible:
            res=self.watch.result(r,xyz(d))
            if res:print(json.dumps(res,ensure_ascii=False),file=self.journal)
        self.marked=None
        print('[결과 수신]',d.get('hit'),'MARK 후보' if possible else '연속 입력 보류' if blocked else '미연결',flush=True)
    def receive(self,path,d):
        with self.lock:
            r=time.perf_counter()
            raw={k:v for k,v in d.items() if k!='lidarPoints'} if isinstance(d,dict) else d
            if isinstance(raw,dict) and isinstance(d.get('lidarPoints'),list):
                raw['lidar_count']=len(d['lidarPoints'])
            print(json.dumps(dict(path=path,t_recv=r,wall_time=time.time(),data=raw),ensure_ascii=False),file=self.raw)
            if path=='/init':
                self.clock.pending=True
                self.reset()
            elif path in ('/info','/update_bullet') and not isinstance(d,dict):
                if path=='/info':
                    self.current=None
                self.note(r,'Q_INVALID '+path)
            elif path=='/info':
                self.info(d,r)
            elif path=='/update_bullet':
                self.impact(d,r)
            elif path=='/get_action':
                self.note(r,'Tracking 요청 감지. 수동 시험 설정을 확인하세요.')

def app_for(session):
    from flask import Flask,request,jsonify
    app=Flask(__name__)
    @app.get('/circle')
    def circle():
        return (Path(__file__).resolve().parent/'output/atlas.html').read_text(encoding='utf8')
    @app.get('/live')
    def circle_data():
        with session.lock:
            return jsonify(session.watch.view(time.perf_counter()))
    @app.get('/init')
    @app.get('/start')
    @app.post('/info')
    @app.post('/get_action')
    @app.post('/update_bullet')
    @app.post('/collision')
    @app.post('/update_obstacle')
    def collect():
        path=request.path
        if path=='/info' and request.remote_addr=='127.0.0.1':
            from space_input import identify
            identify(session,request.environ.get('REMOTE_PORT'))
        session.receive(path,request.get_json(force=True,silent=True))
        if path=='/init':
            print("[/init]",INIT_CONFIG,flush=True)
            return jsonify(INIT_CONFIG)
        if path=='/start':
            # 초기화 도중의 시작 폴링에만 응답하고, 이후 사용자가 건 일시정지는 유지한다.
            return jsonify(control="start" if session.clock.pending else "")
        if path=='/get_action':
            return jsonify({**{k:dict(command='',weight=0.0) for k in ('moveWS','moveAD','turretQE','turretRF')},'fire':False})
        return jsonify(status='OK' if path=='/update_bullet' else 'success',control='')
    return app

def run(s):
    from werkzeug.serving import make_server
    import logging
    logging.getLogger('werkzeug').setLevel(logging.WARNING)
    server=make_server('127.0.0.1',5000,app_for(s),threaded=False)
    try:
        red=make_server('127.0.0.1',5100,s.red_app(),threaded=False)
    except BaseException:
        server.server_close()
        raise
    red_thread=threading.Thread(target=red.serve_forever,daemon=True)
    red_thread.start()
    th=threading.Thread(target=server.serve_forever,daemon=True)
    th.start()
    try:
        print('기록 폴더',s.folder.resolve())
        if os.name=='nt':
            from space_input import run as monitor
            monitor(s)
        else:
            print('Windows 외 환경은 Enter 수동 표시만 지원합니다.')
            while True:
                input()
                s.mark()
    except (KeyboardInterrupt,EOFError):
        pass
    finally:
        server.shutdown()
        server.server_close()
        th.join()
        red.shutdown()
        red.server_close()
        red_thread.join()

def review(folder):
    folder=Path(folder)
    def read(name):
        with (folder/name).open(encoding='utf-8-sig') as f:
            return list(csv.DictReader(f))
    marks={(r['episode'],r['t_mark']):r for r in read('marks.csv')}
    events=read('events.csv')
    groups=sorted({r['episode'] for r in read('inputs.csv')}|{k[0] for k in marks}|{r['episode'] for r in events if r['episode']},key=int)
    fields=['episode','demo','snapshot_time','snapshot_recv','input_review','scenario_review',
            'n_reports','candidate_hit_raw','association','result','reason']
    with (folder/'review.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fields,extrasaction='ignore')
        w.writeheader()
        for ep in groups:
            reports=[r for r in events if r['episode']==ep]
            matches=[r for r in reports if r['association']=='CANDIDATE_ONLY' and (ep,r['mark_recv']) in marks]
            candidate=matches[0] if matches else {}
            m=marks.get((ep,candidate.get('mark_recv')),{})
            reason=f'MARK_CANDIDATES={len(matches)} / REPORTS={len(reports)}'
            w.writerow(dict(m,episode=ep,n_reports=len(reports),candidate_hit_raw=candidate.get('hit'),
                            association=candidate.get('association'),result='INCONCLUSIVE',reason=reason))
    return len(groups)
