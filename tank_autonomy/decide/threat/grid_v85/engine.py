"""Tank Challenge v8.5 simulator grid. No advantage model or control outputs."""
from pathlib import Path
import json, math, argparse
import numpy as np
from camera_geometry import rotation_unity, intrinsics
from perception import select_cw
from src.risk_engine import config
from src.risk_engine.inputs.model import EnemyTrack, InputFrame, InputQuality, OwnState, TerrainGrid, TurretSpec
from src.risk_engine.quality import Q
from src.risk_engine.zones.threat import compute_threat, reach_map, terrain_for_zones, own_point

BASE = Path(__file__).resolve().parent

def finite(v):
    return isinstance(v,(int,float,np.integer,np.floating)) and not isinstance(v,bool) and math.isfinite(v)

def muzzle_input(obs,cam,x,z,own):
    """Return world azimuth, recognition status and uncertainty. The view
    condition flags have no role in determining recognition status."""
    raw = obs.get('turret')
    status = obs.get('muzzle_status','UNKNOWN' if raw is None else 'KNOWN')
    sigma = obs.get('turret_sigma')
    if not finite(sigma) or sigma<0:
        sigma = None
    if status=='UNKNOWN':
        if (own.x,own.z)==(x,z):
            return None,'INVALID',None
        return math.degrees(math.atan2(own.x-x,own.z-z))%360,status,sigma
    if status not in ('KNOWN','AXIS_ONLY') or not finite(raw) or not cam:
        return None,'INVALID',None
    return (math.degrees(math.atan2(cam['x']-x,cam['z']-z))+raw)%360,status,sigma

def terrain(name):
    with np.load(BASE/(name+'.npz'),allow_pickle=False) as data:
        h = data['dem']
        if float(data['cell']) != 0.5 or any(data[k].shape != (600,600) for k in ('dem','surface','coverage')):
            raise ValueError('V8.5 maps require 600 x 600 cells at 0.5 m')
        return TerrainGrid(0,0,float(data['cell']),h.shape[1],h.shape[0],h,
                           np.zeros_like(h,bool),'interface',
                           fill_info={'surface':data['surface'],'coverage':data['coverage']})

def camera_checks(ter,info,shape,point,vfov):
    cam,rot = info.get('stereoCameraLeftPos'),info.get('stereoCameraLeftRot')
    if not cam or not rot:
        return False,False
    start = np.array([cam[a] for a in 'xyz'])
    delta = np.asarray(point)-start
    x,y,z = rotation_unity(*(rot[a] for a in 'xyz')).T @ delta
    k = intrinsics(shape[1],shape[0],vfov)
    fov = z>0 and abs(x*k.fx)<=z*k.cx and abs(y*k.fy)<=z*k.cy
    steps = math.ceil(math.hypot(delta[0],delta[2])/(ter.c/2))
    ray = start[:,None]+delta[:,None]*(np.arange(1,steps)/max(steps,1))
    i,j,inside = ter.idx(ray[0],ray[2])
    visible = np.all(inside & ~ter.b[i,j] & (ray[1]>ter.surface[i,j]))
    return bool(fov),bool(visible)

class ThreatEngine:
    def __init__(self,name='shortdist',grid=None):
        self.cfg = config.load()
        self.grid = grid if grid is not None else terrain(name)
        p = self.cfg['turret_local']
        self.tu = TurretSpec(p['yaw_rate_deg_s_per_weight'],p['pitch_rate_deg_s'],
                             p['pitch_min_deg'],p['pitch_max_deg'],'local')
        c = self.cfg['zones']['cell_m']
        self.X,self.Z = np.meshgrid(*[(np.arange(round(n*self.grid.cell_m/c))+.5)*c
                                     for n in (self.grid.nx,self.grid.nz)])

    def update(self,info,shape,obs,n=None):
        t = info['time']
        p = info['playerPos']
        own = OwnState(t,p['x'],p['y'],p['z'],info.get('playerSpeed'),info.get('playerBodyX'),
                       info.get('playerBodyY'),info.get('playerBodyZ'),info.get('playerTurretX'),
                       info.get('playerTurretY'),None)
        q = InputQuality(own=Q.OK,own_pose=Q.OK,mode='simulation',terrain=Q.OK,turret=Q.OK)
        frame = InputFrame(1,t,own,[],self.grid,self.tu,[],q)
        ter,_ = terrain_for_zones(frame,self.cfg)
        zc = self.cfg['zones']
        # Keep the friendly observation condition unchanged from v8.0.
        radius = reach_map(ter,own.x,own.z,self.X,self.Z,zc,self.tu,directional=False)[0]
        obs = dict(obs or {})
        if 'angle' in obs:
            # A raw Unified result may include a distance-based top-level fallback.
            select_cw(obs)
        pos = obs.get('pos')
        valid = (isinstance(pos,(list,tuple,np.ndarray)) and np.shape(pos)==(3,)
                 and all(finite(v) for v in pos) and bool(ter.idx(pos[0],pos[2])[2]))
        state = obs.get('state','OBSERVED') if valid else 'LOST'
        quality = {'OBSERVED':Q.OK,'LOST':Q.LOST,'PREDICTED':Q.PREDICTED}[state]
        x,y,z = pos if valid else (None,None,None)
        fov,los,inside = False,False,False
        az,status,sigma = None,'INVALID',None
        if valid:
            fov,los = camera_checks(ter,info,shape,pos,self.cfg['camera_vfov_deg'])
            inside = radius is not None and math.hypot(x-own.x,z-own.z)<=radius
            cam = info.get('stereoCameraLeftPos')
            az,status,sigma = muzzle_input(obs,cam,x,z,own)
            if state in ('PREDICTED','LOST'):
                status='PREDICTED_AIM'
        conditions = bool(fov and los and inside and state=='OBSERVED')
        track = EnemyTrack('E',t,state,t if state=='OBSERVED' else None,None,x,z,obs.get('pos_cov'),
                           obs.get('speed'),obs.get('speed_dir'),az,sigma,None,
                           'tank',obs.get('conf'),quality,muzzle_status=status)
        frame.tracks.append(track)
        q.tracks['E'] = quality
        result = compute_threat(frame,self.cfg)
        result.flags['own_point'] = own_point(frame,ter,self.cfg)
        result.flags['own_cell'] = result.level_at(own.x,own.z)
        result.flags['observation'] = dict(in_camera=fov,clear_los=los,in_own_range=inside,
            position_reason=obs.get('pos_reason') if valid else (obs.get('pos_reason') or ('INVALID_POSITION' if obs else 'NOT_DETECTED')),
            turret_from=obs.get('turret_from'),cw_known=obs.get('cw_known'),
            applied_sigma_deg=sigma,raw_sigma_deg=obs.get('cw_sigma_raw'),
            muzzle_status=status,axis_assumed=status=='UNKNOWN',
            all_met=conditions,own_radius_m=radius,track_state=state,frame=n)
        return result

def run(name,source,folder):
    engine = ThreatEngine(name)
    folder.mkdir(parents=True,exist_ok=True)
    if source.is_dir():
        from perception import record
        observations = folder/'observations.jsonl'
        record(source, observations)
        source = observations
    summaries = []
    for line in source.read_text(encoding='utf8').splitlines():
        row = json.loads(line)
        g = engine.update(**row)
        n = int(row['n'])
        layer = g.layers.get('E',{})
        np.savez_compressed(folder/f'{n}.npz',level=g.level,lower=g.lower,upper=g.upper,
                            trajectory_checked=layer.get('trajectory_checked',np.zeros_like(g.level,bool)),
                            trajectory_collision=layer.get('trajectory_collision',np.zeros_like(g.level)),
                            origin=g.origin,cell_m=g.cell_m)
        r = g.flags.get('range_circle',{}).get('E',{})
        summary = dict(version=g.param_version,map=name,cell_m=g.cell_m,shape=list(g.level.shape),**g.flags['observation'],enemy_radius_m=r.get('radius_exact_m'),
                       own_point=g.flags['own_point'],own_cell=g.flags['own_cell'],
                       trajectory=g.flags.get('trajectory',{}).get('E'),
                       terrain_slope=g.flags.get('tilt_slope',{}).get('E'),
                       muzzle_pitch_limits_deg=r.get('pitch_limits_deg'),
                       assumed=r.get('assumed',False),sector=g.flags.get('sectors',{}).get('E'),
                       counts=g.counts(),reasons=g.reasons)
        print(n,r.get('radius_m'),g.counts())
        summaries.append(summary)
    (folder/'summary.json').write_text(json.dumps(summaries,ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--map',choices=['shortdist','longdist'],default='shortdist')
    cli.add_argument('--input',type=Path,default=BASE/'sample.jsonl')
    cli.add_argument('--output',type=Path)
    args = cli.parse_args()
    run(args.map,args.input,args.output or BASE/('output_'+args.map))
