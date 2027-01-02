"""Simulation only. Read team stereo pairs without importing scoring labels."""
import sys, os, json, math
from pathlib import Path
import numpy as np

BASE = Path(__file__).resolve().parent
MODEL = BASE / 'vendor' / 'final_operating_model'

def select_cw(r, distance=None):
    """Use the CW verdict at every distance, both before and after stereo localization."""
    a = r.get('angle') or {}
    known = a.get('known')
    def number(v):
        return isinstance(v,(int,float,np.integer,np.floating)) and not isinstance(v,bool) and math.isfinite(v)
    angle, sigma, pitch = (a.get(k) for k in ('rel','sigma','pitch'))
    valid = isinstance(known,(bool,np.bool_))
    state = 'INVALID'
    if valid and not known:
        state = 'UNKNOWN'
    elif valid and number(angle) and number(sigma) and sigma>=0:
        state = 'KNOWN'
    use = state == 'KNOWN'
    r.update(muzzle_status=state, turret_from='CW', turret=angle%360 if use else None,
             turret_sigma=sigma if use and number(sigma) and sigma>=0 else None,
             turret_pitch=pitch if use and number(pitch) else None,
             cw_known=bool(known) if valid else None,
             cw_sigma_raw=sigma if number(sigma) and sigma>=0 else None,
             cw_conf=a.get('conf'),cw_spread=a.get('spread'))


def detector():
    os.environ.setdefault('YOLO_CONFIG_DIR', str(BASE / '.yolo'))
    sys.path.insert(0, str(MODEL))
    import unified
    if Path(unified.__file__).resolve().parent != MODEL.resolve():
        raise RuntimeError('Wrong unified module loaded. Restart Python in the v8.5 directory.')
    class SimulationStereo(unified.Unified):
        pick_turret = staticmethod(select_cw)
    return SimulationStereo()

def pairs(run):
    import cv2
    from core.pose_sync import PoseHistory
    from tools.recorder import image_time, image_path, read_jsonl
    history = PoseHistory(offset_window_s=0.5)
    samples = []
    for row in read_jsonl(run/'info.jsonl'):
        info = {k:v for k,v in row['info'].items() if k.startswith(('player','stereoCamera')) or k=='time'}
        history.add(info, row['wall'])
        samples.append(info)
    for rec in read_jsonl(run/'frames.jsonl'):
        t,_ = image_time(history,rec,0.03)
        info,_,_,why = history.at(t)
        if why:
            raise ValueError(why)
        own = min(samples,key=lambda s:abs(s['time']-t))
        info = {**own, **info, 'time':t}
        images = [cv2.imdecode(np.fromfile(image_path(run,rec['n'],s),np.uint8),1) for s in 'LR']
        yield rec['n'],info,*images

def infer(model,info,left,right):
    r = model.update(left,right,info,info['time'])
    if r is None:
        return None
    keys = ('pos','pos_reason','conf','front','turret','turret_pitch','turret_from','turret_sigma','speed','speed_dir','box')
    return {k:r.get(k) for k in (*keys,'muzzle_status','cw_known','cw_sigma_raw','cw_conf','cw_spread')}

def record(run=MODEL/'sample',output=BASE/'sample.jsonl'):
    model = detector()
    rows = []
    for n,info,left,right in pairs(run):
        obs = infer(model,info,left,right)
        rows.append(json.dumps(dict(n=n,info=info,shape=left.shape[:2],obs=obs),
                               default=lambda x:np.asarray(x).tolist(),allow_nan=False))
        print(n,obs and obs['pos'], flush=True)
    output.write_text('\n'.join(rows)+'\n',encoding='utf8')

if __name__=='__main__':
    record()
