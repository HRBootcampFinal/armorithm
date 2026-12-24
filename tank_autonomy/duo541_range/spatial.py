"""Read-only TankChallenge game telemetry, world XYZ and horizontal XZ."""
import json,math,statistics,struct
from pathlib import Path
ROOT=Path(__file__).resolve().parent
def read(name):return json.loads((ROOT/name).read_text(encoding='utf8'))
def write(name,d):(ROOT/name).write_text(json.dumps(d,ensure_ascii=False,allow_nan=False,separators=(',',':')),encoding='utf8')
def wrap(a):return (a+180)%360-180
def feat(a,b):
    dx,dy,dz=[b[i]-a[i] for i in range(3)]
    h=math.hypot(dx,dz)
    return [h,dy,wrap(a[3]-math.degrees(math.atan2(dx,dz))),wrap(a[4]),a[1],a[0],a[2]]
def turn(v,theta):
    x,z=v;t=math.radians(theta)
    return x*math.cos(t)+z*math.sin(t),z*math.cos(t)-x*math.sin(t)
def label(a,c):return turn((c[0]-a[0],c[2]-a[2]),-a[3])
def reverse(a,b):
    return [*b[:3],(a[3]+180)%360,a[4]],a[:3]
def point(a,v):
    x,z=turn(v,a[3])
    return [a[0]+x,a[2]+z]
def spread(preds,center):
    return max(10.,math.sqrt(statistics.mean(math.dist(p,center)**2 for p in preds)))
def decode(t,x):
    i=0
    while t[i][0]>=0:
        j,v,l,r=t[i]
        i=l if x[j]<=v else r
    return t[i][1:]
def predict(model,a,b):
    v=feat(a,b)
    n=sum(all(abs(w[i]-v[i])<=lim for i,lim in enumerate([25,9,20,8])) for w in model['ref'])
    x=struct.unpack('7f',struct.pack('7f',*v))
    pts=[decode(t,x) for t in model['trees']]
    center=[statistics.mean(q) for q in zip(*pts)]
    return dict(center=point(a,center),radius=model['scale']*spread(pts,center),n=n)
def live(model,h):
    if not h.get('paired'):return {'reason':'두 차량 연결 대기'}
    cars=[h['sides'][k] for k in ['5000','5100']]
    if any(c.get('age_s') is None or not 0<=c['age_s']<=1 for c in cars):return {'reason':'좌표 갱신 대기'}
    a,b=[c['latest'] for c in cars]
    if not all(p and len(p)>=5 and all(type(i) in (int,float) and math.isfinite(i) for i in p[:5]) for p in (a,b)):return {'reason':'위치 또는 각도 누락'}
    d=math.dist(a[:3],b[:3])
    if not 80<=d<150:return {'reason':f'{d:.1f}m · 기존 주행 유지, 중거리 원 생략'}
    def supported(a,b):
        r=predict(model,a,b)
        return r if r['n']>=5 else {'n':r['n']}
    return dict(a=a,b=b,dist=d,blue=supported(a,b),red=supported(b,a),src='LIVE',ep=h.get('ep'))
