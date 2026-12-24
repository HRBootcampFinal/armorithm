from spatial import *
import csv,itertools
from sklearn.ensemble import ExtraTreesRegressor
from collections import defaultdict
from statistics import mean
import numpy as np
rows=read('cases.json')
runs=sorted(set(r['run'] for r in rows))
X=np.array([feat(r['a'],r['b']) for r in rows])
Y=np.array([label(r['a'],r['c']) for r in rows])
G=np.array([r['run'] for r in rows])
def fit(skip):
    keep=~np.isin(G,list(skip))
    return ExtraTreesRegressor(n_estimators=64,min_samples_leaf=3,random_state=541,n_jobs=1).fit(X[keep],Y[keep])
def export(m,scale):
    trees=[]
    for tr in m.estimators_:
        t=tr.tree_
        trees.append([[int(j),float(t.threshold[i]),int(t.children_left[i]),int(t.children_right[i])] if j>=0 else [-1,*map(float,t.value[i,:,0])] for i,j in enumerate(t.feature)])
    return dict(trees=trees,scale=scale,ref=X.tolist())
def quantile(vals):return sorted(vals)[math.ceil(.80*len(vals))-1]
def scores(m,run):
    keep=(G==run)
    pred=np.stack([t.predict(X[keep]) for t in m.estimators_])
    centers=pred.mean(axis=0)
    sd=np.maximum(10,np.sqrt(np.mean(np.sum((pred-centers)**2,axis=2),axis=0)))
    return (np.linalg.norm(Y[keep]-centers,axis=1)/sd).tolist()
# For each outer held-out run, use inner run-held-out errors from its training partition only.
inner=defaultdict(list)
for i,j in itertools.combinations(runs,2):
    m=fit([i,j])
    inner[i]+=scores(m,j);inner[j]+=scores(m,i)
final=[]
for run in runs:
    m=fit([run]);final+=scores(m,run)
    model=export(m,quantile(inner[run]))
    model['ref']=X[G!=run].tolist()
    for r in rows:
        if r['run']!=run:continue
        a,b=r['a'],r['b']
        q=r['blue']=predict(model,a,b)
        assert math.dist(q['center'],point(a,m.predict([feat(a,b)])[0]))<1e-6
        q['err']=math.dist(q['center'],r['c'][::2])
        q['ok']=q['err']<=q['radius']
        ar,br=reverse(a,b)
        r['red']=predict(model,ar,br)
        r['red_input']=ar
model=export(fit([]),quantile(final))
write('forest.json',model)
write('replay.json',rows)
def save(name,records):
    with (ROOT/name).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=records[0].keys());w.writeheader();w.writerows(records)
pairs=[];res=[]
for r in rows:
    for side in ['blue','red']:
        a,b=(r['a'],r['b']) if side=='blue' else reverse(r['a'],r['b'])
        q=r[side]
        pairs.append(dict(parent_id=r['id'],run=r['run'],episode=r['ep'],source=r['src'],side=side,synthetic=int(side=='red'),actor_x=a[0],actor_y=a[1],actor_z=a[2],yaw=a[3],pitch=a[4],other_x=b[0],other_y=b[1],other_z=b[2],report_x=r['c'][0] if side=='blue' else '',report_z=r['c'][2] if side=='blue' else '',estimate_x=q['center'][0],estimate_z=q['center'][1],radius80=q['radius'],similar=q['n'],actual_error=q.get('err',''),inside=q.get('ok','')))
def summary(name,v,method):
    s=[r[method] for r in v if 'err' in r[method]]
    if not s:return
    res.append(dict(group=name,method=method,total=len(v),evaluated=len(s),inside=sum(q['ok'] for q in s),coverage=round(mean(q['ok'] for q in s)*100,2),mean_error=round(mean(q['err'] for q in s),2),mean_radius=round(mean(q.get('radius',q.get('r80')) for q in s),2)))
summary('full',rows,'blue')
for name,ls in [('comparable',[r for r in rows if 'err'in r['knn']]),('MARK',[r for r in rows if r['src']=='MARK']),('PROXY',[r for r in rows if r['src']=='PROXY']),('supported',[r for r in rows if r['blue']['n']>=5])]:
    summary(name,ls,'blue');summary(name,ls,'knn')
for lo in range(80,150,10):
    summary(str(lo),[r for r in rows if lo<=r['dist']<lo+10],'blue')
save('metrics.csv',res);save('paired290.csv',pairs)
write('metrics.json',res)
print(res[:9])
