"""Read-only spatial analysis for TankChallenge. Python 3.10+ standard library."""
import base64
import csv
import json
import math
import hashlib
import shutil
import sys
import statistics
import collections
from pathlib import Path
from urllib.request import urlopen
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HOME = Path(__file__).resolve().parent
ROOT = HOME.parent
DATA = ROOT / 'studio541/data'
LOGS = ROOT / 'sim5000/logs'
OUT = HOME / 'output'
REVIEW = HOME / 'review.csv'


def read(p):
    with p.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def write(p, rows):
    if not rows:
        return
    tmp = p.with_suffix('.tmp')
    with tmp.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    tmp.replace(p)


def dump(d):
    return json.dumps(d, ensure_ascii=False, allow_nan=False, separators=(',', ':'))


def xyz(r, p=''):
    return [float(r[p + k]) for k in 'xyz']


def band(d):
    return 'near' if 0 < d < 80 else 'mid' if 80 <= d < 150 else None


def index(rows, key):
    v = {}
    for r in rows:
        k = key(r)
        v[k] = None if k in v else r
    return v


def pose(f, g, obs):
    a = xyz(f) + [float(f['playerTurretX']), float(f['playerTurretY'])]
    b = xyz(g, 'e')
    try:
        angles = [float(obs['enemyTurretX']), float(obs['enemyTurretY'])]
        if all(map(math.isfinite, angles)):
            b += angles
    except (TypeError, KeyError, ValueError):
        pass
    if not all(map(math.isfinite, a + b)):
        raise ValueError
    return a, b


def event(key, run, ep, src, a, b, c, hit):
    return dict(id=key, run=run, ep=ep, src=src, a=a, b=b, c=c, obj=hit, dist=math.dist(a[:3], b[:3]))


def scan(save=False, allow_shrink=False):
    previous = {r['key']: r for r in read(REVIEW)} if REVIEW.exists() else {}
    old = ROOT / 'range_lab/review.csv'
    saved = ROOT / 'space541/review.csv'
    if not saved.exists():
        saved = ROOT / 'circle541/review.csv'
    if not saved.exists():
        saved = ROOT / 'zone541/review.csv'
    if not REVIEW.exists() and saved.exists():
        previous = {r['key']: r for r in read(saved)}
    hints = {r['key']: r['approve'] for r in read(old)} if old.exists() else {}
    rows = {}
    approved = []
    tracks = []
    stats = collections.Counter()
    for d in sorted(LOGS.glob('run_*')):
        if not all((d / n).is_file() for n in ['run_meta.json', 'evaluation_gt.csv', 'inputs.csv', 'events.csv']):
            stats['incomplete'] += 1
            continue
        m = json.loads((d / 'run_meta.json').read_text(encoding='utf-8-sig'))
        if m.get('init_response', {}).get('trackingMode') is not False:
            continue
        stats['manual_runs'] += 1
        tag = lambda r: (r['episode'], r['sim_time'])
        fs = index(read(d / 'inputs.csv'), tag)
        gs = index(read(d / 'evaluation_gt.csv'), tag)
        marks = index(read(d / 'marks.csv'), lambda r: (r['episode'], r['t_mark'])) if (d / 'marks.csv').exists() else {}
        events = read(d / 'events.csv')
        counts = collections.Counter((e['episode'], e['last_info_time']) for e in events)
        poses = {}
        for key, f in fs.items():
            g = gs.get(key)
            if not f or not g or f['quality'] != 'Q_OK' or f['t_recv'] != g['t_recv']:
                continue
            try:
                a, b = pose(f, g, {})
            except (TypeError, KeyError, ValueError):
                continue
            kind = band(math.dist(a[:3], b[:3]))
            if kind:
                tracks.append((d.name, key[0], a, b))
            if kind == 'mid':
                poses[key] = f
        wanted = {float(f['t_recv']) for f in poses.values()}
        raw = {}
        if wanted and (d / 'received.jsonl').exists():
            with (d / 'received.jsonl').open(encoding='utf-8-sig') as stream:
                for line in stream:
                    try:
                        r = json.loads(line)
                    except ValueError:
                        continue
                    if r.get('path') == '/info' and r.get('t_recv') in wanted:
                        v = r.get('data') or {}
                        if isinstance(v, dict):
                            raw[r['t_recv']] = {k: v.get(k) for k in ['enemyTurretX', 'enemyTurretY']}
        for e in events:
            if e.get('association') == 'AMBIGUOUS':
                stats['ambiguous'] += 1
                continue
            ep = e['episode']
            mark = marks.get((ep, e.get('mark_recv'))) if e.get('association') == 'CANDIDATE_ONLY' else None
            t = mark['snapshot_time'] if mark else e['last_info_time']
            f = poses.get((ep, t))
            g = gs.get((ep, t))
            if not f or counts[ep, e['last_info_time']] != 1:
                stats['outside_or_ambiguous'] += 1
                continue
            try:
                a, b = pose(f, g, raw.get(float(f['t_recv']), {}))
                c = xyz(e)
                moment = float(mark['t_mark'] if mark else e['t_recv'])
                lag = moment - float(f['t_recv'])
                if not (all(map(math.isfinite, c)) and 0 <= lag <= 0.85 and 0 <= float(e['t_recv']) - moment <= 6):
                    raise ValueError
            except (KeyError, TypeError, ValueError):
                stats['invalid'] += 1
                continue
            key = hashlib.sha256(json.dumps([e, f, g, mark], sort_keys=True).encode()).hexdigest()
            if key in rows:
                continue
            oldrow = previous.get(key, {})
            src = 'MARK' if mark else 'PROXY'
            rows[key] = dict(
                approve=oldrow.get('approve', ''),
                stable=oldrow.get('stable', ''),
                prior_approval=hints.get(key, ''),
                source=src,
                object=e['hit'],
                run=d.name,
                episode=ep,
                event=e['event_index'],
                meters=round(math.dist(a[:3], b[:3]), 3),
                **dict(zip('x y z tx ty ex ey ez end_x end_y end_z'.split(), a + b[:3] + c)),
                gap=lag,
                review=g.get('review', ''),
                key=key,
            )
            if rows[key]['approve'].strip().upper() == 'Y' and (mark or rows[key]['stable'].strip().upper() == 'Y'):
                approved.append(event(key, d.name, ep, src, a, b, c, e['hit']))
    if save and rows:
        if REVIEW.exists() and (set(previous) - set(rows)):
            if not allow_shrink:
                raise SystemExit('기존 검토 행 누락. 원본 로그 확인 필요 (--allow-shrink로 백업 후 갱신 가능)')
            backup = REVIEW.with_suffix('.bak.csv')
            shutil.copy2(REVIEW, backup)
            print('기존 검토표 백업:', backup)
        write(REVIEW, list(rows.values()))
    print('80~150m 후보', len(rows), '승인', len(approved), dict(stats))
    if save:
        print(REVIEW if rows else '후보 없음. 로그 위치 ' + str(LOGS))
    return approved, tracks


def legacy():
    events = []
    tracks = []
    for r in read(DATA / 'samples.csv'):
        a, b = pose(r, r, r)
        c = xyz(r, 'report_')
        if band(math.dist(a[:3], b[:3])) == 'near' and all(map(math.isfinite, c)):
            events.append(event(r['event_id'], r['run'], r['episode'], 'UNLINKED', a, b, c, r['hit']))
    for r in read(DATA / 'frames.csv'):
        a, b = pose(r, r, r)
        if band(math.dist(a[:3], b[:3])) in ('near', 'mid'):
            tracks.append((r['run'], r['episode'], a, b))
    return events, tracks


def cells(tracks, k):
    visits = collections.defaultdict(set)
    close = collections.defaultdict(set)
    for run, ep, a, b in tracks:
        if not all(0 <= v <= 300 for v in (a[0], a[2], b[0], b[2])):
            continue
        key = (min(14, int(a[0] // 20)), min(14, int(a[2] // 20)))
        visits[key].add((run, ep))
        if band(math.dist(a[:3], b[:3])) == k:
            close[key].add((run, ep))
    return sorted(
        [dict(x=x * 20, z=z * 20, n=len(close[x, z]), total=len(v)) for (x, z), v in visits.items()],
        key=lambda r: (-r['n'], -r['total'], r['x'], r['z']),
    )


def wrap(x):
    return (x + 180) % 360 - 180


def feature(a, b):
    dx, dy, dz = [b[i] - a[i] for i in range(3)]
    return (math.hypot(dx, dz), dy, wrap(a[3] - math.degrees(math.atan2(dx, dz))), wrap(a[4]), a[0], a[2])


def project(r, a):
    t = math.radians(a[3] - r['a'][3])
    dx = r['c'][0] - r['a'][0]
    dz = r['c'][2] - r['a'][2]
    return [a[0] + dx * math.cos(t) + dz * math.sin(t), a[2] + dz * math.cos(t) - dx * math.sin(t)]


def model(rows):
    return [(feature(r['a'], r['b']), r) for r in rows]


def predict(pool, a, b, exclude=None):
    if len(a) < 5:
        return dict(reason='각도 누락')
    f = feature(a, b)
    matches = []
    for v, r in pool:
        if r['run'] == exclude:
            continue
        dif = [f[i] - v[i] for i in range(6)]
        for i in [2, 3]:
            dif[i] = wrap(dif[i])
        if any(abs(x) > limit for x, limit in zip(dif, [25, 9, 20, 8])):
            continue
        score = sum((x / s) ** 2 for x, s in zip(dif, [12, 5, 8, 3, 85, 85]))
        matches.append((score, r))
    matches.sort(key=lambda x: x[0])
    selected = matches[:20]
    if len(selected) < 5:
        return dict(reason='유사 표본 5건 미만', n=len(selected))
    pts = [project(r, a) for _, r in selected]
    center = [statistics.median(v) for v in zip(*pts)]
    d = sorted(math.dist(p, center) for p in pts)
    return dict(
        center=center,
        points=pts,
        r80=d[math.ceil(0.8 * len(d)) - 1],
        n=len(pts),
        runs=len(set(r['run'] for _, r in selected)),
    )


def validate(pool):
    tests = []
    for _, r in pool:
        q = predict(pool, r['a'], r['b'], r['run'])
        ok = 'center' in q
        err = math.dist(q['center'], r['c'][::2]) if ok else None
        tests.append(
            dict(
                id=r['id'],
                run=r['run'],
                source=r['src'],
                object=r['obj'],
                error_m=err,
                baseline_m=math.dist(r['b'][:3:2], r['c'][::2]) if ok else None,
                inside=int(err <= q['r80']) if ok else None,
                r80=q.get('r80'),
            )
        )
    valid = [r for r in tests if r['error_m'] is not None]
    avg = lambda key: round(statistics.mean(r[key] for r in valid), 3) if valid else None
    return tests, dict(n=len(valid), mae=avg('error_m'), baseline=avg('baseline_m'), coverage=avg('inside'))


def build():
    OUT.mkdir(exist_ok=True)
    near, tracks = legacy()
    mid, extra = scan()
    data = {}
    for k, rows in [('near', near), ('mid', mid)]:
        pool = model(rows)
        grid = cells(tracks + extra, k)
        tests, stats = validate(pool)
        print(k, len(rows), stats, grid[:3])
        for name, table in [('cells', grid), ('validation', tests)]:
            p = OUT / (k + '_' + name + '.csv')
            if table:
                write(p, table)
            elif p.exists():
                p.unlink()
        (OUT / (k + '.json')).write_text(dump(rows), encoding='utf8')
        values = []
        for r in rows:
            values.append(
                dict(**r, blue=predict(pool, r['a'], r['b'], r['run']), red=predict(pool, r['b'], r['a'], r['run']))
            )
        exported = []
        for r in values:
            fields = dict(
                id=r['id'],
                run=r['run'],
                episode=r['ep'],
                source=r['src'],
                dist=r['dist'],
                obj=r['obj'],
                x=r['a'][0],
                z=r['a'][2],
                ex=r['b'][0],
                ez=r['b'][2],
                end_x=r['c'][0],
                end_y=r['c'][1],
                end_z=r['c'][2],
            )
            for side in ('blue', 'red'):
                q = r[side]
                x, z = q.get('center', [None, None])
                fields.update({side + '_x': x, side + '_z': z, side + '_r80': q.get('r80'), side + '_status': q.get('reason', 'ESTIMATE')})
            exported.append(fields)
        p = OUT / (k + '_events.csv')
        if exported:
            write(p, exported)
        elif p.exists():
            p.unlink()
        data[k] = dict(rows=values, grid=grid, stats=stats)
    img = DATA / 'map.webp'
    html = (HOME / 'layout.html').read_text(encoding='utf8').replace(
        '__IMAGE__', base64.b64encode(img.read_bytes()).decode() if img.exists() else ''
    )
    (OUT / 'atlas.html').write_text(html.replace('__DATA__', dump(data).replace('<', r'\u003c')), encoding='utf8')
    print(OUT / 'atlas.html')


def snapshot(pools, payload):
    """Accept either legacy /health payload or recorder.py/watch.py /live payload."""
    if not isinstance(payload, dict):
        return dict(reason='응답 형식 오류')
    if 'paired' in payload and 'sides' in payload:
        if not payload.get('paired'):
            return dict(reason='두 포트 연결 대기')
        s = [payload['sides'][p] for p in ['5000', '5100']]
        if any(c['age_s'] is None or not 0 <= c['age_s'] <= 1 for c in s):
            return dict(reason='좌표 갱신 대기')
        a, b = [c['latest'] for c in s]
        if not all(v and len(v) >= 5 and all(isinstance(x, (int, float)) and math.isfinite(x) for x in v[:5]) for v in [a, b]):
            return dict(reason='상태 누락')
        d = math.dist(a[:3], b[:3])
        k = band(d)
        if not k:
            return dict(reason='0~150m 구간 밖')
        return dict(a=a, b=b, dist=d, band=k, blue=predict(pools[k], a, b), red=predict(pools[k], b, a), level=None)

    # /live format from recorder.py (watch.view())
    a = payload.get('a')
    b = payload.get('b')
    if not (isinstance(a, list) and isinstance(b, list) and len(a) >= 5 and len(b) >= 3):
        return dict(reason=payload.get('reason', '좌표 갱신 대기'))
    d = math.dist(a[:3], b[:3])
    k = band(d)
    if not k:
        return dict(reason='0~150m 구간 밖', dist=d)
    blue = payload.get('blue') or predict(pools[k], a, b)
    red = predict(pools[k], b, a) if len(b) >= 5 else dict(reason='상대 각도 누락')
    return dict(a=a, b=b, dist=d, band=k, blue=blue, red=red, stage=payload.get('stage'))


def _fetch_live(pools):
    for url in ('http://127.0.0.1:5000/live', 'http://127.0.0.1:5000/health'):
        try:
            with urlopen(url, timeout=0.7) as res:
                return snapshot(pools, json.load(res))
        except (ValueError, KeyError, TypeError, OSError):
            continue
    return dict(reason='5000 포트 응답 대기 (/live, /health)')


def serve():
    pools = {
        k: model(json.loads((OUT / (k + '.json')).read_text(encoding='utf8')))
        if (OUT / (k + '.json')).is_file() else []
        for k in ('near', 'mid')
    }

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path == '/':
                body = (OUT / 'atlas.html').read_bytes()
                mime = 'text/html'
            elif self.path == '/live':
                q = _fetch_live(pools)
                body = dump(q).encode()
                mime = 'application/json'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', mime + '; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

    print('http://127.0.0.1:5418', flush=True)
    ThreadingHTTPServer(('127.0.0.1', 5418), Handler).serve_forever()


if __name__ == '__main__':
    action = sys.argv[1:] or ['build']
    if action[0] == 'scan':
        scan(True, allow_shrink=('--allow-shrink' in action[1:]))
    elif action == ['build']:
        build()
    elif action == ['live']:
        serve()
    else:
        raise SystemExit('python zone.py scan [--allow-shrink] | build | live')
