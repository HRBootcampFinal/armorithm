"""위험도 지도 앵커 캐시 미리 만들기 (선택). 없으면 데모가 필요한 앵커만 그때그때 만든다.

  python scripts/build_risk_map_cache.py [--workers 6]

앵커마다 위협구역 엔진 v0.7.7 compute_threat를 1회 호출(1 m, 약 0.5 s)해 results/risk_map/cache/에 저장한다.
"""
import argparse
import os
import sys
import time
from multiprocessing import Pool

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(ROOT, "src"))

_CACHE = None


def _init(cfg_path):
    global _CACHE
    from risk_map import config
    from risk_map.context import build_context
    from risk_map.zone_cache import AnchorCache
    rm = config.load(cfg_path)
    _CACHE = AnchorCache(build_context(rm), rm)


def _one(a):
    _CACHE.ensure(*a)
    return a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=os.path.join(ROOT, "config", "risk_map_v0.1.json"))
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    a = ap.parse_args()
    _init(a.config)
    todo = [x for x in _CACHE.all_anchors() if not os.path.exists(_CACHE.path(*x))]
    print(f"앵커 {len(_CACHE.all_anchors())}개 중 새로 만들 것 {len(todo)}개, 작업자 {a.workers}, 저장 {_CACHE.dir}")
    t0 = time.time()
    with Pool(a.workers, initializer=_init, initargs=(a.config,)) as pool:
        for i, _ in enumerate(pool.imap_unordered(_one, todo, chunksize=4), 1):
            if i % 100 == 0 or i == len(todo):
                print(f"  {i}/{len(todo)}  {time.time() - t0:.0f} s", flush=True)
    print("완료")


if __name__ == "__main__":
    main()
