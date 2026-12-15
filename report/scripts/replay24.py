"""Replay the 24-case comparison with current sources, keeping frozen evidence intact."""
from concurrent.futures import ProcessPoolExecutor
import json, math, sys
from pathlib import Path
from verify_data import curvature_tv
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from rdw_sim.benchmark import COMMON_LIMITS
from rdw_sim.registry import make_controller
from rdw_sim.simulation import run_scenario
BASE=ROOT/'independent-eval3-results'
def check(pair):
    case, method = pair
    name=case['id']+'__'+method
    old=json.loads((BASE/'raw'/(name+'.json')).read_text(encoding='utf8'))
    new=run_scenario(case['config'],make_controller(method,common_limits=True),options=COMMON_LIMITS,native_reset=False,record_trace=True)
    def facts(r):
        return [r['status'],len(r['events']),sum(u['progress']['virtual_distance'] for u in r['users']),curvature_tv(r)]
    a,b=facts(old),facts(new)
    return dict(run=name,frozen=a,current=b,match=a[:2]==b[:2] and all(math.isclose(x,y,abs_tol=1e-6) for x,y in zip(a[2:],b[2:])))
if __name__=='__main__':
    cases=json.loads((BASE/'preregistration.json').read_text(encoding='utf8'))['cases']
    methods=list(json.loads((ROOT/'report/data/verified_summary.json').read_text(encoding='utf8'))['independent24']['methods'])
    with ProcessPoolExecutor(max_workers=5) as pool:
        rows=list(pool.map(check,[(c,m) for c in cases for m in methods]))
    (ROOT/'report/review/replay24.json').write_text(json.dumps(rows,indent=1),encoding='utf8')
    print(len(rows),sum(r['match'] for r in rows),[r['run'] for r in rows if not r['match']][:10])
