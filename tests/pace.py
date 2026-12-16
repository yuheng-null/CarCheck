"""Compare pace and wheel response after a simulated one-metre calibration.

Each case calls the production estimator and feedback loops. The motor,
camera, geometry and tyre model are hypothetical. No hardware access.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
import sys

from sweep import init, simulate_case
from track import ROOT, compile_host


RESPONSES = {
    'nominal': {},
    'sluggish': dict(motor=3.2,tau=.080,friction=12,spread=-.12),
    'quick': dict(motor=6.,tau=.030,spread=.10),
}


def cases():
    for name, changes in RESPONSES.items():
        for reverse in (False, True):
            for target in (250, 400, 550, 700, 850):
                yield name, dict(shape='campus',reverse=reverse,sparse=True,
                                 target_mm_s=target,**changes)
        # Set the encoder scale exactly, including both limits of ROLL.
        # The implied counts per turn may be fractional for this ideal plant.
        for i, counts in enumerate((800, 1200, 1800, 2600, 4000, 4800, 8000, 12000, 16000, 24000)):
            yield name, dict(shape='campus',reverse=bool(i%2),sparse=True,cpr=counts*math.pi*.034,
                             calibrated=True,**changes)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--output',type=Path,default=ROOT/'build/pace.json')
    args=parser.parse_args()
    lib=compile_host('pace')
    with ProcessPoolExecutor(max_workers=args.workers, initializer=init, initargs=(lib._name,)) as pool:
        rows=[]
        for result in pool.map(simulate_case, cases()):
            params=result['params']
            cpm=round(params.get('cpr',280)/(.034*math.pi))
            result['counts_m']=cpm
            result['setpoint_mm_s']=round(result['speed']*10000/cpm)
            print('ok' if result['passed'] else 'FAIL',result['case'],cpm,
                  'rev' if result['reverse'] else 'fwd',result['setpoint_mm_s'],
                  result['outcome'],result['seconds'],result['margin_mm'],result['heading_deg'],flush=True)
            rows.append(result)
    args.output.write_text(json.dumps(rows,indent=2)+'\n',encoding='utf-8')
    print(sum(r['passed'] for r in rows),'/',len(rows),'passed.')
    return 0 if all(r['passed'] for r in rows) else 1


if __name__=='__main__':
    sys.exit(main())
