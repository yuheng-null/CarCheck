"""Reproducible driver-in-loop tests with declared assumptions and a JSON report."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import random
from pathlib import Path
import sys

import cv2
from track import ROOT,compile_host,load_host,simulate

# Relative to the reference 45 cm strip and nominal camera calibration.
CASES = {
    'normal': {},
    'compat120': dict(period=7,w=120,delay=3),
    'slow_motor': dict(spread=-.1,period=5,tau=.08),
    'dim': dict(angle=.05,offset=-.025,noise=9,contrast=84),
    'narrow_fov': dict(near=100,far=46,reach=.62),
    'wide_fov': dict(near=138,far=74,aim=.16,reach=.48),
    'narrow_lane': dict(road_width=.38,axle=.14),
    'mismatch': dict(motor=2.8,spread=.18),
    'delayed': dict(delay=6,period=8,noise=10),
    'jitter': dict(period=6,delay=2,jitter=2),
    'friction': dict(friction=17,spread=-.12,slip=.12),
    'mount': dict(cam_offset=.012,cam_yaw=-.03),
    'joints': dict(seam=2),
    'shadow': dict(shadow=.58),
    'blur': dict(blur=5),
    'small': dict(road_width=.36,scale=.80),
    'large': dict(road_width=.54,scale=1.20),
    'motor_fast': dict(motor=6.2,tau=.06,spread=.15),
    'cpr_high': dict(cpr=520),
    'cpr_low': dict(cpr=160),
}


def init(lib):
    global driver
    cv2.setNumThreads(1)
    driver=load_host(lib)


def simulate_case(pair):
    name,options=pair
    result=simulate(driver,**options)
    checks={'completed':result['outcome']=='finish',
            'wheel_margin':(result['margin_mm'] or 0)>0,'bounded_turn':result['max_cross_turn']<=140}
    if options['shape']=='campus':
        checks.update(both_passes=result['center_visits']==2,straight=result['heading_deg']<20,
                      seen_both=result['cross_entries']==2)
    elif options['shape']=='eight':
        checks.update(two_passes=result['cross_entries']==2)
    else:
        checks.update(no_false_cross=result['cross_entries']==0)
    return dict(case=name,params={k:v for k,v in options.items() if k!='texture'},photo='texture' in options,
                checks=checks,passed=all(checks.values()),**result)


def cases(family,texture,fast,seed_offset=0):
    if family in ('all','general'):
        for shape in ('s','eight','oval'):
            for i,(k,v) in enumerate(list(CASES.items())[:9]):
                yield k,dict(shape=shape,speed=155,seed=i,**v)
    if family in ('all','campus','quick'):
        for reverse in (False,True):
            for speed in (65,235):
                yield 'reference',dict(shape='campus',reverse=reverse,speed=speed)
            if family=='quick': continue
            for i,(k,v) in enumerate(CASES.items()):
                yield k,dict(shape='campus',speed=fast,seed=i,reverse=reverse,sparse='blur' not in v,**v)
    if family=='stress':
        # Fixed seeds per batch. Vary mechanics, lighting, timing and
        # extrinsics together. Known geometry is deliberately approximate.
        for i in range(seed_offset,seed_offset+48):
            gen=random.Random(637+i)
            u=gen.uniform
            ratio=u(.90,1.1)
            yield 'mixed-'+str(i),dict(shape='campus',seed=122+i,reverse=bool(i%2),speed=fast,
                near=gen.randint(110,137),far=gen.randint(50,69),aim=u(.153,.21),reach=u(.50,.61),
                cam_offset=u(-.009,.009),cam_yaw=u(-.025,.025),offset=u(-.018,.018),angle=u(-.04,.04),
                road_width=.45*ratio,scale=ratio,axle=u(.117,.146),wheel=u(.031,.038),cpr=gen.randint(205,410),
                friction=gen.randint(-11,11),motor=u(3.2,5.5),tau=u(.033,.069),spread=u(-.12,.12),slip=u(0,.11),
                noise=u(1.,6.),contrast=u(123,190),shadow=u(.66,1.),period=gen.randint(4,6),
                delay=gen.randint(1,4),jitter=1,seam=gen.randint(0,2),sparse=True)
    if family=='light':
        for shade in (.50,.56,.58,.62,.68,.78,.90):
            for speed in (95,155,235):
                if shade==.58 and speed==155: continue  # present in the basic batch
                for reverse in (False,True):
                    yield f'shadow-{shade}',dict(shape='campus',reverse=reverse,shadow=shade,
                                                  seed=13,sparse=True,speed=speed)
    if family=='combined':
        # Vary the lens and use real ALIGN at the same time as mechanical,
        # illumination and scheduling variation. Default seeds start at 240.
        for j,(name,d) in enumerate(cases('stress',None,fast,240+seed_offset)):
            rng=random.Random(72423+seed_offset+j)
            d.pop('speed')
            n=rng.randint(94,136)
            d.update(radial=rng.uniform(0.,.50),align=True,near=n,far=round(n*rng.uniform(.47,.58)),
                     target_mm_s=rng.choice([350,500,650]))
            yield name,d
    if family=='optics':
        # Start on the factory widths, fit a centred straight with ALIGN, then
        # use the learned values on the complete course. Both directions.
        for distortion in (0.,.2,.45,.7):
            for near,far in ((118,62),(92,46),(136,70),(82,42),(102,50)):
                for rev in (False,True):
                    yield f'lens-{distortion}-{near}',dict(shape='campus',near=near,far=far,
                        align=True,radial=distortion,sparse=True,reverse=rev,target_mm_s=550)
    if family=='photo':
        assert texture
        for rev in (False,True):
            for speed in (65,155,235):
                yield 'floor',dict(shape='campus',reverse=rev,speed=speed,texture=str(texture))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--family',choices=['all','general','campus','photo','quick','stress','optics','combined','light'],default='all')
    ap.add_argument('--speed',type=int,default=155)
    ap.add_argument('--calibrated',action='store_true',help='Stress batch after perfect one-metre calibration')
    ap.add_argument('--seed-offset',type=int,default=0,help='Start of a 48-case stress batch')
    ap.add_argument('--workers',type=int,default=4)
    ap.add_argument('--texture',type=Path)
    ap.add_argument('--output',type=Path)
    args=ap.parse_args()
    lib=compile_host()
    jobs=list(cases(args.family,args.texture,args.speed,args.seed_offset))
    if args.calibrated:
        if args.family!='stress': ap.error('Use --family stress with --calibrated')
        for name,options in jobs:
            options.pop('speed')
            options['calibrated']=True
    with ProcessPoolExecutor(max_workers=args.workers,initializer=init,initargs=(lib._name,)) as pool:
        rows=[]
        for r in pool.map(simulate_case,jobs):
            rows.append(r)
            print('ok' if r['passed'] else 'FAIL',r['shape'],int(r['reverse']),r['case'],r['speed'],
                  r['outcome'],r['progress'],r['margin_mm'],r['cross_entries'],r['heading_deg'],flush=True)
    out=args.output or ROOT/'build'/('sweep-'+args.family+'.json')
    out.write_text(json.dumps(rows,indent=2)+'\n',encoding='utf-8')
    print(sum(r['passed'] for r in rows),'/',len(rows),'passed.')
    return 0 if all(r['passed'] for r in rows) else 1


if __name__=='__main__':
    sys.exit(main())
