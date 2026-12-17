"""Closed-loop synthetic PVC trials. Distances in metres, headings positive right.
No recognition result is fed from the map to the controller.
"""
import argparse
import csv
import ctypes as C
import math
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
KEYS = 'phase reason road error turn goal_l goal_r enc_l enc_r pwm_l pwm_r quality wide rows near far contrast threshold seed trusted prior_cross guided partial_ticks weak_ticks ceiling'.split()
PRACTICE = ('armed running gates laps speed pending_speed finishing confirmed lap_speed lap_ticks '
            'first_mm second_mm flags error_p95 peak weak_pm rail_pm edge_pm max_age proposal best '
            'best_ticks verdict risk_ticks age_ms').split()
WHY = 'none manual stale lost sign stall fast cross_timeout limit align unchecked timer cable moving other_wheel bt_loss trial_end host_stop need_arm gate risk'.split()
DT=.005
PPM=360


def compile_host(name='plant'):
    (ROOT/'build').mkdir(exist_ok=True)
    so=ROOT/'build'/(name+('.dll' if sys.platform=='win32' else '.so'))
    subprocess.run(['gcc','-save-temps=obj','-std=c11','-O2','-Wall','-Wextra','-Werror','-shared','-fPIC','-Icore',
                    *(p.relative_to(ROOT) for p in sorted((ROOT/'core').glob('*.c'))),
                    'tests/plant.c','-o',so.relative_to(ROOT)],
                   cwd=ROOT,check=True)
    return load_host(so)


def load_host(so):
    lib=C.CDLL(str(so))
    lib.camera.argtypes=[C.c_void_p,C.c_int]
    lib.reset_car.argtypes=[C.c_int]*6
    lib.align_camera.argtypes=[C.c_void_p,C.c_int]
    lib.align_camera.restype=C.c_int
    lib.roll_metre.argtypes=[C.c_int]
    lib.roll_metre.restype=C.c_int
    lib.set_speed.argtypes=[C.c_int]
    lib.set_speed.restype=C.c_int
    lib.stage.argtypes=[C.c_int]*3
    lib.approve.argtypes=[C.c_int]*2
    lib.report.argtypes=[C.POINTER(C.c_int)]
    lib.report.restype=None
    lib.sample.argtypes=[C.c_int,C.c_int,C.POINTER(C.c_int)]
    lib.camera.restype=lib.sample.restype=lib.reset_car.restype=None
    return lib


def campus():
    """A constructed PVC layout in metres. A 270 degree bend touches both
    exits of a perpendicular crossing. No roundabout. All sizes are estimates."""
    def arc(x,y,r,start,stop):
        a=np.linspace(math.radians(start),math.radians(stop),401)
        return np.c_[x+r*np.cos(a),y+r*np.sin(a)]
    gap=math.sqrt(.5)
    return np.vstack([[[1.82,.4]],arc(1.32,-1.45,.5,0,-90),
                      arc(-1.24,-1.45,.5,-90,-315),arc(-1.24+gap,-1.45+gap,.5,-135,0),
                      arc(-.24+gap,.50,.5,180,-90),arc(-.88,.50,.5,-90,-180),
                      arc(-1.88,1.12,.5,0,90),arc(-2.40,2.23,.61,-90,-270),
                      arc(1.32,2.34,.5,90,0)])


def course(shape, width, reverse=False, scale=1., texture=None):
    # Two equal, tangent loops with a 90-degree intersection. The alternate
    # course has an S bend, a long straight and tighter return radii.
    if shape=='campus':
        raw=campus()
    elif shape=='eight':
        a=np.linspace(0,2*math.pi,12001)
        raw=np.c_[1.85*np.sin(a),.925*np.sin(2*a)]
        raw=np.roll(raw,-320,axis=0)
    elif shape=='s':
        a=np.linspace(0,2*math.pi,12001)
        raw=np.c_[2.1*np.cos(a),1.1*np.sin(a)]
        raw[:,1]+=np.where(raw[:,1]>0,.29*np.cos(3.85*raw[:,0])*np.exp(-.75*raw[:,0]**2),0.)
        raw=np.roll(raw,-9000,axis=0)
    elif shape=='oval':
        a=np.linspace(0,2*math.pi,10001)
        raw=np.c_[1.9*np.cos(a),1.08*np.sin(a)]
        raw=np.roll(raw,-2500,axis=0)
    else:
        raw=np.loadtxt(shape,delimiter=',',ndmin=2)[:,:2]
    if reverse: raw=np.roll(raw[::-1],1,axis=0)
    raw=np.vstack([raw,raw[:1]])*scale
    shift=1.0-raw.min(axis=0)
    raw+=shift
    lengths=np.r_[0,np.cumsum(np.linalg.norm(np.diff(raw,axis=0),axis=1))]
    length=lengths[-1]
    steps=round(length/.004)
    points=np.stack([np.interp(np.arange(steps)*length/steps,lengths,col) for col in raw.T],axis=1)
    image=np.full(tuple(np.ceil((points.max(axis=0)[::-1]+1)*PPM).astype(int)),44,np.uint8)
    cv2.polylines(image,[(points*PPM).round().astype(np.int32)],True,212,round(width*PPM),cv2.LINE_AA)
    if texture:
        # Optional local ground map with 5 mm cells and (-3,-3) origin.
        # Replace the hidden ring and missing field of view with synthetic ground.
        scene=np.load(texture,allow_pickle=False)
        v,u=np.indices(image.shape,dtype=np.float32)
        xx=(u/PPM-float(shift[0]))/scale
        yy=(v/PPM-float(shift[1]))/scale
        zone=(xx>-1.98)&(xx<2.15)&(yy>-2.22)&(yy<1.30)
        projected=cv2.remap(scene,(xx+3)*200,(yy+3)*200,cv2.INTER_LINEAR)
        image[zone]=projected[zone]
    return points, length, image


def simulate(lib,shape='eight',speed=65,kp=9,kd=3,slow=50,w=160,period=4,delay=1,
             road_width=.45,axle=.132,wheel=.034,cpr=280,motor=4.5,tau=.045,spread=.07,
             near=118,far=62,aim=.18,reach=.56,seed=7,contrast=168,noise=3.0,offset=0.,angle=0.,
             save=None,verbose=False,roll=False,reverse=False,scale=1.,texture=None,
             shadow=1.,seam=0,blur=0,slip=0.,friction=0,cam_offset=0.,cam_yaw=0.,jitter=0,
             sparse=False,calibrated=False,target_mm_s=None,radial=0.,align=False,
             practice=None):
    rng=np.random.default_rng(seed)
    pts,length,world=course(shape,road_width,reverse,scale,texture)
    stride=length/len(pts)
    if seam:
        # Thin dark joins across the floor at three oblique angles.
        for f in (.19,.44,.68):
            cv2.line(world,(int(f*world.shape[1])-420,0),
                     (int(f*world.shape[1])+460,world.shape[0]),47,int(seam),cv2.LINE_AA)
    if shadow!=1:
        x0,y0=world.shape[1]//3,world.shape[0]//2
        strip=world[y0-80:y0+95,:]
        strip[:]=(strip*shadow).astype(np.uint8)
        area=world[:y0-80,x0:x0+250]
        area[:]=(area*shadow).astype(np.uint8)
    # Heading error within the center of the campus junction, in each direction.
    center_cross=(np.array([math.sqrt(.5)-.24-.5,0.])+np.array([3.01,1.95]))*scale+1
    cross_angles=[]
    cross_peak=0
    crossings=0
    inside=False
    # Flat ground pinhole projection: apparent width is linear in image row;
    # distance along the ground is affine in reciprocal width.
    ys,xs=np.mgrid[0:120,0:w].astype(np.float32)
    # One-parameter inverse barrel distortion. Radius is measured in
    # half-frame widths. This is a sensitivity study, not a lens calibration.
    factor=1.+radial*(((xs-w/2)*160/w)**2+(ys-60)**2)/6400.
    u=(xs-w/2)*factor
    v=60+(ys-60)*factor
    px=np.maximum(14.,far+(near-far)*(v-36)/64)
    z=aim+(reach-aim)*(near/px-1)/(near/far-1)
    side=u*(160/w)*road_width/px
    gradient=(xs/w-.5)*22+(ys/120-.5)*10
    if align:
        stripe=cam_offset+math.sin(cam_yaw)*z+math.cos(cam_yaw)*side
        straight=np.where(np.abs(stripe)<road_width*.5,212,44).astype(np.uint8)
    if sparse:
        if blur or roll: raise ValueError('Blur/rotation require the complete frame')
        z,side,gradient=z[::4],side[::4],gradient[::4]
        sensor=np.zeros((120,w),np.uint8)
    heading=math.atan2(*(pts[5]-pts[-5])[::-1])+angle
    x,y=pts[0]+np.array([-math.sin(heading),math.cos(heading)])*offset
    travel=[0.,0.]
    vl=vr=0.
    progress=0
    minimum=10.
    curved=0
    cross_visits=0
    cross_now=False
    worst=0.
    status='no_finish'
    pending=[]
    data=(C.c_int*len(KEYS))()
    lib.reset_car(speed,kp,kd,slow,118 if align else near,62 if align else far)
    learned=None
    if align:
        pair=lib.align_camera(straight.ctypes.data,w)
        if not pair: raise ValueError('ALIGN rejected the reference view')
        learned=divmod(pair,256)
    if practice or calibrated or target_mm_s is not None:
        calibrated=True
        counts_m=round(cpr/(math.pi*wheel))
        speed=lib.roll_metre(counts_m)
        if not speed: raise ValueError('Count scale outside the supported range')
        if target_mm_s is not None:
            speed=lib.set_speed((counts_m*target_mm_s+5000)//10000)
            if not speed: raise ValueError('Requested speed outside the supported range')
    trace=[]
    start=None
    sample_frame=None
    # Keep the camera running through the physical launch delay.
    next_frame=0
    limit=min(37000,round((4+length*2.8/(speed*.1*math.pi*wheel*100/cpr))/DT))
    launch=max(40,period*7+delay)
    sessions=[]
    if practice:
        report=(C.c_int*len(PRACTICE))()
        seconds=practice.get("seconds",1200)
        limit=seconds*200+500
        target=practice.get("ceiling",430)
        cap=min(600,counts_m*target//10000)
        approved=0
        coach={}
    for step in range(limit):
        ca,sa=math.cos(heading),math.sin(heading)
        if step==next_frame:
            next_frame=step+period+(int(rng.integers(-jitter,jitter+1)) if jitter else 0)
            sc,ss=math.cos(heading+cam_yaw),math.sin(heading+cam_yaw)
            frame=cv2.remap(world,(float(x)-cam_offset*sa+z*sc-side*ss)*PPM,
                            (float(y)+cam_offset*ca+z*ss+side*sc)*PPM,cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_CONSTANT,borderValue=44)
            if blur: frame=cv2.GaussianBlur(frame,(blur,blur),0)
            if noise or contrast!=168:
                frame=np.clip(120+(frame.astype(np.float32)-128)*contrast/168+gradient+
                              rng.normal(0,noise,frame.shape),0,255).astype('uint8')
            if roll: frame=np.ascontiguousarray(frame[::-1,::-1])
            pending.append((step+delay,frame))
        if pending and step>=pending[0][0]:
            _,sample_frame=pending.pop(0)
            if sparse:
                sensor[::4]=sample_frame
                sample_frame=sensor
            lib.camera(sample_frame.ctypes.data,w)
        if step==launch:
            if practice and not lib.stage(cap,practice.get("laps",11),seconds):
                status="rejected"
                break
            lib.launch()
        if practice and step>=launch and (step-launch)%80==0 and step<practice.get("lost",limit):
            lib.heartbeat()
            lib.report(report)
            state=dict(zip(PRACTICE,report))
            if state["proposal"] and not state["finishing"] and state["gates"]>approved:
                assert lib.approve(state["laps"],state["proposal"])
                approved=state["gates"]
        lib.sample(*(round(s*cpr/(math.pi*wheel)) for s in travel), data)
        phase,reason,road,err,turn,t1,t2,d1,d2,p1,p2,*rest=data
        if phase==2 and start is None: start=step
        if start is not None:
            # Match only the local arc. At a crossing a jump to the other
            # branch cannot masquerade as a valid lap.
            around=np.arange(progress-3,progress+10)
            seg=pts[around%len(pts)]
            dist2=(seg[:,0]-x)**2+(seg[:,1]-y)**2
            k=int(np.argmin(dist2))
            progress=int(around[k])
            error=math.sqrt(dist2[k])
            worst=max(worst,error)
            # Outside sidewall and the two leading supports. Their centres
            # are estimates; verify the entire tyre footprint on the real car.
            for along,half in ((0,axle*.5+.009),(.125,.052)):
                local=progress+round(along/stride)
                segment=pts[np.arange(local-32,local+33)%len(pts)]
                for lateral in (-half,half):
                    dx=segment[:,0]-(x+along*ca-lateral*sa)
                    dy=segment[:,1]-(y+along*sa+lateral*ca)
                    minimum=min(minimum,road_width*.5-math.sqrt(float((dx*dx+dy*dy).min())))
            if shape=='campus':
                is_center=(x-center_cross[0])**2+(y-center_cross[1])**2<(.18*scale)**2
                if is_center:
                    if not inside: crossings+=1
                    # Signed tangent checks also reject entry into a side branch.
                    tangent=pts[(progress+3)%len(pts)]-pts[(progress-3)%len(pts)]
                    cross_angles.append(abs(math.degrees(math.atan2(sa*tangent[0]-ca*tangent[1],
                                                                  ca*tangent[0]+sa*tangent[1]))))
                inside=is_center
            if road==2: cross_peak=max(cross_peak,abs(turn))
            if road==2 and not cross_now: cross_visits+=1
            if road==2 and turn: curved+=1
            cross_now=road==2
        if save or verbose:
            trace.append([step*DT,x,y,heading,progress*stride,minimum,*list(data)])
        if practice and (step%5==0 or phase in (0,5)):
            lib.report(report)
            coach=dict(zip(PRACTICE,report))
            if coach["laps"]>len(sessions):
                sessions.append(coach|{"ground":round(progress/len(pts),4),"time":round(step*DT,3)})
        if phase==5 or (start is not None and phase==0): status=WHY[reason]; break
        if minimum<0: status='out'; break
        if not practice and progress>=len(pts): status='finish'; break
        vl+=(max(0,p1-45-friction)*motor*(1+spread)*.001-vl)*(1-math.exp(-DT/tau))
        vr+=(max(0,p2-45+friction)*motor*(1-spread)*.001-vr)*(1-math.exp(-DT/tau))
        travel[0]+=DT*vl; travel[1]+=DT*vr
        heading+=(vl-vr)/axle*(1-slip)*DT
        x+=ca*(vl+vr)*.5*DT
        y+=sa*(vl+vr)*.5*DT
    if save:
        save=Path(save)
        save.parent.mkdir(parents=True,exist_ok=True)
        with save.open('w',encoding='utf-8',newline='') as file:
            writer=csv.writer(file)
            writer.writerow(['s','x','y','yaw','progress','margin',*KEYS])
            writer.writerows(trace)
        if sample_frame is not None:
            if sparse: sample_frame=np.repeat(sample_frame[::4],4,axis=0)
            save.with_suffix('.pgm').write_bytes(f'P5\n{w} 120\n255\n'.encode()+sample_frame.tobytes())
    if verbose:
        print('time progress',' '.join(KEYS))
        for row in trace[-100::period]+trace[-1:]:
            print('%.3f %.3f'%(row[0],row[4]),*row[6:])
    return dict(**({"session":sessions,"practice":coach,"counts_m":counts_m} if practice else {}),
                shape=str(shape),speed=speed,calibrated=calibrated,learned=learned,kp=kp,kd=kd,seed=seed,reverse=bool(reverse),outcome=status,
                center_visits=crossings,heading_deg=round(max(cross_angles,default=0),2),max_cross_turn=cross_peak,
                progress=round(progress/len(pts),4),seconds=round((step-(start or step))*DT,3),
                margin_mm=round(minimum*1000,1) if start is not None else None,
                drift_mm=round(worst*1000,1),cross_entries=cross_visits,nonzero_in_cross=curved)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('shape',nargs='?',default='eight')
    for key,value in dict(speed=65,kp=9,kd=3,slow=50,w=160,period=4,delay=1,seed=7).items():
        parser.add_argument('--'+key,type=int,default=value)
    parser.add_argument('--save')
    parser.add_argument('--reverse',action='store_true')
    parser.add_argument('--calibrated',action='store_true',help='Simulate a measured metre, overriding speed')
    parser.add_argument('--radial',type=float,default=0.,help='Inverse radial distortion factor at the side')
    parser.add_argument('--align',action='store_true',help='Use ALIGN on an ideal straight before the lap')
    parser.add_argument('--target-mm-s',type=int,help='Set a physical speed after simulated calibration')
    parser.add_argument('--texture')
    parser.add_argument('--verbose',action='store_true')
    trial=simulate(compile_host(),**vars(parser.parse_args()))
    print(trial)
    sys.exit(trial['outcome']!='finish')
