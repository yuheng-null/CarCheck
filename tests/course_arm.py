"""Exercise 5+5 laps in emulated F407 main + interrupts. Project a flat
PVC course into 160x120 RGB565 frames. Drive a synthetic differential plant
from actual CCRs and apply incremental 16-bit encoder counts at each tick.
"""
import argparse
import math
import tempfile

import test_continuation as tc
from boot import BRAKE
from track import np,cv2,course,PPM,DT
cv2.setNumThreads(1)


class World:
    def __init__(self):
        self.pts,length,self.road=course('campus',.45)
        self.ds=length/len(self.pts)
        self.x,self.y=self.pts[0]
        self.heading=math.atan2(*(self.pts[5]-self.pts[-5])[::-1])
        self.v=np.zeros(2)
        self.travel=np.zeros(2)
        self.count=np.zeros(2,dtype=np.int32)
        self.progress=self.gates=0
        self.inside=False
        self.margin=1.
        self.junction=0.
        self.rng=np.random.default_rng(71)
        ys,xs=np.mgrid[0:120,0:160].astype(np.float32)
        span=np.maximum(14.,62+56*(ys-36)/64)
        self.z=.18+.38*(118/span-1)/(118/62-1)
        self.side=(xs-80)*.45/span
        self.gradient=(xs/160-.5)*22+(ys/120-.5)*10
        self.open=np.arange(-3,10)
        self.around=np.arange(-32,33)
        self.alpha=1-math.exp(-DT/.045)
        self.visits=0

    def image(self):
        c,s=math.cos(self.heading),math.sin(self.heading)
        frame=cv2.remap(self.road,(float(self.x)+self.z*c-self.side*s)*PPM,
                        (float(self.y)+self.z*s+self.side*c)*PPM,cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT,borderValue=44)
        l=np.clip((frame+self.gradient+self.rng.normal(0,3.,frame.shape))/8,0,31).astype('<u2')
        self.visits+=1
        return (l[::-1,::-1]*0x841).tobytes()

    def step(self,pwm):
        c,s=math.cos(self.heading),math.sin(self.heading)
        p=self.pts;n=len(p)
        where=self.progress+self.open
        diff=p[where%n]-(self.x,self.y)
        self.progress=int(where[np.argmin(np.sum(diff*diff,axis=1))])
        for along,w in ((0,.075),(.125,.052)):
            path=p[(self.progress+round(along/self.ds)+self.around)%n]
            for lateral in (-w,w):
                dx=path[:,0]-(self.x+along*c-lateral*s)
                dy=path[:,1]-(self.y+along*s+lateral*c)
                self.margin=min(self.margin,.225-math.sqrt(float((dx*dx+dy*dy).min())))
        assert self.margin>0,(self.progress,self.margin)
        inside=(self.x-(math.sqrt(.5)-.24-.5+3.01+1))**2+(self.y-2.95)**2 < .18**2
        if inside:
            self.gates+=int(not self.inside)
            tangent=p[(self.progress+3)%n]-p[(self.progress-3)%n]
            self.junction=max(self.junction,abs(math.degrees(math.atan2(s*tangent[0]-c*tangent[1],
                                                                    c*tangent[0]+s*tangent[1]))))
        self.inside=inside
        effort=np.array([pwm[0]-pwm[1],pwm[2]-pwm[3]])/4.2
        self.v+=(np.maximum(0,effort-45)*(.004815,.004185)-self.v)*self.alpha
        self.travel+=DT*self.v
        self.heading+=(self.v[0]-self.v[1])/.132*DT
        self.x+=c*self.v.sum()*.5*DT
        self.y+=s*self.v.sum()*.5*DT
        counts=np.rint(self.travel*2800).astype(np.int32)
        d=counts-self.count
        self.count=counts
        return [int(a) for a in d]


class RealFrames(tc.Exercise):
    def move(self,n):
        m=self.machine
        if not self.age:
            self.world=World()
            self.delta=(0,0)
        a=self.world
        for i in range(n):
            t=self.age
            if m.t%4==0:
                m.raw=a.image()
            pwm=m.tick('C' if 15<=t<149 else '',*self.delta)
            self.age+=1
            if pwm!=BRAKE:
                self.motion=True
            elif self.motion and m.data()[0]!=2:
                self.age=None
                print('CLOSED',a.progress/len(a.pts),a.gates,round(a.margin*1000,2),round(a.junction,3),a.visits,m.data()[:3],flush=True)
                assert a.gates==11 and a.junction<20 and a.margin>.04 and 5<a.progress/len(a.pts)<6
                m.raw=tc.frame(0)
                m.hold(40)
                break
            if self.motion:
                self.delta=a.step(pwm)
            if self.age and self.age%4000==0:
                print('time',round(self.age*DT,2),'progress',round(a.progress/len(a.pts),3),'clearance',round(a.margin*1e3,1),'visits',a.gates,flush=True)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--keil",action="store_true",help="Use the Keil AXF instead of the GNU ELF")
    image="Project/Objects_5640/CarCheck_OV5640.axf" if ap.parse_args().keil else "dist/CarCheck_OV5640.elf"
    with tempfile.TemporaryDirectory() as lab:
        tc.exercise(tc.ROOT/image,lab,driver=RealFrames,seconds=1200)
