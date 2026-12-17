"""Test two staged sessions on each linked image. The simulated peripherals
include wheel counters, key presses, flash status and the lane observations
during two 5-lap runs. No radio scan, serial port, probe or hardware required.
"""
import argparse
import os
import struct
import tempfile
from unittest.mock import patch

from test_session import Board, Link, Clock, car, coach, ROOT
from boot import frame, BRAKE, PWM
from arm import TEMP
from unicorn import UC_HOOK_MEM_READ
URI='car://ble/BD-BT26'


class Exercise(Link):
    def __init__(self,m,clock):
        super().__init__(m)
        self.clock=clock
        self.age=None
        self.motion=False
        self.save=False
        self.signed=[]
        self.beats=0
        # Simulate an idle Flash controller with no errors. Storage is RAM.
        def status(cpu,access,addr,size,val,data):
            m.put(0x40023c0c,0)
        m.cpu.hook_add(UC_HOOK_MEM_READ,status,begin=0x40023c0c,end=0x40023c0f)
    def move(self,n):
        m=self.machine
        for i in range(n):
            t=self.age
            d=0
            if t>=352:
                # Integrate the commanded wheel velocity, in 0.01 counts/10ms.
                goal=struct.unpack('<h',bytes(m.cpu.mem_read(m.sym['car']+8,2)))[0]
                self.frac+=goal
                d,self.frac=divmod(self.frac,200)
                self.travel+=d
            if t%4==0:
                mm=self.travel*1000//2800%8100
                cross=650<=mm<=880 or 2700<=mm<=2930
                # A straight, or a crossing with paired guidance, from the
                # post-estimator C interface. Never patch a result/lap count.
                data=struct.pack("<4h9B",0,0,0,0,2 if cross else 1,92,98,170,25,4,118,62,1)
                m.cpu.mem_write(TEMP+720,data)
                m.call("car_frame",m.sym['car'],TEMP,50000+t//4)
            pwm=m.tick('C' if 15<=t<149 else '',d,d,frames=False)
            self.age+=1
            if pwm!=BRAKE:
                self.motion=True
            elif self.motion:
                self.age=None
                m.hold(40)
                break
    def write(self,data):
        m=self.machine
        cmd=data.strip().split(b'*')[0].split()[1:]
        op=int(cmd[1]) if cmd[0]==b'J' else None
        if self.age is not None:
            self.clock.sleep(.60)
            self.move(120)
        else:
            self.clock.sleep(.35)
            m.hold(10)
        if self.save and op==0:
            self.save=False
            m.hold(225,'C')
            m.hold(23)
        n=super().write(data)
        if op==9:
            self.travel=self.frac=self.age=0
            self.motion=False
        if op==10:self.beats+=1
        if op==11:self.signed.append([int(k) for k in cmd[2:]])
        if op==4:
            self.save=True
            m.hold(8)
        return n


def exercise(path,lab,driver=Exercise,seconds=210):
    print('Image',path.name,flush=True)
    m=Board(path)
    m.boot()
    m.raw=frame(0)
    m.hold(40)
    m.arm(); m.calibrate(); m.hold(30)
    clock=Clock()
    link=driver(m,clock)
    with patch.dict(os.environ,{"LOOPTRIAL_HOME":str(lab),"LOOPTRIAL_CAR_KEY":str(ROOT/"local/carcheck.key")}),\
         patch.object(coach,'time',clock),patch.object(car,'_BlePipe',return_value=link):
        get=lambda *a:coach.run(coach.arguments(list(a)))
        b=car.LiveBoard(URI)
        s=b.panel()
        assert s['verified']==3 and s['road']==1 and s['available'],s
        folder=coach.training()
        folder.mkdir(exist_ok=True,parents=True)
        coach.write(folder/('view-'+s['instance']+'.json'),b.describe(URI)['panel'])
        b.close()
        r=get('train','--start','340','--cap','450','--laps','5','--seconds',str(seconds),'--summary-only')
        print("First stage, raw speed",r["candidate_raw"],"signed steps",link.signed)
        assert r['stop']=='trial_end' and r['check_laps']==[4,5] and r['candidate_raw']==104,r
        first=link.signed.copy()
        assert first in ([[2,104]],[[2,104]]*2) and [m.get(a) for a in PWM]==BRAKE
        assert bytes(m.cpu.mem_read(0x08060000,128)) == b"\xff"*128
        assert get('review',r['id'])['result']['check_laps']==[4,5]
        saved=get('accept',r['id'],'--clear-run')
        assert saved['saved'] and saved['parameters']['speed']==104
        assert bytes(m.cpu.mem_read(0x08060000,64))!=b'\xff'*64
        assert bytes(m.cpu.mem_read(0x08060040,64))==b'\xff'*64
        assert m.call("restore_board",TEMP+1792)
        assert struct.unpack('<h',bytes(m.cpu.mem_read(TEMP+1792,2)))[0]==104
        print("Emulated SAVE and restore OK. Trying same-boot resume.",flush=True)
        r2=get('train','--resume',r['id'],'--cap','470','--laps','5','--seconds',str(seconds),'--summary-only')
        print("Continuation, raw speed",r2["candidate_raw"],"signed steps",link.signed)
        assert r2['candidate_raw']==114 and r2['check_laps']==[4,5] and r2['stop']=='trial_end'
        assert link.signed[len(first):] in ([[2,114]],[[2,114]]*2)
        if driver is Exercise:
            assert link.signed==[[2,104],[2,114]]
        assert [m.get(a) for a in PWM]==BRAKE
        assert bytes(m.cpu.mem_read(0x08060040,64))==b'\xff'*64
        print('Integrated ARM: 10 synthetic splits, 2 speed changes, one local SAVE, restore and resume OK. Beats',link.beats,flush=True)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--keil",action="store_true")
    targets=[ROOT/"dist/CarCheck_OV5640.elf"]
    if ap.parse_args().keil:
        targets.append(ROOT/"Project/Objects_5640/CarCheck_OV5640.axf")
    for target in targets:
        with tempfile.TemporaryDirectory() as lab:
            exercise(target,lab)
