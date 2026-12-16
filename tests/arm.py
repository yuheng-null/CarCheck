"""Execute linked Thumb code under Unicorn. Peripheral registers are RAM stubs.

Runs startup through main entry with synthetic PLL ready flags. No camera bus,
PWM waveform or wall time is emulated.
Calls production estimator, foreground handoff, actual TIM7 interrupt, GPIO read,
motor compare writes, CCM logger and CC1 reply functions in the linked image.
"""
import argparse
import binascii
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_READ
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M4, UC_ARM_REG_PC, UC_ARM_REG_LR,
                               UC_ARM_REG_R0, UC_ARM_REG_SP, UC_ARM_REG_XPSR)

ROOT = Path(__file__).resolve().parents[1]
TEMP = 0x20030000
END = 0x0807fff0
CYCLES = 0xe0001004
COUNTS = [0x40000c24, 0x40010024]
PWM = [0x4000043c,0x40000440,0x40014034,0x40014038]
B, E = 0x40020410,0x40021010
KEYS = {'L':(E,3),'R':(E,2),'D':(B,11),'U':(E,1),'C':(B,10)}
BRAKE = [4200]*4


class Target:
    def __init__(self,path,w,manual=True):
        self.w=w
        self.t=0
        self.frame=0
        self.cpu=Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        for addr,size in [(0x08000000,512),(0x10000000,64),(0x20000000,128),
                          (TEMP,4),(0x40000000,192),(0xe0000000,128)]:
            self.cpu.mem_map(addr,size*1024)
        with path.open('rb') as f:
            elf=ELFFile(f)
            for s in elf.iter_segments():
                if s['p_type']=='PT_LOAD' and s['p_filesz']:
                    self.cpu.mem_write(s['p_paddr'],s.data())
            self.sym={s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
        self.cpu.reg_write(UC_ARM_REG_XPSR,1<<24)
        self.sp=self.get(0x08000000)
        self.cpu.reg_write(UC_ARM_REG_SP,self.sp)
        self.cpu.mem_write(0x20000000,b'\xa5'*(128*1024))
        self.cpu.hook_add(UC_HOOK_MEM_READ,self.clock_flags,begin=0x40023800,end=0x40023808)
        entry=self.sym['main']&~1
        self.cpu.emu_start(self.get(0x08000004),entry,count=1500000)
        assert self.cpu.reg_read(UC_ARM_REG_PC)==entry
        assert self.get(self.sym['SystemCoreClock'])==168000000
        assert self.get(self.sym['identity'])==self.get(self.sym['tracker'])==0
        self.call('SystemCoreClockUpdate')
        assert self.get(self.sym['SystemCoreClock'])==168000000
        assert self.get(0x40023808)&0xfc0f==0x940a
        assert self.get(0x08000000+(16+55)*4)==self.sym['TIM7_IRQHandler']
        if not manual:
            return
        self.call('defaults',self.sym['cfg'])
        self.call('car_init',self.sym['car'],0,0)
        self.gray(0)
        self.tick()

    def clock_flags(self,cpu,access,a,size,value,data):
        reg=self.get(a)
        if a==0x40023800:
            self.put(a,reg|((reg&0x1010001)<<1))
        elif a==0x40023808:
            self.put(a,(reg&~12)|((reg&3)<<2))

    def call(self,name,*args):
        m=self.cpu
        sp=self.sp-32
        m.reg_write(UC_ARM_REG_SP,sp)
        m.reg_write(UC_ARM_REG_LR,END|1)
        for i,x in enumerate(args):
            if i<4: m.reg_write(UC_ARM_REG_R0+i,x)
            else: self.put(sp+(i-4)*4,x)
        try:
            m.emu_start(self.sym[name]|1,END,count=1500000)
        except Exception:
            print('Error in',name,'at',hex(m.reg_read(UC_ARM_REG_PC)))
            raise
        assert m.reg_read(UC_ARM_REG_PC)==END and m.reg_read(UC_ARM_REG_SP)==sp,name
        return m.reg_read(UC_ARM_REG_R0)

    def get(self,a):
        return int.from_bytes(self.cpu.mem_read(a,4),'little')

    def put(self,a,v):
        self.cpu.mem_write(a,(v&0xffffffff).to_bytes(4,'little'))

    def gray(self,offset):
        pixels=bytearray([32])*(120*self.w)
        if offset is not None:
            for y in range(120):
                span=int((62+56*(y-36)/64)*self.w/160)
                x=(self.w-span)//2+offset
                pixels[y*self.w+x:y*self.w+x+span]=b'\xd0'*span
        self.cpu.mem_write(self.sym['camera_frame_buffer'],bytes(pixels))

    def tick(self,key='',left=0,right=0,frames=True,late=False):
        if frames and self.t%4==0:
            self.frame+=1
            self.call('analyze',self.sym['tracker'],self.sym['cfg'],self.sym['camera_frame_buffer'],
                      self.w,self.sym['lane'])
            self.call('car_frame',self.sym['car'],self.sym['lane'],self.frame)
        self.put(E,0xffff)
        self.put(B,0xffff)
        if key:
            port,pin=KEYS[key]
            self.put(port,0xffff^(1<<pin))
        for addr,delta in zip(COUNTS,(left,right)):
            self.put(addr,self.get(addr)+delta)
        self.put(CYCLES,self.get(CYCLES)+(1680000 if late else 840000))
        self.call('TIM7_IRQHandler')
        self.t+=1
        return [self.get(a) for a in PWM]

    def hold(self,n,key='',left=0,right=0):
        for _ in range(n):
            pwm=self.tick(key,left,right)
        return pwm

    def ask(self,op):
        self.call('snapshot',TEMP)
        data=('@123 '+op).encode()
        self.cpu.mem_write(TEMP+1024,data+f'*{binascii.crc_hqx(data,65535):04X}'.encode()+b'\0')
        n=self.call('respond',TEMP+1024,TEMP+1536,TEMP,self.sym['memory'],0)
        line=bytes(self.cpu.mem_read(TEMP+1536,n))
        body,crc=line.split(b'*')
        assert crc==f'{binascii.crc_hqx(body,65535):04X}\n'.encode() and body.startswith(b'@123 OK '),line
        return body.decode().split()[2:]

    def data(self):
        return struct.unpack('<15h',bytes.fromhex(self.ask('T')[3]))

    def arm(self):
        self.hold(25)
        self.hold(8,'D')
        self.hold(10)
        for k in 'LR':
            pwm=self.hold(79,k)
            assert pwm==([4200,3780,4200,4200] if k=='L' else [4200,4200,4200,3780]),pwm
            pwm=self.hold(52,k,int(k=='L'),int(k=='R'))
            assert pwm==BRAKE
            self.hold(24)
            self.hold(8,'C')
            self.hold(10)
        self.hold(8,'U')
        self.hold(25)
        assert self.data()[14]==3
        diag=struct.unpack('<iiIIIIBBBB',bytes.fromhex(self.ask('D')[0]))
        assert diag[0]>0 and diag[1]>0 and diag[0]==diag[1],diag

    def calibrate(self):
        for _ in range(5):
            self.hold(9,'D')
            self.hold(10)
        self.hold(10,'C')
        assert self.hold(10)==[0]*4
        assert self.hold(280,'',10,10)==[0]*4
        self.hold(30)
        self.hold(10,'C')
        assert self.hold(12)==BRAKE
        self.call('operate_panel')
        values=struct.unpack('<25h',bytes.fromhex(self.ask('R')[1]))
        assert values[0]==70 and values[-1]==2800, values
        for _ in range(5):
            self.hold(9,'U')
            self.hold(10)

    def start(self):
        self.gray(0)
        self.hold(130,'C')
        assert self.hold(15)==BRAKE
        assert self.data()[0]==1
        self.hold(196)
        assert self.data()[0]==2


def run(path,width):
    m=Target(path,width)
    h=m.ask('H')
    assert h[:3]==['CC1','F407VE','1'] and h[3]==('5640' if width==160 else '7670')
    assert m.data()[2]==1 and m.data()[14]==0
    m.arm()
    m.calibrate()
    for fault,reason in [('key',1),('missing',2),('blank',3),('late',11)]:
        m.start()
        m.gray(11)
        pwm=m.hold(16,'',2,2)
        row=m.data()
        assert row[4]>0 and row[5]>row[6] and pwm[1]<pwm[3] and min(pwm)>=3150,(row,pwm)
        if fault=='key':
            pwm=m.tick('C')
        elif fault=='missing':
            for _ in range(21): pwm=m.tick(frames=False)
        elif fault=='blank':
            m.gray(None)
            pwm=m.hold(5)
        else:
            pwm=m.tick(late=True)
        assert pwm==BRAKE and m.data()[1]==reason,(pwm,m.data())
        token,count,digest,cfg=m.ask('S')
        assert int(count)>=2 and len(cfg)==100
        raw=bytes.fromhex(m.ask(f'F {token} 0')[2])
        assert binascii.crc_hqx(raw,65535)==int(digest)
        assert struct.unpack_from('<H15h',raw,len(raw)-32)[2]==reason
        m.gray(0)
        m.hold(32)
    print(path.name, m.t, 'TIM7 interrupts;',m.frame,'analyzed frames; CC1, keys, 1m calibration, PWM, 4 stop paths OK')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--keil',action='store_true',help='Also check rebuilt Keil AXFs.')
    args=parser.parse_args()
    for sensor,w in [('5640',160),('7670',120)]:
        stem='CarCheck_OV'+sensor
        run(ROOT/'dist'/(stem+'.elf'),w)
        if args.keil:
            run(ROOT/'Project'/('Objects_'+sensor)/(stem+'.axf'),w)
