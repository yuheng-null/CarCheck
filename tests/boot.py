"""Boot production OV5640 firmware against a small set of peripheral models.

SCCB is observed at the GPIO level. The fake sensor responds with its chip ID,
stores register writes and supplies a known RGB565 frame via the configured
DMA target. Timing, LCD pixels, optics and the physical buses remain untested.
"""
import argparse
import binascii
import struct

from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_PC, UC_ARM_REG_LR, UC_ARM_REG_R2
from arm import Target, ROOT, CYCLES, B, E, PWM, BRAKE, END

PD = 0x40020C00
DCMI = 0x50050000
DMA2 = 0x40026400
STREAM = DMA2 + 0x28
DMA_TC = 1 << 11


class SCCB:
    """One SCCB slave at write address 0x78, 16-bit register addresses."""

    def __init__(self, present=True):
        self.reg = {0x300A: 0x56, 0x300B: 0x40}
        self.clock = self.data = 1
        self.active = self.reading = False
        self.transaction = []
        self.ptr = self.count = self.byte = self.writes = self.starts = 0
        self.present = present
        self.sample(1)

    def sample(self, bit):
        self.pins = (1 << 3) | (bit << 6)

    def bus(self, addr, value):
        high = (addr == PD + 24)
        if value & (1 << 6):
            if self.clock and high != self.data:
                self.active = not high
                self.reading = False
                self.transaction = []
                self.count = self.byte = 0
                if self.active:
                    self.starts += 1
            self.data = int(high)
            self.sample(self.data)
        if not (value & (1 << 3)) or high == self.clock:
            return
        self.clock = int(high)
        if not self.active or not high:
            return
        if self.count == 8:
            if not self.reading:
                self.transaction.append(self.byte)
                op = self.transaction
                self.sample(int(not self.present or op[0] not in (0x78, 0x79)))
                if op[0] == 0x79:
                    self.reading = True
                elif len(op) == 3:
                    self.ptr = op[1]*256+op[2]
                elif len(op) == 4:
                    self.reg[self.ptr] = op[3]
                    self.writes += 1
            self.count = self.byte = 0
        else:
            if self.reading:
                self.sample((self.reg.get(self.ptr, 0) >> (7-self.count)) & 1)
            else:
                self.byte = (self.byte << 1) | self.data
            self.count += 1


def frame(offset=6):
    pixels = bytearray()
    for y in range(120):
        span = int((62+56*(y-36)/64))
        for x in range(160):
            # Sensor is mounted upside down. Lane is 6 pixels to the right.
            on = abs(x-80-offset) < span/2
            level = (26 if on else 4) + (x+3*y)%3
            pixels.extend(struct.pack("<H", level*0x841))
    return b"".join(pixels[i:i+2] for i in range(len(pixels)-2, -1, -2))


class Board(Target):
    def __init__(self, path, present=True):
        super().__init__(path, 160, manual=False)
        self.path = path
        self.messages = []
        self.stop_at = ""
        self.dma_error = False
        self.frames = 0
        self.targets = set()
        self.raw = frame()
        self.sensor = SCCB(present)
        # A write hook inside Thumb IT blocks can leave a stale condition
        # in Unicorn 2.1.4. Use the dedicated MMIO interface for GPIO A-D.
        self.gpio = bytearray(4096)
        self.cpu.mem_unmap(0x40020000, 4096)
        self.cpu.mmio_map(0x40020000, 4096, self.read_gpio, None, self.write_gpio, None)
        self.put(0x40020000, 0xa8000000)  # SWD on reset
        self.put(0x40020400, 0x280)
        self.put(B, 0xFFFF)
        self.put(E, 0xFFFF)
        self.cpu.mem_map(DCMI, 4096)
        self.cpu.mem_map(0x50060000,4096)
        self.put(0x50060804,1)
        self.words=0
        self.cpu.hook_add(UC_HOOK_MEM_READ,self.entropy,begin=0x50060808,end=0x5006080B)
        self.cpu.mem_map(0x1FFF7000, 4096)
        self.cpu.mem_write(0x08060000, b"\xff"*131072)
        # SPI3 ready, SPI2 ready but with no matching IMU identity.
        self.put(0x40003C08, 2)
        self.put(0x40003808, 3)
        for address, fn, size in ((DMA2+8, self.clear, 4),
                                  (DCMI+20, self.clear, 4)):
            self.cpu.hook_add(UC_HOOK_MEM_WRITE, fn, begin=address, end=address+size-1)
        for address in (self.sym["TimingDelay"], CYCLES, DCMI+8, DMA2):
            self.cpu.hook_add(UC_HOOK_MEM_READ, self.progress, begin=address, end=address+3)
        for name in ["LCD_Clear", "LCD_DisplayString", "LCD_ClearRect", "LCD_DisplayGray8Lines"]:
            if name in self.sym:
                address = self.sym[name] & ~1
                self.cpu.hook_add(UC_HOOK_CODE, self.display, name, begin=address, end=address)

    def entropy(self,cpu,access,addr,size,value,data):
        self.words+=1
        self.put(addr,0x10293847+self.words)

    def read_gpio(self, cpu, offset, size, data):
        if offset == 0xC10:
            return self.sensor.pins
        return int.from_bytes(self.gpio[offset:offset+size], "little")

    def write_gpio(self, cpu, offset, size, value, data):
        self.gpio[offset:offset+size] = value.to_bytes(size, "little")
        if offset in (0xC18,0xC1A):
            self.sensor.bus(0x40020000+offset, value)

    def clear(self, cpu, access, addr, size, value, data):
        reg = DMA2 if addr == DMA2+8 else DCMI+8
        self.put(reg, self.get(reg) & ~value)

    def display(self, cpu, addr, size, name):
        if name == "LCD_DisplayString":
            ptr = cpu.reg_read(UC_ARM_REG_R2)
            self.messages.append(bytes(cpu.mem_read(ptr, 32)).split(b"\0")[0].decode(errors="replace"))
            if self.stop_at and self.stop_at in self.messages[-1]:
                cpu.emu_stop()
                return
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    def progress(self, cpu, access, addr, size, value, data):
        if addr == self.sym["TimingDelay"]:
            self.put(addr, 0)
        elif addr == CYCLES:
            self.put(addr, self.get(addr)+1680)
        elif self.get(DCMI) & 0x4001 == 0x4001 and self.get(STREAM) & 1:
            p = self.get(STREAM+12)
            assert self.get(STREAM+4)*4 == len(self.raw)
            assert self.get(STREAM+8) == DCMI+0x28 and (self.get(STREAM)>>25)&7 == 1
            assert 0x20000000 <= p <= 0x20020000-len(self.raw) and p % 4 == 0
            assert self.get(DCMI) & 2
            self.targets.add(p)
            if self.dma_error:
                self.put(DMA2, 1 << 9)  # TEIF1
                return
            cpu.mem_write(p, self.raw)
            self.put(STREAM+4, 0)
            self.put(STREAM, self.get(STREAM) & ~1)
            self.put(DCMI, self.get(DCMI) & ~1)
            self.put(DCMI+8, 1)
            self.put(DMA2, DMA_TC)
            self.frames += 1

    def verify_pins(self):
        pins = {
            0: "A8 A13 A14",
            1: "E9 E11",
            2: "A0 A1 B0 B1",
            3: "A2 A3",
            5: "B13 B14 B15",
            6: "B3 B5",
            7: "A9 A10 C10 C11",
            13: "A4 A6 B6 B7 C6 C7 C8 C9 E4 E5 E6",
        }
        for af, names in pins.items():
            for pin in names.split():
                base = 0x40020000+1024*(ord(pin[0])-65)
                n = int(pin[1:])
                assert (self.get(base) >> (2*n)) & 3 == 2, pin
                assert (self.get(base+32+4*(n//8)) >> (4*(n%8))) & 15 == af, pin
        for bit in (3,6):
            assert self.get(PD+4) & (1<<bit) and (self.get(PD)>>(2*bit))&3 == 1
        for address,psc,arr in ((0x40000400,0,4199), (0x40014000,1,4199), (0x40001400,839,499)):
            assert self.get(address)&1 and self.get(address+40)==psc and self.get(address+44)==arr
        for base in (0x40000C00,0x40010000):
            assert (self.get(base+8)&7)==3 and self.get(base+44)==65535
        assert self.get(0x40011008)==729 and self.get(0x40004808)==4375
        assert self.get(0x40003000)==0xCCCC and self.get(0x40003008)==349

    def boot(self, stop_at=""):
        self.stop_at = stop_at
        pc = self.sym["main"] | 1
        target = END if stop_at else self.sym["links_poll"] & ~1
        try:
            self.cpu.emu_start(pc, target, timeout=20000000)
            assert [self.get(a) for a in PWM] == BRAKE
            if stop_at:
                assert self.messages and stop_at in self.messages[-1]
                assert self.get(0x40001400) & 1 == 0 and self.get(self.sym["camera_frame_id"]) == 0
                return
            assert self.cpu.reg_read(UC_ARM_REG_PC) == target
        except Exception:
            here = self.cpu.reg_read(UC_ARM_REG_PC)
            loc = max(((v, name) for name, v in self.sym.items() if v <= here and name), default=(0,""))
            print(hex(here),loc[1],self.messages[-6:],self.frames,self.sensor.starts,self.sensor.writes)
            raise
        assert self.get(self.sym["camera_frame_id"]) == 1
        assert [self.get(a) for a in PWM] == BRAKE
        self.main_state = self.cpu.context_save()
        # Keep auxiliary calls below the suspended main stack frame.
        self.sp -= 1024
        assert self.data()[:4] == (0,0,1,6)
        self.verify_pins()
        r = self.sensor.reg
        assert self.frames == 15 and self.sensor.writes > 300
        assert (r[0x3808]*256+r[0x3809],r[0x380a]*256+r[0x380b]) == (160, 120)
        assert r[0x4300]==0x6F and r[0x501F]==1
        assert (r[0x3500]*65536+r[0x3501]*256+r[0x3502]) == 16*541
        assert r[0x3503] & 1 and r[0x3008] == 2

    def boot_error_link(self, message):
        # Continue beyond the intercepted display call, into the actual
        # error retry loop. Camera setup must service the radio here.
        self.boot(message)
        self.stop_at = ""
        endpoint = self.sym["links_poll"] & ~1
        self.cpu.emu_start(self.cpu.reg_read(UC_ARM_REG_LR)|1, endpoint, timeout=3000000)
        assert self.cpu.reg_read(UC_ARM_REG_PC) == endpoint
        self.sp -= 1024

    def advance(self):
        # Resume at links_poll and stop at the same point of the next iteration.
        cpu = self.cpu
        cpu.context_restore(self.main_state)
        end = self.sym["links_poll"] & ~1
        cpu.emu_start(end|1, END, count=1)
        cpu.emu_start(cpu.reg_read(UC_ARM_REG_PC)|1, end, timeout=3000000)
        assert cpu.reg_read(UC_ARM_REG_PC) == end, hex(cpu.reg_read(UC_ARM_REG_PC))
        self.main_state = cpu.context_save()

    def tick(self,key='',left=0,right=0,frames=True,late=False):
        if frames and self.t % 4 == 0:
            self.advance()
        return super().tick(key,left,right,False,late)

    def serial(self, radio, op, corrupt=False):
        cmd = ("@256 " + op).encode()
        check = binascii.crc_hqx(cmd, 65535) ^ int(corrupt)
        answer=self.exchange(cmd + f"*{check:04X}\n".encode(),radio)
        if corrupt:
            assert not answer
            return None
        body, crc = answer.split(b"*")
        assert crc == f"{binascii.crc_hqx(body,65535):04X}\n".encode() and body.startswith(b"@256 ")
        return body.decode().split()[1:]

    def exchange(self, request, radio=True):
        address,irq = ((0x40004800,"USART3_IRQHandler") if radio else (0x40011000,"USART1_IRQHandler"))
        for b in request:
            self.put(address, 0x20)
            self.put(address+4, b)
            self.call(irq)
        for _ in range(4):
            self.call("links_poll")
        answer = bytearray()
        while self.get(address+12) & 0x80:
            self.put(address, 0x80)
            self.call(irq)
            if self.get(address+12) & 0x80:
                answer.append(self.get(address+4)&255)
            assert len(answer)<464
        return bytes(answer)


def exercise(path):
    m=Board(path)
    m.boot()
    assert m.words==5
    m.advance()
    assert len(m.targets)==2
    assert m.serial(False,"H")[:5]==["OK","CC1","F407VE","1","5640"]
    m.serial(False,"H",True)
    setup=m.serial(False,"R")
    write=f"W {setup[1]} 70 9 3 50 7 9 70 45 45"
    assert m.serial(False,write)==["ERR","LOCKED"]
    m.hold(26)
    # UP wraps to Contrast. The pre-edit pixels must become unavailable
    # until the capture loop has analyzed a frame with the new settings.
    m.hold(8,"U")
    m.hold(10)
    assert m.serial(False,"I")[0]=="OK"
    for key in ["R","L"]:
        for _ in range(7):
            m.tick(key,frames=False)
        m.call("operate_panel")
        assert m.serial(False,"I")==["ERR","EMPTY"]
        m.hold(12)
        assert m.serial(False,"I")[0]=="OK"
    assert m.serial(False,"R")==setup
    m.hold(8,"C")
    m.hold(12)
    for _ in range(3):
        m.hold(9,"D")
        m.hold(10)
    assert m.serial(True,write)==["ERR","LOCKED"]
    assert m.serial(False,write)[0]=="OK"
    assert m.serial(False,write)==["ERR","CHANGED"]
    assert struct.unpack("<25h",bytes.fromhex(m.serial(True,"R")[2]))[0]==70
    m.hold(10,"C")
    m.hold(20)
    m.arm()
    m.start()
    m.hold(22,"",2,2)
    assert m.data()[0]==2 and m.data()[3]==6
    m.dma_error=True
    m.advance()
    assert m.tick(frames=False)==BRAKE
    assert m.data()[:2]==(5,12), m.data()
    assert m.get(m.sym["camera_capture_errors"])==1
    assert m.serial(False,"S")[1]==m.serial(False,"I 1")[1]
    print(path.name,m.frames,"RGB565 frames,",m.sensor.writes,
          "SCCB writes; pins, exposure, dual UART, keys and DMA fault OK")
    Board(path,present=False).boot("SCCB NO ACK")
    bad=Board(path)
    bad.raw=b"\x00\x00\x00\x00\xff\xff\xff\xff"*(160*120//4)
    bad.boot("BAD FRAME")
    print(path.name,"missing camera and repeated corrupt frames inhibited launch")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--keil",action="store_true")
    args=ap.parse_args()
    exercise(ROOT/"dist/CarCheck_OV5640.elf")
    if args.keil:
        exercise(ROOT/"Project/Objects_5640/CarCheck_OV5640.axf")
