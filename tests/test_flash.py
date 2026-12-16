"""Exercise every invasive operation against a memory-backed fake only."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import flash


class MemoryProbe:
    def __init__(self,fault=''):
        self.fault=fault
        self.contents=bytearray(b'\x88'*flash.SIZE)
        self.operations=[]
        self.identity_reads=0

    def __call__(self,args):
        assert args[:5]==['-c','port=SWD','sn=AB1234','freq=1000','mode=NORMAL']
        cmd,*opts=args[5:]
        self.operations.append(cmd)
        if self.fault=='disconnected':
            raise RuntimeError('probe disconnected')
        if cmd=='-u':
            addr,size,path=opts
            count=int(size,0)
            if int(addr,0)==flash.FACTORY:
                self.identity_reads+=1
                uid=bytes([4 if self.fault=='swap' and self.identity_reads>=3 else 3])*12
                value=uid+b'\xff'*6+(1024 if self.fault=='density' else 512).to_bytes(2,'little')
            else:
                assert int(addr,0)==flash.BASE and count==flash.SIZE
                value=bytes(self.contents)
                if self.fault=='short': value=value[1:]
                if self.fault=='unstable': self.contents[11]^=2
                if self.fault=='protected': value=bytes(count)
            Path(path).write_bytes(value)
        elif cmd=='-d':
            assert opts[1:]==[hex(flash.BASE),'-v']
            image=Path(opts[0]).read_bytes()
            self.contents[:len(image)]=image
            if self.fault=='bad_image': self.contents[10]^=255
            if self.fault=='settings': self.contents[flash.APP_SIZE]^=1
        else:
            assert cmd=='-rst' and not opts
        return 'Device ID : '+('0x410' if self.fault=='family' else '0x0413')


class FlashTest(unittest.TestCase):
    image=b'CC1!'*12500

    def test_verified(self):
        with TemporaryDirectory() as path:
            fake=MemoryProbe()
            board=flash.Programmer('AB1234',Path(path),fake)
            old=board.save(Path(path))
            self.assertEqual(next(Path(path).glob('before*.bin')).read_bytes(),old)
            board.program(self.image,old)
            self.assertEqual(fake.contents[:len(self.image)],self.image)
            self.assertEqual(fake.operations.count('-d'),1)
            self.assertEqual(fake.operations[-1],'-rst')

    def test_do_not_write(self):
        for fault in ('disconnected','family','swap','density','short','unstable','protected'):
            with self.subTest(fault=fault),TemporaryDirectory() as path:
                fake=MemoryProbe(fault)
                board=flash.Programmer('AB1234',Path(path),fake)
                with self.assertRaises((ValueError,RuntimeError)):
                    board.program(self.image,board.save(Path(path)))
                self.assertNotIn('-d',fake.operations)
                self.assertNotIn('-rst',fake.operations)

    def test_do_not_reset_or_retry(self):
        for fault in ('bad_image','settings'):
            with self.subTest(fault=fault),TemporaryDirectory() as path:
                fake=MemoryProbe(fault)
                board=flash.Programmer('AB1234',Path(path),fake)
                with self.assertRaises(ValueError):
                    board.program(self.image,board.save(Path(path)))
                self.assertEqual(fake.operations.count('-d'),1)
                self.assertNotIn('-rst',fake.operations)


if __name__=='__main__':
    unittest.main()
