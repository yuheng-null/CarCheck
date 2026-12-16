"""Check or program one CarCheck image. Default operation is entirely offline."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

from board import ROOT, SENSORS
from build import fingerprint

BASE = 0x08000000
SIZE = 512*1024
APP_SIZE = 384*1024
FACTORY = 0x1FFF7A10
SECTOR_ENDS = (0x4000,0x8000,0xC000,0x10000,0x20000,0x40000,0x60000)
sha = lambda data: hashlib.sha256(data).hexdigest()


def cli():
    name = 'STM32_Programmer_CLI'
    if found := shutil.which(name):
        return found
    root = Path(os.getenv('LOCALAPPDATA',''))/'stm32cube/bundles/programmer'
    for path in sorted(root.glob('*/bin/'+name+'.exe'),reverse=True):
        return str(path)
    raise ValueError('Install STM32CubeProgrammer and put STM32_Programmer_CLI on PATH.')


def invoke(args):
    result = subprocess.run([cli(),*args],capture_output=True,timeout=120)
    output = (result.stdout+result.stderr).decode(errors='replace')
    output = re.sub(r'\x1b\[[0-9;]*m','',output)
    if result.returncode or re.search(r'\b(?:error|failed)\b',output,re.I):
        raise RuntimeError('CubeProgrammer stopped. No unlock or retry attempted.\n'+output[-1700:])
    return output


def check_image(sensor):
    stem = 'CarCheck_OV'+sensor
    info = json.loads((ROOT/'dist'/(stem+'.json')).read_text(encoding='ascii'))
    name = stem+'.bin'
    image = (ROOT/'dist'/name).read_bytes()
    if (info['sensor'] != sensor or sha(image) != info['artifacts'][name] or
            info['inputs'] != fingerprint()):
        raise ValueError('Inputs or image changed. Rebuild with python tools/build.py.')
    if not 392 <= len(image) <= APP_SIZE:
        raise ValueError('Image size outside application partition.')
    stack, reset = struct.unpack_from('<II',image)
    if stack != 0x20020000 or not reset & 1 or not BASE < reset < BASE+len(image):
        raise ValueError('Unexpected stack or reset vector.')
    print(f'OV{sensor}  {len(image)} bytes  {sha(image)}')
    return image


class Programmer:
    def __init__(self,sn,folder,runner=invoke):
        if not re.fullmatch('[0-9a-zA-Z]{4,64}',sn):
            raise ValueError('Specify one ST-LINK serial as printed by --probes.')
        self.sn = sn
        self.folder = folder
        self.run = runner
        self.uid = None

    def target(self,*command):
        result = self.run(['-c','port=SWD','sn='+self.sn,'freq=1000','mode=NORMAL',*command])
        if not re.search(r'Device\s+ID\s*:\s*0x0*413\b',result,re.I):
            raise ValueError('Expected the 0x413 family. Check the physical STM32F407VET6 marking.')
        return result

    def read(self,addr,n):
        path = self.folder/'read.bin'
        path.unlink(missing_ok=True)
        self.target('-u',hex(addr),hex(n),str(path))
        data = path.read_bytes()
        if len(data)!=n:
            raise ValueError('Incomplete device read.')
        return data

    def identify(self):
        # F405/407/415/417 share DEV_ID. Validate density and stay on the same UID.
        info = self.read(FACTORY,20)
        uid = info[:12]
        if (int.from_bytes(info[18:20],'little')!=512 or uid in (b'\0'*12,b'\xff'*12)
                or (self.uid is not None and uid != self.uid)):
            raise ValueError('Target changed, unreadable UID or wrong Flash density.')
        self.uid = uid

    def save(self,folder):
        self.identify()
        old = self.read(BASE,SIZE)
        if old != self.read(BASE,SIZE) or old == b'\0'*SIZE:
            raise ValueError('Unstable or unreadable previous Flash. Check read protection.')
        self.identify()
        folder.mkdir(exist_ok=True,parents=True)
        filename = 'before-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.bin'
        path = folder/filename
        with path.open('xb') as stream:
            stream.write(old)
        if old != path.read_bytes():
            raise ValueError('Backup could not be verified.')
        path.with_suffix('.sha256').write_text(sha(old)+'  '+filename+'\n',encoding='ascii')
        print('Backup verified:',path,sha(old))
        return old

    def program(self,image,old):
        if not self.uid or len(old)!=SIZE or not 392<=len(image)<=APP_SIZE:
            raise ValueError('Verified backup and application required.')
        path = self.folder/'application.bin'
        path.write_bytes(image)
        self.identify()
        print('Programming selected probe. Keep motor power isolated until verified.')
        self.target('-d',str(path),hex(BASE),'-v')
        self.identify()
        actual = self.read(BASE,SIZE)
        end = next(limit for limit in SECTOR_ENDS if len(image)<=limit)
        if actual[:len(image)]!=image or actual[end:]!=old[end:]:
            raise ValueError('Flash differs from expected application or untouched sectors. No retry.')
        self.target('-rst')
        print('Full image and untouched sectors verified. Reset requested.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensor',choices=SENSORS,help='Default program target is OV5640. Use 7670 only on a matching board.')
    parser.add_argument('--serial',help='ST-LINK probe serial number')
    commands = parser.add_mutually_exclusive_group()
    commands.add_argument('--probes',action='store_true',help='List probes without attaching to a target.')
    commands.add_argument('--backup',action='store_true',help='Connect over SWD and save all 512 KiB.')
    commands.add_argument('--program',action='store_true',help='Back up, program, verify and reset the selected F407VE.')
    args = parser.parse_args()
    if args.probes:
        print(invoke(['-l','st-link-only']))
        return
    if not args.backup and not args.program:
        for sensor in ([args.sensor] if args.sensor else SENSORS):
            check_image(sensor)
        print('Offline checks only. No SWD access.')
        return
    if not args.serial:
        parser.error('SWD needs --serial.')
    image = check_image(args.sensor or '5640') if args.program else None
    folder = ROOT/'local'/'backups'
    folder.mkdir(exist_ok=True,parents=True)
    with TemporaryDirectory(dir=folder) as temp:
        swd = Programmer(args.serial,Path(temp))
        previous = swd.save(folder)
        if args.program:
            swd.program(image,previous)


if __name__=='__main__':
    try:
        main()
    except (ValueError,KeyError,OSError,RuntimeError,subprocess.TimeoutExpired) as e:
        sys.exit(str(e))
