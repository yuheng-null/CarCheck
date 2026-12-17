"""Build F407VE images with Arm GNU tools. Does not connect a probe."""
import argparse
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
from board import ROOT, SENSORS, DEFINES, INCLUDES, groups, pairing


def tool(name):
    app = 'arm-none-eabi-' + name
    if found := shutil.which(app):
        return found
    for path in sorted((Path(os.getenv('LOCALAPPDATA',''))/'stm32cube/bundles/gnu-tools-for-stm32').glob(
            '*/bin/'+app+'.exe'),reverse=True):
        return str(path)
    raise SystemExit('Add Arm GNU tools to PATH')


def run(*args, **kwargs):
    # Keep all project paths relative for Windows binaries using ANSI argv.
    cmd = [str(a.relative_to(ROOT)) if isinstance(a, Path) else str(a) for a in args]
    return subprocess.run(cmd, cwd=ROOT, check=True, **kwargs)


def check(elf, binary, sensor):
    names={}
    for line in run(tool('nm'),'-n',elf,capture_output=True,text=True).stdout.splitlines():
        parts=line.split()
        if len(parts)==3:
            names[parts[2]]=int(parts[0],16)
    irq={1:'Reset_Handler',3:'HardFault_Handler',15:'SysTick_Handler',16+55:'TIM7_IRQHandler',
         16+39:'USART3_IRQHandler',16+37:'USART1_IRQHandler'}
    if sensor=='7670':
        irq[16+57]='DMA2_Stream1_IRQHandler'
    buf=binary.read_bytes()
    v=struct.unpack_from('<98I',buf)
    if v[0]!=0x20020000 or len(buf)>384*1024:
        raise ValueError('Stack or flash bounds')
    for i,n in irq.items():
        if v[i]!=names[n]|1 or names[n]==names['Default_Handler'] or not 0x08000000<=v[i]<0x08000000+len(buf):
            raise ValueError('Bad vector '+n)
    for n in ['camera_frame_buffer','cam_capture_buffer']:
        if not 0x20000000<=names[n]<0x20020000 or names[n]%4:
            raise ValueError('Bad buffer '+n)
    print(f'OV{sensor}: vectors OK, {len(buf)} flash bytes, {v[0]-names["_ebss"]} bytes SRAM headroom')


def fingerprint():
    pairing()
    digest = hashlib.sha256()
    paths = [ROOT/'tools'/n for n in ['build.py','board.py','f407.ld']]
    for name in ['core','firmware','bsp']:
        paths.extend(p for p in (ROOT/name).rglob('*') if p.suffix.lower() in {'.c','.s','.h'})
    for path in sorted(paths):
        digest.update(path.relative_to(ROOT).as_posix().encode()+b'\0')
        digest.update(path.read_bytes()+b'\0')
    return digest.hexdigest()


def build(sensor, compile_only=False):
    inputs = fingerprint()
    out=ROOT/'build'/sensor
    out.mkdir(parents=True,exist_ok=True)
    pattern='CarCheck_OV'+sensor
    base=out/pattern
    gcc=tool('gcc')
    arch='-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard'.split()
    common=[*arch,'-g','-O2','-std=gnu11','-ffunction-sections','-fdata-sections','-fno-strict-aliasing',
            '-fstack-usage','--specs=nano.specs','-Wall','-Wextra',
            *['-D'+d for d in DEFINES+[f'CAM_SENSOR={SENSORS[sensor]}']],
            *['-I'+d for d in INCLUDES]]
    def compile_one(path):
        obj=out/(Path(path).stem+'.o')
        extra=['-Werror'] if not path.startswith('bsp/') else []
        run(gcc,*common,*extra,'-c',path,'-o',obj)
        return obj
    paths=[p for sources in groups().values() for p in sources if p.endswith(('.c','.s'))]
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        objects=list(pool.map(compile_one,paths))
    if compile_only:
        return
    elf=base.with_suffix('.elf')
    # Keep collect2 scratch files under build/ even with a Unicode TEMP.
    run(gcc,*arch,'-save-temps=obj','-Ttools/f407.ld','-nostartfiles','--specs=nano.specs','--specs=nosys.specs',
        '-Wl,--gc-sections,--print-memory-usage,-Map='+str(base.relative_to(ROOT))+'.map',*objects,'-lm','-o',elf)
    for ext,fmt in [('hex','ihex'),('bin','binary')]:
        run(tool('objcopy'),'-O',fmt,elf,base.with_suffix('.'+ext))
    check(elf,base.with_suffix('.bin'),sensor)
    dest=ROOT/'dist'
    dest.mkdir(exist_ok=True)
    artifacts = {}
    for ext in ('.hex','.bin','.elf'):
        out_file = dest/(pattern+ext)
        shutil.copyfile(base.with_suffix(ext),out_file)
        artifacts[out_file.name] = hashlib.sha256(out_file.read_bytes()).hexdigest()
    if inputs != fingerprint():
        raise RuntimeError("Source changed while building. Run the build again.")
    report = dict(sensor=sensor, inputs=inputs, artifacts=artifacts)
    (dest/(pattern+'.json')).write_text(json.dumps(report,indent=2)+'\n',encoding='ascii')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--sensor',choices=SENSORS)
    ap.add_argument('--compile-only',action='store_true')
    args=ap.parse_args()
    for sensor in ([args.sensor] if args.sensor else SENSORS):
        build(sensor,args.compile_only)
    if not args.compile_only:
        d=ROOT/'dist'
        (d/'SHA256SUMS.txt').write_text(''.join(
            f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.name}\n'
            for p in sorted(d.glob('CarCheck_OV*.*')) if p.suffix in {'.hex','.bin','.elf','.json'}),encoding='ascii')
