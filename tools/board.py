"""Import only the matching board drivers, without publishing the club archive."""
import argparse
import copy
import hashlib
import secrets
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
SHA = '1cf4fd408a4bec43b3210c0ed07b4a3799c06901b766218eb8b2ec2b566e3cca'
CMSIS = 'bsp/STM32/CMSIS'
DEVICE = CMSIS + '/Device/ST/STM32F4xx'
TEMPLATES = DEVICE + '/Source/Templates'
SPL = 'bsp/STM32/STM32F4xx_StdPeriph_Driver'
LIBS = dict(cam='camera_app dcmi ov5640 ov7670 sccb', lcd='lcd_fonts lcd_spi_154',
            system='clock delay', motor='motor encoder', imu='bmi160')
INCLUDES = ['core','firmware','bsp/MY',DEVICE+'/Include', CMSIS+'/Include', SPL+'/inc',
            *['bsp/Lib/'+name+'/Include' for name in LIBS]]
DEFINES = ['USE_STDPERIPH_DRIVER','STM32F40_41xxx','HSE_VALUE=8000000U']
SENSORS = {'5640':1,'7670':0}


def groups(keil=False):
    startup = 'arm' if keil else 'gcc_ride7'
    items = {
        'CarCheck': [str(p.relative_to(ROOT).as_posix()) for d in ('core','firmware')
                     for p in sorted((ROOT/d).glob('*.[ch]'))],
        'CMSIS': [f'{TEMPLATES}/{startup}/startup_stm32f40_41xxx.s', TEMPLATES+'/system_stm32f4xx.c'],
        'SPL': [SPL+'/src/misc.c']+[SPL+'/src/stm32f4xx_'+n+'.c' for n in
                                    'rcc gpio tim usart spi dcmi dma exti syscfg flash'.split()],
    }
    for name, src in LIBS.items():
        items[name] = ['bsp/Lib/'+name+'/Source/'+n+'.c' for n in src.split()]
    return items


PAIR = ROOT/'local/carcheck.key'
HEADER = ROOT/'bsp/MY/cc_pair.h'


def pairing(provision=False):
    """Keep the firmware and host paired locally. Never log or publish this value."""
    if provision and not PAIR.exists() and not HEADER.exists():
        PAIR.parent.mkdir(exist_ok=True)
        with PAIR.open('xb') as stream:
            stream.write(secrets.token_bytes(32))
    if not PAIR.is_file():
        raise ValueError('Restore local/carcheck.key from the matching private kit.')
    key = PAIR.read_bytes()
    if len(key)!=32 or len(set(key))<2:
        raise ValueError('Invalid local/carcheck.key')
    data = ('/* Local only */\n#define CAR_PAIR_BYTES {'+
            ','.join(map(str,key))+'}\n').encode('ascii')
    if provision and not HEADER.exists():
        HEADER.write_bytes(data)
    if not HEADER.is_file() or HEADER.read_bytes()!=data:
        raise ValueError('Pairing header differs. Recover both files from one kit.')


def prepare(path):
    if hashlib.sha256(path.read_bytes()).hexdigest() != SHA:
        raise ValueError('Board package differs from the validated one. Check pins and drivers first.')
    targets = {f[4:] for option in (True,False) for srcs in groups(option).values()
               for f in srcs if f.startswith('bsp/')}
    with ZipFile(path,metadata_encoding='gbk') as z:
        for name in z.namelist():
            f = name.partition('/')[2]
            if f == 'Project/STM32F407.uvprojx':
                (ROOT/'bsp').mkdir(exist_ok=True)
                (ROOT/'bsp/base.xml').write_bytes(z.read(name))
                continue
            if not (f in targets or (f.endswith('.h') and 'bsp/'+f.rsplit('/',1)[0] in INCLUDES)):
                continue
            data = z.read(name).replace(b'\r',b'')
            # AC5 uses __align; GCC gets the same 4-byte DMA alignment.
            if b'__align(4)' in data:
                data = (b'#if defined(__GNUC__) && !defined(__CC_ARM)\n'
                        b'#define __align(n) __attribute__((aligned(n)))\n#endif\n' + data)
            if f.endswith('/system_stm32f4xx.c'):
                data = data.replace(b'!= RCC_CFGR_SWS_PLL);\n    {\n    }', b'!= RCC_CFGR_SWS_PLL) { }')
            if f.endswith('/lcd_spi_154.c'):
                data = data.replace(b'LCD_WriteData_16bit(LCD.Color)\t;', b'LCD_WriteData_16bit((uint16_t)color);')
                data = data.replace(b'sprintf( Number_Buffer , "%0.*d",len, number )',
                                    b'snprintf(Number_Buffer,sizeof Number_Buffer,"%.*ld",len,(long)number)')
                data = data.replace(b'sprintf( Number_Buffer , "%*d",len, number )',
                                    b'snprintf(Number_Buffer,sizeof Number_Buffer,"%*ld",len,(long)number)')
            if f.endswith('/camera_app.c'):
                data = data.replace(b'static uint32 camera_exposure_us = 0U;',
                                    b'#if CAM_SENSOR == CAM_SENSOR_OV5640\nstatic uint32 camera_exposure_us = 0U;\n#endif')
                # Keep diagnostics available even during the template's retry loop.
                data = b'extern void boot_wait(unsigned,unsigned);\n' + data
                data = data.replace(b'Camera_ShowInitError(try_times);',b'Camera_ShowInitError(try_times);\n        boot_wait(100U+CAM_GetErrorCode(),500);')
                data = data.replace(b'Delay_ms(CAM_INIT_RETRY_MS);',b'boot_wait(0,CAM_INIT_RETRY_MS);')
                # A repeatedly corrupt warmup must not silently become "ready".
                old = b'if (!Camera_StartupNeedsRestart(startup_state, restarts)) { break; }'
                assert data.count(old)==1
                data = data.replace(old,b'''if (startup_state == CAM_BOOT_NO_SIGNATURE) { break; }
            if (!Camera_StartupNeedsRestart(startup_state, restarts))
            {
                LCD_SetAsciiFont(&ASCII_Font16);
                LCD_SetColor(LCD_RED);
                LCD_DisplayString(0, 96, "BAD FRAME - CHECK CABLE");
                restarts = 0U;
                boot_wait(200U+startup_state,500);
            }''')
            dest = ROOT/'bsp'/f
            dest.parent.mkdir(exist_ok=True,parents=True)
            dest.write_bytes(data)
    project()


def project():
    pairing(provision=True)
    tree = ET.parse(ROOT/'bsp/base.xml')
    targets = tree.find('Targets')
    base = targets.find('Target')
    targets.remove(base)
    for sensor,code in SENSORS.items():
        target = copy.deepcopy(base)
        targets.append(target)
        name = 'CarCheck_OV'+sensor
        edits = {
            'TargetName':name, 'Device':'STM32F407VE','PackID':'Keil.STM32F4xx_DFP.1.0.8',
            'pCCUsed':'5060960::V5.06 update 7 (build 960)::ARMCC',
            'RegisterFile':r'..\bsp\STM32\CMSIS\Device\ST\STM32F4xx\Include\stm32f4xx.h',
            'SFDFile':r'$$Device:STM32F407VE$SVD\STM32F40x.svd',
            'OutputName':name, 'OutputDirectory':'.\\Objects_'+sensor+'\\',
            'ListingPath':'.\\Listings_'+sensor+'\\',
            'umfTarg':'0', 'ScatterFile':r'.\CarCheck.sct',
            'Cads/VariousControls/Define':','.join(DEFINES+['CAM_SENSOR='+str(code)]),
            'Cads/VariousControls/IncludePath':';'.join('..\\'+p.replace('/','\\') for p in INCLUDES),
        }
        for key,value in edits.items():
            target.find('.//'+key).text=value
        flash = target.find('.//FlashDriverDll')
        flash.text = flash.text.replace('STM32F407VETx$CMSIS\\','STM32F407VE$')
        cpu=target.find('.//Cpu')
        cpu.text=cpu.text.replace('CLOCK(12000000)','CLOCK(8000000)')
        g = target.find('Groups')
        g.clear()
        for group, paths in groups(True).items():
            item = ET.SubElement(g,'Group')
            ET.SubElement(item,'GroupName').text=group
            files = ET.SubElement(item,'Files')
            for p in paths:
                if not (ROOT/p).exists():
                    raise FileNotFoundError(p)
                f=ET.SubElement(files,'File')
                ET.SubElement(f,'FileName').text=Path(p).name
                ET.SubElement(f,'FileType').text={'.s':'2','.c':'1','.h':'5'}[Path(p).suffix]
                ET.SubElement(f,'FilePath').text='..\\'+p.replace('/','\\')
    ET.indent(tree)
    tree.write(ROOT/'Project/CarCheck.uvprojx',encoding='utf-8',xml_declaration=True)


if __name__ == '__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('zip', nargs='?', type=Path)
    args=ap.parse_args()
    prepare(args.zip) if args.zip else project()
