"""Integration using LoopTrial 0.4 and the car's production CC1 endpoint."""
import binascii
import contextlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

from looptrial import engine, live, api
from looptrial.hardware import HardwareError
import serial

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
import replay
import pit
import laps


class Pipe:
    def __init__(self, device, sensor):
        self.device = subprocess.Popen([str(device), str(sensor)], stdin=subprocess.PIPE,
                                       stdout=subprocess.PIPE)
        self.commands = []

    def open(self, port, baud, **options):
        assert port == 'COM997' and baud in (115200, 9600)
        return self

    def close(self):
        pass  # A serial reconnect leaves MCU RAM intact.

    def finish(self):
        self.device.stdin.close()
        self.device.stdout.close()
        assert self.device.wait(timeout=5) == 0

    def write(self, data):
        self.commands.append(data.split(b' ', 1)[1].split(b'*')[0].decode())
        self.device.stdin.write(data)
        self.device.stdin.flush()
        return len(data)

    def read_until(self, end, size):
        return self.device.stdout.readline(size)

    def direct(self, op, damage=False):
        body = b'@1 '+op.encode('ascii')
        crc = binascii.crc_hqx(body, 65535) ^ int(damage)
        self.write(body+f'*{crc:04X}\n'.encode())
        return self.read_until(b'\n', 464)


def compile_device():
    (ROOT/'build').mkdir(exist_ok=True)
    device = ROOT/'build'/('device.exe' if os.name == 'nt' else 'device')
    subprocess.run(['gcc','-save-temps=obj','-Icore','-std=c11','-O2','-Wall','-Wextra','-Werror',
                    *(p.relative_to(ROOT) for p in sorted((ROOT/'core').glob('*.c'))),
                    'tests/device.c','-o',device.relative_to(ROOT)],
                   cwd=ROOT,check=True)
    return device


@contextlib.contextmanager
def peer(device, sensor):
    pipe = Pipe(device, sensor)
    try:
        # This endpoint deliberately implements legacy CC1 only. The shell may
        # already be configured for an authenticated BT1 session.
        with tempfile.TemporaryDirectory() as lab, patch.dict(os.environ, {'LOOPTRIAL_HOME':lab, 'LOOPTRIAL_CAR_KEY':''}), \
                patch.object(serial,'Serial',pipe.open):
            yield pipe
    finally:
        pipe.finish()


def integration(device, vision, sensor):
    uri = 'car://COM997'
    with peer(device, sensor) as sim:
        assert sim.direct('W 0 65 9 3 50 7 9 70 45 45',damage=True) == b'\n'
        for invalid in ['W 4294967296','W 0 -1','W   1','W 12a','W 0 0 0 0 0 0 0 0 0 0 0']:
            assert sim.direct(invalid) == b'\n'
        for op, err in [('START','OP'),('A','OP'),('P 0 0','STALE'),('F 1 4000','STALE'),
                        ('W 1 65 9 3 50 7 9 70 45 45','CHANGED')]:
            response = sim.direct(op)
            if op=='START':
                assert response==b'\n'
            else:
                assert b'ERR '+err.encode()+b'*' in response
        raw = sim.direct('R')
        digest = raw.split(b' ')[2].decode()
        assert b'ERR RANGE*' in sim.direct(f'W {digest} 601 9 3 50 7 9 70 45 45')
        assert sim.direct('R') == raw

        info = engine.describe(uri)
        assert info['sensor']==f'OV{sensor}' and info['writable']
        diag=info['diagnostics']
        assert diag['left_counts']==diag['right_counts']>500 and diag['frames']>100
        assert diag['fps']==50 and diag['vision_us']==243 and not diag['camera_errors']
        assert 115<=diag['span_near']<=119 and diag['contrast']>150
        assert engine.read_parameters(uri)['verified']['speed']==65
        writes = len([k for k in sim.commands if k.startswith('W ')])
        try:
            engine.apply_parameters(uri+'?baud=9600', {'speed':80})
        except engine.Problem as exc:
            assert exc.code == 'cc1_locked'
        else:
            raise AssertionError('radio accepted write')
        assert len([k for k in sim.commands if k.startswith('W ')])==writes
        receipt=engine.apply_parameters(uri, {'speed':80,'steer_d':5})
        assert receipt['state']=='verified' and receipt['verified']['speed']==80
        assert len([k for k in sim.commands if k.startswith('W ')])==writes+1
        run = engine.run_experiment(uri,'last_run',goals={'error_p95':{'le':12}},constraints={'fault':{'le':0}})
        assert run['status']=='completed' and run['passed'],run
        assert run['parameters']['speed']==65 and run['device_state']['values']['speed']==80
        assert run['samples']==15 and run['metrics']['stop_code']==1 and 'last_parameter_write' not in run
        assert engine.review(run['id'])['recomputed']
        duplicate = engine.run_experiment(uri,'last_run')
        try:
            engine.compare(run['id'],duplicate['id'])
        except engine.Problem as exc:
            assert 'duplicate on-board recording' in exc.details['differences']
        else:
            raise AssertionError('duplicate recording accepted as new evidence')
        for stopped in [True, False]:
            snap=engine.car_image(uri,stopped)
            assert snap['parameters']['speed']==(65 if stopped else 80)
            result, _, _ = replay.replay(vision,snap)
            assert result['exact'] and result['computed']['road']==1,result
            assert len(snap['markers'])==25 and all(len(m)==3 for m in snap['markers'])
            altered = snap | {'markers': [[-1,-1,-1]] * 25}
            assert not replay.replay(vision,altered)[0]['exact']
            (ROOT/'build'/f"shot-{sensor}-{int(stopped)}.json").write_text(json.dumps(snap),encoding='utf-8')
        state=pit.status(uri)
        assert state['parameters']['speed']==80 and state['checks']['verified_both_wheels']
        proposed=pit.scale(state,250,250)
        assert 81<=proposed['suggested_speed']<=84 and not proposed['written']
        for left in [-1,0,100,60000]:
            invalid = state | {'diagnostics': state['diagnostics'] | {'left_counts':left}}
            try:
                pit.scale(invalid,250,250)
            except ValueError:
                pass
            else:
                raise AssertionError("bad calibration accepted")
        report=pit.collect(uri,'Synthetic pipe')
        assert report['replay']['exact'] and report['stop']=='key'
        assert report['run_parameters']['speed']==65 and report['current_parameters']['speed']==80
        assert (Path(report['folder'])/'scan.png').is_file()
        # Manual timing is separate from motion duration. Re-downloading the
        # same recording cannot improve the count or the fastest time.
        for wrong in (0, -1, float('nan'), float('inf'), None):
            try:
                laps.label(report['id'],'day','A','valid',wrong)
            except ValueError:
                pass
            else:
                raise AssertionError('invalid time accepted')
        laps.label(report['id'],'day','A','valid',1.02,'timed by observer')
        assert laps.table('other')==[]
        first=laps.table('day')[0]
        assert first['valid']==first['total']==1 and first['best_s']==first['median_s']==1.02
        assert first['parameters']['speed']==65 and first['attempts'][0]['recorded_s']==1.38
        try:
            laps.label(duplicate['id'],'day','B','valid',.94)
        except ValueError as error:
            assert 'already' in str(error)
        else:
            raise AssertionError('duplicate ranked twice')
        laps.label(run['id'],'day','A','tyre',note='video correction',replace=True)
        updated=laps.table('day')[0]
        assert updated['total']==1 and updated['valid']==0 and updated['best_s'] is None
        assert updated['results']=={'tyre':1}
        assert len([k for k in sim.commands if k.startswith('W ')])==writes+1
        with patch.object(api,'call',return_value=snap | {'stopped':True,'token':4242}):
            try:
                pit.snapshot(uri,Path(report['folder']),True,run)
            except ValueError as error:
                assert 'differ' in str(error)
            else:
                raise AssertionError('mismatched stop image accepted')
        engine.runtime=live.LiveSession()
        try:
            assert api.call('connect',dict(uri=uri))['connected']
            deadline=time.monotonic()+3
            while time.monotonic()<deadline and len(engine.runtime.snapshot()['stream'])<3:
                time.sleep(.02)
            assert len(engine.runtime.snapshot()['stream'])>=3
            live_status=api.call('run_experiment',dict(uri=uri,action='capture',
                    conditions={'samples':4,'period_ms':30},goals={'error_p95':{'le':200}}))
            assert live_status['status']=='completed' and not live_status['passed']
            assert api.call('car_image',dict(uri=uri))['parameters']['speed']==80
            assert engine.runtime.snapshot()['connected']
        finally:
            engine.runtime.close()
            engine.runtime=None
        print(f'OV{sensor}: serial, write interlock, historical snapshot, offline evaluation, '
              f'image replay and studio session passed ({len(sim.commands)} packets)')


def test_link():
    device=compile_device()
    vision=replay.compile_estimator()
    for sensor in [5640,7670]:
        integration(device,vision,sensor)


if __name__=='__main__':
    test_link()
