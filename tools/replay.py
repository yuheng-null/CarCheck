"""Replay a CarCheck CC1 image with the actual C estimator; no hardware access."""
import argparse
import ctypes as C
import json
from hashlib import sha256
import shutil
from functools import cache
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
FIELDS = ("speed steer_p steer_d slow wheel_p wheel_i feed bias_l bias_r "
          "pwm_cap course offset near far mirror flip swap motor1 motor2 encoder1 encoder2 "
          "test_pwm exposure_ms_ov5640 min_contrast counts_per_m").split()


class Tracker(C.Structure):
    _fields_ = [('seed', C.c_int16), ('trusted', C.c_uint8), ('crossing', C.c_uint8)]


class Lane(C.Structure):
    _fields_ = ([(k, C.c_int16 * 120) for k in ('left', 'right', 'mid')] +
                [(k, C.c_int16) for k in ('error', 'near_error', 'far_error', 'bend')] +
                [(k, C.c_uint8) for k in 'state quality threshold contrast rows wide span_n span_f guided'.split()])


def kit_library():
    """The private Win64 kit ships a matching CPU build for trackside laptops."""
    manifest = ROOT / 'SHA256SUMS.txt'
    lib = ROOT / 'offline/vision.dll'
    if not manifest.is_file() or not lib.is_file():
        return None
    hashes = {name: digest for digest, name in
              (s.split('  ', 1) for s in manifest.read_text(encoding='utf-8').splitlines())}
    for item in ('offline/vision.dll', 'core/lane.c', 'core/settings.c', 'core/car.h', 'tools/replay.py'):
        if hashes.get(item) != sha256((ROOT/item).read_bytes()).hexdigest():
            raise ValueError('Field kit replay inputs changed. Use a native 64-bit GCC or a verified kit.')
    return lib


@cache
def compile_estimator():
    out = ROOT/'build'
    out.mkdir(exist_ok=True)
    lib = out/('vision.dll' if sys.platform == 'win32' else 'vision.so')
    # Older MinGW cannot round-trip a Unicode project or TEMP directory.
    # Write intermediates next to the output and give GCC relative paths.
    if sys.platform == 'win32' and not shutil.which('gcc'):
        lib = kit_library()
        if lib is None:
            raise ValueError('Image replay needs a native 64-bit GCC or the offline Win64 kit.')
    else:
        try:
            subprocess.run(['gcc', '-save-temps=obj', '-O2', '-shared', '-fPIC', '-std=c11', '-Icore',
                            'core/lane.c', 'core/settings.c', '-o', str(lib.relative_to(ROOT))],
                           cwd=ROOT, check=True)
        except subprocess.CalledProcessError as exc:
            raise ValueError('Failed to build the C estimator. Check native GCC and sources.') from exc
    engine = C.CDLL(str(lib))
    engine.analyze.argtypes = [C.POINTER(Tracker), C.c_void_p, C.c_void_p, C.c_int, C.POINTER(Lane)]
    engine.analyze.restype = None
    return engine


def replay(engine, shot, overrides=None):
    w = shot['width']
    if (shot['format'] != 'CC1/1' or w not in (120, 160) or shot['height'] != 30 or
            shot['row_stride'] != 4):
        raise ValueError('Expected CC1/1 sensor lines at y=0,4,...116')
    raw = bytes.fromhex(shot['intensity_hex'])
    if len(raw) != 30*w:
        raise ValueError('Missing sensor lines')
    values = shot['parameters'] | shot['panel'] | (overrides or {})
    if set(values) != set(FIELDS) or any(type(x) is not int or not -32768 <= x < 32768 for x in values.values()):
        raise ValueError('Bad parameter keys or types')
    cfg = (C.c_int16*len(FIELDS))(*(values[k] for k in FIELDS))
    if not engine.config_valid(C.byref(cfg)):
        raise ValueError('Invalid settings')
    tracker = Tracker(**shot['tracker'])
    lane = Lane()
    # Every fourth row includes ALL analysis rows. Duplicates provide context
    # for a human viewing the preview; they are never consumed by analyze.
    gray = b''.join(raw[y*w:(y+1)*w]*4 for y in range(30))
    engine.analyze(C.byref(tracker), C.byref(cfg), gray, w, C.byref(lane))
    output = dict(road=lane.state, error=lane.error, threshold=lane.threshold)
    markers = [[lane.left[y], lane.right[y], lane.mid[y]] for y in range(108, 11, -4)]
    same = markers == shot["markers"]
    return dict(exact=output == shot["output"] and same, markers_match=same, recorded=shot["output"], computed=output,
                near=lane.span_n, far=lane.span_f, contrast=lane.contrast, quality=lane.quality,
                rows=lane.rows, wide=lane.wide, near_error=lane.near_error, far_error=lane.far_error), lane, gray


def save_preview(path, w, lane, gray):
    import cv2
    import numpy as np
    frame = np.frombuffer(gray, dtype=np.uint8).reshape(120, w)
    img = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    for y in range(12, 109, 4):
        for line, colour in [(lane.left, (52, 55, 244)), (lane.right, (30, 215, 32)), (lane.mid, (0, 215, 255))]:
            if line[y] >= 0:
                cv2.circle(img, (line[y], y), 1, colour, -1)
    path.write_bytes(cv2.imencode('.png', cv2.resize(img, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))[1].tobytes())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('image', type=Path)
    p.add_argument('--set', action='append', default=[], help='override one integer field, e.g. near=110')
    p.add_argument('--preview', type=Path, help='PNG with measured edges and center points')
    a = p.parse_args()
    shot = json.loads(a.image.read_text(encoding='utf-8-sig'))
    changes = {k: int(v) for k, v in (item.split('=', 1) for item in a.set)}
    if changes.keys() & {'mirror','flip'}:
        p.error('Frames are already oriented. Change mirror/flip on the parked vehicle and re-capture.')
    result, lane, gray = replay(compile_estimator(), shot, changes)
    if a.preview:
        save_preview(a.preview, shot['width'], lane, gray)
    print(json.dumps(result, indent=2))
    return 0 if a.set or result['exact'] else 1


if __name__ == '__main__':
    sys.exit(main())
