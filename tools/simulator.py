"""Build an offline, key-free West Coast simulator from the production C core."""
import argparse
import base64
import hashlib
from importlib.resources import files
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tests"))
import track


def build(compiler):
    src = ["core/drive.c", "core/settings.c", "core/lane.c", "core/coach.c",
           "sim/memory.c", "tests/plant.c"]
    exports = ("step reset_car roll_metre set_speed stage launch heartbeat approve halt "
               "image_ptr data_ptr see profile").split()
    wasm = ROOT/"build/sim.wasm"
    wasm.parent.mkdir(exist_ok=True)
    zig = [compiler,"cc"] if Path(compiler).stem.lower()=="zig" else [compiler]
    subprocess.run([*zig,"-target","wasm32-freestanding","-std=c11","-Oz","-nostdlib",
                    "-ffreestanding","-fno-builtin","-Icore","-Isim/include",*src,
                    "-Wl,--no-entry","-Wl,--export-memory",*["-Wl,--export="+s for s in exports],
                    "-Wl,--strip-all","-o","build/sim.wasm"],cwd=ROOT,check=True)
    return wasm.read_bytes()


def package(compiler, output, shape):
    wasm = build(compiler)
    src = ROOT/"sim"
    upstream = files("looptrial").joinpath("race_assets","upstream")
    # Load only the MIT motor model and its PRNG from LoopTrial's pinned snapshot.
    # Keep the full upstream licence with the standalone simulator.
    def upstream_file(name):
        return upstream.joinpath(name).read_text(encoding="utf-8")
    model = "\n".join(upstream_file(s) for s in ("noise.js","plant.js"))
    model = re.sub(r"^import \{ gaussian \} from [^\n]*","",model,flags=re.M)
    model = model.replace("export function ","function ")
    assert "function createPlant(" in model and "</script" not in model.lower()
    points, length, _ = track.course(shape,.45)
    course = {"pts":points[::4].round(5).tolist(),"campus":shape=="campus"}
    text = (src/"index.html").read_text(encoding="utf-8")
    substitutions = {"LICENSE":upstream_file("LICENSE"), "MOTOR":model,
                     "WASM":base64.b64encode(wasm).decode(), "HASH":hashlib.sha256(wasm).hexdigest()[:12],
                     "TRACK":json.dumps(course,separators=(",",":")),
                     "KEYS":json.dumps(track.KEYS+track.PRACTICE),
                     "MODEL":(src/"model.js").read_text(encoding="utf-8"),
                     "UI":(src/"ui.js").read_text(encoding="utf-8"),
                     "EDITOR":(src/"editor.js").read_text(encoding="utf-8")}
    for k in ["MODEL","UI","EDITOR","LICENSE","MOTOR","WASM","HASH","TRACK","KEYS"]:
        v = substitutions[k]
        assert text.count("@@"+k+"@@")==1, k
        text=text.replace("@@"+k+"@@",v)
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(text,encoding="utf-8",newline="\n")
    print(f"{output.name} | {length:.2f} m | {len(wasm):,} bytes of WASM | {output.stat().st_size:,} bytes offline")


if __name__ == "__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cc",default=shutil.which("zig") or shutil.which("clang") or "zig")
    ap.add_argument("--output",type=Path,default=ROOT/"dist/CarCheck-Simulator.html")
    ap.add_argument("--track",default="campus",help="campus or CSV centreline in metres without headings")
    args=ap.parse_args()
    package(args.cc,args.output,args.track)
