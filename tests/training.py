"""Continuous supervision tests. Compare board-estimated laps to geometric truth."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import track


def run_case(request):
    name,opts,libname=request
    track.cv2.setNumThreads(1)
    plant=track.load_host(libname)
    opts={"sparse":True,"shape":"campus","practice":{"laps":11}}|opts
    r=track.simulate(plant,**opts)
    s=r["session"]
    state=r["practice"]
    if name=="lost":
        ok=r["outcome"]=="bt_loss" and not state["armed"] and not s
    elif name in ("oval","equal"):
        ok=(not state["best"] and (r["outcome"]=="gate" or
             (r["outcome"]=="trial_end" and state["verdict"]==7 and state["flags"]&1)))
    elif name=="cap":
        ok=state["verdict"]==2 and r["outcome"]=="trial_end" and state["best"]==state["speed"]
    else:
        ok=(r["outcome"]=="trial_end" and len(s)>=5 and state["best"]>r["speed"]
            and state["gates"]==len(s)*2+1 and r["center_visits"]==state["gates"]
            and state["verdict"] in (2,3) and not state["armed"]
            and all(abs(b["ground"]-a["ground"]-1)<.02 for a,b in zip(s,s[1:])))
        last=r["speed"]
        for i,lap in enumerate(s):
            if lap["lap_speed"]!=last:
                ok=ok and i>=2 and s[i-1]["confirmed"]>=2 and lap["flags"]==32
                ok=ok and last<lap["lap_speed"]<=last*1.1
            else:
                ok=ok and lap["flags"]==0
            last=lap["lap_speed"]
    ok=bool(ok and r["margin_mm"]>30 and r["heading_deg"]<18)
    print("PASS" if ok else "FAIL",name,r["outcome"],"splits",len(s),"min mm",r["margin_mm"],flush=True)
    return dict(name=name,passed=ok,**r)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers",type=int,default=4)
    ap.add_argument("--texture",type=Path)
    ap.add_argument("--output",type=Path,default=track.ROOT/"build"/"training.json")
    a=ap.parse_args()
    cases={"forward":{},"reverse":dict(reverse=True),"shadows":dict(shadow=.63,seam=3,slip=.1,cam_offset=.007),
           "counts":dict(cpr=1150),"lost":dict(practice={"lost":1260}),"oval":dict(shape="oval"),
           "equal":dict(shape="eight"),"cap":dict(practice={"ceiling":255})}
    if a.texture:
        cases["local"]=dict(texture=str(a.texture.resolve()))
    dll=track.compile_host("practice")
    task=[(k,v,dll._name) for k,v in cases.items()]
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        records=list(pool.map(run_case,task))
    a.output.write_text(json.dumps(records,indent=2)+"\n",encoding="utf-8")
    passed=sum(r["passed"] for r in records)
    print("Training scenarios",passed,"/",len(records))
    if passed!=len(records):
        raise SystemExit(1)


if __name__=="__main__":
    main()
