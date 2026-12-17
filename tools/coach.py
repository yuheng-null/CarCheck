"""BD-BT26 supervised commissioning and lap training. Physical start and Flash only."""
from __future__ import annotations

import argparse
from contextlib import ExitStack, contextmanager, suppress
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import sys
import time

from filelock import Timeout
from looptrial import api, car, engine, live
from looptrial.hardware import HardwareError

import pit
from replay import ROOT

URI = "car://ble/BD-BT26"
LOCK = "carcheck/supervisor"
ERRORS = (OSError, ValueError, RuntimeError, HardwareError, engine.Problem)
VERDICT = {
    "checking":"待复核", "faster":"可提速", "at_limit":"达到上限", "budget":"剩余预算不足",
    "variable":"圈时波动超过 4%", "no_gain":"改善不足 2%", "margin":"误差增大", "disqualified":"风险超限",
}
STOP = {
    "ble_lost":"心跳失联，现场确认已停车", "trial_end":"本轮结束", "key":"实体键停车",
    "remote_stop":"电脑请求停车", "edge_risk":"偏离风险", "gate_error":"十字间距或时序异常",
    "lost":"丢线", "reverse":"编码器反向", "stalled":"未检测到轮子转动", "other_wheel":"另一侧也在计数",
    "old_frame":"图像超时", "camera":"相机异常", "timeout":"训练超时", "need_arm":"未处于授权窗口",
}


def say(message):
    print(message,file=sys.stderr,flush=True)


def now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def write(path,record):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(record,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    tmp.replace(path)


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def training():
    return engine.home()/"training"


def fingerprint(setup):
    data=setup["parameters"] | setup["panel"]
    return car.crc(car.CONFIG.pack(*(data[k] for k in (*car.PARAMS,*car.PANEL))))


def identity(s):
    return s["instance"], s["sensor"], s["boot_id"]


def same(a,b):
    if identity(a)!=identity(b):
        raise ValueError("设备或上电会话已改变。重新验轮并确认标定。")


def speed(raw,scale):
    return round(raw*10000/scale) if scale and raw else None


def digest(s):
    return {k:s[k] for k in ("tick","frame","mode_name","stop_name","road_name","quality",
            "error","age_ms","page_name","pending","verified","rolling","event_name","dirty","armed",
            "gates","laps","speed","best","proposal","warnings","verdict_name")}


def safe_report(s,setup):
    recommended=s["best"] if (s["stop_name"]=="trial_end" and s["max_laps"] and
             s["verdict_name"] not in ("checking","disqualified") and not s["warnings"] and
             s["mode_name"]=="park" and not s["armed"] and not s["running"] and
             not s["uncertain"] and s["config_crc"]==fingerprint(setup)) else 0
    return {"candidate_raw":recommended or None,
            "candidate_mm_s":speed(recommended,setup["panel"]["counts_per_m"]),
            "mean_s":s["best_s"] if recommended else None,
            "requires_external_tyre_check":True,"saved":False}


def recommendation(info):
    """Identify the exact two clean board splits to check from trackside."""
    s=info["final"]
    result=safe_report(s,info["setup"])
    best=result["candidate_raw"]
    pair=[]
    laps=info["laps"]
    if best and len(laps)==s["laps"]:
        for a,b in zip(laps,laps[1:]):
            if (a["laps"]+1==b["laps"] and not (a["flags"] or b["flags"])
                    and b["confirmed"]>=2 and a["lap_speed"]==b["lap_speed"]==best
                    and (a["lap_ticks"]+b["lap_ticks"])//2==s["best_ticks"]):
                pair=[a["laps"],b["laps"]]
    if best and not pair:
        raise ValueError("找不到与板端一致的两圈记录，禁止采用。")
    return result|{"check_laps":pair}


def review(session):
    """Read only local files. No connection and no automatic acceptance."""
    if session is not None:
        if not re.fullmatch(r"[0-9]{8}-[0-9]{6}-[0-9]{6}",session):
            raise ValueError("需要完整的本机训练编号。")
        folder=training()/session
    else:
        results=sorted(training().glob("*/result.json"))
        if not results:
            raise ValueError("尚无已结束的试跑。正在训练时用 live 查看。")
        folder=results[-1].parent
    info=read(folder/"result.json")
    s=info["final"]
    scale=info["setup"]["panel"]["counts_per_m"]
    rtts=[]
    straight=[]
    count=0
    with (folder/"stream.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row=json.loads(line)
            if row.get("operation")=="next":
                continue
            rtts.append(row["rtt_ms"])
            if row["running"]:
                count+=1
                if row["road"]==1 and abs(row["turn"])<=100 and row["quality"]>=55:
                    straight.append(row)
    def p95(samples):
        return sorted(samples)[(95*len(samples)-1)//100] if samples else None
    link={"beats":len(rtts),"p95_ms":p95(rtts),"peak_ms":max(rtts,default=None),
          "slow_beats":sum(v>850 for v in rtts)}
    tracking={"samples":count,"straight_samples":len(straight)}
    if straight:
        for side in ("l","r"):
            # Signed bias over sparse observations, not a travelled distance.
            bias=sum(row["actual_"+side]-row["goal_"+side]/100 for row in straight)/len(straight)
            tracking[side+"_bias_mm_s"]=round(bias*100000/scale,1)
    laps=[]
    for lap in info["laps"]:
        laps.append({"lap":lap["laps"],"target_mm_s":speed(lap["lap_speed"],scale),"seconds":lap["lap_s"],
                     "legs_mm":[lap["first_mm"],lap["second_mm"]],"p95_px":lap["error_p95"],
                     "peak_px":lap["peak"],"near_limit_pct":lap["rail_pm"]/10,
                     "weak_pct":lap["weak_pm"]/10,"warnings":lap["warnings"],
                     "decision":"换速圈" if lap["flags"]==32 else VERDICT[lap["verdict_name"]]})
    candidate=recommendation(info)
    receipt=folder/"accepted.json"
    if receipt.is_file():
        saved=read(receipt)
        same(saved,s)
        candidate["saved"]=saved["token"]==s["token"] and saved["raw"]==candidate["candidate_raw"]
    return {"id":folder.name,"mode":info["mode"],"direction":info["direction"],
            "stop":STOP.get(s["stop_name"],s["stop_name"]),"link":link,"tracking":tracking,
            "laps":laps,"gates":s["gates"],"result":candidate,"record":info.get("record"),
            "archive_error":info.get("archive_error")}


@contextmanager
def connected(uri):
    """Use Studio when available. An in-process session keeps the same BLE
    connection for a headless run. Only foreground commands send heartbeats."""
    private=engine.runtime is None
    if private:
        engine.runtime=live.LiveSession(polling=False)
    try:
        if api.descriptor().is_file():
            existing=api.call("snapshot",{})
            if existing["connected"] and existing["uri"]!=uri:
                raise ValueError("LoopTrial 正在使用其它设备，请先结束原会话。")
        snap=api.call("connect",{"uri":uri})
        if not snap["connected"] or not snap["info"].get("radio_authenticated"):
            raise ValueError("需要匹配的本机密钥和 BT1 固件。若已启动 Studio，请从本工程重新打开。")
        yield
    finally:
        if private:
            try:
                engine.runtime.close()
            finally:
                engine.runtime=None


class Supervisor:
    def __init__(self,uri):
        self.uri=uri
        self.session=None
        self.pending_stop=None
        self.last_rtt=0.
        self.slowest=0.

    def panel(self,action="inspect",values=None,expected=None):
        t=time.monotonic()
        state=api.call("car_panel",dict(uri=self.uri,action=action,values=values,expected_crc=expected))
        self.last_rtt=time.monotonic()-t
        self.slowest=max(self.slowest,self.last_rtt)
        if self.session is None:
            self.session=state
        same(self.session,state)
        if action!="stop" and (state["boot"] or state["uncertain"]):
            raise ValueError(f'相机未就绪，启动码 {state["boot"]}，曝光状态 {state["uncertain"]}。先检查供电及排线。')
        return state

    def current(self):
        setup=pit.status(self.uri)
        s=self.panel()
        if s["config_crc"]!=fingerprint(setup):
            raise ValueError("配置在读取期间发生变化，请重新检查。")
        return s,setup

    def check_stop(self):
        if self.pending_stop and self.pending_stop.exists():
            raise KeyboardInterrupt

    def wait(self,predicate,timeout=120,show=None):
        deadline=time.monotonic()+timeout
        previous=None
        while time.monotonic()<deadline:
            self.check_stop()
            s=self.panel()
            if predicate(s):
                return s
            if show:
                message=show(s)
                if message!=previous:
                    say(message)
                    previous=message
            time.sleep(.10)
        raise ValueError("现场步骤超时，未自动继续。")

    def stationary(self):
        return self.wait(lambda s:s["available"] and not s["armed"],timeout=6)

    def open(self,action):
        s=self.stationary()
        return self.panel(action,expected=s["config_crc"])

    def prepare(self,force=False):
        """No estimation of the physical direction from ticks alone."""
        s,setup=self.current()
        if s["mode"] not in (0,5) or s["armed"] or s["rolling"]:
            raise ValueError("请先停车并结束其它操作。")
        if s["sensor"]!="OV5640" or setup["panel"]["course"]!=0:
            raise ValueError("训练仅用于 OV5640 和西海岸宽白 PVC 配置。")
        new_scale=force or not setup["panel"]["counts_per_m"]
        if s["verified"]!=3:
            self.open("lift")
            say("架稳车身，轮子悬空，手和线远离轮胎。依次按住左、右键约 0.7 秒，各松开一次。")
            say("每次只在对应车轮确实向前时短按中键确认。轮子不对不要确认，先停止调试。")
            def prompt(s):
                if s["pending"]:
                    return ("左" if s["pending"]==1 else "右")+"轮有计数，目视核实后短按中键。"
                if s["mode"]==5:
                    return "验轮未通过，"+STOP.get(s["stop_name"],s["stop_name"])
                return "请点动"+("右" if s["verified"]&1 else "左")+"轮。"
            s=self.wait(lambda s:s["verified"]==3 and s["available"],show=prompt,timeout=240)
            say("两侧已确认。")
        if new_scale:
            self.open("roll")
            say("把车放到平直地面的 0 米线。静止后短按中键开始自由滚动。")
            s=self.wait(lambda s:s["rolling"] or s["event"]!=0)
            if s["rolling"]:
                say("在 30 秒内手推直行 1 米，停稳后再短按中键。不能回驱的减速箱请勿硬推。")
                s=self.wait(lambda s:s["event"]!=0,timeout=36)
            if s["event_name"]!="scale_ok":
                raise ValueError("一米标定失败。检查方向、轮子打滑和左右计数。")
            s,setup=self.current()
            say(f'标定为 {setup["panel"]["counts_per_m"]} 计数/米。')
        alignment=training()/("view-"+s["instance"]+".json")
        if new_scale or not alignment.is_file() or read(alignment)!=setup["panel"]:
            self.open("align_page")
            say("正对长直道，车身居中静止，镜头看到两侧边缘。短按中键采集。")
            s=self.wait(lambda s:s["event"]!=0)
            if s["event_name"]!="aligned":
                raise ValueError("标定未通过。用 check --scan 检查近端宽度、俯角、镜像和曝光。")
            self.orientation()
            s,setup=self.current()
            alignment.parent.mkdir(parents=True,exist_ok=True)
            write(alignment,setup["panel"])
        self.open("home")
        return self.stationary()

    def orientation(self):
        say("镜像检查。保持车头平行，把整车向赛道左边平移约 4 cm，保持 2 秒。")
        n=0
        def left(s):
            nonlocal n
            if s["road"]!=1 or s["quality"]<55 or abs(s["error"])<5:
                n=0
            elif s["error"]>0:
                n=max(0,n)+1
            else:
                n=min(0,n)-1
            if n<=-3:
                raise ValueError("左移后误差为负。确认平移方向和相机镜像设置，修正后重新标定。")
            return n>=3
        self.wait(left)
        say("左右方向通过。放回长直道中间并保持静止。")
        n=0
        def centre(s):
            nonlocal n
            n=n+1 if s["available"] and s["road"]==1 and s["quality"]>=60 and abs(s["error"])<=4 else 0
            return n>=3
        self.wait(centre)

    def probe(self,checks=6):
        """Measure the whole J round trip at the same payload size as a beat."""
        values=[]
        previous=None
        for _ in range(checks):
            self.check_stop()
            s=self.panel()
            values.append(round(self.last_rtt*1000,1))
            if s["mode"] not in (0,5) or s["armed"] or s["rolling"]:
                raise ValueError("先停车，退出其它训练和推车标定。")
            if previous and (s["tick"]==previous["tick"] or s["frame"]==previous["frame"]):
                raise ValueError("控制时钟或相机帧未前进。")
            previous=s
            time.sleep(.055)
        return {"roundtrips_ms":values,"slowest_ms":max(values),"ready":max(values)<=850}

    def write_speed(self,state,setup,raw):
        if setup["parameters"]["speed"]==raw:
            return state,setup
        result=api.call("apply_parameters",dict(uri=self.uri,values={"speed":raw}))
        if result["before"]!=setup["parameters"] or result["verified"]!=setup["parameters"]|{"speed":raw}:
            raise ValueError("参数已被其他操作修改。核对新的读回值。")
        current,after=self.current()
        same(state,current)
        if after["panel"]!=setup["panel"] or after["parameters"]!=result["verified"]:
            raise ValueError("标定或参数已改变，停止试跑准备。")
        return current,after

    def drive(self,folder,args):
        """Foreground only. If the process stalls, the board expires the lease."""
        short=args.action=="short"
        self.prepare(args.recalibrate)
        s,setup=self.current()
        scale=setup["panel"]["counts_per_m"]
        if not scale or s["verified"]!=3 or not setup["writable"]:
            raise ValueError("两轮确认、一米标定和静止条件均需满足。")
        resume=getattr(args,"resume",None)
        if resume:
            prior=read(training()/resume/"accepted.json")
            same(prior,s)
            raw=prior["raw"]
            if (args.direction!=prior["direction"] or s["dirty"] or s["guarded"] or s["stop_name"]!="trial_end" or s["token"]!=prior["token"]
                    or s["best"]!=raw or setup["parameters"]["speed"]!=raw
                    or setup["parameters"]!=prior["parameters"] or setup["panel"]!=prior["panel"]):
                raise ValueError("上一轮保存的配置与车上状态不符，改用低速预检。")
        else:
            raw=min((scale*args.start+5000)//10000,scale*350//10000)
        cap=raw if short else min(600,scale*args.cap//10000)
        if not resume:
            raw=min(raw,cap)
        if not 20<=raw<=cap<=600 or (not resume and raw*10000>scale*350):
            raise ValueError("此编码器分辨率下无法表示起步或上限值。降低起步速度，或留出量化余量。")
        s,setup=self.write_speed(s,setup,raw)
        link=self.probe()
        if not link["ready"]:
            raise ValueError("蓝牙往返超过 850 ms。靠近车辆，关闭其它连接，检查模块和电源。")
        s=self.stationary()
        if s["config_crc"]!=fingerprint(setup) or s["road"]!=1 or abs(s["error"])>10:
            raise ValueError("请确认参数，放在长直道中央再准备。")
        command=[cap,0 if short else args.laps,args.seconds]
        details={"created":now(),"id":folder.name,"mode":args.action,"direction":args.direction,
                 "link":link,"stage":command,"setup":setup,"before":s,"laps":[]}
        write(folder/"initial.json",details)
        self.slowest=0
        self.check_stop()
        stage=self.panel("stage",command,s["config_crc"])
        if not stage["armed"] or stage["speed"]!=raw or stage["ceiling"]!=cap:
            raise ValueError("未收到本次授权的正确回执。")
        say(f'预检通过。起步 {speed(raw,scale)} mm/s，最高 {speed(cap,scale)} mm/s。')
        say("保持有人看护，场地清空。90 秒内按住中键约 0.7 秒后松开，倒计时 1 秒。任意键停车。")
        state=self.follow(folder,details,stage)
        status=STOP.get(state["stop_name"],state["stop_name"])
        say(f'结束状态为 {status}。请现场确认车已停稳，保持供电。')
        details.update(finished=now(),final=state,slowest_ms=round(1000*self.slowest,1))
        details["result"]=recommendation(details)
        write(folder/"result.json",details)
        answer={"id":folder.name,"folder":str(folder),"stop":state["stop_name"],
                "verdict":state["verdict_name"],"laps":state["laps"],**details["result"]}
        if not args.summary_only and state["token"]!=s["token"] and state["rows"]>=2:
            say("正在取回最近一段波形和停车图，蓝牙传输可能需要几分钟。")
            try:
                check=self.panel()
                if check["token"]!=state["token"] or check["mode"] not in (0,5):
                    raise ValueError("车载记录已更新，保留原训练日志。")
                record=pit.collect(self.uri,"监督训练 "+folder.name+" "+args.direction)
                if engine.get_run(record["id"])["recording"]["token"]!=state["token"]:
                    raise ValueError("本次记录已被新行驶覆盖。")
                answer["record"]=record["id"]
                details["record"]=record["id"]
            except ERRORS as exc:
                details["archive_error"]=answer["archive_error"]=str(exc)
            write(folder/"result.json",details)
        return answer

    def follow(self,folder,details,stage):
        baseline=stage
        latest=stage
        approved=0
        began=False
        high_rtt=0
        durations=[]
        timeout=time.monotonic()+details["stage"][2]+98
        last_notice=last_write=0.
        advanced=time.monotonic()
        approval_deadline=0.
        with (folder/"stream.jsonl").open("x",encoding="utf-8",buffering=1) as stream:
            while True:
                self.check_stop()
                started=time.monotonic()
                if started>timeout:
                    raise ValueError("主机时间预算已用完。")
                s=self.panel("beat")
                elapsed=self.last_rtt
                high_rtt=high_rtt+1 if elapsed>.85 else 0
                durations.append(elapsed)
                stream.write(json.dumps({"at":now(),"rtt_ms":round(elapsed*1000,1),**s},separators=(",",":"))+"\n")
                if s["config_crc"]!=baseline["config_crc"]:
                    raise ValueError("训练中参数已变化。")
                if s["tick"]!=latest["tick"]:
                    advanced=started
                elif started-advanced>1.5:
                    raise ValueError("板端时钟没有前进。")
                if s["gates"]>latest["gates"]:
                    approval_deadline=started+2.5
                if s["laps"]>len(details["laps"]):
                    if s["laps"]!=len(details["laps"])+1:
                        raise ValueError("计时圈不连续。")
                    details["laps"].append(s)
                    label="换速圈" if s["flags"]==32 else VERDICT[s["verdict_name"]]
                    say(f'第 {s["laps"]} 圈 {s["lap_s"]:.2f} s，目标 {speed(s["lap_speed"],details["setup"]["panel"]["counts_per_m"])} mm/s，P95 {s["error_p95"]} px，{label}。')
                if s["running"] and not began:
                    began=True
                    say("正在行驶。注意观察车轮、十字和前方，随时准备停车。")
                if started-last_write>=1 or not s["armed"]:
                    write(folder/"latest.json",{"at":now(),**digest(s)})
                    last_write=started
                if started-last_notice>=15:
                    say(f'{s["mode_name"]} · {s["road_name"]} · 偏差 {s["error"]} px · 质量 {s["quality"]}% · 往返 {elapsed*1000:.0f} ms')
                    last_notice=started
                if not s["armed"]:
                    if s["running"] or s["mode"] in (1,2,3,4):
                        raise ValueError("失去监督后仍报告运动状态，请立刻在车上停车。")
                    if not began and s["token"]==stage["token"]:
                        raise ValueError("发车窗口已结束，本次未开始行驶。")
                    return s
                if high_rtt>=2:
                    raise ValueError("连续两次通信慢于 850 ms，主动结束本轮。")
                if s["proposal"] and s["gates"]>approved and not s["pending_speed"] and not s["finishing"]:
                    # A valid next command renews the lease once. Avoid sending it
                    # late in the four-second decision window on a busy radio.
                    if (s["running"] and not s["flags"] and s["confirmed"]>=2 and not s["risk_ticks"]
                            and max(durations[-6:])<=.80 and s["age_ms"]<65 and s["quality"]>=55
                            and time.monotonic()<approval_deadline):
                        self.check_stop()
                        reply=self.panel("next",[s["laps"],s["proposal"]])
                        if reply["pending_speed"]!=s["proposal"] and reply["speed"]!=s["proposal"]:
                            raise ValueError("下一档回执不匹配。")
                        approved=s["gates"]
                        stream.write(json.dumps({"at":now(),"operation":"next",**reply},separators=(",",":"))+"\n")
                        say("电脑确认下一档，等待车上判断直道。" if approved%2 else
                            "上次未遇到合适直道。已在另一出口重新复核，等待车上判断直道。")
                latest=s
                time.sleep(max(.005,.34-(time.monotonic()-started)))

    def accept(self,args):
        if not args.clear_run:
            raise ValueError("只有现场人员确认所选圈未越线、未抄近路后才能使用 --clear-run。")
        if not re.fullmatch(r"[0-9]{8}-[0-9]{6}-[0-9]{6}",args.session):
            raise ValueError("请指定本机的训练编号。")
        info=read(training()/args.session/"result.json")
        state,setup=self.current()
        final=info["final"]
        same(final,state)
        chosen=recommendation(info)["candidate_raw"]
        if (not chosen or state["best"]!=chosen or state["token"]!=final["token"]
                or state["stop_name"]!="trial_end" or state["mode"]!=0 or not state["available"]
                or state["config_crc"]!=final["config_crc"] or state["verified"]!=3
                or info["setup"]["panel"]!=setup["panel"] or info["setup"]["parameters"]!=setup["parameters"]):
            raise ValueError("无法核实候选参数或该轮已失效。检查会话、标定和记录编号。")
        state,after=self.write_speed(state,setup,chosen)
        self.panel("save_page",expected=fingerprint(after))
        say("候选参数已写入 RAM 并读回。要保存请在车上按住中键约 1.1 秒再松开。")
        receipt=self.wait(lambda s:s["event"]!=0,timeout=90)
        if receipt["event_name"]!="saved" or receipt["dirty"] or receipt["config_crc"]!=fingerprint(after):
            raise ValueError("未验证到 Flash 保存成功，状态为 "+receipt["event_name"])
        self.open("home")
        write(training()/args.session/"accepted.json",{
              "at":now(),"instance":state["instance"],"boot_id":state["boot_id"],"sensor":state["sensor"],
              "token":state["token"],"direction":info["direction"],"raw":chosen,"panel":after["panel"],"parameters":after["parameters"]})
        return {"accepted":args.session,"parameters":after["parameters"],"saved":True,
                "external_confirmation":True,"verified_crc":receipt["config_crc"]}

def last_session():
    """The connection can be busy with a scan. Only this session's lock counts."""
    store=training()
    try:
        marker=read(store/"active.json")
    except FileNotFoundError:
        return {"id":None,"action":None,"active":False,"status":"idle"}
    if (not isinstance(marker,dict) or not isinstance(marker.get("id"),str)
            or not re.fullmatch(r"[0-9]{8}-[0-9]{6}-[0-9]{6}",marker["id"])
            or type(marker.get("active")) is not bool):
        raise ValueError("本机监督记录损坏，无法判断状态。请立即现场核实。")
    if marker["active"]:
        try:
            with engine.lock_for(LOCK+"/"+marker["id"]):
                return marker|{"active":False,"status":"interrupted"}
        except Timeout:
            return marker|{"status":"active"}
    failed=(store/marker["id"]/"interrupted.json").is_file()
    return marker|{"status":"interrupted" if failed else "closed"}


def live_status():
    """Report freshness of the PC's last local sample, never vehicle safety."""
    marker=last_session()
    state=age=None
    if marker["id"]:
        path=training()/marker["id"]/"latest.json"
        if path.is_file():
            state=read(path)
            age=round((datetime.now(timezone.utc)-datetime.fromisoformat(state["at"])).total_seconds(),2)
    return marker|{"state":state,"age_s":age,"fresh":marker["active"] and age is not None and 0<=age<3}


def stops_now():
    """Ask the process already holding the BLE connection to send HALT."""
    try:
        with engine.lock_for(LOCK):
            return False
    except Timeout:
        active=last_session()
        if not active["active"]:
            raise ValueError("连接被占用，未找到正在监督的进程。未发出停车请求，请立即现场确认停车。")
        (training()/active["id"]/"stop.request").touch()
        say("已写入本机停车请求，尚未确认车端收到。立即观察车辆，必要时用实体键或隔离动力。")
        return True


def arguments(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--uri",default=URI,help="car://ble/BD-BT26 or car://ble/<address>")
    commands=ap.add_subparsers(dest="action",required=True)
    commands.add_parser("check",help="接收状态与六次往返耗时").add_argument("--scan",action="store_true")
    commands.add_parser("review",help="离线复核指定或最近一次已结束试跑").add_argument("session",nargs="?")
    commands.add_parser("live",help="读本机训练摘要，不占用蓝牙")
    commands.add_parser("stop",help="请求停车，仍须现场确认")
    commands.add_parser("collect",help="取回最后一段板载记录和停车画面")
    commands.add_parser("image",help="读取当前画面").add_argument("--stopped",action="store_true")
    commands.add_parser("setup",help="验轮、推一米、直道与左右检查")
    edit=commands.add_parser("panel",help="停车状态下只改变设置或页面")
    edit.add_argument("op",choices=("inspect","lift","align","align_page","roll","save_page","home","view","wiring","pulse","exposure"))
    edit.add_argument("values",nargs="*",type=int)
    for name in ("short","train"):
        short=name=="short"
        cmd=commands.add_parser(name,help="有限时长试跑" if short else "双圈复核、小步提速")
        origin=cmd.add_mutually_exclusive_group()
        origin.add_argument("--start",type=int,default=250,metavar="MM_S")
        if not short:
            origin.add_argument("--resume",metavar="ID",help="从同一次上电已现场验证并保存的训练记录继续")
        cmd.add_argument("--seconds",type=int,default=4 if short else 1200)
        cmd.add_argument("--recalibrate",action="store_true",help="重新推行一米并检查镜像")
        cmd.add_argument("--direction",choices=("A","B"),default="A",help="仅记录方向，需手动摆车")
        cmd.add_argument("--summary-only",action="store_true",help="保留本机训练时间线，跳过慢速下载")
        if not short:
            cmd.add_argument("--laps",type=int,default=11)
            cmd.add_argument("--cap",type=int,default=430,metavar="MM_S")
    accept=commands.add_parser("accept",help="核对已观察的候选参数并等待本地保存")
    accept.add_argument("session")
    accept.add_argument("--clear-run",action="store_true",help="现场人员已确认所选圈全部轮胎在白色路面内，十字直行，无抄近路")
    args=ap.parse_args(argv)
    if not isinstance(args.uri,str) or not args.uri.startswith("car://"):
        ap.error("请使用 car://ble/… 或 H3 透传地址。")
    if args.action in ("short","train"):
        if not 1<=args.start<=350 or not 2<=args.seconds<=(180 if args.action=="short" else 1200):
            ap.error("起步目标最高 350 mm/s，短跑时长 2–180 秒，连续训练 2–1200 秒。")
        if args.action=="train" and args.resume is not None and (args.recalibrate or
                not re.fullmatch(r"[0-9]{8}-[0-9]{6}-[0-9]{6}",args.resume)):
            ap.error("接续训练需已保存的训练编号，不能同时重新标定。")
        if args.action=="train" and not (args.start<=args.cap<=850 and 2<=args.laps<=24):
            ap.error("速度上限应在起步目标到 850 mm/s 之间，计时圈预算为 2–24 圈。")
    return args


def operate(machine,args,folder):
    action=args.action
    if action=="stop":
        return digest(machine.panel("stop"))
    if action=="check":
        s,setup=machine.current()
        answer={"state":digest(s),"setup":setup,"link":machine.probe()}
        if not args.scan:
            return answer
    if action in ("check","image"):
        view=engine.home()/"pit"/str(time.time_ns())
        scan={"folder":str(view),**pit.snapshot(args.uri,view,getattr(args,"stopped",False))}
        return answer|{"scan":scan} if action=="check" else scan
    if action=="collect":
        return pit.collect(args.uri,"BT1 停车复盘")
    if action=="panel":
        return machine.panel(args.op,args.values)
    if action=="accept":
        return machine.accept(args)
    if action=="setup":
        machine.prepare(force=True)
        return pit.status(args.uri)
    return machine.drive(folder,args)


def run(args):
    store=training()
    if args.action=="review":
        return review(args.session)
    if args.action=="live":
        return live_status()
    if args.action=="stop" and stops_now():
        return {"requested":True,"confirmed":False}
    with engine.lock_for(LOCK), ExitStack() as session:
        machine=Supervisor(args.uri)
        folder=None
        if args.action in ("short","train","setup","accept"):
            folder=store/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            folder.mkdir(parents=True)
            session.enter_context(engine.lock_for(LOCK+"/"+folder.name))
            machine.pending_stop=folder/"stop.request"
            write(store/"active.json",dict(id=folder.name,active=True,action=args.action))
            say("本机记录 "+str(folder))
        try:
            with connected(args.uri):
                try:
                    return operate(machine,args,folder)
                except BaseException as exc:
                    if folder:
                        with suppress(Exception):
                            write(folder/"interrupted.json",{"at":now(),"error":str(exc) or type(exc).__name__})
                        say("流程已中止，正在请求停车。请现场核实，必要时按车上任意键停车。")
                        with suppress(Exception):
                            machine.panel("stop")
                    raise
        finally:
            if folder:
                write(store/"active.json",dict(id=folder.name,active=False,action=args.action))


def main():
    os.environ.setdefault("LOOPTRIAL_HOME",str(ROOT/"lab"))
    os.environ.setdefault("LOOPTRIAL_CAR_KEY",str(ROOT/"local/carcheck.key"))
    args=arguments()
    try:
        result=run(args)
        print(json.dumps(result,indent=2,ensure_ascii=False))
        if args.action in ("train","short") and result["stop"]!="trial_end":
            return 2
        if result.get("archive_error"):
            return 3
        if args.action=="check" and not result["link"]["ready"]:
            return 4
    except KeyboardInterrupt:
        say("已取消。请用实体键确认停车。")
        return 130
    except Timeout:
        say("当前已有进程使用训练连接。用 live 查看，用 stop 请求停车。")
        return 1
    except ERRORS as exc:
        say(str(exc))
        return 1
    return 0


if __name__=="__main__":
    sys.exit(main())
