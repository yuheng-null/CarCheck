"""Replay the native C training splits through the actual Python supervisor.

Compress the uneventful portions between splits. No hardware or BLE discovery.
The full UART and physical-key paths are exercised separately in test_session.
"""
import os
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import coach
import field
from coach import car, read, write, fingerprint

ID="20000101-000000-000001"


class Clock:
    value=100.
    def sleep(self,seconds):
        self.value+=seconds
    def monotonic(self):
        return self.value


def check_failure(expected,fun,*args):
    try:
        fun(*args)
    except ValueError as exc:
        assert expected in str(exc),str(exc)
        return
    raise AssertionError("operation unexpectedly succeeded")


def run():
    results=read(coach.ROOT/"build"/"training.json")
    source=next(r for r in results if r["name"]=="forward")
    assert source["passed"]
    setup={"parameters":{k:v["default"] for k,v in car.PARAMS.items()}|{"speed":source["speed"]},
           "panel":dict(zip(car.PANEL,[450,0,0,118,62,0,0,0,1,1,1,1,100,4,26,source["counts_m"]],strict=True)),
           "writable":True}
    base=dict.fromkeys(car.radio.WORDS,0)
    base.update(instance="test",sensor="OV5640",boot_id="session1",token=1,mode_name="drive",mode=2,
        road_name="good",road=1,max_laps=11,ceiling=112,stop_name="idle",verified=3,
        armed=1,running=1,quality=75,age_ms=20,config_crc=fingerprint(setup),available=0,
        page_name="drive",event_name="idle",uncertain=0,guarded=1,rows=0)
    def decode(row):
        return base|row|dict(tick=round(row.get("time",1050)*200),
            lap_s=row["lap_ticks"]/200,best_s=row["best_ticks"]/200,warnings=[],
            verdict_name=car.radio.VERDICTS[row["verdict"]])
    splits=[decode(s) for s in source["session"]]
    end=decode(source["practice"])|dict(mode=0,mode_name="park",stop_name="trial_end",available=1)
    clock=Clock()
    rig=coach.Supervisor(coach.URI)
    folder=coach.training()/ID
    folder.mkdir(parents=True)
    stage=base|dict(running=0,token=0,laps=0,tick=20,speed=source["speed"])
    def play(name,events,rtt=.39):
        q=folder/name
        q.mkdir()
        log={"setup":setup,"laps":[],"stage":[112,11,1200]}
        approved=[]
        it=iter(events)
        def exchange(action,values=None):
            clock.sleep(rtt)
            rig.last_rtt=rtt
            if action=="next":
                approved.append(values)
                return {"pending_speed":values[1]}
            assert action=="beat"
            return next(it)
        with patch.object(rig,"panel",exchange):
            last=rig.follow(q,log,stage)
        return last,approved,log
    with patch.object(coach,"time",clock),patch.object(coach,"say"):
        last,steps,details=play("ok",splits+[end])
        assert steps==[[2,72],[5,79]] and last==end and len(details["laps"])==8
        # The short straight was missed. A validated second passage is a
        # fresh offer, not permission to apply anything without a new check.
        retry=splits[1]|{"gates":6,"tick":splits[1]["tick"]+4000}
        for v,repeat in [(75,True),(51,False)]:
            plays=play("retry"+str(v),splits[:2]+[splits[1],retry|{"quality":v}]+splits[2:]+[end],.6)
            assert plays[1]==[[2,72]]*(1+repeat)+[[5,79]],plays[1]
        candidate=coach.safe_report(last,setup)
        assert candidate["candidate_raw"]==79 and candidate["candidate_mm_s"]==301
        assert not candidate["saved"] and candidate["requires_external_tyre_check"]
        for changes in ({"stop_name":"key"},{"warnings":["edge"]},{"uncertain":1},
                        {"verdict_name":"disqualified"},{"config_crc":0},{"armed":1}):
            assert not coach.safe_report(last|changes,setup)["candidate_raw"]
        # The C board may have proposed a speed while supervision has deteriorated.
        for key,value in (("risk_ticks",1),("quality",54),("age_ms",65),("flags",32),("confirmed",1)):
            assert not play(key,[splits[0],splits[1]|{key:value},end|{"laps":2}])[1]
        check_failure("慢于",play,"slow",splits,.9)
        check_failure("不连续",play,"gap",splits[1:])
        check_failure("参数",play,"drift",[splits[0]|dict(config_crc=0)])
        check_failure("时钟",play,"frozen",[splits[0]]*10)
        details.update(mode="train",direction="A",final=end,result=candidate)
        write(folder/"result.json",details)
        (folder/"stream.jsonl").write_bytes((folder/"ok"/"stream.jsonl").read_bytes())
        report=coach.run(coach.arguments(["review"]))
        assert report["result"]["check_laps"]==[7,8] and report["link"]["beats"]==9
        assert report["laps"][2]["decision"]=="换速圈"
        check_failure("两圈",coach.recommendation,details|{"laps":splits[:-1]})
        check_failure("编号",coach.review,"../")
        with patch("builtins.input",return_value=""),patch.object(coach,"connected") as transport:
            field.perform("9","A")
            transport.assert_not_called()
        check_failure("--clear-run",rig.accept,coach.arguments(["accept",ID]))
        args=coach.arguments(["accept",ID,"--clear-run"])
        with patch.object(rig,"current",return_value=(end|{"boot_id":"reboot"},setup)):
            check_failure("上电",rig.accept,args)
        with patch.object(rig,"current",return_value=(end|{"token":2},setup)):
            check_failure("已失效",rig.accept,args)
        saved=setup|{"parameters":setup["parameters"]|{"speed":79}}
        rest=end|dict(config_crc=fingerprint(saved),dirty=0,guarded=0,event=3,event_name="saved")
        with patch.object(rig,"current",return_value=(end,setup)),\
             patch.object(rig,"write_speed",return_value=(end,saved)),patch.object(rig,"panel"),\
             patch.object(rig,"open"),patch.object(rig,"wait") as wait:
            wait.return_value=rest|dict(event_name="flash_failed")
            check_failure("Flash",rig.accept,args)
            assert not (folder/"accepted.json").exists()
            wait.return_value=rest
            assert rig.accept(args)["saved"]
            assert coach.review(ID)["result"]["saved"]
        trial=coach.arguments(["train","--resume",ID,"--cap","550","--summary-only"])
        with patch.object(rig,"prepare"),patch.object(rig,"current") as get,\
             patch.object(rig,"stationary",return_value=rest),patch.object(rig,"probe",return_value={"ready":True}),\
             patch.object(rig,"panel",return_value=rest|{"speed":79,"armed":1,"ceiling":144}) as panel,\
             patch.object(rig,"follow",return_value=rest|{"token":2,"stop_name":"key"}):
            for changes in ({"dirty":1},{"guarded":1},{"token":2},{"best":72}):
                get.return_value=(rest|changes,saved)
                check_failure("不符",rig.drive,folder,trial)
            get.return_value=(rest,saved)
            trial.direction="B"
            check_failure("不符",rig.drive,folder,trial)
            panel.assert_not_called()
            trial.direction="A"
            new=folder/"resume"
            new.mkdir()
            assert not rig.drive(new,trial)["candidate_raw"]
            panel.assert_called_once_with("stage",[144,11,1200],fingerprint(saved))
    print("Host supervisor: native lap replay, approval holds, timeouts, tyre confirmation, SAVE and guarded resume OK")


if __name__=="__main__":
    with tempfile.TemporaryDirectory() as lab,patch.dict(os.environ,{"LOOPTRIAL_HOME":lab}):
        run()
