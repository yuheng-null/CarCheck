"""Drive the field CLI through the actual Cortex-M4 image using synthetic hands."""
from contextlib import redirect_stdout
from io import StringIO
import json
import os
import subprocess
import sys
import tempfile
from unittest.mock import patch

from test_radio import Board, Link, ROOT, car
from boot import frame

sys.path.insert(0,str(ROOT/"tools"))
import coach
import field


class Clock:
    value=800.0
    def sleep(self,s):
        self.value+=s
    def time_ns(self):
        return int(self.value*1e9)
    def monotonic(self):
        return self.value


class Driver(Link):
    """Supply physical key edges, encoder travel and a shifted optical scene."""
    def __init__(self,board,clock):
        super().__init__(board)
        self.panel=0
        self.index=0
        self.clock=clock
        self.started=0
        self.cancel=False
        self.press=True
        self.before=[]

    def physical(self):
        m=self.machine
        self.index+=1
        i=self.index
        p=self.panel
        if p==1 and i in (1,3):
            k="L" if i==1 else "R"
            m.hold(79,k)
            m.hold(52,k,int(k=="L"),int(k=="R"))
            m.hold(24)
        if p==1 and i in (2,4) or p==3 and i in (1,2) or p==14 and i==1:
            if p==3 and i==2:
                m.hold(280,"",10,10)
                m.hold(32)
            m.hold(10,"C")
            m.hold(15)
        elif p==14 and i in (2,5):
            m.raw=frame(17 if i==2 else 6)
            m.hold(24)
        elif p==9:
            if self.cancel:
                current=coach.live_status()
                assert current["active"] and current["status"]=="active"
                assert coach.stops_now()
                self.cancel=False
            t=self.started
            for _ in range(80):
                d=3 if self.press and t>=350 else 0
                m.tick("C" if self.press and 12<=t<144 else "",d,d)
                t+=1
            self.started=t
        elif p==2 and i==1:
            m.hold(30)

    def write(self,data):
        m=self.machine
        self.clock.sleep(.4)
        cmd=data.strip().split(b"*")[0].split()[1:]
        if cmd[0]==b"J" and int(cmd[1]) in (0,10):
            self.physical()
        if self.panel!=9:
            m.hold(12)
        if cmd[0]==b"J" and int(cmd[1]) not in (0,10,11):
            self.panel=int(cmd[1])
            self.index=self.started=0
        n=super().write(data)
        if cmd[0]==b"J" and int(cmd[1]) not in (0,10,11):
            m.hold(12)  # page change precedes the next physical key edge
        if self.panel==9 and self.started>=750:
            self.panel=0
        return n


def local_monitor(get):
    output=StringIO()
    with redirect_stdout(output):
        field.perform("6","A")
    assert "尚无监督记录" in output.getvalue()
    assert get("live")==dict(id=None,action=None,active=False,status="idle",state=None,age_s=None,fresh=False)
    store=coach.training()
    folder=store/"20000101-000000-000000"
    folder.mkdir(parents=True)
    marker=dict(id=folder.name,action="train",active=True)
    coach.write(store/"active.json",marker)
    # An unrelated connection must not revive a stale marker after a crash.
    with coach.engine.lock_for(coach.LOCK):
        old=get("live")
        assert not old["active"] and old["status"]=="interrupted"
        try:
            get("stop")
        except ValueError as exc:
            assert "未发出停车请求" in str(exc)
        else:
            raise AssertionError("A dead supervisor must not receive a stop request")
        assert not (folder/"stop.request").exists()
        with coach.engine.lock_for(coach.LOCK+"/"+folder.name):
            assert get("live")["active"] and not get("live")["fresh"]
            coach.write(folder/"latest.json",{"at":"2000-01-01T00:00:00+00:00"})
            late=get("live")
            assert not late["fresh"] and late["age_s"]>=3
            coach.write(folder/"latest.json",{"at":coach.now()})
            assert get("live")["fresh"]
            # Exercise a real second process without inheriting the mocked BLE transport.
            child=subprocess.run([sys.executable,str(ROOT/"tools/coach.py"),"live"],
                                 capture_output=True,text=True,check=True,timeout=25)
            assert json.loads(child.stdout)["status"]=="active"
        assert get("live")["status"]=="interrupted"


def run():
    m=Board(ROOT/"dist/CarCheck_OV5640.elf")
    m.boot()
    clock=Clock()
    device=Driver(m,clock)
    with tempfile.TemporaryDirectory() as folder,patch.dict(os.environ,
          {"LOOPTRIAL_HOME":folder,"LOOPTRIAL_CAR_KEY":str(ROOT/"local/carcheck.key")}),\
          patch.object(coach,"time",clock),patch.object(car,"_BlePipe",return_value=device):
        get=lambda *a:coach.run(coach.arguments(list(a)))
        local_monitor(get)
        before=get("check")
        assert before["link"]["ready"] and before["state"]["verified"]==0
        field.perform("1","A")
        assert len(list((coach.engine.home()/"pit").glob("*/scan.png")))==1
        answer=get("short","--seconds","2")
        assert answer["stop"]=="trial_end" and answer["laps"]==0 and not answer["candidate_raw"],answer
        assert "record" in answer and "archive_error" not in answer,answer
        recap=get("review",answer["id"])
        assert not recap["laps"] and not recap["result"]["check_laps"] and recap["link"]["beats"]>2
        run=coach.engine.get_run(answer["record"])
        assert run["metrics"]["stop_code"]==16 and run["segment"]==1
        assert run["setup"]["counts_per_m"]==2800
        history=get("live")
        assert not history["active"] and not history["fresh"] and history["status"]=="closed"
        assert history["state"] is not None
        field.perform("6","A")
        field.perform("8","A")
        field.perform("9","A")
        assert not get("check")["state"]["armed"]
        device.cancel=True
        try:
            get("short","--summary-only")
        except KeyboardInterrupt:
            pass
        else:
            raise AssertionError("missing stop.request")
        assert get("live")["status"]=="interrupted"
        assert not get("check")["state"]["armed"]
        try:
            get("accept",answer["id"],"--clear-run")
        except ValueError as exc:
            assert "候选参数" in str(exc)
        else:
            raise AssertionError("short probe must not become a recommendation")
        assert get("check")["state"]["dirty"]
        print("Field CLI: idle, second process, stale and interrupted states -> initial pairing -> physical L/R -> 1 m -> ALIGN -> mirror -> "
              "2 s short -> immutable log + picture -> IPC cancellation -> accept denied OK")


if __name__=="__main__":
    run()
