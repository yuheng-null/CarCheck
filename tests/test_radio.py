"""End-to-end: real Python BT1 client -> byte stream -> actual F407 IRQ handlers.

Unicorn replaces the physical peripherals. There is no BLE scan, flash or SWD.
"""
import argparse
import os
import tempfile
from unittest.mock import patch

from looptrial import car
from looptrial.hardware import HardwareError

from boot import Board, ROOT, BRAKE, PWM

URI = "car://ble/BD-BT26"


class Link:
    def __init__(self, machine):
        self.machine = machine
        self.response = bytearray()
        self.requests = []

    def write(self, data):
        self.requests.append(data)
        self.response += self.machine.exchange(data)
        return len(data)

    def read_until(self, end, size):
        n = min(size, 17, len(self.response))
        data = self.response[:n]
        del self.response[:n]
        return data

    def close(self):
        pass


def rejects(code, op, *args):
    try:
        op(*args)
    except HardwareError as e:
        assert e.code == code, (e.code,code)
        return
    raise AssertionError("unexpected success: " + code)


def exercise(path):
    m = Board(path)
    m.boot()
    m.hold(28)
    link = Link(m)
    assert m.serial(True,"J 0") == ["ERR","LOCKED"]
    with patch.object(car,"_BlePipe",return_value=link):
        with patch.object(car.radio,"local_key",return_value=bytes(range(32))):
            rejects("unauthenticated",car.LiveBoard,URI)
        b = car.LiveBoard(URI)
        assert b.describe(URI)["radio_authenticated"]
        status = b.panel()
        assert status["boot"] == 0 and status["available"] and not status["verified"]
        assert status["frame"] and status["quality"] >= 55 and status["error"] == 6
        request = link.requests[-1]
        assert not m.exchange(request)  # exact replay
        assert not m.exchange(request.replace(b"J 0",b"J 1"))
        previous = b._auth
        b._last_signed -= 7
        b.panel()
        assert b._auth != previous and not m.exchange(request)
        rejects("cc1_changed",b.panel,"lift",[],status["config_crc"] ^ 1)
        rejects("cc1_unsafe",b.panel,"stage",[90,6,800])
        rejects("cc1_locked",b.apply,URI,b.read(URI))
        assert b.panel("exposure",[8])["page_name"] == "align"
        m.hold(28)
        assert b.describe(URI)["panel"]["exposure_ms_ov5640"] == 8
        assert b.panel("view",[0,0,26])["frame"] == 0
        m.hold(32)
        assert b.panel("align")["event_name"] == "aligned"
        m.hold(32)
        assert b.panel("wiring",[0])["page_name"] == "lift"
        m.hold(16)
        assert b.panel("home")["page_name"] == "drive"
        m.arm()
        m.calibrate()
        assert b.describe(URI)["panel"]["counts_per_m"] == 2800
        params = b.read(URI)
        assert b.apply(URI,params|{"speed":68})["speed"] == 68
        # A signed setting cannot initiate a drive. Starting locally still
        # requires an active reserve until a local save or a power cycle.
        m.hold(128,"C")
        assert m.hold(12) == BRAKE and b.panel()["stop_name"] == "need_arm"
        m.hold(24)
        rejects("cc1_unsafe",b.panel,"stage",[239,6,800])
        s = b.panel("stage",[105,6,800])
        assert s["armed"] and not s["running"] and s["max_laps"] == 6
        assert m.hold(20) == BRAKE
        rejects("cc1_busy",b.panel,"wiring",[0])
        rejects("cc1_unsafe",b.panel,"next",[0,72])
        m.hold(130,"C")
        assert b.panel("beat")["armed"]
        m.hold(125)
        assert b.panel("beat")["mode_name"] == "countdown"
        m.hold(90)
        assert b.panel("beat")["running"]
        assert m.hold(250,"",3,3) != BRAKE
        assert m.tick(left=3,right=3) == BRAKE
        end = b.panel("beat")
        assert not end["armed"] and end["stop_name"] == "ble_lost"
        m.hold(28)
        result = b.prepare("last_run")
        rows = b.acquire(URI,"last_run",{},params)
        assert result["segment"] == 1 and rows[-1]["stop"] == 15
        assert b.image(True)["token"] == end["token"]
        assert b.panel("stage",[68,0,2])["armed"]
        m.hold(10)
        m.hold(130,"C")
        b.panel("beat")
        m.hold(120)
        stop = b.panel("stop")
        assert stop["stop_name"] == "remote_stop", stop
        assert [m.get(a) for a in PWM] == BRAKE
        m.hold(25)
        assert b.panel("save_page")["dirty"]
        assert bytes(m.cpu.mem_read(0x08060000,128)) == b"\xff"*128
        b.close()
    print(path.name,"BT1 pairing, replay, lens, keys, scale, signed RAM, heartbeat loss, stop log + image OK")
    missing = Board(path,present=False)
    missing.boot_error_link("SCCB NO ACK")
    with patch.object(car,"_BlePipe",return_value=Link(missing)):
        b = car.LiveBoard(URI)
        s = b.panel()
        assert 100 < s["boot"] < 200 and not s["available"] and not s["armed"],s
        rejects("cc1_busy",b.panel,"lift")
        assert [missing.get(a) for a in PWM] == BRAKE
        b.close()
    print(path.name,"camera absent, BT1 startup code",s["boot"],"and motor lock OK")
    failed = Board(path)
    failed.put(0x50060804,2)
    failed.boot()
    assert failed.serial(True,"H")[0] == "OK"
    with patch.object(car,"_BlePipe",return_value=Link(failed)):
        rejects("cc1_rng",car.LiveBoard,URI)
    print(path.name,"RNG failure disables BT1, read-only CC1 still works")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--keil",action="store_true")
    args = ap.parse_args()
    with tempfile.TemporaryDirectory() as lab, patch.dict(os.environ,
             {"LOOPTRIAL_HOME":lab,"LOOPTRIAL_CAR_KEY":str(ROOT/"local/carcheck.key")}):
        exercise(ROOT/"dist/CarCheck_OV5640.elf")
        if args.keil:
            exercise(ROOT/"Project/Objects_5640/CarCheck_OV5640.axf")
