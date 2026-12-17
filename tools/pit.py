"""Read, calibrate on paper or archive a CC1 drive. No motion, write or flash operations."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import time

import replay

from looptrial import api, engine, records
from looptrial.car import MODES, ROADS, STOPS
from looptrial.hardware import HardwareError


def status(uri):
    info = api.call("describe", {"uri": uri})
    state = api.call("read_parameters", {"uri": uri})
    if info["instance"] != state["instance"]:
        raise ValueError("Device changed during readback.")
    row, panel, levels = info["status"], info["panel"], state["verified"]
    checks = {
        "verified_both_wheels": row["verified"] == 3,
        "recent_camera_frame": info["diagnostics"]["frames"] > 0 and row["age"] < 100,
        "centered_now": row["road"] == 1 and row["quality"] >= 55 and abs(row["error"]) <= 18,
        "scale_measured": bool(panel["counts_per_m"]),
    }
    return {"sensor": info["sensor"], "mode": MODES[row["mode"]], "road": ROADS[row["road"]],
            "reason": STOPS[row["stop"]], "writable": info["writable"], "checks": checks,
            "setpoint_mm_s": round(levels["speed"]*10000/panel["counts_per_m"]) if panel["counts_per_m"] else None,
            "parameters": levels, "panel": panel, "diagnostics": info["diagnostics"], "sample": row}


def scale(info, distance_mm, target_mm_s):
    if info["mode"] not in ("park", "fault") or not info["checks"]["verified_both_wheels"]:
        raise ValueError("Park and verify the wheels on LIFT first.")
    if not 100 <= distance_mm <= 10000 or target_mm_s <= 0:
        raise ValueError("Enter a measured 100..10000 mm straight and a positive setpoint.")
    d = info["diagnostics"]
    left, right = d["left_counts"], d["right_counts"]
    mean = (left + right) / 2
    if min(left, right) <= 0 or abs(left-right) > .08*mean:
        raise ValueError("Check wheel directions, slip or encoder wiring. Left/right differ by more than 8% or are nonpositive.")
    counts_m = int(1000*mean/distance_mm + .5)
    if not 800 <= counts_m <= 24000:
        raise ValueError("Counts per metre outside the calibrated range.")
    value = (counts_m*target_mm_s+5000)//10000
    if not 20 <= value <= 600:
        raise ValueError(f"Requested speed {value} outside 20..600. No settings changed.")
    return {"counts_per_m": counts_m, "suggested_speed": value,
            "setpoint_mm_s": round(value*10000/counts_m), "written": False}


def save_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def snapshot(uri, destination, stopped=False, run=None):
    shot = api.call("car_image", {"uri": uri, "stopped": stopped})
    if run is not None and (not shot["stopped"] or shot["instance"] != run["instance"]
                            or shot["token"] != run["recording"]["token"]
                            or shot["parameters"] != run["parameters"]
                            or {"sensor": shot["sensor"], **shot["panel"]} != run["setup"]):
        raise ValueError("Stop image and log differ. Keep the board powered and check for a newer drive.")
    destination.mkdir(exist_ok=True, parents=True)
    save_json(destination/"scan.json", shot)
    analysis, lane, pixels = replay.replay(replay.compile_estimator(), shot)
    save_json(destination/"replay.json", analysis)
    replay.save_preview(destination/"scan.png", shot["width"], lane, pixels)
    if not analysis["exact"]:
        raise ValueError(f"Replay differs. Check firmware revision and the saved data in {destination}")
    return analysis


def inspect(rows, run):
    m, setup = run["metrics"], run["setup"]
    moving = [r for r in rows if r["mode"] == 2]
    cap = setup["pwm_cap"]
    saturated = sum(max(r["pwm_l"], r["pwm_r"]) >= cap - 8 for r in moving)
    limit_pct = round(100 * saturated / max(len(moving), 1), 1)
    notes = []
    stop = STOPS[m["stop_code"]]
    if stop in ("camera", "old_frame", "timer") or m["frame_age_peak_ms"] >= 80:
        notes.append("先排查相机排线、供电、曝光和帧率，再调转向。")
    if stop in ("reverse", "stalled", "overspeed", "other_wheel"):
        notes.append("架空重做双轮点动，确认轮向、编码器配对和机械阻力。")
    if not setup["counts_per_m"] or stop == "timeout":
        notes.append("在 6 ROLL 标定一米，核对速度量纲和本轮时间上限。")
    if stop in ("ble_lost","need_arm"):
        notes.append("检查蓝牙供电、通信耗时和训练会话。断联后重新检查，不自动重启。")
    if stop=="gate_error":
        notes.append("十字出现次数或分段距离异常，复查路线、相机方向和每米计数。")
    if stop in ("lost", "long_cross", "edge_risk"):
        notes.append("看停车帧的边缘和中点，核对近远宽度、相机俯角和方向，先降速复现。")
    if limit_pct >= 5:
        notes.append("左右轮接近输出上限，先降目标速度检查底盘、摩擦和电源，保留转向余量。")
    if not notes:
        notes.append("核对录像和轮胎是否越线，重复同方向、同起点的完整圈再比较，单次记录不能判定有效成绩。")
    return {"stop": stop, "pwm_near_limit_pct": limit_pct, "observations": notes,
            "metrics": m, "run_parameters": run["parameters"], "setup": setup,
            "current_parameters": run["device_state"]["values"]}


def collect(uri, note=""):
    run = api.call("run_experiment", {"uri": uri, "action": "last_run", "note": note})
    if run["status"] != "completed":
        raise ValueError(f"Log not complete ({run['id']}): {run.get('error')}")
    directory, record = engine.load_record(run["id"])
    if not engine.review(run["id"])["recomputed"]:
        raise ValueError(f"Log verification failed in {directory}")
    rows = records.load_samples(directory, record)
    report = {"id": run["id"], "log": str(directory), "segment":run.get("segment"), **inspect(rows, run)}
    destination = engine.home() / "pit" / run["id"]
    destination.mkdir(exist_ok=True, parents=True)
    report["folder"] = str(destination)
    save_json(destination/"report.json", report)
    try:
        report["replay"] = snapshot(uri, destination, True, run)
    except Exception as error:
        raise RuntimeError(f"Log and report saved in {destination}. Image check failed: {error}") from error
    save_json(destination/"report.json", report)
    return report


def main():
    os.environ.setdefault("LOOPTRIAL_HOME", str(replay.ROOT / "lab"))
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("studio").add_argument("--no-browser", action="store_true")
    for op in ("status", "scale", "image", "collect"):
        cmd = commands.add_parser(op)
        cmd.add_argument("port", help="COM7 or a full car:// URI")
        if op == "scale":
            cmd.add_argument("--distance-mm", type=int, default=1000)
            cmd.add_argument("--target-mm-s", type=int, default=250)
        elif op == "image":
            cmd.add_argument("--stopped", action="store_true")
        elif op == "collect":
            cmd.add_argument("--note", default="")
    args = parser.parse_args()
    if args.action == "studio":
        from looptrial import studio
        return studio.main(["--no-browser"] if args.no_browser else [])
    uri = args.port if args.port.startswith("car://") else "car://" + args.port
    if args.action == "collect":
        result = collect(uri, args.note)
    elif args.action == "image":
        folder = engine.home() / "pit" / str(time.time_ns())
        result = {"folder": str(folder), **snapshot(uri, folder, args.stopped)}
    else:
        result = status(uri)
        if args.action == "scale":
            result = scale(result, args.distance_mm, args.target_mm_s)
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, HardwareError, engine.Problem) as e:
        sys.exit(str(e))
