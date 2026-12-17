"""Run reproducible offline checks. No ST-LINK, serial port or BLE discovery."""
import argparse
import json
from pathlib import Path
import os
import subprocess
import sys
import time

from board import ROOT

BUILD = ROOT / "build"


def run(*command, log=None):
    print("+", *command, flush=True)
    if log:
        with log.open("w", encoding="utf-8") as stream:
            result = subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
        lines = log.read_text(encoding="utf-8", errors="replace").splitlines()
        if result.returncode:
            print("\n".join(s for s in lines if s.startswith("FAIL")) or "\n".join(lines[-15:]))
        elif lines:
            print(lines[-1])
        result.check_returncode()
    else:
        subprocess.run(command, cwd=ROOT, check=True)


def py(file, *args, **kwargs):
    run(sys.executable, file, *args, **kwargs)


def checks(options):
    BUILD.mkdir(exist_ok=True)
    os.environ.update(PYTHONUTF8="1", PYTHONDONTWRITEBYTECODE="1")
    if options.full:
        options.link = options.firmware = options.keil = options.sweep = True
    program = BUILD / ("check.exe" if os.name == "nt" else "check")
    run("gcc", "-save-temps=obj", "-Icore", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
        *sorted(str(f.relative_to(ROOT)) for f in (ROOT/"core").glob("*.c")),
        "tests/test_car.c", "-o", program.relative_to(ROOT))
    run(program)
    py("tests/test_flash.py")
    if options.link:
        py("tests/test_link.py")
    if options.firmware or options.keil:
        py("tools/build.py")
        if options.keil:
            py("tools/keil.py")
        py("tools/flash.py")  # offline verification, no arguments
        for file in ("tests/arm.py", "tests/boot.py"):
            py(file, *(["--keil"] if options.keil else []))
        if options.link:
            py("tests/test_radio.py", *(["--keil"] if options.keil else []))
            py("tests/test_session.py")
            py("tests/test_continuation.py", *(["--keil"] if options.keil else []))
    if options.wasm:
        py("tools/simulator.py","--cc",options.wasm)
        run("node","tests/simulator.cjs","dist/CarCheck-Simulator.html","build/virtual.json")
    if options.full or options.training:
        extra=["--texture",str(options.texture.resolve())] if options.texture else []
        py("tests/training.py","--workers",str(options.workers),*extra)
        if options.link:
            py("tests/test_supervisor.py")
    if options.host_only and not options.sweep:
        return
    groups = {"quick": ["--family", "quick"]}
    if options.sweep:
        groups = {
            "basic": ["--family", "all"],
            "light": ["--family", "light"],
            "optics": ["--family", "optics"],
            "combined": ["--family", "combined"],
            "combined2": ["--family", "combined", "--seed-offset", "48"],
            "random": ["--family", "stress"],
            "roll": ["--family", "stress", "--seed-offset", "48", "--calibrated"],
            "random2": ["--family", "stress", "--seed-offset", "96"],
            "fast": ["--family", "stress", "--seed-offset", "144", "--speed", "235"],
            "roll2": ["--family", "stress", "--seed-offset", "192", "--calibrated"],
        }
    if options.texture:
        groups["local_photo"] = ["--family", "photo", "--texture", str(options.texture.resolve())]
    summaries = {}
    if options.sweep:
        groups["pace"] = []
    failures = []
    for name, args in groups.items():
        test = "pace" if name == "pace" else "sweep"
        file = BUILD / ("pace.json" if name == "pace" else "sweep-" + name + ".json")
        file.unlink(missing_ok=True)
        try:
            py(f"tests/{test}.py", *args, "--workers", str(options.workers), "--output", file,
               log=file.with_suffix(".log"))
        except subprocess.CalledProcessError as exc:
            # Completed simulations publish their report even when a lap fails.
            # Stop immediately on a tool failure or an incomplete report.
            if exc.returncode != 1 or not file.exists():
                raise
            failures.append(name)
        results = json.loads(file.read_text(encoding="utf-8"))
        summaries[name] = {
            "cases": len(results), "passed": sum(r["passed"] for r in results),
            "min_margin_mm": min((r["margin_mm"] for r in results if r["margin_mm"] is not None), default=None),
            "max_heading_deg": max(r["heading_deg"] for r in results),
        }
    (BUILD/"simulation.json").write_text(json.dumps(summaries, indent=2)+"\n", encoding="utf-8")
    print("Closed-loop passes:", sum(s["passed"] for s in summaries.values()))
    print("Individual synthetic results in", BUILD)
    if failures:
        sys.exit("Failed simulations: " + ", ".join(failures))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host-only", action="store_true", help="Skip the quick laps; no Python packages needed")
    parser.add_argument("--link", action="store_true", help="Test the LoopTrial bridge using a pipe")
    parser.add_argument("--firmware", action="store_true", help="Build both GNU images and run CPU tests")
    parser.add_argument("--keil", action="store_true", help="Add both Keil targets to firmware checks")
    parser.add_argument("--sweep", action="store_true", help="547 synthetic closed-loop scenarios")
    parser.add_argument("--training", action="store_true", help="Continuous guard, promotions and geometric lap checks")
    parser.add_argument("--wasm", metavar="ZIG", help="Path to zig. Build the offline simulator and run Node regressions")
    parser.add_argument("--full", action="store_true", help="Enable link, firmware, Keil, training and sweep")
    parser.add_argument("--texture", type=Path, help="Optional private floor texture for six extra laps")
    parser.add_argument("--workers", type=int, default=4)
    started = time.monotonic()
    try:
        checks(parser.parse_args())
    except (OSError, subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))
    print("Offline checks passed in %.1f s" % (time.monotonic()-started))
