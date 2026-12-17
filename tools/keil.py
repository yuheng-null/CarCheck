"""Rebuild the generated Keil project in the background. Never invokes Download."""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from board import ROOT, SENSORS, groups, pairing


def locate():
    if os.environ.get("UV4"):
        return Path(os.environ["UV4"])
    if exe := shutil.which("UV4.exe"):
        return Path(exe)
    for disk in "CDE":
        for parent in ("Keil_v5", "Keil", "Keil5"):
            uv4 = Path(f"{disk}:/{parent}/UV4/UV4.exe")
            if uv4.is_file():
                return uv4
    raise OSError("Specify UV4.exe with --uv4 or the UV4 environment variable.")


def rebuild(exe, sensor):
    pairing()
    project = ROOT / "Project" / "CarCheck.uvprojx"
    name = "CarCheck_OV" + sensor
    target = ET.parse(project).find(f"./Targets/Target[TargetName='{name}']")
    entries = set() if target is None else {
        (project.parent / f.text).resolve() for f in target.iter("FilePath")
    }
    required = {ROOT / p for block in groups(keil=True).values() for p in block if p.endswith((".c", ".s"))}
    if not required.issubset(entries):
        raise ValueError("Stale project file. Regenerate it with python tools/board.py.")
    logfile = ROOT / "build" / f"keil-{sensor}.log"
    logfile.parent.mkdir(exist_ok=True)
    logfile.unlink(missing_ok=True)
    info = subprocess.STARTUPINFO()
    info.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    info.wShowWindow = subprocess.SW_HIDE
    started = time.time()
    proc = subprocess.run([exe, "-r", project, "-t", name, "-j0", "-o", logfile], cwd=ROOT,
                          startupinfo=info, creationflags=subprocess.CREATE_NO_WINDOW, timeout=180)
    report = logfile.read_bytes().decode("mbcs", errors="replace") if logfile.exists() else ""
    summary = [line for line in report.splitlines()
               if line.strip() and not re.match(r'\s*(compiling|assembling)\b', line, re.I)]
    print("\n".join(summary[-8:]))
    if proc.returncode or not re.search(r"\b0 Error\(s\), 0 Warning\(s\)", report):
        detail = f"See {logfile}" if logfile.exists() else "No build log produced."
        if not str(project).isascii():
            detail += " This version of uVision may need a short ASCII-only project path."
        raise ValueError(f"Keil status {proc.returncode}. {detail}")
    for ext in (".axf", ".hex"):
        output = project.parent / ("Objects_" + sensor) / (name + ext)
        if not output.stat().st_size or output.stat().st_mtime < started - 2:
            raise ValueError(f"Missing fresh output {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensor", choices=SENSORS)
    parser.add_argument("--uv4", type=Path)
    args = parser.parse_args()
    if os.name != "nt":
        sys.exit("Keil uVision requires Windows. Use tools/build.py for GNU builds.")
    try:
        program = args.uv4 or locate()
        for sensor in ([args.sensor] if args.sensor else SENSORS):
            rebuild(program, sensor)
    except (OSError, ValueError, subprocess.TimeoutExpired) as error:
        sys.exit(str(error))
