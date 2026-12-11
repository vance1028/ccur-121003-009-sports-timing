#!/usr/bin/env python3
"""Generate a stimulus capture and a test bench wrapper from data.

The Verilog bench (sim/tb_race.v) bundles a set of scenarios through
sim/scenarios.vh.  This script turns an edge/round/calibration description
(JSON or CSV) into a iverilog plusarg command, runs it, and reports the
result.  It deliberately keeps all generated files under build/.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path
from typing import Dict, List

ROOT = Path(__file__).resolve().parent.parent
IV = "iverilog"
VVP = "vvp"


def load_case(path: Path) -> Dict:
    if path.suffix == ".json":
        return json.loads(path.read_text(encoding="utf-8"))
    raise SystemExit(f"unsupported capture format: {path.suffix}")


def build_command(case: Dict, vvp: Path) -> List[str]:
    cmd = [str(vvp), f"+SCENARIO={case.get('scenario', 'normal')}"]
    for key, value in case.get("plusargs", {}).items():
        cmd.append(f"+{key}={value}")
    return cmd


def main(argv: List[str]) -> int:
    ap = argparse.ArgumentParser(description="Run one race-timer capture")
    ap.add_argument("capture", type=Path)
    ap.add_argument("--build", type=Path, default=ROOT / "build")
    ap.add_argument("--keep", action="store_true")
    args = ap.parse_args(argv)
    case = load_case(args.capture)
    args.build.mkdir(parents=True, exist_ok=True)
    vvp = args.build / "tb_race.vvp"
    compile_cmd = [IV, "-g2005", "-s", "tb_race", "-o", str(vvp),
                   str(ROOT / "sim" / "tb_race.v"),
                   str(ROOT / "rtl" / "race_timer.v")]
    if "clear_us" in case:
        compile_cmd[1:1] = ["-P", f"tb_race.CLEAR_US={case['clear_us']}"]
    subprocess.run(compile_cmd, check=True)
    run = subprocess.run(build_command(case, vvp), text=True, capture_output=True)
    sys.stdout.write(run.stdout)
    sys.stderr.write(run.stderr)
    trace = case.get("trace")
    if trace:
        out = args.build / trace
        print(f"trace -> {out}")
    return 0 if "PASS" in run.stdout else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
