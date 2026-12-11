#!/usr/bin/env python3
"""Print the evidence log of a scenario as a host would read it.

Usage: vvp build/tb_race.vvp +SCENARIO=normal +TRACE=build/normal.trace
       python3 sim/run_log.py build/normal.trace
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import host  # noqa: E402


def parse(text: str):
    """Parse one trace line into a dict, tolerating the round layout."""
    parts = text.split()
    if not parts or len(parts) < 8:
        return None
    try:
        values = [int(p, 16) for p in parts]
    except ValueError:
        return None
    op = values[0]
    if op == host.OP_RAW and len(parts) >= 11:
        return {
            "op": op, "group": values[1], "lane": values[2] & 0xF,
            "raw": values[3], "cal_id": values[4], "lo": values[5],
            "hi": values[6], "anom": values[7], "live": values[8],
            "status": values[9], "rank": values[10],
            "corrected": values[11] if len(values) > 11 else 0,
        }
    if op == host.OP_ROUND and len(parts) >= 12:
        return {
            "op": op, "group": values[1], "start": values[3],
            "close": values[4], "window": values[5], "complete": values[6],
            "mask": values[7], "cal_unc": values[8], "ovl_unc": values[9],
            "live_unc": values[10],
            "status": 0, "rank": 0, "anom": 0, "live": 0,
        }
    return None


def main(argv):
    for path in argv:
        print(f"== {path}")
        records = []
        for line in Path(path).read_text(encoding="ascii").splitlines():
            rec = parse(line)
            if rec:
                records.append(rec)
        for line in host.summarize(records):
            print(line)
        for rec in records:
            if rec.get("op") == host.OP_RAW:
                print(f"  L{rec['lane']} raw={rec['raw']}us cal={rec['cal_id']} "
                      f"interval={rec['lo']}..{rec['hi']}us "
                      f"status={host.STATUS_TEXT.get(rec['status'], '?')} "
                      f"rank={rec['rank']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
