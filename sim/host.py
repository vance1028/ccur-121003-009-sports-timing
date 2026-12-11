#!/usr/bin/env python3
"""Host-side record helpers for the race timer export.

The RTL exposes one compact 64-bit transaction per line.  This module turns
those lines into raw-edge, calibration, and final-order records plus a short
uncertainty report.  Nothing here is needed by the hardware; it exists so a
host can re-check the board's evidence after the fact.
"""
from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional

OP_RAW = 0x01
OP_CAL = 0x02
OP_ORDER = 0x03
OP_ROUND = 0x04

STATUS_TEXT = {
    0: "PROVEN",
    1: "OVERLAP",
    7: "NO_CAL",
}


@dataclass
class RawRecord:
    op: int
    group: int
    lane: int
    tick: int
    cal_id: int
    lo: int
    hi: int
    anom: int
    live: int
    status: int
    rank: int
    corrected: int

    def line(self) -> str:
        return (f"{self.op:02x} {self.group:04x} {self.lane:1x} "
                f"{self.tick:08x} {self.cal_id:1x} {self.lo:1x} {self.hi:1x} "
                f"{self.anom:1x} {self.live:1x} {self.status:1x} "
                f"{self.rank:1x} {self.corrected:06x}")


@dataclass
class CalRecord:
    op: int
    group: int
    lane: int
    tick: int
    cal_id: int
    lo: int
    hi: int
    accepted: int

    def line(self) -> str:
        return (f"{self.op:02x} {self.group:04x} {self.lane:1x} "
                f"{self.tick:08x} {self.cal_id:1x} {self.lo:1x} {self.hi:1x} "
                f"{self.accepted:1x} 00000000 0 0 000000")


@dataclass
class RoundRecord:
    op: int
    group: int
    mask: int
    start_tick: int
    close_tick: int
    window: int
    complete: int
    cal_unc: int
    ovl_unc: int
    live_unc: int
    anom_mask: int
    accepted: int

    def line(self) -> str:
        return (f"{self.op:02x} {self.group:04x} 0 {self.start_tick:08x} "
                f"{self.close_tick:08x} {self.window:08x} {self.complete:1x} "
                f"{self.mask:1x} {self.cal_unc:1x} {self.ovl_unc:1x} "
                f"{self.live_unc:1x}")


def parse_line(text: str) -> Optional[Dict[str, int]]:
    """Parse either the machine format or the relaxed 'key=value' form."""
    text = text.strip()
    if not text or text.startswith("#"):
        return None
    fields: Dict[str, int] = {}
    if "=" in text:
        for chunk in text.split():
            if "=" in chunk:
                key, val = chunk.split("=", 1)
                try:
                    fields[key] = int(val, 0)
                except ValueError:
                    return None
        return fields
    parts = text.split()
    try:
        values = [int(p, 16) for p in parts]
    except ValueError:
        return None
    if len(parts) == 11:
        # lane line: op group lane raw cal lo hi anom live status rank
        return {
            "op": values[0], "group": values[1], "lane": values[2] & 0xF,
            "tick": values[3], "cal_id": values[4], "lo": values[5],
            "hi": values[6], "anom": values[7], "live": values[8],
            "status": values[9], "rank": values[10], "corrected": 0,
        }
    if len(parts) == 12:
        return {
            "op": values[0], "group": values[1], "lane": values[2] & 0xF,
            "tick": values[3], "cal_id": values[4], "lo": values[5],
            "hi": values[6], "anom": values[7], "live": values[8],
            "status": values[9], "rank": values[10], "corrected": values[11],
        }
    return None


def summarize(records: Iterable[Dict[str, int]]) -> List[str]:
    """Group records by round and say whether each round's order is settled."""
    order: List[int] = []
    rounds: Dict[int, Dict[str, int]] = {}
    lanes: Dict[int, List[Dict[str, int]]] = {}
    for rec in records:
        g = rec.get("group", 0)
        op = rec.get("op", 0)
        if g not in order:
            order.append(g)
        if op == OP_ROUND:
            rounds[g] = rec
        elif op == OP_RAW:
            lanes.setdefault(g, []).append(rec)

    out: List[str] = []
    for g in order:
        rnd = rounds.get(g, {})
        lane_recs = lanes.get(g, [])
        if not rnd:
            out.append(f"round {g:04x}: no round record")
            continue
        settled = "yes" if not (rnd.get("cal_unc") or rnd.get("ovl_unc")) else "no"
        detail = ", ".join(
            f"L{r['lane']}={STATUS_TEXT.get(r['status'], '?')}" for r in lane_recs
        )
        out.append(
            f"round {g:04x}: window={rnd.get('window', 0)}us "
            f"complete={rnd.get('complete', 0)} order-settled={settled} "
            f"({detail or 'no edges'})"
        )
    return out


def main(argv: List[str]) -> int:
    ap = argparse.ArgumentParser(description="Summarise a race timer export")
    ap.add_argument("path", help="text export, one transaction per line")
    args = ap.parse_args(argv)
    records = []
    with open(args.path, "r", encoding="ascii") as handle:
        for raw in handle:
            rec = parse_line(raw)
            if rec:
                records.append(rec)
    for line in summarize(records):
        print(line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
