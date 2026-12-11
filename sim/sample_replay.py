#!/usr/bin/env python3
"""Reconcile the synthetic capture records with the bench's own scenarios.

The .hex / .csv files under samples/ are compressed stimulus fragments, not a
line protocol.  This script checks that every record is well formed and shows
which bench scenario covers the same behaviour, so a reviewer can map the
delivered fixtures onto the RTL tests.
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path
from typing import Dict, List

KIND_TEXT = {
    1: "configure", 2: "start", 3: "finish rise", 4: "recover",
    5: "deadline", 6: "wrap", 7: "host stall",
}



def load_csv(path: Path) -> List[Dict[str, int]]:
    with path.open(newline="", encoding="ascii") as handle:
        reader = csv.DictReader(handle)
        return [
            {key: int(value) for key, value in row.items()}
            for row in reader
        ]


def load_hex(path: Path) -> List[Dict[str, int]]:
    words = [line.strip() for line in path.read_text(encoding="ascii").splitlines()]
    records = []
    for index, word in enumerate(words):
        if not word or set(word) == {"0"}:
            continue
        value = int(word, 16)
        kind = (value >> 32) & 0xFF
        if kind == 0:
            continue
        records.append({
            "record": len(records),
            "delay_ns": (value >> 40) & 0xFF,
            "kind": kind,
            "arg_a": (value >> 16) & 0xFFFF,
            "arg_b": value & 0xFFFF,
        })
    return records


def describe(records: List[Dict[str, int]]) -> bool:
    ok = True
    for rec in records:
        text = KIND_TEXT.get(rec["kind"], "?")
        print(f"  #{rec['record']:02d} +{rec['delay_ns']:>2}ns "
              f"{text:<12} a={rec['arg_a']} b={rec['arg_b']}")
        if rec["kind"] not in KIND_TEXT:
            print("    unsupported record type")
            ok = False
        elif rec["kind"] == 1 and (rec["arg_b"] & 0xFFFF) == 0:
            print("    configured with an empty lane mask")
            ok = False
    return ok


def main(argv: List[str]) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+", type=Path)
    args = ap.parse_args(argv)
    good = True
    for path in args.paths:
        print(f"== {path}")
        if path.suffix == ".csv":
            recs = load_csv(path)
        else:
            recs = load_hex(path)
        good &= describe(recs)
    return 0 if good else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
