#!/usr/bin/env python3
"""Summarize the per-robot logs of docker/run_multirobot_demo.sh.

Usage: summarize_demo.py <log dir>   (expects <robot>.log files)
Prints a delivery table and "[demo] RESULT: PASS|FAIL". PASS needs all three
robots to report, every stream (including the relayed ground1 <-> aerial1
ones) to deliver its final message, and no losses other than the messages
superseded while aerial1 was out of range.
"""
import glob
import json
import os
import sys


def fmt(value):
    return "-" if value is None else f"{value:.2f}"


def main(log_dir):
    reports = {}
    for path in sorted(glob.glob(os.path.join(log_dir, "*.log"))):
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                if "[agent] REPORT " in line:
                    rep = json.loads(line.split("[agent] REPORT ", 1)[1])
                    reports[rep["robot"]] = rep
    if not reports:
        print("[demo] no agent reports found")
        print("[demo] RESULT: FAIL")
        return 1
    sent = {r["robot"]: r["sent_per_topic"] for r in reports.values()}
    ok = len(reports) == 3
    total = got = 0
    print(f"{'receiver':<12} {'stream':<24} {'recv':>6} {'last':>5} "
          f"{'lat_med':>8} {'lat_max':>8} {'reconnect':>9}  missing")
    for robot, rep in sorted(reports.items()):
        for name, r in sorted(rep["received"].items()):
            n = sent.get(name.split("/")[1], 0)
            total += n
            got += r["count"]
            last = "-" if r["last_seq"] is None else r["last_seq"]
            print(f"{robot:<12} {name:<24} {r['count']:>3}/{n:<2} {last:>5} "
                  f"{fmt(r['lat_median']):>8} {fmt(r['lat_max']):>8} "
                  f"{fmt(r['first_after_reconnect']):>9}  {r['missing']}")
            if n == 0 or r["last_seq"] != n - 1 or r["unexpected_missing"]:
                ok = False
                print(f"[demo]   ^ unexpected: {r['unexpected_missing']}")
    rep = next(iter(reports.values()))
    print(f"[demo] {rep['offline_robot']} out of range during "
          f"T0+{rep['offline_window'][0]:.0f}..{rep['offline_window'][1]:.0f} s")
    print(f"[demo] robots reporting: {len(reports)}; "
          f"messages delivered: {got}/{total}")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
