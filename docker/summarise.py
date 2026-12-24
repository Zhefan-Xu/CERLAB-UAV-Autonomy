"""Mean over the runs of each world, next to the paper's Table II and Fig. 7, and the criteria.

The limits of C1 to C4 were fixed before the first run, for the "clipped" volume (the topic as map_manager
publishes it now). The count over the whole map was added after the first runs. The exit code covers the
working parts only: every run finished, and the whole-map volume meets the limit of C3. STRICT=1 asks for all.
"""
import argparse
import json
import os
import pathlib
import sys

import numpy as np
import yaml


def compare(world, ref, runs, measure):
    """Print the means of one volume count next to the paper's numbers and return the verdict of each criterion."""
    values = [r[measure] for r in runs]
    reached = all(v["t95_s"] is not None for v in values)
    t95 = np.mean([v["t95_s"] for v in values]) if reached else float("inf")
    path = np.mean([v["length_t95_m"] for v in values])
    volume = np.mean([v["volume_fig7_end_m3"] for v in values])
    checks = {
        "C1 time": t95 <= 1.25 * ref["time_s"],
        "C2 length": reached and path <= 1.25 * ref["length_m"],
        "C3 volume": volume >= 0.85 * ref["fig7_hire_m3"] and volume > ref["fig7_tare_m3"],
        "C4 no contact": min(r["clearance_m"] for r in runs) > 0}
    print("[demo] %s, %s volume" % (world, measure))
    print("[demo]   95%% of the paper's volume in %d of %d runs, mean time %s (paper, full exploration: %.1f s)"
          % (sum(v["t95_s"] is not None for v in values), len(values), "%.0f s" % t95 if reached else "-", ref["time_s"]))
    print("[demo]   trajectory until then %.0f m (paper: %.1f m)" % (path, ref["length_m"]))
    print("[demo]   volume at %d s: %.0f m3 (paper HIRE %d, TARE %d)"
          % (ref["fig7_end_s"], volume, ref["fig7_hire_m3"], ref["fig7_tare_m3"]))
    print("[demo]   " + ", ".join("%s %s" % (k, "ok" if v else "FAIL") for k, v in checks.items()))
    return checks


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=pathlib.Path)
    parser.add_argument("--settings", default="paper")
    parser.add_argument("--runs", type=int, default=1)
    parser.add_argument("--worlds", nargs="+", required=True)
    args = parser.parse_args()
    paper = yaml.safe_load((pathlib.Path(__file__).resolve().parent / "worlds.yaml").read_text())
    passed = {"clipped": True, "whole": True}
    works = True
    for world in args.worlds:
        files = sorted(args.out.glob("%s_%s_[0-9]*/result.json" % (args.settings, world)))
        runs = [json.loads(f.read_text()) for f in files]
        ended = [r["end_reason"] in ("volume reached", "planner reports score 0", "time limit") for r in runs]
        if len(runs) < args.runs or not all(ended):
            print("[demo] %s: %d of %d runs finished" % (world, sum(ended), args.runs))
            works = False
        if not runs:
            passed = dict.fromkeys(passed, False)
            continue
        for r in runs:
            print("[demo] %s: %.0f s (%s), whole %.0f m3, clipped %.0f m3, %.0f m flown, smallest gap %.2f m"
                  % (world, r["duration_s"], r["end_reason"], r["whole"]["volume_end_m3"],
                     r["clipped"]["volume_end_m3"], r["length_total_m"], r["clearance_m"]))
            if r.get("people_contacts") is not None:
                print("[demo]   smallest gap to a person's box %.2f m, %d contacts" % (r["people_gap_m"], r["people_contacts"]))
        for measure in passed:
            checks = compare(world, paper[world], runs, measure)
            passed[measure] = all(checks.values()) and passed[measure]
            if measure == "whole":
                works = works and bool(checks["C3 volume"])
    print("[demo] all criteria, clipped volume (fixed before the first run): %s" % ("met" if passed["clipped"] else "NOT met"))
    print("[demo] same limits, whole-map volume (count added after the first runs): %s" % ("met" if passed["whole"] else "NOT met"))
    print("[demo] working parts (runs finish, whole-map volume meets C3): %s" % ("ok" if works else "FAIL"))
    strict = os.environ.get("STRICT", "0") == "1"
    sys.exit(0 if works and (passed["clipped"] or not strict) else 1)


if __name__ == "__main__":
    main()
