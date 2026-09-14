"""Transport-inflation diagnostic for the transport trajectory repair.

Walks every ``stats.json`` under a log root (or an explicit list of files),
pulls ``stats['transport_recovery']['segments']`` and reports, per transport
segment, how much longer the seed joint path is than the straight joint chord
between its endpoints (``inflation = seed_len_js / d_direct``).

Usage
-----
    # text histogram + the 20 most-inflated segments
    python planning/diagnose_transport_inflation.py --log-root logs/kuka_pdz8_table111x115

    # flat rows as JSON (feed this to --compare)
    python planning/diagnose_transport_inflation.py --log-root logs/ttr_sweep_20260903 --json > after.json

    # before vs after, joined on (log, command_index)
    python planning/diagnose_transport_inflation.py --compare before.json after.json

    # a hand-picked set of stats files
    python planning/diagnose_transport_inflation.py --stats a/stats.json b/stats.json

Design doc: docs/transport_trajectory_repair_testing_plan.md (Tier 4).
No new deps: stdlib json / argparse + numpy for the histogram.
"""

import argparse
import json
import os
import sys

import numpy as np


# Fields lifted from each segment dict. Everything is optional - a stats.json
# written before a given phase landed simply omits the key, and .get() yields
# None, which the histogram / band logic skips.
SEGMENT_FIELDS = (
    "command_index",
    "motion_type",
    "active_part",
    "d_direct",
    "seed_len_js",
    "inflation",          # SEED inflation: seed_len_js / d_direct, measured at
                          # Phase 0 BEFORE any repair - unchanged by repair on/off
    "final_len_js",       # joint length after Phase 3 replan / recovery
    "replan_len_js",
    "branch_reconciled",
    "d_alt",
    "replan_attempted",
    "replan_accepted",
    "accepted_stage",
    "gate_tripped",
    "seed_min_sigma_min",
    "final_min_sigma_min",
)

# Inflation bands the plan cares about.
TAIL_BANDS = (1.6, 2.0, 3.0)
NECESSARY_TRAVEL_BAND = (1.05, 1.25)


# --------------------------------------------------------------------------- IO
def _iter_stats_files(log_root):
    for dirpath, _dirnames, filenames in os.walk(log_root):
        if "stats.json" in filenames:
            yield os.path.join(dirpath, "stats.json")


def _log_label(stats_path, log_root):
    """Stable identifier for a stats.json: the containing dir relative to the
    log root (or to cwd for --stats), so --compare can join before/after."""
    d = os.path.dirname(os.path.abspath(stats_path))
    base = os.path.abspath(log_root) if log_root else os.getcwd()
    try:
        rel = os.path.relpath(d, base)
    except ValueError:
        rel = d
    return rel if rel not in (".", "") else os.path.basename(d)


def _rows_from_stats(stats_path, log_root):
    try:
        with open(stats_path) as fp:
            stats = json.load(fp)
    except (OSError, ValueError) as exc:
        print(f"[warn] cannot read {stats_path}: {exc}", file=sys.stderr)
        return []
    tr = stats.get("transport_recovery")
    if not isinstance(tr, dict):
        return []
    segments = tr.get("segments") or []
    label = _log_label(stats_path, log_root)
    rows = []
    for seg in segments:
        if not isinstance(seg, dict):
            continue
        row = {"log": label}
        for key in SEGMENT_FIELDS:
            row[key] = seg.get(key)
        # SEED inflation (Phase 0). Recompute if the writer omitted the field.
        if row["inflation"] is None and row["seed_len_js"] and row["d_direct"]:
            row["inflation"] = row["seed_len_js"] / max(row["d_direct"], 1e-9)
        # EFFECTIVE inflation: the joint length actually shipped for this segment
        # over the straight chord. Phase 3 replan / Phase 4 STOMP write the
        # shortened path into final_len_js (and replan_len_js); with the feature
        # off, final_len_js == seed_len_js so effective == seed. THIS is the
        # metric that moves between a repair-off and a repair-on sweep.
        eff_len = row.get("final_len_js")
        if eff_len is None and row.get("replan_accepted") and row.get("replan_len_js") is not None:
            eff_len = row["replan_len_js"]
        if eff_len is None:
            eff_len = row.get("seed_len_js")
        if eff_len is not None and row.get("d_direct"):
            row["effective_inflation"] = eff_len / max(row["d_direct"], 1e-9)
        else:
            row["effective_inflation"] = row.get("inflation")
        rows.append(row)
    return rows


def collect_rows(log_root=None, stats_files=None):
    rows = []
    if log_root:
        for p in sorted(_iter_stats_files(log_root)):
            rows.extend(_rows_from_stats(p, log_root))
    for p in stats_files or []:
        rows.extend(_rows_from_stats(p, None))
    return rows


def _load_rows_json(path):
    with open(path) as fp:
        blob = json.load(fp)
    if isinstance(blob, dict) and "rows" in blob:
        return blob["rows"]
    if isinstance(blob, list):
        return blob
    raise SystemExit(f"{path}: not a diagnose_transport_inflation --json dump")


# ---------------------------------------------------------------- text reports
def _inflations(rows, key="effective_inflation"):
    def _val(r):
        v = r.get(key)
        if v is None and key == "effective_inflation":
            v = r.get("inflation")
        return v
    return np.array(
        [_val(r) for r in rows if isinstance(_val(r), (int, float))],
        dtype=float,
    )


def _histogram(vals, width=60):
    if vals.size == 0:
        return "  (no inflation values)"
    edges = np.array([0.0, 1.05, 1.1, 1.15, 1.2, 1.25, 1.3, 1.4, 1.6, 2.0, 3.0, np.inf])
    counts, _ = np.histogram(vals, bins=edges)
    peak = max(int(counts.max()), 1)
    lines = []
    for i, c in enumerate(counts):
        lo, hi = edges[i], edges[i + 1]
        hi_s = "inf " if np.isinf(hi) else f"{hi:>4.2f}"
        bar = "#" * int(round(width * c / peak))
        lines.append(f"  x[{lo:>4.2f}, {hi_s}) {c:>4d} |{bar}")
    return "\n".join(lines)


def _band_counts(vals):
    out = {f">x{b}": int((vals > b).sum()) for b in TAIL_BANDS}
    lo, hi = NECESSARY_TRAVEL_BAND
    out[f"necessary-travel x[{lo},{hi}]"] = int(((vals >= lo) & (vals <= hi)).sum())
    return out


def _phase_attribution(rows):
    def _truthy(r, k):
        return bool(r.get(k))

    return {
        "n_segments": len(rows),
        "n_branch_reconciled": sum(_truthy(r, "branch_reconciled") for r in rows),
        "n_replan_accepted": sum(_truthy(r, "replan_accepted") for r in rows),
        "n_gate_tripped": sum(_truthy(r, "gate_tripped") for r in rows),
        "n_stomp_inflation": sum(
            r.get("accepted_stage") == "stomp_inflation" for r in rows
        ),
        "n_accepted_stage": sum(
            r.get("accepted_stage") not in (None, "none") for r in rows
        ),
    }


def _fmt(v, spec="{:.3f}"):
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "T" if v else "F"
    if isinstance(v, (int, float)):
        return spec.format(v)
    return str(v)


def print_text_report(rows, top=20):
    seed_vals = _inflations(rows, key="inflation")
    vals = _inflations(rows)  # effective
    print(f"transport segments: {len(rows)}   with inflation: {vals.size}")
    if vals.size:
        print(
            f"effective inflation  min {vals.min():.2f}  median {np.median(vals):.2f}  "
            f"mean {vals.mean():.2f}  p90 {np.percentile(vals, 90):.2f}  "
            f"max {vals.max():.2f}"
        )
        print(
            f"seed inflation (pre-repair)  median {np.median(seed_vals):.2f}  "
            f"p90 {np.percentile(seed_vals, 90):.2f}  max {seed_vals.max():.2f}"
        )
    print("\neffective-inflation histogram (shipped joint length / d_direct):")
    print(_histogram(vals))
    print("\nband counts (effective):")
    for k, v in _band_counts(vals).items():
        print(f"  {k:<28} {v}")
    print("\nband counts (seed, pre-repair):")
    for k, v in _band_counts(seed_vals).items():
        print(f"  {k:<28} {v}")
    print("\nphase attribution:")
    for k, v in _phase_attribution(rows).items():
        print(f"  {k:<22} {v}")

    ranked = sorted(
        (r for r in rows if isinstance(r.get("inflation"), (int, float))),
        key=lambda r: r["inflation"],
        reverse=True,
    )[:top]
    print(f"\ntail - {len(ranked)} segments by SEED inflation (seed -> effective):")
    hdr = (
        f"  {'log':<28} {'cid':>4} {'type':<5} {'part':<12} "
        f"{'d_dir':>6} {'seed_x':>6} {'eff_x':>6} {'brec':>4} {'d_alt':>6} "
        f"{'rpln':>4} {'stage':<12} {'sig0':>7} {'sigF':>7}"
    )
    print(hdr)
    for r in ranked:
        print(
            f"  {str(r['log'])[:28]:<28} {_fmt(r['command_index'], '{:d}'):>4} "
            f"{str(r.get('motion_type') or '-'):<5} "
            f"{str(r.get('active_part') or '-')[:12]:<12} "
            f"{_fmt(r.get('d_direct'), '{:.2f}'):>6} "
            f"{_fmt(r.get('inflation'), '{:.2f}'):>6} "
            f"{_fmt(r.get('effective_inflation'), '{:.2f}'):>6} "
            f"{_fmt(r.get('branch_reconciled')):>4} "
            f"{_fmt(r.get('d_alt'), '{:.2f}'):>6} "
            f"{_fmt(r.get('replan_accepted')):>4} "
            f"{str(r.get('accepted_stage') or '-')[:12]:<12} "
            f"{_fmt(r.get('seed_min_sigma_min'), '{:.4f}'):>7} "
            f"{_fmt(r.get('final_min_sigma_min'), '{:.4f}'):>7}"
        )


# ------------------------------------------------------------------- --compare
def _key(r):
    return (r.get("log"), r.get("command_index"))


def print_compare(path_a, path_b):
    rows_a = {_key(r): r for r in _load_rows_json(path_a)}
    rows_b = {_key(r): r for r in _load_rows_json(path_b)}
    keys = sorted(
        set(rows_a) | set(rows_b),
        key=lambda k: (str(k[0]), k[1] if k[1] is not None else -1),
    )

    vals_a = _inflations(list(rows_a.values()))
    vals_b = _inflations(list(rows_b.values()))
    print(f"A = {path_a}   ({len(rows_a)} segments)")
    print(f"B = {path_b}   ({len(rows_b)} segments)")

    print("\naggregate band counts, EFFECTIVE inflation (A -> B):")
    ba, bb = _band_counts(vals_a), _band_counts(vals_b)
    for k in ba:
        print(f"  {k:<28} {ba[k]:>4} -> {bb[k]:<4}")

    print("\nphase attribution (A -> B):")
    pa = _phase_attribution(list(rows_a.values()))
    pb = _phase_attribution(list(rows_b.values()))
    for k in pa:
        print(f"  {k:<22} {pa[k]:>4} -> {pb[k]:<4}")

    def _eff(r):
        v = r.get("effective_inflation")
        return v if v is not None else r.get("inflation")

    print("\nper-segment EFFECTIVE-inflation delta (join on log, command_index):")
    print(
        f"  {'log':<26} {'cid':>4} {'seedA':>6} {'effA':>6} {'effB':>6} {'dEff':>7} "
        f"{'rplnB':>5} {'stageB':<12} {'brecB':>5}"
    )
    n_better = n_worse = n_new_change = 0
    for k in keys:
        ra, rb = rows_a.get(k), rows_b.get(k)
        ea = _eff(ra) if ra else None
        eb = _eff(rb) if rb else None
        delta = (eb - ea) if isinstance(ea, (int, float)) and isinstance(eb, (int, float)) else None
        if delta is not None:
            if delta < -1e-6:
                n_better += 1
            elif delta > 1e-6:
                n_worse += 1
        if rb and (rb.get("accepted_stage") not in (None, "none") or rb.get("replan_accepted")
                   or rb.get("branch_reconciled")):
            n_new_change += 1
        print(
            f"  {str(k[0])[:26]:<26} {_fmt(k[1], '{:d}'):>4} "
            f"{_fmt((ra or {}).get('inflation'), '{:.2f}'):>6} "
            f"{_fmt(ea, '{:.2f}'):>6} {_fmt(eb, '{:.2f}'):>6} "
            f"{_fmt(delta, '{:+.2f}'):>7} "
            f"{_fmt((rb or {}).get('replan_accepted')):>5} "
            f"{str((rb or {}).get('accepted_stage') or '-')[:12]:<12} "
            f"{_fmt((rb or {}).get('branch_reconciled')):>5}"
        )
    print(
        f"\nsegments improved: {n_better}   worsened: {n_worse}   "
        f"with an accepted repair action in B: {n_new_change}"
    )

    # necessary-travel guard: the x[1.05, 1.25] EFFECTIVE band must not lose
    # members and no in-band segment should have been touched by a repair action.
    lo, hi = NECESSARY_TRAVEL_BAND
    band_a = {k for k in rows_a if isinstance(_eff(rows_a[k]), (int, float))
              and lo <= _eff(rows_a[k]) <= hi}
    band_b = {k for k in rows_b if isinstance(_eff(rows_b[k]), (int, float))
              and lo <= _eff(rows_b[k]) <= hi}
    lost = band_a - band_b
    # segments that were ALREADY necessary-travel in the baseline (A) but got a
    # repair action in B - those are the ones that must be left alone.
    changed_in_band = [
        k for k in band_a
        if k in rows_b and (rows_b[k].get("accepted_stage") not in (None, "none")
                            or rows_b[k].get("replan_accepted")
                            or rows_b[k].get("branch_reconciled"))
    ]
    # segments that moved INTO the band because a repair action shortened them -
    # expected and good, reported separately.
    repaired_into_band = [
        k for k in (band_b - band_a)
        if rows_b[k].get("replan_accepted") or rows_b[k].get("branch_reconciled")
        or rows_b[k].get("accepted_stage") not in (None, "none")
    ]
    print(f"necessary-travel band x[{lo}, {hi}]: {len(band_a)} -> {len(band_b)}")
    if repaired_into_band:
        print(f"  {len(repaired_into_band)} segment(s) repaired down into the band "
              f"(expected): {sorted(str(k) for k in repaired_into_band)}")
    if lost:
        print(f"  WARNING lost {len(lost)} baseline member(s): "
              + ", ".join(f"{l}" for l in sorted(map(str, lost))))
    if changed_in_band:
        print(f"  WARNING {len(changed_in_band)} segment(s) that were already "
              "necessary-travel in A got a repair action in B:")
        for k in changed_in_band:
            print(f"    {k}  stage={rows_b[k].get('accepted_stage')} "
                  f"replan={rows_b[k].get('replan_accepted')} "
                  f"brec={rows_b[k].get('branch_reconciled')}")
    if not lost and not changed_in_band:
        print("  OK - no baseline necessary-travel segment lost or touched by repair")


# ------------------------------------------------------------------------ main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--log-root", help="directory to recurse for stats.json")
    src.add_argument("--stats", nargs="+", metavar="FILE",
                     help="explicit stats.json file(s)")
    ap.add_argument("--json", action="store_true",
                    help="dump the flat per-segment rows as JSON instead of a report")
    ap.add_argument("--top", type=int, default=20,
                    help="how many tail segments to list (default 20)")
    ap.add_argument("--compare", nargs=2, metavar=("A.json", "B.json"),
                    help="join two --json dumps on (log, command_index) and print the delta")
    args = ap.parse_args(argv)

    if args.compare:
        print_compare(*args.compare)
        return 0

    if not args.log_root and not args.stats:
        ap.error("one of --log-root / --stats / --compare is required")

    rows = collect_rows(log_root=args.log_root, stats_files=args.stats)
    if args.json:
        json.dump({"rows": rows}, sys.stdout, indent=2, default=str)
        sys.stdout.write("\n")
        return 0

    if not rows:
        print("no transport_recovery segments found "
              "(feature not run, or pre-instrumentation stats.json)")
        return 0
    print_text_report(rows, top=args.top)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
