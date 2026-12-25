#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Monte Carlo of the full closed loop: the unmodified cFS flight software
# flying Dragon in the Trick/JEOD world, one dispersed case per seed
# (sim/SIM_rpod/Modified_data/dispersions.py).
#
#   tools/monte_carlo.sh [first_seed] [last_seed]      (default 1..20)
#
# Cases run one after another (each needs the single cFS instance). About two
# minutes per case. MC_BASELINE=<results.jsonl> ends the run with
# tools/mc_compare.py against that baseline (exit status 1 if it differs).
# Results: run_logs/mc_<stamp>/results.jsonl, one verdict per seed (see
# tools/run_summary.py). Every seed gets a row: a case that did not
# start or could not be summarized is a row with docked false and an "error"
# field, and counts in the denominator. Each case's logs, flight recorder files
# and truth recording are in run_logs/mc_<stamp>/seed_<n>/; a short report is
# printed at the end. Watch a run from a browser or phone with
# tools/mc_dashboard.py.
#
# Another scenario, dispersed the same way: RPOD_SCENARIO=<name>, with MC_STOP=<s>
# if it needs longer than 1100 s. For the long approach:
#   RPOD_SCENARIO=long_approach MC_STOP=1900 \
#   MC_BASELINE=tests/mc_baseline/long_approach_seeds_1_20.jsonl tools/monte_carlo.sh 1 20
#
# RPOD_FAILURES=1 gives each seed one random hardware failure as well, and ends
# the run with tools/failure_report.py: how often Dragon stayed safe. No GO is
# sent after an automatic stop, and there is no baseline to compare with.

set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
if [ "${RPOD_FAILURES:-0}" = 1 ]; then
    if [ -n "${MC_BASELINE:-}" ]; then
        echo "monte_carlo: the baseline has no failures in it; unset MC_BASELINE or RPOD_FAILURES"
        exit 2
    fi
    export RPOD_STRICT_GO=1
fi
FIRST="${1:-1}"
LAST="${2:-20}"
STOP="${MC_STOP:-1100}"
OUT="$ROOT/run_logs/mc_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
RESULTS="$OUT/results.jsonl"
RUN_DIR="$ROOT/sim/SIM_rpod/RUN_nominal"
# What this run is, for tools/mc_dashboard.py
python3 - "$FIRST" "$LAST" "$$" "${MC_BASELINE:-}" >"$OUT/run.json" <<'EOF'
import json, os, sys, time
first, last, pid, baseline = sys.argv[1:]
print(json.dumps({"first": int(first), "last": int(last), "pid": int(pid), "started": time.time(),
                  "container": os.environ.get("RPOD_NATIVE_CFS") == "1",
                  "baseline": os.path.abspath(baseline) if baseline else None}))
EOF

# Build both sides once up front (a no-op when current); the cases then skip
# it, so every case flies the same build even if sources change mid-run.
# shellcheck source=scripts/lib.sh
source "$ROOT/scripts/lib.sh"
"$ROOT/sim/build.sh" >"$OUT/sim_build.log" 2>&1 || {
    echo "monte_carlo: the sim did not build (see $OUT/sim_build.log)"
    exit 3
}
cfs_build "$OUT/fsw_build.log" || {
    echo "monte_carlo: the flight software did not build (see $OUT/fsw_build.log)"
    exit 3
}

for seed in $(seq "$FIRST" "$LAST"); do
    printf 'seed %-4s ' "$seed"
    CASE="$OUT/seed_$seed"
    mkdir -p "$CASE"
    rm -f "$RUN_DIR"/log_rpod.*   # never summarize a stale recording
    CLOSED_LOOP_DIR="$CASE" CLOSED_LOOP_STAMP="seed_$seed" CLOSED_LOOP_SKIP_BUILD=1 RPOD_SEED="$seed" \
        "$ROOT/tools/closed_loop.sh" RUN_nominal "$STOP" >"$OUT/closed_loop_$seed.out" 2>&1
    rc=$?
    cp "$RUN_DIR/log_rpod.trk" "$RUN_DIR/log_rpod.header" "$CASE/" 2>/dev/null
    # One row per seed, whatever happened to the case.
    python3 - "$ROOT/tools" "$seed" "$rc" "$CASE/closed_loop_seed_${seed}_sim.log" "$CASE/log_rpod.trk" \
        >>"$RESULTS" <<'EOF'
import json, os, sys
tools, seed, rc, sim_log, trk = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4], sys.argv[5]
sys.path.insert(0, tools)
if not os.path.exists(sim_log):
    row = {"docked": False, "error": "did not start (closed_loop exit %d)" % rc}
else:
    try:
        from run_summary import summarize
        row = summarize(sim_log, trk if os.path.exists(trk) else None)
        if not os.path.exists(trk):
            row["error"] = "no truth recording"
    except Exception as e:  # a broken log must still produce a row
        row = {"docked": False, "error": "summary failed: %s: %s" % (type(e).__name__, e)}
row.setdefault("seed", seed)
row["auto_go_rc"] = rc
print(json.dumps(row))
EOF
    tail -1 "$RESULTS" | python3 -c "
import json,sys; d=json.load(sys.stdin)
if d.get('error') and not d['docked']:
    print('NOT DOCKED ', d['error'])
else:
    print(('DOCKED' if d['docked'] else 'NOT DOCKED').ljust(11),
          'contact %.3f m/s %.3f m %.2f deg' % (d.get('contact_speed_mps',float('nan')), d.get('contact_lateral_m',float('nan')), d.get('contact_angle_deg',float('nan'))),
          ' prop %.1f kg' % d.get('prop_used_kg',float('nan')), ' ABORT' if d.get('aborted') else '',
          ' LINK rx_bad %s rejected %s' % (d.get('rx_bad'), d.get('commands_rejected')) if d.get('link_ok') is False else '')"
done

python3 - "$RESULTS" <<'EOF'
import json, statistics, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
ok = [r for r in rows if r["docked"]]
print("\n%d / %d cases docked (hard mate)" % (len(ok), len(rows)))
def stat(key, fmt):
    v = [r[key] for r in ok if key in r]
    if v:
        print("  %-22s mean " % key + fmt % statistics.mean(v) + "   max " + fmt % max(v))
for key, fmt in (("contact_speed_mps", "%.3f"), ("contact_lateral_m", "%.3f"), ("contact_angle_deg", "%.2f"),
                 ("mate_lateral_m", "%.4f"), ("prop_used_kg", "%.1f"), ("hard_mate_t", "%.0f")):
    stat(key, fmt)
bad = [r.get("seed") for r in rows if not r["docked"]]
if bad:
    print("  not docked: seeds", bad)
link = [r.get("seed") for r in rows if r.get("link_ok") is False]
if link:
    print("  link or actuator errors (rx_bad / commands_rejected): seeds", link)
stale = sum(r.get("rx_stale", 0) for r in rows)
if stale:
    print("  stale answers from cFS (rx_stale), all cases: %d" % stale)
err = [(r.get("seed"), r["error"]) for r in rows if r.get("error")]
for seed, e in err:
    print("  seed %s: %s" % (seed, e))
EOF
echo "results: $RESULTS"

if [ "${RPOD_FAILURES:-0}" = 1 ]; then
    echo
    python3 "$ROOT/tools/failure_report.py" "$OUT"
    exit
fi

# Regression gate: MC_BASELINE=<results.jsonl> compares this run against it
if [ -n "${MC_BASELINE:-}" ]; then
    echo
    python3 "$ROOT/tools/mc_compare.py" "$MC_BASELINE" "$RESULTS"
fi
