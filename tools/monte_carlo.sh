#!/usr/bin/env bash
# Monte Carlo of the full closed loop: the unmodified cFS flight software
# flying Dragon in the Trick/JEOD world, one dispersed case per seed
# (sim/SIM_rpod/Modified_data/dispersions.py).
#
#   tools/monte_carlo.sh [first_seed] [last_seed]      (default 1..20)
#
# Cases run one after another (each needs the single cFS instance). About a
# minute per case. Results: run_logs/mc_<stamp>/results.jsonl (one verdict per
# seed, see tools/run_summary.py), each case's logs and truth recording in
# run_logs/mc_<stamp>/seed_<n>/, and a short report at the end.

set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
FIRST="${1:-1}"
LAST="${2:-20}"
OUT="$ROOT/run_logs/mc_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
RESULTS="$OUT/results.jsonl"

for seed in $(seq "$FIRST" "$LAST"); do
    printf 'seed %-4s ' "$seed"
    rm -f "$ROOT"/sim/SIM_rpod/RUN_nominal/log_rpod.*   # never summarize a stale recording
    RPOD_SEED="$seed" "$ROOT/tools/closed_loop.sh" RUN_nominal 1100 >"$OUT/closed_loop_$seed.out" 2>&1
    rc=$?
    stamp="$(ls -t "$ROOT"/run_logs/closed_loop_*_sim.log | head -1)"
    stamp="${stamp%_sim.log}"
    mkdir -p "$OUT/seed_$seed"
    mv "$stamp"_*.log "$OUT/seed_$seed/" 2>/dev/null
    cp "$ROOT/sim/SIM_rpod/RUN_nominal/log_rpod.trk" "$ROOT/sim/SIM_rpod/RUN_nominal/log_rpod.header" "$OUT/seed_$seed/" 2>/dev/null
    line="$(python3 "$ROOT/tools/run_summary.py" "$OUT/seed_$seed/$(basename "$stamp")_sim.log" "$OUT/seed_$seed/log_rpod.trk")"
    echo "$line" | python3 -c "import json,sys; d=json.load(sys.stdin); d['auto_go_rc']=$rc; print(json.dumps(d))" >>"$RESULTS"
    tail -1 "$RESULTS" | python3 -c "
import json,sys; d=json.load(sys.stdin)
print(('DOCKED' if d['docked'] else 'NOT DOCKED').ljust(11),
      'contact %.3f m/s %.3f m %.2f deg' % (d.get('contact_speed_mps',float('nan')), d.get('contact_lateral_m',float('nan')), d.get('contact_angle_deg',float('nan'))),
      ' prop %.1f kg' % d.get('prop_used_kg',float('nan')), ' ABORT' if d.get('aborted') else '')"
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
EOF
echo "results: $RESULTS"
