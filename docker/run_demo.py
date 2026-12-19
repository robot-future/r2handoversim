"""Headless CPU demo for R2HandoverSim (no Isaac Sim).

Runs the unit tests, evaluates the 12 bundled handover traces offline and
compares them with the recorded Isaac Sim results, plans the bundled trials
with the proxy IK + RRT-Connect planner, and checks the Table I replay records.
Prints ``[demo] RESULT: PASS`` or ``[demo] RESULT: FAIL``.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent.parent
CHECKS = ["stability", "plan", "reach", "affordance", "safe"]


def run(cmd, cwd, check=True):
    print("[demo] $ " + " ".join(map(str, cmd)), flush=True)
    proc = subprocess.run([str(c) for c in cmd], cwd=cwd, check=False)
    if check and proc.returncode != 0:
        raise RuntimeError(f"command failed with exit code {proc.returncode}")
    return proc.returncode


def cli(*args, cwd, check=True):
    return run([sys.executable, "-m", "r2handoversim", *args], cwd, check)


def main():
    seed = int(os.environ.get("DEMO_SEED", "0"))
    iterations = int(os.environ.get("DEMO_ITERATIONS", "600"))
    out_env = os.environ.get("DEMO_OUTPUT")
    tmp = None
    if out_env:
        out = Path(out_env)
        out.mkdir(parents=True, exist_ok=True)
    else:
        tmp = tempfile.TemporaryDirectory(prefix="r2h-demo-")
        out = Path(tmp.name)
    ok = True

    print("[demo] 1/4 unit tests", flush=True)
    if run([sys.executable, "-m", "unittest", "discover", "-s", "tests"], ROOT, check=False) != 0:
        ok = False
        print("[demo] unit tests FAILED")

    print("[demo] 2/4 offline evaluation of the 12 bundled traces", flush=True)
    cli("evaluate", "--object", "all", "--variant", "all", "--output", out / "offline", cwd=out)
    rows = {r["trial_id"]: r for r in json.loads((out / "offline/results.json").read_text())}
    reference = json.loads((ROOT / "docs/demo_results.json").read_text())
    matches = 0
    for ref in reference:
        got = rows.get(ref["trial_id"])
        same = got is not None and got["first_failure"] == ref["first_failure"] and all(
            bool(got["metrics"].get(k)) == bool(ref["metrics"][k]) for k in CHECKS)
        matches += same
        print(f"[demo]   {ref['trial_id']:32s} offline={(got or {}).get('first_failure') or 'success':11s} "
              f"isaac={ref['first_failure'] or 'success':11s} {'match' if same else 'MISMATCH'}")
    print(f"[demo] offline vs recorded Isaac Sim outcomes: {matches}/{len(reference)} match")
    ok &= matches == len(reference) == len(rows)

    print(f"[demo] 3/4 proxy planner (full-pose IK + RRT-Connect, seed {seed}, {iterations} iterations)", flush=True)
    from r2handoversim.demos import NAMES, VARIANTS, load_demo
    planned_ok = 0
    variants = [v for v in VARIANTS if v in ("intent_aware", "region_agnostic")]
    for name in NAMES:
        for variant in variants:
            src = out / "planned" / f"{name}_{variant}_input.json"
            dst = out / "planned" / f"{name}_{variant}.json"
            src.parent.mkdir(parents=True, exist_ok=True)
            src.write_text(json.dumps(load_demo(name, variant)))
            code = cli("plan", "--trial", src, "--seed", str(seed), "--iterations", str(iterations),
                       "--output", dst, cwd=out, check=False)
            trial = json.loads(dst.read_text())
            status = trial["planning"]["status"]
            planned_ok += status == "succeeded"
            print(f"[demo]   {name}_{variant}: planning {status} ({trial['planning']['reason'] or 'ok'}), "
                  f"IK solutions {trial['planning']['ik_solutions']}, {len(trial['executed_joints'])} frames, exit {code}")
    cli("evaluate", "--trial", out / "planned" / "hammer_region_agnostic.json", "--output", out / "planned_eval", cwd=out)
    print(f"[demo] planned trajectories found: {planned_ok}/{len(NAMES) * len(variants)}")
    ok &= planned_ok > 0

    print("[demo] 4/4 Table I replay records", flush=True)
    cli("paper-replay", "--output", out / "paper_replay", cwd=out)
    cli("replay-trial", "--record", "S1_m4_0000", "--output", out / "replay_trial.json", cwd=out)
    cli("evaluate", "--trial", out / "replay_trial.json", "--output", out / "replay_eval", cwd=out)

    print(f"[demo] outputs: {out}")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}", flush=True)
    if tmp is not None:
        tmp.cleanup()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
