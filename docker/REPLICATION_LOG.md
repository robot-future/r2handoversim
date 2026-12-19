---
venue: IROS
year: 2026
repo: robot-future__r2handoversim
url: https://github.com/robot-future/r2handoversim
commit: 3cb152e
paper: "R2HandoverSim: A Simulation Framework and Benchmark for Robot-to-Human Object Handovers"
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.py
base_image: python:3.11-slim
gpu_required: optional
data: bundled (12 handover traces, 8,000 Table I replay records)
demo: CPU-only, no Isaac Sim; 64 unit tests, offline five-check evaluation of the 12 bundled traces against the recorded Isaac Sim outcomes, proxy IK + RRT-Connect planning on 6 trials, Table I replay-record check
run_command: docker build -t osrr/robot-future__r2handoversim:demo . && docker run --rm --name osrr_r2h --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/robot-future__r2handoversim:demo
result: partial
result_detail: "64 tests OK; offline evaluation of 12 bundled traces matches the recorded Isaac Sim first-failure outcomes 12/12; proxy planner 3/6 (region_agnostic plan, intent_aware goals collide with proxies); 8,000 replay records / 108 Table I cells verified; Isaac Sim replay not run (no GPU, NVIDIA licence, assets not shipped)"
fixes: none needed in upstream code; added a Dockerfile with a non-root demo user and a demo script
image_size: 371 MB
build_minutes: 1
work_minutes: 30
date: "2026-12-19"
---

## Summary

R2HandoverSim is a Python package (NumPy/SciPy) plus an NVIDIA Isaac Sim 5.0 backend
for robot-to-human handover benchmarking (UR5e + Robotiq 2F-85, fixed MANO receiver,
five checks: Stability, Plan, Reach, Affordance, Safe). Everything that does not need
Isaac Sim runs in a small CPU Docker image: the unit tests, the offline evaluation of
the 12 bundled traces, the proxy IK + RRT-Connect planner and the Table I replay-record
audit. The core contribution, the Isaac Sim PhysX replay with the original UR5e USD,
object meshes and MANO hands, could not be run. That is why the result is **partial**.

## Repository

- Python package `src/r2handoversim` (CLI `r2handoversim`), `tests/` (64 unittest cases), `scripts/` (Isaac launcher, smoke test), `docs/` (guides, GitHub Pages showcase, `demo_results.json` with the recorded Isaac Sim outcomes of the bundled traces).
- No Dockerfile, no ROS, no neural networks (the companion method lives in a separate repository).
- Isaac Sim 5.0 is needed for `demo`, `prepare-candidates` and fixed-receiver planning. The original robot USD, object OBJ files and MANO hands are not distributed (THIRD_PARTY.md).

## Steps

1. Read README, docs/validation.md, docs/workflows.md, cli.py and the CI workflow. The CI already defines a CPU path (unit tests + `scripts/release_smoke.py`).
2. Probe in `python:3.11-slim` (`--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`): `pip install .[planning,assets]`, 64 tests OK, `evaluate --object all --variant all` gave 12 outcomes, `paper-replay` gave 8,000 records / 108 cells verified. `plan` on `hammer_intent_aware` returned `Planning failed: search_or_collision_failure` (exit 2).
3. Planner probe over seeds 0-2: all three `region_agnostic` trials plan successfully (8 IK solutions, 49-frame path). All three `intent_aware` trials fail. All 8 IK goal configurations of `intent_aware` are in collision with the release box proxies, and so is the bundled authored final configuration. The proxy planner reports this honestly as a failure. The documented intent-aware/fixed-receiver path plans in Isaac Sim instead (`isaacsim_physx_rrt_connect`), so this is a limit of the proxy planner, not a crash.
4. Wrote `Dockerfile` (python:3.11-slim, `pip install .[planning,assets]`, non-root user `demo`), `.dockerignore` (excludes `.git`, media) and `docker/run_demo.py` (subprocess calls only; outputs go to a `tempfile` directory or `$DEMO_OUTPUT`). Build took about 1 minute and needed no compilation, so the `-j3` limit did not apply. All runs used `--cpus=3`.
5. Ran the demo as the image's non-root user, and also with `--user $(id -u):$(id -g)` plus a `/out` volume. Both printed PASS. pyflakes is clean; bandit reports only 2 Low notices (subprocess import/use).

## Result

```
Ran 64 tests in 35.442s
OK
[demo]   hammer_intent_aware              offline=success     isaac=success     match
[demo]   hammer_region_agnostic           offline=success     isaac=success     match
[demo]   hammer_execution_deviation       offline=safe        isaac=safe        match
[demo]   hammer_missed_delivery           offline=reach       isaac=reach       match
[demo]   screwdriver_intent_aware         offline=success     isaac=success     match
[demo]   screwdriver_region_agnostic      offline=affordance  isaac=affordance  match
[demo]   screwdriver_execution_deviation  offline=safe        isaac=safe        match
[demo]   screwdriver_missed_delivery      offline=reach       isaac=reach       match
[demo]   bottle_intent_aware              offline=success     isaac=success     match
[demo]   bottle_region_agnostic           offline=success     isaac=success     match
[demo]   bottle_execution_deviation       offline=safe        isaac=safe        match
[demo]   bottle_missed_delivery           offline=reach       isaac=reach       match
[demo] offline vs recorded Isaac Sim outcomes: 12/12 match
[demo]   hammer_intent_aware: planning failed (search_or_collision_failure), IK solutions 8, 1 frames, exit 2
[demo]   hammer_region_agnostic: planning succeeded (ok), IK solutions 8, 49 frames, exit 0
[demo]   screwdriver_intent_aware: planning failed (search_or_collision_failure), IK solutions 8, 1 frames, exit 2
[demo]   screwdriver_region_agnostic: planning succeeded (ok), IK solutions 8, 49 frames, exit 0
[demo]   bottle_intent_aware: planning failed (search_or_collision_failure), IK solutions 8, 1 frames, exit 2
[demo]   bottle_region_agnostic: planning succeeded (ok), IK solutions 8, 49 frames, exit 0
hammer_region_agnostic: success (offline geometry)
[demo] planned trajectories found: 3/6
Replay: 8000 records, 108 Table I cells verified: /tmp/r2h-demo-.../paper_replay
S1_m4_0000: success (offline geometry)
[demo] RESULT: PASS
```

The demo takes about 1.5 minutes on 3 CPUs.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/robot-future__r2handoversim.git
cd robot-future__r2handoversim
docker build -t osrr/robot-future__r2handoversim:demo .
docker run --rm --name osrr_r2h --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/robot-future__r2handoversim:demo
# keep outputs (results.json, report.html, planned trials, replay records):
mkdir -p out && docker run --rm --name osrr_r2h --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
  -e DEMO_OUTPUT=/out -v "$PWD/out:/out" --user "$(id -u):$(id -g)" osrr/robot-future__r2handoversim:demo
```

## Limitations / notes

- Isaac Sim 5.0 was not run. The host GPU was unavailable during this session (nvidia-smi: "No devices were found"), and Isaac Sim needs an RTX GPU and an NVIDIA licence acceptance anyway. So there was no PhysX contact replay, no video/USD export, no `verify-output`, and no rerun of Table I/II from the simulator.
- The original UR5e/Robotiq USD, object meshes and MANO hands are not shipped and were not obtained (licence/registration). `from-assets`, `prepare-candidates`, `sample-receivers` and `from-experiment` therefore could not be exercised; they also need the companion method's outputs.
- The offline evaluation uses proxy geometry. Its first-failure labels agree 12/12 with the recorded Isaac Sim results, but PhysX contact-frame counts (15/13/15 for the execution-deviation traces, `docs/validation.md`) are a simulator output and were not reproduced.
- `paper-replay` checks that the bundled reconstructed reference records are consistent with the 108 Table I cells. It is an audit of the shipped records, not an independent rerun of the benchmark.
- The release proxy planner cannot plan the `intent_aware` fixtures: every IK goal collides with the box proxies. This matches the documentation, which says fixed-receiver scenes are planned in Isaac Sim (`docs/fixed_receivers.md`: "Fixed-world scene conversion defers planning to Isaac Sim"; README, "The handover protocol").

## Reviewer note (2026-12-19)
Verified against the run log: `Ran 64 tests`, `offline vs recorded Isaac Sim outcomes: 12/12 match`, `planned trajectories found: 3/6`, `8000 records, 108 Table I cells verified` and `[demo] RESULT: PASS`. Partial stands: the framework's offline evaluation checks and the proxy planner ran and agree with the authors' recorded Isaac Sim outcomes, but the Isaac Sim PhysX replay (the paper's core simulation) was not run (no GPU, NVIDIA licence, assets not shipped). The 108-cell Table I check only verifies the shipped reference records; it is not a rerun of the benchmark.
