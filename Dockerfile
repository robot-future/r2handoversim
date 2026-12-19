# CPU-only, headless demo image for R2HandoverSim (IROS 2026).
#
# Isaac Sim 5.0 (needed for the PhysX/RTX replay, `r2handoversim demo`) is NOT
# included: it requires an NVIDIA RTX GPU and an NVIDIA licence acceptance.
# This image runs everything in the package that does not need Kit:
#   1. the repository's unit tests (python -m unittest discover -s tests);
#   2. offline evaluation of the 12 bundled handover traces (Stability, Plan,
#      Reach, Affordance, Safe; first-failure order), compared with the
#      Isaac Sim results recorded in docs/demo_results.json;
#   3. the release proxy planner (numerical full-pose IK + RRT-Connect) on the
#      bundled trials, followed by offline evaluation of the planned trials;
#   4. `paper-replay`: export and consistency check of the 8,000 bundled
#      Table I reference records (108 cells).
# It prints `[demo] RESULT: PASS|FAIL` and exits with 0|1.
#
# Build (from the repository root):
#   docker build -t osrr/robot-future__r2handoversim:demo .
# Run (about 1 minute on 3 CPUs):
#   docker run --rm --name osrr_r2h --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     osrr/robot-future__r2handoversim:demo
# Keep the outputs (results.json, report.html, planned trials, replay records):
#   mkdir -p out && docker run --rm --name osrr_r2h --cpus=3 \
#     -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_OUTPUT=/out \
#     -v "$PWD/out:/out" --user "$(id -u):$(id -g)" osrr/robot-future__r2handoversim:demo
# Options: -e DEMO_SEED=0 (planner seed), -e DEMO_ITERATIONS=600 (RRT iterations).
FROM python:3.11-slim

ENV PYTHONDONTWRITEBYTECODE=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1

WORKDIR /opt/r2handoversim
COPY pyproject.toml README.md LICENSE THIRD_PARTY.md MANIFEST.in ./
COPY src ./src
COPY tests ./tests
COPY configs ./configs
COPY scripts ./scripts
COPY docs/demo_results.json ./docs/demo_results.json
COPY docker ./docker

RUN python -m pip install ".[planning,assets]" \
 && useradd --create-home --uid 1000 demo

USER demo
CMD ["python", "/opt/r2handoversim/docker/run_demo.py"]
