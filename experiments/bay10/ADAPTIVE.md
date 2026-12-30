# Adaptive three-class deck experiment

Start from the root of Jee-K/IFC-TAMP in an environment with the repository requirements and the Fast Downward release build. For a separate checkout of the experiment branch, run the following from an existing clone.

```bash
git fetch origin experiment/grid90-test
git worktree add --detach ../IFC-TAMP-adaptive origin/experiment/grid90-test
cd ../IFC-TAMP-adaptive
```

For a new branch based on local main, use the following from the original checkout instead. This applies only the relevant files relative to the original tested main commit. Review any conflicts if local development diverged. No workflow files are needed locally.

```bash
git fetch origin experiment/grid90-test
git worktree add -b local/adaptive-deck ../IFC-TAMP-adaptive-local main
cd ../IFC-TAMP-adaptive-local
git diff b591da4e8ce447cd0db65b70d33890af4a57ef46 origin/experiment/grid90-test -- \
  examples/pybullet/tamp/{adaptive_stages.py,test_adaptive_stages.py,planner.py,planning/problem.py,run_100_experiments.py} \
  examples/pybullet/utils/pybullet_tools/pr2_primitives.py \
  experiments/bay10/{ADAPTIVE.md,adaptive_seed17.csv,Deck250_layer.json,Deck250_layer.ifc,check_adaptive.py,test_check_adaptive.py} \
  | git apply --3way --index
git diff --cached --stat
```

## Reproduce seed 17

Use Python 3.11 with the repository's dependencies. Build Fast Downward once in a new checkout.

```bash
python -m pip install -r requirements.txt
python downward/build.py release -j2
python examples/pybullet/tamp/test_adaptive_stages.py
python experiments/bay10/test_check_adaptive.py
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONHASHSEED=17
export EXP_RATIO=3.0 EXP_TOUCH_CAP=3 EXP_IK_CAP=1 EXP_SKELETONS=4 EXP_POSES=3
export BIM_TAMP_LOG_DIR="$(mktemp -d)"
echo "$BIM_TAMP_LOG_DIR"
python -u examples/pybullet/tamp/planner.py --batch \
  --scene "$PWD/experiments/bay10/Deck250_layer.json" \
  --adaptive-stages --seed 17 --max-time 90 --mppi off \
  --task-planner ff-lazy --base-planner birrt
```

Use the JSON file to retain the directed support graph. The equivalent IFC is for inspection. Both describe nine identical bays with 250 mm posts and a top elevation of 310 mm. The three groups are grp_0 (36 joists), grp_1 (18 beams) and grp_2 (36 columns). These translate to three drop-off plates. No group encodes an end bay or a target joist.

To use the campaign runner, select `--planning adaptive --sample-ratio 3.0` and specify the scene, seed and budgets explicitly. The independent PDDLStream search option `--algorithm adaptive` alone does not enable this scheduler. To compare strict ordering on the same scene, replace `--adaptive-stages` with `--staged` and give the larger per-group problem an appropriate time budget.

## Collision checks

The adaptive solver omits noncolliding connection markers from its search view. During base search only, a conservative XY bounding-box test skips static boxes farther than the padded robot and payload bounds. It recomputes those bounds on each path sample. The returned base path still goes through the original dense collision certification. The execution check operates on the complete problem, and a separate replay audit checks the saved trajectories.

## Read the result

The scheduler rejects inconsistent support contacts before planning. Every supporting member must wait until all members directly above it are removed. A candidate solve makes only one member movable. Other members remain collision obstacles, including objects on their plates. The planner handles current incident disconnects, pickup, transport and placement. Each accepted solution must pass the repository's execution checks. One continuous PyBullet world and a separate slot count per class are maintained throughout.

The scheduler starts at the perimeter and uses distance from the last placement's original member position to break ties within a class. It revisits class priority after each success. A failed candidate is deferred until a removal within 1.25 m of its original XY position or a stalled sweep. The initial solve uses up to 30 seconds of planner budget per member. One full-budget sweep follows a stalled sweep. These are sampling heuristics, with no global backtracking or proof of infeasibility. A single stream call can overrun its budget. This implementation supports complete single-copy JSON scenes with vertical support contacts. It does not certify load-bearing stability.

The *adaptive.jsonl file contains starts, no-plan outcomes, rejected execution attempts and successful placements. The *checked.json file contains the last successfully executed prefix. A complete result requires 90 distinct placements and 108 unique releases. Look for a failed attempt, a completed lower-priority placement, then a successful retry of the same part. A sequence of mixed classes alone cannot establish that any specific removal was necessary.

## Audit a downloaded run

Extract the GitHub Actions artifact into a directory named diagnostic. Run from the repository root.

```bash
( cd diagnostic && python ../examples/pybullet/tamp/replay_plan.py plan.json --headless --audit --report audit.json )
python experiments/bay10/check_adaptive.py diagnostic
```

The second command independently checks the recorded sequence, local dependencies, unique releases, slot order and agreement with the placement trace. It reports recovered parts and the four center joists. For a timed-out trial, inspect the complete flag separately from the validity of the replayed prefix.

## Observed seed 17 sequence

The [recorded run](https://github.com/Jee-K/IFC-TAMP/actions/runs/52707356225) used commit b3e62bb732a9f35929292b05b6cea2690233eb44. See [adaptive_seed17.csv](adaptive_seed17.csv) for all placements. The scheduler never reads that file. The solver recorded 3,426.069 seconds, 141 candidate searches, 51 no-plan outcomes, 90 successful execution checks, 108 disconnects and 288 base moves. Headless replay reported 307,241 samples and an empty failure count. The separate dependency checker also passed.

| Removal numbers | What was placed |
|---|---|
| 1–32 | All joists outside the center bay |
| 33–48 | All beams outside the center bay |
| 49–56 | Eight columns on the west side |
| 57 | J_MC_0 |
| 58 | C_MW_N1 |
| 59–61 | J_MC_1, J_MC_2, J_MC_3 |
| 62–64 | B_MC_N, C_MC_N1, B_MC_S |
| 65–90 | Remaining columns |

J_MC_2 returned no plan at the state preceding removal 58. The solver then placed C_MW_N1 and J_MC_1 before placing J_MC_2. The four center joists and B_MC_S each had at least one no-plan outcome before a successful retry following a lower-priority removal. This is one observed sequence under sampling budgets. A controlled study would need to hold the robot state and sampling conditions fixed when comparing obstacle configurations to attribute the improvement to a particular removal.

The original workflow shows a failed solve step because Python exited with code 120 after printing batch success. Its stderr logger pointed to a closed log file during shutdown. The [follow-up run](https://github.com/Jee-K/IFC-TAMP/actions/runs/52719917387) tested the corrected logger under Python 3.11, ran eight policy and validation tests, and verified every CSV row against the original run's plan, trace and replay report. This follow-up reused the recorded trajectories. It did not perform another stochastic solve.
