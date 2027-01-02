# Deck250 compact scaling experiment — agent setup guide

**Your job as an agent:** set up this repository on the workstation and give the user the exact command to run.
**Do not start the experiment yourself.** The user types and runs the command.

## What the experiment is

The compact Deck250 series in `Deck250_Compact/` has 9 cases. Case *n* has *n* bays of 10 members each, so 10 to 90 components. The bays are added in the order shown in `Deck250_Compact/README.md`, and `Cases.csv` lists every case. Each case is planned with the adaptive scheduler (`--planning adaptive`), with a window of 3. In each solve, the task planner chooses the order of up to 3 eligible members of the same class. Each case runs **100 seeds (0–99)** by default, like the earlier `run_100_experiments.py` campaigns. `--seeds 0-49` restricts it to a seed range. The task planner defaults to **ff-astar2** (`--task-planner`).

The protocol is fixed inside `run_scaling.py`; don't change it:

| Setting | Value |
|---|---|
| Planning | `--planning adaptive --adaptive-window 3` |
| Budget | `--max-time 90` (30 s per member and solve on the first try, 90 s in a stall sweep) |
| Planners | `ff-astar2` task planner (default; `--task-planner` also accepts ff-lazy, ff-eager, cea-wastar2, dijkstra), `birrt` base planner, PDDLStream `adaptive` |
| Sampling | ik-cap 1, touch-cap 3, poses 3, skeletons 4, sample-ratio 3.0 |
| Other | mppi off, clutter 0, scale 1, `OMP_NUM_THREADS=1`, `OPENBLAS_NUM_THREADS=1`, `PYTHONHASHSEED=<seed>` |
| Trial time limit | members × 110 s + 120 s (runner default, e.g. 10,020 s for 90 members) |

Cases run **one at a time** on a workstation so their timings stay comparable. Don't run two campaigns at once on one machine.

## 1. Get the code

Use the `adaptive-window` branch of `Jee-K/IFC-TAMP`.

```bash
# New clone
git clone -b adaptive-window https://github.com/Jee-K/IFC-TAMP.git ~/IFC-TAMP
cd ~/IFC-TAMP

# Or an existing clone: don't overwrite the user's work. Check `git status` first.
git fetch origin adaptive-window
git switch adaptive-window          # or: git worktree add ../IFC-TAMP-scaling origin/adaptive-window
git pull --ff-only
```

Write down `git rev-parse HEAD`. Every workstation in the study should be on the **same commit**. If `git status` shows local changes to tracked files, stop and ask the user. The runner freezes the working tree, so local edits would end up in the results.

## 2. Environment

Python 3.11 with the repository requirements. Use an existing environment if it already has them, for example the conda env `decontamp` on the original workstation. Otherwise create an isolated one. **Don't upgrade a shared environment in place.**

```bash
conda create -n ifc-tamp python=3.11 -y && conda activate ifc-tamp
python -m pip install -r requirements.txt
```

You also need `cmake`, `make` and `g++` for Fast Downward.

```bash
python downward/build.py release -j2
```

## 3. Check the setup (safe; no planning)

Run these from the repository root with the environment active.

```bash
python examples/pybullet/tamp/test_adaptive_stages.py
python experiments/bay10/test_check_adaptive.py
python experiments/scaling/run_scaling.py --cases all --dry-run
```

- Both test scripts should print `OK`: 9 tests and 3 tests.
- The dry run checks Python, modules and the Fast Downward build. It prints one runner command per case without running anything.
- Fix any `[WARN]` lines before going on.

## 4. Give the user the command

The user splits the cases across workstations. `--cases` accepts `all`, `5`, `1-4`, `1,2,3,4` or mixtures like `1-3,7`. For example:

```bash
# Workstation A
conda activate <env> && cd <repo> && python experiments/scaling/run_scaling.py --cases 1-4 --seeds 0-49 --task-planner ff-astar2

# Workstation B
conda activate <env> && cd <repo> && python experiments/scaling/run_scaling.py --cases 5-9 --seeds 0-49 --task-planner ff-astar2
```

Fill in the real environment name and repository path. Suggest running it inside `tmux` or `screen`, because campaigns take days.

**Run time.** One 90-member trial took about 1.5 h on the original workstation with window 1. Time grows with case size, so `--cases 5-9` is much heavier than `1-4`. For a better balance, the seed range can also be split across machines. Each machine then uses its own fixed seeds and writes to its own hostname folder:

```bash
python experiments/scaling/run_scaling.py --cases 9 --seeds 0-24    # machine C
python experiments/scaling/run_scaling.py --cases 9 --seeds 25-49   # machine D
```

**Earlier example scenes under the same protocol.** `--cases corner,floor8` runs `scenes/corner_2_7col.json` and `scenes/floor8_supports.json` with exactly the same settings, seeds and window. `floor8_supports.json` is `floor8.json` plus its 12 detected contacts; the original file is unchanged. These cases can be mixed with deck cases, e.g. `--cases 1-4,corner,floor8`. Two things differ for them:
- These scenes include **side contacts**. The adaptive scheduler orders a side contact between two groups by the authored group order, earlier group first. Within one group, a side contact is a joint to release with no order. Only *touching* members wait, so the order differs from `--staged`, where a whole later group waits for the whole earlier group.
- `verify` runs only the replay audit for them. `check_adaptive.py` is specific to decks of 10-member bays.

**Resuming.** If a run stops, the user reruns **the same command**. Finished trials are skipped (the runner's `--resume`). A case started with a different `--task-planner`, `--window` or seed range is refused, so mixed protocols don't end up in one folder.

## 5. Where the results go

```
~/ifc-tamp-scaling-runs/<config name>/<hostname>/   e.g. ff-astar2_adaptive_max90_window3_seeds0-49/
  host.json            CPU, cores, Python, commit, branch, dirty flag
  scaling_runs.csv     all finished trials of all cases on this host, with case/bays/components columns
  caseNN_<C>C/         one run_100_experiments campaign per case
    config.json        frozen settings (incl. adaptive_window), input hashes
    code/              frozen code snapshot used for every trial (~200 MB)
    runs.csv, summary.json
    trials/custom_birrt_seedNNNNNN/attempt_01/{console.log, log/...}
```

- The config folder name is `<task planner>_<algorithm>_max<max time>_window<k>_seeds<first>-<last>`, so different configurations never share a folder. `verify` needs the same `--task-planner`, `--window` and `--seeds` as the run, so it finds the same folder.
- `--output-root DIR` changes the root. It has to be outside the repository.
- `status` in `runs.csv`: `success`, `fail` (stalled or no plan) or `timeout` are experimental outcomes. `error` means a crash or a rejected execution, so look at its `console.log`.

## 6. Checking successful plans (optional, after or between campaigns; no planning)

```bash
python experiments/scaling/run_scaling.py verify --cases 1-4
```

For every successful trial this:
- runs the headless replay audit (`replay_plan.py --headless --audit`) with that case's frozen code;
- runs the independent checker `check_adaptive.py`, which checks support order, unique releases, plate slots, and agreement between the attempt record and the plan.

It writes `caseNN_*/verify.csv`. A large plan can take tens of minutes to audit. Treat a success as verified only when `audit_valid` and `checker_ok` are both true and `complete` is true.

## Reporting

When the user asks for results, report for each case:
- successes out of 100, and the failure types;
- median and spread of `runtime` and `wall_seconds` for successful trials;
- verification status.

Also give each host's CPU (`host.json`). Workstations differ in speed and the budgets are wall-clock, so compare times across hosts only with that in mind. Mark any host whose commit differs or whose `dirty` flag is true.
