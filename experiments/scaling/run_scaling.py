#!/usr/bin/env python3
"""Deck250 compact scaling campaign: 1 to 9 bays (10 to 90 components), 100 seeds per case by default.

Each selected case is one run_100_experiments.py campaign (frozen code snapshot,
fixed seeds, per-trial timeout, runs.csv/summary.json). Cases run one after another
so timings stay comparable. Re-running the same command resumes unfinished cases.

Examples (from the repository root, environment active):
    python experiments/scaling/run_scaling.py --cases 1-4 --dry-run
    python experiments/scaling/run_scaling.py --cases 1,2,3,4 --seeds 0-49
    python experiments/scaling/run_scaling.py --cases 5-9 --seeds 0-49
    python experiments/scaling/run_scaling.py verify --cases 1-4   # audit successful trials
The task planner defaults to ff-astar2 (--task-planner). Results are saved under a folder
named after the configuration, e.g.
    ~/ifc-tamp-scaling-runs/ff-astar2_adaptive_max90_window3_seeds0-49/<hostname>/case01_10C

See experiments/scaling/SCALING.md.
"""
import argparse
import csv
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SCENES = HERE / 'Deck250_Compact'
RUNNER = REPO / 'examples/pybullet/tamp/run_100_experiments.py'
# Earlier example scenes, run under the identical protocol for comparison.
# floor8_supports.json is floor8.json plus its 12 detected (side) contacts.
EXTRA = {'corner': dict(json=REPO / 'examples/pybullet/tamp/scenes/corner_2_7col.json', components='11', bays='-'),
         'floor8': dict(json=REPO / 'examples/pybullet/tamp/scenes/floor8_supports.json', components='8', bays='-')}

# Fixed protocol. The task planner (--task-planner, default ff-astar2), seeds and window are flags.
TASK_PLANNERS = ('ff-astar2', 'ff-lazy', 'ff-eager', 'cea-wastar2', 'dijkstra')
PROTOCOL = ['--planning', 'adaptive', '--max-time', '90',
            '--base-planners', 'birrt', '--algorithm', 'adaptive', '--mppi', 'off',
            '--clutter', '0', '--scale', '1', '--ik-cap', '1', '--touch-cap', '3',
            '--poses', '3', '--skeletons', '4', '--sample-ratio', '3.0']


def parse_cases(text):
    """'all', '3', '1,2,3,4', '5-9', mixtures such as '1-3,7', plus 'corner' and 'floor8'."""
    if text.strip().lower() == 'all':
        return list(range(1, 10))
    cases, named = set(), []
    for token in text.split(','):
        token = token.strip().lower()
        if not token:
            continue
        if token in EXTRA:
            named.append(token)
        elif '-' in token:
            lo, hi = (int(v) for v in token.split('-', 1))
            cases.update(range(min(lo, hi), max(lo, hi) + 1))
        else:
            cases.add(int(token))
    if not (cases or named) or not all(1 <= c <= 9 for c in cases):
        raise SystemExit("--cases must select 1-9 and/or corner, floor8, e.g. 1-4 or corner,floor8")
    return sorted(cases) + sorted(set(named))


def case_table():
    with (SCENES / 'Cases.csv').open() as f:
        table = {int(r['case']): dict(r, json=str(SCENES / r['json'])) for r in csv.DictReader(f)}
    table.update({k: dict(v, json=str(v['json'])) for k, v in EXTRA.items()})
    return table


def git(*args):
    return subprocess.run(['git', '-C', str(REPO)] + list(args), capture_output=True, text=True).stdout.strip()


def host_info():
    cpu = ''
    try:
        cpu = next((l.split(':', 1)[1].strip() for l in open('/proc/cpuinfo') if l.startswith('model name')), '')
    except OSError:
        pass
    return dict(host=socket.gethostname(), cpu=cpu, cores=os.cpu_count(), python=platform.python_version(),
                commit=git('rev-parse', 'HEAD'), branch=git('rev-parse', '--abbrev-ref', 'HEAD'),
                dirty=bool(git('status', '--porcelain', '--untracked-files=no')))


def case_dir(root, case, row):
    if isinstance(case, str):
        return root / 'case_{}_{}C'.format(case, row['components'])
    return root / 'case{:02d}_{}C'.format(case, row['components'])


def preflight(args):
    problems = []
    if sys.version_info[:2] != (3, 11):
        problems.append('Python {} found; the protocol uses 3.11'.format(platform.python_version()))
    for mod in ('numpy', 'scipy', 'pybullet', 'ifcopenshell'):
        try:
            __import__(mod)
        except ImportError:
            problems.append('missing Python module: ' + mod)
    if not (REPO / 'downward/builds/release/bin').is_dir():
        problems.append('Fast Downward not built: run  python downward/build.py release -j2')
    if problems and not args.dry_run:
        raise SystemExit('Setup incomplete:\n  ' + '\n  '.join(problems))
    for p in problems:
        print('[WARN]', p)


def run(args):
    preflight(args)
    table = case_table()
    cases = parse_cases(args.cases)
    info = host_info()
    root = output_root(args) / info['host']
    if root == REPO or REPO in root.parents:
        raise SystemExit('--output-root must be outside the repository')
    if info['dirty']:
        print('[WARN] Tracked files have uncommitted changes; the frozen snapshot will include them.')
    env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    print('[SCALING] host={host} cpu="{cpu}" cores={cores} commit={commit} branch={branch}'.format(**info))
    print('[SCALING] cases={} seeds={}..{} task_planner={} window={} output={}'.format(
        cases, args.seed_start, args.seed_start + args.runs - 1, args.task_planner, args.window, root))
    for case in cases:
        row = table[case]
        scene = Path(row['json'])
        out = case_dir(root, case, row)
        if (out / 'config.json').exists():
            command = [sys.executable, str(RUNNER), '--resume', str(out)]
            saved = json.loads((out / 'config.json').read_text())
            started = (saved['task_planner'], saved.get('adaptive_window', 1), saved['runs'], saved['seed_start'])
            if started != (args.task_planner, args.window, args.runs, args.seed_start):
                raise SystemExit('{} was started with task_planner={} window={} runs={} seed_start={}; '
                                 'use matching flags or a new --output-root'.format(out, *started))
        else:
            command = [sys.executable, str(RUNNER), '--scene', str(scene), '--runs', str(args.runs),
                       '--seed-start', str(args.seed_start), '--adaptive-window', str(args.window),
                       '--task-planner', args.task_planner, '--output', str(out)] + PROTOCOL
        print('\n[CASE {}] {} bays, {} components -> {}'.format(case, row['bays'], row['components'], out), flush=True)
        if args.dry_run:
            print('  ' + ' '.join(command))
            continue
        root.mkdir(parents=True, exist_ok=True)
        (root / 'host.json').write_text(json.dumps(info, indent=2) + '\n')
        result = subprocess.run(command, cwd=REPO, env=env)
        if result.returncode:
            raise SystemExit('[CASE {}] runner exited with {}; rerun the same command to resume'.format(case, result.returncode))
        collect(root, table)
    if not args.dry_run:
        print('\n[SCALING DONE] combined table: {}'.format(root / 'scaling_runs.csv'))


def config_name(args):
    """Folder name for one configuration, e.g. ff-astar2_adaptive_max90_window3_seeds0-49."""
    max_time = PROTOCOL[PROTOCOL.index('--max-time') + 1]
    algorithm = PROTOCOL[PROTOCOL.index('--algorithm') + 1]
    return '{}_{}_max{}_window{}_seeds{}-{}'.format(
        args.task_planner, algorithm, max_time, args.window, args.seed_start, args.seed_start + args.runs - 1)


def output_root(args):
    return Path(args.output_root).expanduser().resolve() / config_name(args)


def parse_seeds(text):
    """'0-49' or '7' -> (seed_start, runs). Seeds must be one contiguous range."""
    lo, _, hi = text.strip().partition('-')
    lo, hi = int(lo), int(hi or lo)
    if lo < 0 or hi < lo:
        raise SystemExit("--seeds must be a range like 0-49")
    return lo, hi - lo + 1


def collect(root, table):
    """Merge each case's runs.csv into one table with case/bay/component columns."""
    rows, fields = [], ['case', 'bays', 'components']
    for case, row in sorted(table.items(), key=lambda kv: (isinstance(kv[0], str), str(kv[0]).zfill(2))):
        path = case_dir(root, case, row) / 'runs.csv'
        if not path.exists():
            continue
        with path.open() as f:
            reader = csv.DictReader(f)
            for r in reader:
                fields += [k for k in r if k not in fields]
                rows.append(dict(case=case, bays=row['bays'], components=row['components'], **r))
    with (root / 'scaling_runs.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def verify(args):
    """Headless replay audit + independent checker for every successful trial (no planning)."""
    table = case_table()
    info = host_info()
    root = output_root(args) / info['host']
    env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    for case in parse_cases(args.cases):
        out = case_dir(root, case, table[case])
        if not (out / 'runs.csv').exists():
            print('[VERIFY {}] no runs.csv in {}'.format(case, out))
            continue
        code = out / 'code'   # the frozen snapshot that produced the plans
        results = []
        with (out / 'runs.csv').open() as f:
            trials = [r for r in csv.DictReader(f) if r['status'] == 'success']
        for r in trials:
            diag = Path(r['console_log']).parent / 'diagnostic'
            report = diag / 'audit.json'
            if not report.exists():
                diag.mkdir(exist_ok=True)
                plan = json.loads(Path(r['plan_json']).read_text())
                shutil.copy2(plan['metadata']['scene_file'], diag / 'scene.json')
                plan['metadata'].update(scene_file='scene.json', ifc_file=None)
                (diag / 'plan.json').write_text(json.dumps(plan, separators=(',', ':')))
                for trace in Path(r['plan_json']).parent.glob('*_adaptive.jsonl'):
                    shutil.copy2(trace, diag / trace.name)
                with (diag / 'replay.log').open('w') as log:
                    subprocess.run([sys.executable, str(code / 'examples/pybullet/tamp/replay_plan.py'), 'plan.json',
                                    '--headless', '--audit', '--report', 'audit.json'],
                                   cwd=diag, env=env, stdout=log, stderr=subprocess.STDOUT)
            audit = json.loads(report.read_text()) if report.exists() else {}
            if isinstance(case, str):
                # check_adaptive.py only understands 10-member deck bays; rely on the audit here.
                check = subprocess.CompletedProcess([], 0, '{}', '')
                verdict = dict(complete=None)
            else:
                check = subprocess.run([sys.executable, str(code / 'experiments/bay10/check_adaptive.py'), str(diag)],
                                       capture_output=True, text=True)
                verdict = json.loads(check.stdout) if check.returncode == 0 else {}
            results.append(dict(case=case, seed=r['seed'], audit_valid=audit.get('valid'),
                                audit_failures=json.dumps(audit.get('failure_counts')),
                                samples=audit.get('samples'), checker_ok=check.returncode == 0,
                                checker_error=check.stderr.strip().splitlines()[-1] if check.returncode else '',
                                complete=verdict.get('complete'), placed=verdict.get('placed'),
                                releases=verdict.get('releases'), diagnostic=str(diag)))
            print('[VERIFY {}] seed {} audit_valid={} checker_ok={} complete={}'.format(
                case, r['seed'], audit.get('valid'), check.returncode == 0, verdict.get('complete')), flush=True)
        if results:
            with (out / 'verify.csv').open('w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=list(results[0]))
                writer.writeheader()
                writer.writerows(results)
        print('[VERIFY {}] {} successful trials checked -> {}'.format(case, len(results), out / 'verify.csv'))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('action', nargs='?', choices=['run', 'verify'], default='run')
    p.add_argument('--cases', required=True, help="Cases 1-9 (bays): 'all', '1-4', '1,2,3,4', '5-9', '1-3,7'; "
                   "earlier scenes 'corner', 'floor8' (same protocol)")
    p.add_argument('--seeds', help="Seed range per case, e.g. 0-49 (overrides --runs/--seed-start)")
    p.add_argument('--runs', type=int, default=100, help='Seeds per case (default 100)')
    p.add_argument('--seed-start', type=int, default=0, help='First seed (default 0, i.e. seeds 0-99)')
    p.add_argument('--task-planner', choices=TASK_PLANNERS, default='ff-astar2',
                   help='Fast Downward task planner (default ff-astar2)')
    p.add_argument('--window', type=int, default=3,
                   help='Adaptive window size: task planner orders up to this many same-class members (default 3; 1 = one member per solve)')
    p.add_argument('--output-root', default='~/ifc-tamp-scaling-runs',
                   help='Results go to <root>/<config name>/<hostname>/caseNN_<C>C (default ~/ifc-tamp-scaling-runs)')
    p.add_argument('--dry-run', action='store_true', help='Print the per-case commands without running anything')
    args = p.parse_args()
    if args.seeds:
        args.seed_start, args.runs = parse_seeds(args.seeds)
    if args.runs <= 0 or args.seed_start < 0 or args.window < 1:
        raise SystemExit('runs and window must be positive, seed-start non-negative')
    (verify if args.action == 'verify' else run)(args)


if __name__ == '__main__':
    main()
