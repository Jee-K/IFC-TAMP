"""Extract summary records, no imports or execution from downloaded artifacts."""
from collections import Counter
import json
from pathlib import Path
import os
import subprocess

root = Path('diagnostic')
env = os.environ
def report(key, message):
    print(key, message)
    with open(env['GITHUB_STEP_SUMMARY'], 'a') as file:
        print(key, message, '\n', file=file)
    subprocess.run(['gh','api','--silent','--method','POST',
        'repos/'+env['GITHUB_REPOSITORY']+'/statuses/'+env['GITHUB_SHA'],
        '-f', 'context=deck-report/'+key, '-f', 'state=success',
        '-f', 'description='+str(message)[:139]], check=True)

log = root/'console.txt'
if log.exists():
    lines = []
    with log.open(errors='replace') as stream:
        for line in stream:
            if line.startswith(('Traceback', '  File ', '[RESULT]', '[EXECUTION CHECK]', '[BATCH]', '[PLAN ANALYTICS]')) or 'Error:' in line:
                lines.append(line.strip())
    for i, line in enumerate(lines[-10:]):
        report('log'+str(i),line)
    with log.open('rb') as stream:
        stream.seek(max(0, log.stat().st_size-8000))
        lines = stream.read().decode(errors='replace').splitlines()
    for i,line in enumerate(lines[-4:]):
        report('last'+str(i),line.strip() or 'empty')
if (root/'audit.json').exists():
    a=json.loads((root/'audit.json').read_text())
    report('replay',str((a['valid'],a['samples'],len(a['placements']),a['failure_counts'])))
    for i, issue in enumerate(a['events'][:3]):
        report('issue'+str(i),str(issue))
if (root/'plan.json').exists():
    plan=json.loads((root/'plan.json').read_text())
    report('actions',str(Counter(a['type'] for a in plan['actions'])))
    del plan
files=list(root.glob('*_adaptive.jsonl'))
if files:
    events=[json.loads(line) for line in files[0].read_text().splitlines()]
    report('outcomes',str(Counter(e['result'] for e in events)))
    report('last-event',str(events[-1]))
    for name in ['J_MC_0','J_MC_1','J_MC_2','J_MC_3','B_MC_S']:
        attempts=[(e['step'],e['result']) for e in events if e.get('name')==name and e['result']!='start']
        report(name, str(len(attempts))+' '+str(attempts[-5:]))
import re
job = subprocess.run(['gh','api','repos/'+env['GITHUB_REPOSITORY']+'/actions/jobs/163120919051/logs'],
                     capture_output=True)
report('exit-code',str(re.findall(r'Process completed with exit code (\d+)',job.stdout.decode(errors='replace'))))
