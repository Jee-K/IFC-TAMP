"""Compact telemetry from the trace. Never consumed by the planner."""
from pathlib import Path
import os, json, subprocess, sys

root = Path('diagnostic')
env = os.environ
final = sys.argv[1] == 'final'
def send(key, msg, state='success'):
    print(key, msg)
    subprocess.run(['gh', 'api', '--silent', '--method', 'POST',
        'repos/'+env['GITHUB_REPOSITORY']+'/statuses/'+env['GITHUB_SHA'],
        '-f', 'context=adaptive/'+key, '-f', 'state='+state,
        '-f', 'description='+msg[:139], '-f', 'target_url='+env['GITHUB_SERVER_URL']+'/'+env['GITHUB_REPOSITORY']+'/actions/runs/'+env['GITHUB_RUN_ID']],check=True)

events = [json.loads(line) for f in root.glob('*.jsonl') for line in f.read_text().splitlines()]
done = [e['name'] for e in events if e['result']=='placed']
miss = [e['name'] for e in events if e['result'] in ('no_plan','rejected')]
last = events[-1] if events else {}
info = f"{len(done)}/90 {last.get('result')} {last.get('name','')} miss={len(miss)} | "+','.join(done[-10:])
if final:
    audit = root/'audit.json'
    valid = audit.exists() and json.loads(audit.read_text())['valid']
    send('result',info+' audit='+str(valid),'success' if valid and len(done)==90 else 'failure')
    for i in range(0,len(done),15):
        send('placements-'+str(i+1),','.join(done[i:i+15]))
    with open(env['GITHUB_STEP_SUMMARY'],'a') as out:
        print('Checked placements',len(done),'of 90. Replay audit valid',valid,file=out)
        print(' → '.join(done),file=out)
    if len(done)!=90 or not valid:
        raise SystemExit(1)
else:
    send('progress',info,'pending')
if (root/'console.txt').exists():
    with (root/'console.txt').open('rb') as f:
        f.seek(max(0,os.fstat(f.fileno()).st_size-16000))
        lines=f.read().decode(errors='replace').splitlines()
    if lines:
        send('tail',next((s for s in reversed(lines) if s.strip()),'empty')[:139])
