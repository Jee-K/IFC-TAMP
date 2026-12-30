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
recent = [e for e in events if e['result'] in ('placed','no_plan','rejected')]
if recent:
    item = recent[-1]
    detail = item['detail']
    info2 = '{} {} {}s '.format(item['name'], item['result'], item['seconds'])
    info2 += detail.get('error') or ' '.join(k.split('_')[-1]+'='+str(v) for k,v in detail.items())
    send('attempt',info2)
    if not final and len(done):
        send('sequence-'+str((len(done)-1)//15), ','.join(done[((len(done)-1)//15)*15:]))
    recovered = []
    for i, e in enumerate(recent):
        if e['result'] != 'placed':
            continue
        previous = [j for j, other in enumerate(recent[:i]) if other['name']==e['name']]
        if previous and any(a['result']=='placed' and a['group']>e['group']
                            for a in recent[previous[0]+1:i]):
            recovered.append(e['name']+'@'+str(e['step']))
    if recovered:
        send('recovered',','.join(recovered[-12:]))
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
    send('progress',info,'success')
if (root/'console.txt').exists():
    with (root/'console.txt').open('rb') as f:
        f.seek(max(0,os.fstat(f.fileno()).st_size-16000))
        lines=f.read().decode(errors='replace').splitlines()
    if lines:
        send('tail',next((s for s in reversed(lines) if s.strip()),'empty')[:139])
