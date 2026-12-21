"""Generate Grid E staging variants and optionally limit a disposable planner checkout to the demonstration."""
from pathlib import Path
import json,sys
from generate import OUT,ifc
from access import generate
joists=['J_NC_'+str(i) for i in (2,3,1,0)]
beams=['B_NC_N','B_NC_S']
posts=['C_NC_N1','C_NC_N0','C_NC_S1','C_NC_S0']
def stages(case):
    j=[joists[:2],joists[2:]] if case=='pairs' else [[n] for n in joists]
    rest=[[n] for n in beams+posts] if case=='each' else [beams,posts]
    return j+rest+[['J_MC_2']]
def prepare(case):
    stageset=stages(case)
    src=json.loads((OUT/'GridE_access.json').read_text())
    ranks={n:i for i,group in enumerate(stageset) for n in group}
    for m in src['members']:
        k=m['name']
        r=ranks[k] if k in ranks else m['removal_rank']-4+len(stageset)
        m.update(group='grp_'+str(r),removal_rank=r)
    src['group_order']=['grp_'+str(r) for r in range(len(stageset)+3)]
    assert len(src['members'])==90 and len(src['connections'])==108
    byid={m['guid']:m['removal_rank'] for m in src['members']}
    assert all(byid[t['above']]<byid[t['below']] for t in src['connections'])
    stem='GridE_'+case
    src['source_ifc']=stem+'.ifc'
    (OUT/(stem+'.json')).write_text(json.dumps(src,indent=2)+'\n')
    ifc(stem,src['members'])
def insert(path,anchor,extra):
    text=path.read_text()
    assert text.count(anchor)==1,anchor
    path.write_text(text.replace(anchor,anchor+'\n'+extra))
def limit(case):
    root=Path('examples/pybullet/tamp')
    p=root/'planner.py'
    insert(p,'            save_plan_json(problem, plan, stage_log, cost, planner_name, seed=seed)',
           f'            if gi == {len(stages(case))-1}: break  # stop after checked center placement')
    if case=='matched':
        # Start with the original seven-group scene. Reuse the same physical plates.
        insert(p,'        stage_commands = []',"""        original = dict(problem.object_groups)
        split = {n:i for i,n in enumerate(['J_NC_2','J_NC_3','J_NC_1','J_NC_0'])}
        for b,g in original.items():
            if g == 'grp_0':
                problem.object_groups[b] = 'joist_'+str(split[problem.body_names[b]])
        problem.group_order = ['joist_'+str(i) for i in range(4)]+list(problem.group_order)[1:]""")
        insert(root/'planning/problem.py','        layout = ordered_layout(member_dimensions, upright=upright)',"""        if group.startswith('joist_'):
            idx = int(group.split('_')[1])
            assert len(members)==1
            layout = ordered_layout(member_dimensions*4, upright=upright)
            layout['centers'] = [layout['centers'][idx]]""")
    src='access' if case=='matched' else case
    Path('probe.json').write_bytes((OUT/f'GridE_{src}.json').read_bytes())
if __name__=='__main__':
    generate('GridE_access')
    for case in ('pairs','singles','each'):prepare(case)
    if len(sys.argv)>1:limit(sys.argv[1])
