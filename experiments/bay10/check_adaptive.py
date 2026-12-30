"""Check removal and release order independently of the planner. No simulation."""
import argparse
from collections import Counter, defaultdict
from itertools import groupby
import json
from pathlib import Path


def check(scene, trace, plan, audit=None):
    def require(condition, msg):
        if not condition:
            raise ValueError(msg)
    names = {m['guid']: m['name'] for m in scene['members']}
    group = {m['name']: m['group'] for m in scene['members']}
    order = scene['group_order']
    # Scenes are whole bays of 4 joists, 2 beams and 4 columns (the 3 x 3 deck has 9 bays).
    bays, extra = divmod(len(scene['members']), 10)
    require(bays >= 1 and not extra and len(group) == len(names) == len(scene['members']) and len(order) == 3,
            'Unexpected scene')
    require([list(group.values()).count(g) for g in order] == [4*bays, 2*bays, 4*bays], 'Group sizes')
    contacts = {(names[c['above']], names[c['below']]) for c in scene['connections']}
    require(len(contacts) == 12*bays, 'Expected 12 unique support edges per bay')
    needs, joints = defaultdict(set), defaultdict(set)
    for a, b in contacts:
        needs[b].add(a)
        joints[a].add(frozenset([a, b]))
    failed = defaultdict(list)
    placements, ranks, released, pending = [], Counter(), set(), set()
    held = None
    for a in plan['actions']:
        kind = a['type']
        if kind == 'move_base':
            continue
        if kind == 'disconnect':
            obj = a['extract_object']
            pair = frozenset(a['connection_bodies'])
            require(held is None and needs[obj] <= set(placements), 'Early release')
            require(pair in joints[obj] and pair not in released, 'Wrong or repeated release')
            released.add(pair)
            pending.add(pair)
        elif kind == 'pick':
            obj = a['object_name']
            require(obj in group and obj not in placements and held is None, 'Bad pick')
            require(needs[obj] <= set(placements) and pending == joints[obj], 'Unsupported pick order')
            pending.clear()
            held = obj
        elif kind == 'place':
            obj = a['object_name']
            require(obj == held, 'Bad place')
            ranks[group[obj]] += 1
            require((a['placement_group'], a['placement_rank']) ==
                    (group[obj], ranks[group[obj]]), 'Bad plate or slot')
            held = None
            placements.append(obj)
        else:
            raise ValueError(kind)
    require(held is None and not pending, 'Partial action')
    observed = []
    recovered = []
    for e in trace:
        if e['result'] in ('no_plan', 'rejected'):
            failed[e['name']].append((len(observed), e['result']))
        if e['result'] == 'placed':
            obj = e['name']
            require(group[obj] == e['group'], 'Mislabeled trace')
            for step, reason in failed[obj]:
                intervening = observed[step:]
                if any(order.index(group[b]) > order.index(group[obj]) for b in intervening):
                    recovered.append(dict(name=obj, previous=reason, after=step,
                                          placement=len(observed)+1, intervening=intervening))
                    break
            observed.append(obj)
    require(placements == observed, 'Trace differs from checked plan')
    if audit is not None:
        require(audit['valid'] and len(audit['placements']) == len(placements), 'Replay audit failed')
    return dict(placed=len(placements), releases=len(released), counts=dict(ranks),
                complete=len(placements) == len(names) and len(released) == len(contacts),
                replay_audited=audit is not None,
                sequence=[(k, len(list(items))) for k, items in groupby(map(group.get, placements))],
                center_joist_steps={b:i for i,b in enumerate(placements,1) if b.startswith('J_MC_')},
                recovered=recovered)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    root = args.directory
    def read(file):
        return json.loads((root/file).read_text())
    trace, = root.glob('*_adaptive.jsonl')
    result = check(read('scene.json'), [json.loads(s) for s in trace.read_text().splitlines()],
                   read('plan.json'), read('audit.json'))
    print(json.dumps(result, indent=2))
