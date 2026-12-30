"""Fast policy tests. The fake solver below is never used in a robot run."""
import itertools
import json
from collections import Counter
from pathlib import Path
from types import SimpleNamespace as Record
import unittest

from adaptive_stages import BaseObstacles, schedule, support_graph


def deck():
    path = Path(__file__).resolve().parents[3] / 'experiments/bay10/Deck250_layer.json'
    data = json.loads(path.read_text())
    members = data['members']
    # Derive contacts geometrically, independently of the authored edge list.
    contacts = []
    for a, b in itertools.combinations(members, 2):
        overlap = [min(x, y) - max(u, v) for x, y, u, v in
                   zip(a['aabb_max'], b['aabb_max'], a['aabb_min'], b['aabb_min'])]
        if min(overlap[:2]) > .002 and abs(overlap[2]) < 1e-6:
            contacts.append(Record(bodies=(a['name'], b['name'])))
    names = [m['name'] for m in members]
    problem = Record(scene_path=path, scale=1, movable=names, fixed=['wall'],
                     connections=contacts, group_order=data['group_order'],
                     body_names={b: b for b in names},
                     object_groups={m['name']: m['group'] for m in members},
                     goal_on=[(m['name'], m['group']) for m in members])
    return problem, {m['name']: m['center'][:2] for m in members}


class AdaptiveStagesTest(unittest.TestCase):
    def setUp(self):
        self.p, self.xy = deck()
        self.needs = support_graph(self.p)

    def test_base_filter_includes_payload_and_new_positions(self):
        from unittest.mock import patch
        # Static obstacle indices are positive. Robot and carried item move.
        bounds = {(0, -1): ((0., 0.), (.1, .1)), (0, 0): ((.1, 0.), (.2, .1)),
                  (1, -1): ((.5, 0.), (.6, .1)), (2, -1): ((.61, 0.), (.8, .1)),
                  (3, -1): ((-.9, 0.), (-.8, .1)), (4, -1): ((.15, 0.), (.25, .1))}
        pb = Record(getNumJoints=lambda b: int(b==0),
                    getAABB=lambda b, i=-1: bounds[b, i])
        with patch.dict('sys.modules', {'pybullet': pb}):
            obstacles = BaseObstacles(0, [Record(child=1)], [2, 3, 4])
            self.assertEqual(set(obstacles), {2, 4})
            bounds[0, -1] = ((-.9, 0.), (-.8, .1))
            self.assertEqual(set(obstacles), {2, 3, 4})

    def test_scene(self):
        self.assertEqual(self.p.group_order, ['grp_0', 'grp_1', 'grp_2'])
        self.assertEqual(Counter(self.p.object_groups.values()),
                         {'grp_0': 36, 'grp_1': 18, 'grp_2': 36})
        self.assertEqual(len(self.p.connections), 108)
        self.assertEqual(Counter(len(v) for v in self.needs.values()), {0: 36, 4: 18, 1: 36})
        self.assertEqual(self.needs['B_NC_N'], {'J_NC_0','J_NC_1','J_NC_2','J_NC_3'})

    def test_stale_contacts(self):
        self.p.connections.pop()
        with self.assertRaises(ValueError):
            support_graph(self.p)

    def test_priority_and_revisit(self):
        done, events, counts, releases = [], [], Counter(), []
        def simulate(view, retry):
            b, = view.movable
            group, = view.group_order
            self.assertTrue(self.needs[b].issubset(done))
            self.assertEqual(set(view.fixed), (set(self.p.movable) - {b}) | {'wall'})
            self.assertEqual(view.slot_index, counts[group])
            self.assertEqual(len(view.layout_members), list(self.p.object_groups.values()).count(group))
            if b == 'J_MC_2' and 'C_NC_S0' not in done:
                return 'no_plan', {}
            self.assertNotIn(b, done)
            done.append(b)
            counts[group] += 1
            releases.extend(c.bodies for c in view.connections)
            return 'placed', {}
        self.assertTrue(schedule(self.p, self.needs, self.xy, simulate, events.append))
        self.assertEqual(len(done), 90)
        self.assertEqual(len(set(releases)), 108)
        self.assertEqual(len(releases), 108)
        self.assertEqual(done.index('J_MC_2'), done.index('C_NC_S0') + 1)
        self.assertEqual([b[0] for b in done[:35]], ['J'] * 35)
        self.assertTrue(any(e.get('name') == 'J_MC_2' and e['result'] == 'no_plan' for e in events))

    def test_stalls_without_illegal_advance(self):
        events = []
        def reject(view, retry):
            self.assertEqual(view.group_order, ('grp_0',))
            self.assertEqual(view.slot_index, 0)
            return 'rejected', {}
        self.assertFalse(schedule(self.p, self.needs, self.xy, reject, events.append))
        self.assertEqual(events[-1], dict(result='stalled', placed=0, eligible=36))
        self.assertEqual(sum(e['result'] == 'rejected' for e in events), 72)


if __name__ == '__main__':
    unittest.main()
