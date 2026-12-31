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

    def test_side_contacts_follow_group_order(self):
        import tempfile
        box = lambda lo, hi: dict(aabb_min=lo, aabb_max=hi)
        members = [dict(guid='g1', name='blk', group='A', **box([0, 0, 0], [1, 1, 1])),
                   dict(guid='g2', name='jst', group='B', **box([1, 0, 0], [2, 1, 1])),
                   dict(guid='g3', name='jst2', group='B', **box([0, 1, 0], [1, 2, 1])),
                   dict(guid='g4', name='bm', group='C', **box([2, 0, 0], [3, 1, 1]))]
        edges = [dict(a='g1', b='g2', above=None, below=None, direction='x'),
                 dict(a='g2', b='g3', above=None, below=None, direction='y'),
                 dict(a='g4', b='g2', above=None, below=None, direction='x')]
        def problem(edge_list, order=('A', 'B', 'C')):
            f = tempfile.NamedTemporaryFile('w', suffix='.json', delete=False)
            json.dump(dict(members=members, connections=edge_list), f); f.close()
            names = [m['name'] for m in members]
            guid = {m['guid']: m['name'] for m in members}
            return Record(scene_path=f.name, scale=1, movable=names, body_names={n: n for n in names},
                          object_groups={m['name']: m['group'] for m in members}, group_order=list(order),
                          connections=[Record(bodies=(guid[e['a']], guid[e['b']])) for e in edge_list])
        needs = support_graph(problem(edges))
        # Earlier group first across groups; no order inside group B.
        self.assertEqual(needs, {'blk': set(), 'jst': {'blk'}, 'jst2': set(), 'bm': {'jst'}})
        with self.assertRaises(ValueError):
            support_graph(problem(edges + [dict(a='g1', b='g3', above=None, below=None, direction='w')]))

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

    def window_run(self, blocked):
        """Fake planner: orders each window in reverse; `blocked(b, done)` -> no plan."""
        done, events, counts, releases, views = [], [], Counter(), [], []
        deferred_now = set()
        def simulate(view, retry):
            group, = view.group_order
            views.append(list(view.movable))
            self.assertEqual(len({self.p.object_groups[b] for b in view.movable}), 1)
            self.assertEqual(view.slot_index, counts[group])
            self.assertEqual(view.slot_count, len(view.movable))
            self.assertEqual(set(view.fixed), (set(self.p.movable) - set(view.movable)) | {'wall'})
            for b in view.movable:
                self.assertTrue(self.needs[b].issubset(done))
                self.assertNotIn(b, done)
            if len(view.movable) > 1:
                # Windows never include a member deferred by an earlier one-member failure.
                self.assertTrue(deferred_now.isdisjoint(view.movable))
            if any(blocked(b, done) for b in view.movable):
                if len(view.movable) == 1:
                    deferred_now.add(view.movable[0])
                return 'no_plan', {}
            order = list(reversed(view.movable))
            for b in order:
                done.append(b)
                counts[group] += 1
                deferred_now.discard(b)
            releases.extend(c.bodies for c in view.connections)
            return 'placed', ({'order': order} if len(order) > 1 else {})
        def emit(e):
            events.append(e)
            if e['result'] == 'placed':
                # Mirror the scheduler's readmission rule for the window assertion above.
                xy = self.xy[e['name']]
                for x in list(deferred_now):
                    if (xy[0]-self.xy[x][0])**2 + (xy[1]-self.xy[x][1])**2 <= 1.25**2:
                        deferred_now.discard(x)
        ok = schedule(self.p, self.needs, self.xy, simulate, emit, window=3)
        return ok, done, events, releases, views

    def test_window_planner_orders_members(self):
        ok, done, events, releases, views = self.window_run(lambda b, done: False)
        self.assertTrue(ok)
        self.assertEqual(len(done), 90)
        self.assertEqual(len(set(releases)), 108)
        self.assertEqual(len(releases), 108)
        self.assertTrue(all(len(v) <= 3 for v in views))
        self.assertGreater(sum(len(v) == 3 for v in views), 20)
        # Each committed window follows the planner's (reversed) order, not the rule order.
        first = next(e for e in events if e['result'] == 'window_placed')
        self.assertEqual(first['order'], list(reversed(first['names'])))
        self.assertEqual([e['name'] for e in events if e['result'] == 'placed'], done)
        self.assertEqual([b[0] for b in done[:36]], ['J'] * 36)

    def test_window_failure_falls_back_and_recovers(self):
        blocked = lambda b, done: b == 'J_MC_2' and 'C_NC_S0' not in done
        ok, done, events, releases, views = self.window_run(blocked)
        self.assertTrue(ok)
        self.assertEqual(len(done), 90)
        self.assertEqual(len(set(releases)), 108)
        self.assertGreater(done.index('J_MC_2'), done.index('C_NC_S0'))
        failed = [e for e in events if e['result'] == 'window_no_plan']
        self.assertTrue(failed and all('J_MC_2' in e['names'] for e in failed))
        self.assertTrue(any(e.get('name') == 'J_MC_2' and e['result'] == 'no_plan' for e in events))

    def test_window_one_matches_default(self):
        def run(**kw):
            done, events = [], []
            def simulate(view, retry):
                b, = view.movable
                if b == 'J_MC_2' and 'C_NC_S0' not in done:
                    return 'no_plan', {}
                done.append(b)
                return 'placed', {}
            schedule(self.p, self.needs, self.xy, simulate, events.append, **kw)
            return done, events
        self.assertEqual(run(), run(window=1))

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
