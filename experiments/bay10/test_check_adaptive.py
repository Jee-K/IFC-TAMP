"""Test trace validation with synthetic actions, without importing PyBullet."""
from collections import Counter
import json
from pathlib import Path
import unittest
from check_adaptive import check


class VerifyTest(unittest.TestCase):
    def setUp(self):
        self.scene = json.loads(Path(__file__).with_name('Deck250_layer.json').read_text())
        names = {m['guid']: m['name'] for m in self.scene['members']}
        self.trace = [dict(result='no_plan', name='J_MC_2')]
        self.plan = {'actions': []}
        counts = Counter()
        # Fixture clearing one bay before the remaining classes.
        members = sorted(self.scene['members'], key=lambda m: (
            '_NC_' not in m['name'], m['removal_rank'], m['name']))
        for m in members:
            name, group = m['name'], m['group']
            counts[group] += 1
            for c in self.scene['connections']:
                if names[c['above']] == name:
                    self.plan['actions'].append(dict(type='disconnect', extract_object=name,
                        connection_bodies=[name, names[c['below']]]))
            self.plan['actions'].extend([dict(type='pick', object_name=name),
                dict(type='place', object_name=name, placement_group=group, placement_rank=counts[group])])
            self.trace.append(dict(result='placed', name=name, group=group))

    def test_full(self):
        result = check(self.scene, self.trace, self.plan)
        self.assertTrue(result['complete'])
        self.assertEqual(result['recovered'][0]['name'], 'J_MC_2')
        self.assertFalse(result['replay_audited'])

    def test_wrong_slot(self):
        self.plan['actions'][-1]['placement_rank'] = 1
        with self.assertRaisesRegex(ValueError, 'slot'):
            check(self.scene, self.trace, self.plan)

    def test_early_column(self):
        first_column = next(a for a in self.plan['actions']
                            if a['type'] == 'pick' and a['object_name'].startswith('C_'))
        self.plan['actions'].insert(0, first_column)
        with self.assertRaisesRegex(ValueError, 'order'):
            check(self.scene, self.trace, self.plan)


if __name__ == '__main__':
    unittest.main()
