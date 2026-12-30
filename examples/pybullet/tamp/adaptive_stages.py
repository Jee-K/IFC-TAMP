"""Priority stages for manifest scenes with explicit vertical support edges."""
from collections import Counter
from copy import copy
import json
import math
import time


def support_graph(problem):
    """Resolve GUIDs once and fail closed on missing, ambiguous or stale edges."""
    if not getattr(problem, 'scene_path', None) or problem.scale != 1:
        raise ValueError('Adaptive stages require one JSON scene with support edges')
    with open(problem.scene_path) as stream:
        scene = json.load(stream)
    names = {problem.body_names[b]: b for b in problem.movable}
    members = {m['guid']: m for m in scene['members']}
    if (len(names) != len(problem.movable) or len(members) != len(scene['members'])
            or len(members) != len(names) or {m['name'] for m in members.values()} != set(names)):
        raise ValueError('Expected a complete scene with unique names and GUIDs')
    needs = {b: set() for b in names.values()}
    contacts = Counter(frozenset(c.bodies) for c in problem.connections)
    for edge in scene['connections']:
        upper, lower = members[edge['above']], members[edge['below']]
        a, b = names[upper['name']], names[lower['name']]
        if (edge.get('direction', 'z') != 'z' or a == b or
                abs(upper['aabb_min'][2] - lower['aabb_max'][2]) > 1e-5 or
                any(min(upper['aabb_max'][i], lower['aabb_max'][i]) <=
                    max(upper['aabb_min'][i], lower['aabb_min'][i]) for i in (0, 1))):
            raise ValueError('Expected a vertical support contact')
        needs[b].add(a)
        contacts[frozenset((a, b))] -= 1
    if any(contacts.values()):
        raise ValueError('Support edges disagree with simulator contacts')
    return needs


def candidate_view(problem, body, removed):
    group = problem.object_groups[body]
    view = copy(problem)
    view.movable = [body]
    # robot_geometry.make_connection creates visual-only spheres.
    markers = {getattr(c, 'marker', None) for c in problem.connections}
    view.fixed = ([b for b in problem.fixed if b not in markers] +
                  [b for b in problem.movable if b != body])
    view.base_broad_phase = BaseObstacles
    view.connections = [c for c in problem.connections
                        if body in c.bodies and removed.isdisjoint(c.bodies)]
    view.goal_on = [(b, s) for b, s in problem.goal_on if b == body]
    view.group_order = (group,)
    view.layout_members = [b for b in problem.movable if problem.object_groups[b] == group]
    view.slot_index = len(removed.intersection(view.layout_members))
    view.ik_stats = {'attempts': 0, 'success': 0}
    return view


def schedule(problem, needs, xy, attempt, emit):
    """Greedy one-member solves. Revisit the highest priority after each commit.

    Defer a failed solve until a nearby removal, or retry all eligible members
    once with the full budget if a sweep makes no progress.
    """
    groups = problem.object_groups
    order = {g: i for i, g in enumerate(problem.group_order)}
    center = tuple(sum(x[i] for x in xy.values()) / len(xy) for i in (0, 1))
    removed, deferred = set(), set()
    last = None
    while len(removed) < len(needs):
        eligible = [b for b in needs if b not in removed and needs[b] <= removed]
        def priority(b):
            # Prefer exposed edges initially, then stay local within a class.
            d = -math.dist(xy[b], center) if last is None else math.dist(xy[b], xy[last])
            return order[groups[b]], d, b
        eligible.sort(key=priority)
        for retry in (False, True):
            for b in eligible:
                if b in deferred and not retry:
                    continue
                event = dict(step=len(removed)+1, name=problem.body_names[b],
                             group=groups[b], retry=retry)
                emit(dict(event, result='start'))
                start = time.monotonic()
                result, detail = attempt(candidate_view(problem, b, removed), retry)
                emit(dict(event, result=result, detail=detail,
                          seconds=round(time.monotonic()-start, 3)))
                if result == 'placed':
                    removed.add(b)
                    last = b
                    deferred = {x for x in deferred if x != b and math.dist(xy[b], xy[x]) > 1.25}
                    break
                deferred.add(b)
            else:
                continue
            break
        else:
            emit(dict(result='stalled', placed=len(removed), eligible=len(eligible)))
            return False
    emit(dict(result='complete', placed=len(removed)))
    return True


class BaseObstacles:
    """Broad phase for base path search with static box obstacles.

    Recompute moving AABBs at every interpolated pose. Use a superset of
    overlaps for both the robot and payload, expanded by 20 mm (the base
    planner queries at most 5 mm). The original narrow phase, dense path
    certification and checked execution are independent of this filter.
    """
    def __init__(self, robot, attachments, obstacles):
        import pybullet as pb
        self.bounds = pb.getAABB
        moving = [robot] + [a.child for a in attachments]
        self.links = [(b, i) for b in moving for i in range(-1, pb.getNumJoints(b))]
        self.boxes = []
        self.other = []
        for b in obstacles:
            if not isinstance(b, int) or pb.getNumJoints(b):
                self.other.append(b)
            else:
                lo, hi = self.bounds(b)
                self.boxes.append((b, lo[0]-.02, hi[0]+.02, lo[1]-.02, hi[1]+.02))

    def __iter__(self):
        yield from self.other
        # Reject only in XY. Include all z values and all link shapes.
        bounds = [self.bounds(b, i) for b, i in self.links]
        xmin = min(lo[0] for lo, hi in bounds)
        xmax = max(hi[0] for lo, hi in bounds)
        ymin = min(lo[1] for lo, hi in bounds)
        ymax = max(hi[1] for lo, hi in bounds)
        for b, left, right, bottom, top in self.boxes:
            if left <= xmax and right >= xmin and bottom <= ymax and top >= ymin:
                yield b
