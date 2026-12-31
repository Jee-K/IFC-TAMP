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
    rank = {g: i for i, g in enumerate(problem.group_order)}
    for edge in scene['connections']:
        direction = edge.get('direction', 'z')
        if direction == 'z':
            # Vertical support: the upper member is removed before the one it rests on.
            upper, lower = members[edge['above']], members[edge['below']]
            a, b = names[upper['name']], names[lower['name']]
            if (a == b or abs(upper['aabb_min'][2] - lower['aabb_max'][2]) > 1e-5 or
                    any(min(upper['aabb_max'][i], lower['aabb_max'][i]) <=
                        max(upper['aabb_min'][i], lower['aabb_min'][i]) for i in (0, 1))):
                raise ValueError('Expected a vertical support contact')
            needs[b].add(a)
        elif direction in ('x', 'y'):
            # Side contact: a joint to release. Order only from the authored group
            # order (earlier group first); none within one group.
            a, b = names[members[edge['a']]['name']], names[members[edge['b']]['name']]
            if a == b:
                raise ValueError('Expected a contact between two members')
            ra, rb = rank[problem.object_groups[a]], rank[problem.object_groups[b]]
            if ra < rb:
                needs[b].add(a)
            elif rb < ra:
                needs[a].add(b)
        else:
            raise ValueError('Unknown contact direction {!r}'.format(direction))
        contacts[frozenset((a, b))] -= 1
    if any(contacts.values()):
        raise ValueError('Support edges disagree with simulator contacts')
    # Fail closed if vertical supports and group order contradict each other.
    pending, cleared = dict(needs), set()
    while pending:
        ready = [b for b, v in pending.items() if v <= cleared]
        if not ready:
            raise ValueError('Contact precedence contains a cycle')
        cleared.update(ready)
        for b in ready:
            del pending[b]
    return needs


def candidate_view(problem, bodies, removed):
    """Solve view for one member, or a window of same-class members.

    With several members the task planner chooses their order. Each takes
    the next consecutive slot on the class plate.
    """
    bodies = list(bodies) if isinstance(bodies, (list, tuple)) else [bodies]
    selected = set(bodies)
    group = problem.object_groups[bodies[0]]
    if len(selected) != len(bodies) or any(problem.object_groups[b] != group for b in bodies):
        raise ValueError('A window needs distinct members of one class')
    view = copy(problem)
    view.movable = bodies
    # robot_geometry.make_connection creates visual-only spheres.
    markers = {getattr(c, 'marker', None) for c in problem.connections}
    view.fixed = ([b for b in problem.fixed if b not in markers] +
                  [b for b in problem.movable if b not in selected])
    view.base_broad_phase = BaseObstacles
    view.connections = [c for c in problem.connections
                        if not selected.isdisjoint(c.bodies) and removed.isdisjoint(c.bodies)]
    view.goal_on = [(b, s) for b, s in problem.goal_on if b in selected]
    view.group_order = (group,)
    view.layout_members = [b for b in problem.movable if problem.object_groups[b] == group]
    view.slot_index = len(removed.intersection(view.layout_members))
    view.slot_count = len(bodies)
    view.ik_stats = {'attempts': 0, 'success': 0}
    return view


def schedule(problem, needs, xy, attempt, emit, window=1):
    """Greedy solves. Revisit the highest priority after each commit.

    Defer a failed solve until a nearby removal, or retry all eligible members
    once with the full budget if a sweep makes no progress.

    With window > 1, first offer the planner the top `window` eligible members
    of the leading class and let it order them. A successful window must
    return detail['order'], the placed bodies in plan order; all are committed.
    A failed window defers nobody. Its members fall back to one-member
    attempts (in the usual priority order) until a nearby removal readmits a
    deferred one. window=1 reproduces the one-member behaviour exactly.
    """
    groups = problem.object_groups
    order = {g: i for i, g in enumerate(problem.group_order)}
    center = tuple(sum(x[i] for x in xy.values()) / len(xy) for i in (0, 1))
    removed, deferred, solo = set(), set(), set()
    last = None

    def commit(b):
        nonlocal deferred, last
        removed.add(b)
        last = b
        readmitted = {x for x in deferred if x != b and math.dist(xy[b], xy[x]) <= 1.25}
        deferred -= readmitted | {b}
        solo.difference_update(readmitted | {b})

    while len(removed) < len(needs):
        eligible = [b for b in needs if b not in removed and needs[b] <= removed]
        def priority(b):
            # Prefer exposed edges initially, then stay local within a class.
            d = -math.dist(xy[b], center) if last is None else math.dist(xy[b], xy[last])
            return order[groups[b]], d, b
        eligible.sort(key=priority)
        ready = [b for b in eligible if b not in deferred]
        if window > 1 and ready and ready[0] not in solo:
            batch = [b for b in ready if groups[b] == groups[ready[0]] and b not in solo][:window]
            if len(batch) > 1:
                names = [problem.body_names[b] for b in batch]
                event = dict(step=len(removed)+1, names=names, group=groups[batch[0]], window=len(batch))
                emit(dict(event, result='window_start'))
                start = time.monotonic()
                result, detail = attempt(candidate_view(problem, batch, removed), False)
                detail = dict(detail)
                placed = detail.pop('order', None) if result == 'placed' else None
                if result == 'placed' and (placed is None or sorted(placed) != sorted(batch)):
                    raise RuntimeError('A successful window must place every member once')
                emit(dict(event, result='window_'+result, detail=detail,
                          seconds=round(time.monotonic()-start, 3),
                          order=[problem.body_names[b] for b in placed] if placed else None))
                if result == 'placed':
                    for b in placed:
                        commit(b)
                        emit(dict(step=len(removed), name=problem.body_names[b],
                                  group=groups[b], retry=False, window=len(batch), result='placed'))
                    continue
                solo.update(batch)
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
                    commit(b)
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
