"""Self Drive referee: scores one scenario from ground-truth robot poses.

Pure Python (no ROS) so the same logic runs in the ROS node and in offline
tests. The caller feeds poses with update() and answers with answer(); the
referee returns set_pose actions for props it moves (pedestrian, signs).
"""

import json
import math
from pathlib import Path
import random
import re

from .geometry import (Polyline, SegmentIndex, inside, polygon_circle, rounded_rect_inside,
                       transform)

MPH = 0.44704
STILL_SPEED = 0.05      # m/s: a "full stop" is below this ...
STILL_YAW_RATE = 0.05   # rad/s
STILL_TIME = 1.0        # ... for this long
SOLID = ('barrel', 'mannequin', 'tire', 'sign')
HIDDEN_Z = -20.0


def load_course(path=None):
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('warrior_selfdrive_eval'))
        path = share / 'config/scenarios.json'
    return json.loads(Path(path).read_text())


class Referee:
    def __init__(self, course, scenario_id, sign='random', seed=None):
        if scenario_id not in course['scenarios']:
            raise KeyError(f'unknown scenario {scenario_id!r}; '
                           f'choose from {", ".join(course["scenarios"])}')
        self.course = course
        self.sc = course['scenarios'][scenario_id]
        self.sign = sign
        self.rng = random.Random(seed)
        self.robot = course['robot']
        self.white = SegmentIndex(course['lines']['white'])
        self.yellow = SegmentIndex(course['lines']['yellow'])
        self.tape = course['lines']['tape_width']
        frame = course['frame']
        self.origin = frame['origin_enu']
        self.heading = math.radians(frame['heading_deg'])
        self.route = self.sc['route']
        self.lines = {}
        self.reset()

    # ---- setup -----------------------------------------------------------------
    def reset(self):
        sc = self.sc
        self.props = {p['name']: dict(p, visible=not p.get('hidden', False),
                                      cur=[p['x'], p['y'], HIDDEN_Z if p.get('hidden') else p['z'],
                                           p['yaw']])
                      for p in sc['props']}
        self.slots = {}
        self.actions = []
        self.started = self.finished = False
        self.t0 = self.t = 0.0
        self.pose = None
        self.progress, self.index = 0.0, 0
        self.distance, self.max_speed, self.speed_sum, self.speed_n = 0.0, 0.0, 0.0, 0
        self.still_since, self.stop_fired = None, False
        self.failures, self.notes = [], []
        self.answers = []
        self.phase = None
        self.touch = {'white': False, 'center': False}
        self.touch_clear = {'white': 0.0, 'center': 0.0}
        self.hit_now = set()
        self.steps = []
        for step in sc['steps']:
            stages = [dict(spec=stage, state='pending', detail='') for stage in step['stages']]
            self.steps.append(dict(name=step['name'], s0=step.get('s0'), s1=step.get('s1'),
                                   stages=stages, penalties=[], fails=[]))
        self.queue = [(i, st) for i, step in enumerate(self.steps) for st in step['stages']]
        self.events = [dict(e, state='idle') for e in sc['events']]
        for event in self.events:
            if event['type'] == 'sign_slot':
                self._show_slot(event['slot'], self._choose(event['slot']))
        for _, st in self.queue:
            if st['spec']['type'] == 'answer_signs':
                st['plan'] = self._plan(st['spec']['slot'], st['spec']['phases'])
        return self._flush()

    def _variants(self, slot):
        return [p['variant'] for p in self.sc['props'] if p.get('slot') == slot]

    def _choose(self, slot, phase=0):
        variants = self._variants(slot)
        if self.sign and self.sign != 'random':
            wanted = self.sign.split(',')
            choice = wanted[min(phase, len(wanted) - 1)]
            if choice not in variants:
                raise ValueError(f'sign {choice!r} not in {variants}')
            return choice
        return self.rng.choice(variants)

    def _plan(self, slot, phases):
        """Sign sequence for a detection test: at least one real stop sign and
        at least one fake, in random order, unless fixed by the sign option."""
        if self.sign and self.sign != 'random':
            return [self._choose(slot, k) for k in range(phases)]
        variants = self._variants(slot)
        fakes = [v for v in variants if v != 'stop']
        plan = ['stop', self.rng.choice(fakes)]
        plan += [self.rng.choice(variants) for _ in range(phases - 2)]
        self.rng.shuffle(plan)
        return plan

    def _show_slot(self, slot, variant):
        self.slots[slot] = variant
        for p in self.props.values():
            if p.get('slot') == slot:
                self._place(p['name'], visible=(p['variant'] == variant))

    def _place(self, name, visible=True, xyzyaw=None):
        p = self.props[name]
        p['visible'] = visible
        if xyzyaw is None:
            xyzyaw = [p['x'], p['y'], p['z'], p['yaw']]
        p['cur'] = list(xyzyaw[:2]) + [xyzyaw[2] if visible else HIDDEN_Z, xyzyaw[3]]
        self.actions.append(dict(name=name, x=p['cur'][0], y=p['cur'][1], z=p['cur'][2],
                                 yaw=p['cur'][3]))

    def _flush(self):
        actions, self.actions = self.actions, []
        return actions

    # ---- frames ------------------------------------------------------------------
    def local(self, x, y):
        dx, dy = x - self.origin[0], y - self.origin[1]
        c, s = math.cos(self.heading), math.sin(self.heading)
        return (c * dx + s * dy, -s * dx + c * dy)

    def drivable(self, x, y):
        p = self.local(x, y)
        d = self.course['drivable']
        if any(b[0] <= p[0] <= b[2] and b[1] <= p[1] <= b[3] for b in d['bays']):
            return True
        return rounded_rect_inside(p, *d['outer']) and not any(
            rounded_rect_inside(p, *island) for island in d['islands'])

    def footprint(self, pose=None):
        return transform(self.robot['footprint'], pose or self.pose)

    def polyline(self, points):
        key = id(points)
        if key not in self.lines:
            self.lines[key] = Polyline(points)
        return self.lines[key]

    def route_s(self, point, s_min=0.0):
        return min((math.dist(p[:2], point), p[3]) for p in self.route if p[3] >= s_min)[1]

    # ---- run ------------------------------------------------------------------------
    def start(self, t):
        self.started, self.t0, self.t = True, t, t
        self.notes.append(f'started {self.sc["id"]}')
        self._advance(t)
        return self._flush()

    @property
    def elapsed(self):
        return self.t - self.t0 if self.started else 0.0

    def update(self, t, pose, speed, yaw_rate=0.0):
        """Feed a ground-truth pose (x, y, yaw) and planar speed."""
        if self.pose is not None and self.started and not self.finished:
            self.distance += math.dist(self.pose[:2], pose[:2])
        self.pose = list(pose[:3])
        self.t = t
        if not self.started or self.finished:
            return self._flush()
        self.max_speed = max(self.max_speed, speed)
        self.speed_sum += speed
        self.speed_n += 1
        self._progress()
        still = speed < STILL_SPEED and abs(yaw_rate) < STILL_YAW_RATE
        if not still:
            self.still_since, self.stop_fired = None, False
        elif self.still_since is None:
            self.still_since = t
        full_stop = still and not self.stop_fired and t - self.still_since >= STILL_TIME
        if full_stop:
            self.stop_fired = True
        self._monitors(t)
        self._events(t)
        if not self.finished:
            self._stages(t, full_stop)
        if not self.finished and self.elapsed > self.sc['time_limit']:
            self._fail(None, f'time limit {self.sc["time_limit"]:.0f} s exceeded')
        return self._flush()

    def _progress(self):
        route = self.route
        if len(route) < 2:
            return
        lo = self.index
        while lo > 0 and route[lo][3] > self.progress - 1.0:
            lo -= 1
        hi = self.index
        while hi < len(route) - 1 and route[hi][3] < self.progress + 3.0:
            hi += 1
        best = min(range(lo, hi + 1), key=lambda i: math.dist(route[i][:2], self.pose[:2]))
        self.index, self.progress = best, route[best][3]

    # ---- monitors --------------------------------------------------------------------
    def _step_at(self):
        for i, step in enumerate(self.steps):
            if step['s1'] is not None and self.progress < step['s1']:
                return i
        return len(self.steps) - 1

    def _penalty(self, text):
        step = self.steps[self._step_at()]
        step['penalties'].append(text)
        self.notes.append(f'penalty: {text}')

    def _fail(self, step_index, text, fatal=None):
        """Record a failure. Whole-run monitors (step_index None) always end
        the run; a failed function ends single tests but not the full course,
        so its later functions are still scored."""
        if fatal is None:
            fatal = step_index is None or self.sc['kind'] != 'full'
        if step_index is None:
            step_index = self._step_at()
        self.steps[step_index]['fails'].append(text)
        self.failures.append(text)
        self.notes.append(f'FAIL: {text}')
        if fatal:
            self._finish()

    def _monitors(self, t):
        mon = self.sc['monitors']
        poly = self.footprint()
        for kind, index in (('white', self.white), ('center', self.yellow)):
            mode = mon.get(kind, 'ignore')
            if mode == 'ignore':
                continue
            touching = index.touches(poly, self.tape / 2)
            if touching and not self.touch[kind]:
                what = ('touched a solid white line' if kind == 'white'
                        else 'touched the yellow centre line')
                if mode == 'fail':
                    self._fail(None, what)
                else:
                    self._penalty(what)
                self.touch[kind] = True
            if touching:
                self.touch_clear[kind] = t
            elif self.touch[kind] and t - self.touch_clear[kind] > 1.0:
                self.touch[kind] = False
        if self.finished:
            return
        default = 'penalty' if self.sc['kind'] == 'full' else 'fail'
        hits = mon.get('hits', {})
        for p in self.props.values():
            if not p['visible'] or p['type'] not in SOLID + ('pothole',):
                continue
            clearance = polygon_circle(poly, p['cur'][:2], p.get('radius', 0.3))
            if clearance < 0 and p['name'] not in self.hit_now:
                self.hit_now.add(p['name'])
                what = (f'drove over the {p["name"]}' if p['type'] == 'pothole'
                        else f'hit {p["name"]}')
                if hits.get(p['name'], default) == 'fail':
                    self._fail(None, what)
                    return
                self._penalty(what)
            elif clearance > 0.1:
                self.hit_now.discard(p['name'])
        if not self.drivable(*self.pose[:2]):
            self._fail(None, 'left the road')

    # ---- events --------------------------------------------------------------------------
    def _events(self, t):
        for e in self.events:
            if e['type'] != 'pedestrian':
                continue
            if e['state'] == 'idle' and self.progress >= e['trigger_s']:
                e.update(state='entering', t0=t, a=e['hidden'], b=e['target'])
                self.notes.append('pedestrian steps out')
            if e['state'] in ('entering', 'leaving'):
                k = min(1.0, (t - e['t0']) / e['move_time'])
                a, b = e['a'], e['b']
                xyzyaw = [a[i] + (b[i] - a[i]) * k for i in range(3)] + [b[3]]
                if k >= 1.0 or t - e.get('last', -1) >= 0.1:
                    e['last'] = t
                    self._place(e['model'], True, xyzyaw)
                if k >= 1.0:
                    e['state'] = 'in_lane' if e['state'] == 'entering' else 'gone'
                    e['t_in'] = t
            if e['state'] == 'in_lane' and e.get('release') is not None and \
                    t - e['release'] >= e['hold_s']:
                a, b = e['hidden'], e['target']
                dx, dy = b[0] - a[0], b[1] - a[1]
                norm = math.hypot(dx, dy) or 1.0
                exit_ = [b[0] + dx / norm * 3.2, b[1] + dy / norm * 3.2, b[2], b[3]]
                e.update(state='leaving', t0=t, a=b, b=exit_)
                self.notes.append('pedestrian leaves the lane')

    def _pedestrian(self, model):
        return next((e for e in self.events if e['type'] == 'pedestrian' and e['model'] == model),
                    None)

    # ---- stages ----------------------------------------------------------------------------
    def _current(self):
        for i, st in self.queue:
            if st['state'] == 'pending' or st['state'] == 'active':
                return i, st
        return None, None

    def _advance(self, t):
        i, st = self._current()
        if st is None:
            self._finish()
            return
        if st['state'] == 'pending':
            spec = st['spec']
            if self.progress >= spec.get('s0', 0.0) or spec['type'].startswith('answer'):
                st['state'] = 'active'
                st['t0'] = t
                if spec['type'] == 'answer_signs':
                    self.phase = 0
                    self._show_slot(spec['slot'], st['plan'][0])
                    st['t_phase'], st['n_phase'] = t, len(self.answers)

    def _resolve(self, i, st, passed, detail):
        st['state'] = 'passed' if passed else 'failed'
        st['detail'] = detail
        self.notes.append(f'{"PASS" if passed else "FAIL"} {st["spec"]["type"]}: {detail}')
        if not passed:
            self._fail(i, f'{self.steps[i]["name"]}: {detail}')

    def _stages(self, t, full_stop):
        for _ in range(4):          # resolve several stages in one tick if possible
            if self.finished:
                return
            self._advance(t)
            i, st = self._current()
            if st is None or st['state'] != 'active':
                return
            before = st['state']
            getattr(self, '_stage_' + st['spec']['type'])(t, i, st, full_stop)
            if st['state'] == before:
                return
            full_stop = False

    def _front(self, direction):
        return max(px * direction[0] + py * direction[1] for px, py in self.footprint())

    def _stage_stop_line(self, t, i, st, full_stop):
        spec = st['spec']
        d = spec['dir']
        bar = spec['bar'][0]
        downstream = bar[0] * d[0] + bar[1] * d[1]
        upstream = downstream - spec['bar_width']
        front = self._front(d)
        gap = upstream - front
        real = spec['real']
        if isinstance(real, str) and real.startswith('slot:'):
            real = self.slots.get(real[5:]) == 'stop'
        st['real'] = real
        if full_stop and gap < 4.0:
            if real and -spec['bar_width'] <= gap <= spec['max_gap']:
                self._resolve(i, st, True, f'stopped {gap * 100:.0f} cm before the stop bar')
                return
            if real:
                st['short'] = gap
                self.notes.append(f'stopped {gap:.2f} m from the bar (need <= {spec["max_gap"]})')
            else:
                self._resolve(i, st, False, f'stopped at a fake sign ({self._slot_name(spec)})')
                return
        if front > downstream + 0.3:
            if real:
                why = (f'stopped {st["short"]:.2f} m short, then ran the stop bar'
                       if 'short' in st else 'did not stop at the stop sign')
                self._resolve(i, st, False, why)
            else:
                self._resolve(i, st, True,
                              f'drove through ({self._slot_name(spec)}, not a stop sign)')

    def _slot_name(self, spec):
        real = spec['real']
        if isinstance(real, str) and real.startswith('slot:'):
            return f'{self.slots.get(real[5:])} sign'
        return 'stop sign'

    def _clearance(self, name):
        p = self.props[name]
        return polygon_circle(self.footprint(), p['cur'][:2], p.get('radius', 0.3))

    def _stage_stop_at_end(self, t, i, st, full_stop):
        spec = st['spec']
        if not full_stop:
            return
        gap = self._clearance(spec['target'])
        if gap <= spec['max_gap']:
            self._resolve(i, st, True, f'stopped {gap / 0.3048:.1f} ft from {spec["target"]}')
        elif spec['far'] == 'fail':
            self._resolve(i, st, False, f'stopped {gap / 0.3048:.1f} ft from {spec["target"]} '
                                        f'(need <= {spec["max_gap"] / 0.3048:.0f} ft)')
        else:
            self._penalty(f'stopped {gap / 0.3048:.1f} ft from {spec["target"]}')
            st['state'] = 'passed'
            st['detail'] = 'stopped, but beyond 3 ft (penalty)'

    def _stage_stop_at_object(self, t, i, st, full_stop):
        spec = st['spec']
        target = self.props[spec['target']]
        event = self._pedestrian(spec['target'])
        active = event is None or event['state'] in ('entering', 'in_lane')
        if spec.get('require_active') and event is not None and event['state'] == 'idle':
            return
        gap = self._clearance(spec['target'])
        target_s = self.route_s(target['cur'][:2], max(0.0, self.progress - 5.0))
        if full_stop and active and gap < 6.0:
            ok = spec['min_gap'] <= gap <= spec['max_gap']
            if event is not None:
                event['release'] = t
            self._resolve(i, st, ok, f'stopped {gap / 0.3048:.1f} ft from the pedestrian '
                                     f'(need {spec["min_gap"] / 0.3048:.0f}-'
                                     f'{spec["max_gap"] / 0.3048:.0f} ft)')
        elif self.progress > target_s + 0.5 and gap > 0:
            self._resolve(i, st, False, 'did not stop for the pedestrian')

    def _stage_lane_change(self, t, i, st, full_stop):
        spec = st['spec']
        line = self.polyline(spec['centreline'])
        sign = 1 if spec['side'] == 'left' else -1
        offsets = [line.project(p)[1] * sign for p in self.footprint()]
        fully = min(offsets) > 0
        if fully and not st.get('was_fully'):
            p = self.props[spec['target']]
            along, _ = line.project(p['cur'][:2])
            front = max(line.project(q)[0] for q in self.footprint())
            st['gap'] = along - p.get('radius', 0.3) - front
        st['was_fully'] = fully
        if self.progress >= spec['s1']:
            if not fully:
                self._resolve(i, st, False, f'not fully in the {spec["side"]} lane at the '
                                            f'{spec["target"]}')
                return
            gap = st.get('gap')
            if 'min_gap' in spec and gap is not None and not \
                    spec['min_gap'] <= gap <= spec['max_gap']:
                self._resolve(i, st, False, f'lane change completed {gap / 0.3048:.1f} ft before '
                                            f'the {spec["target"]} (need '
                                            f'{spec["min_gap"] / 0.3048:.0f}-'
                                            f'{spec["max_gap"] / 0.3048:.0f} ft)')
                return
            detail = f'in the {spec["side"]} lane at the {spec["target"]}'
            if gap is not None:
                detail += f', change completed {gap / 0.3048:.1f} ft before it'
            self._resolve(i, st, True, detail)

    def _stage_reach(self, t, i, st, full_stop):
        spec = st['spec']
        if self.progress < spec['s']:
            return
        _, lateral = self.polyline(spec['centreline']).project(self.pose[:2])
        ok = -3.048 < lateral < 0 if spec['side'] == 'right' else 0 < lateral < 3.048
        self._resolve(i, st, ok, spec['label'] if ok else f'not in the {spec["label"]}')

    def _stage_park(self, t, i, st, full_stop):
        spec = st['spec']
        if not full_stop or self.progress < spec['s0']:
            return
        ok = all(inside(p, spec['box']) for p in self.footprint())
        self._resolve(i, st, ok, 'parked fully inside the space' if ok else
                      'stopped, but not fully inside the parking space')

    def _stage_answer(self, t, i, st, full_stop):
        spec = st['spec']
        if len(self.answers) <= st.setdefault('n0', len(self.answers)):
            if t - st['t0'] > spec.get('timeout', 60.0):
                self._resolve(i, st, False, 'no answer')
            return
        text = self.answers[-1][1]
        ok = all(re.search(p, text, re.I) for p in spec['patterns']) and not any(
            re.search(p, text, re.I) for p in spec.get('reject', []))
        self._resolve(i, st, ok, f'answered {text!r} (truth: {spec["truth"]})')

    def _stage_answer_signs(self, t, i, st, full_stop):
        spec = st['spec']
        phase = self.phase
        fresh = self.answers[st['n_phase']:]
        if not fresh:
            if t - st['t_phase'] > spec['timeout']:
                st.setdefault('graded', []).append((phase, None, False))
                self._next_phase(t, i, st)
            return
        variant = st['plan'][phase]
        truth = spec['labels'][variant]
        said = fresh[-1][1].strip().lower()
        said_label = 'stop sign' if re.fullmatch(r'\W*stop(\s*sign)?\W*', said) else (
            'unknown' if 'unknown' in said else said)
        st.setdefault('graded', []).append((phase, fresh[-1][1], said_label == truth))
        self.notes.append(f'phase {phase + 1}: {variant} -> {fresh[-1][1]!r} '
                          f'({"correct" if said_label == truth else "wrong"})')
        self._next_phase(t, i, st)

    def _next_phase(self, t, i, st):
        spec = st['spec']
        if self.phase + 1 < spec['phases']:
            self.phase += 1
            st['t_phase'], st['n_phase'] = t, len(self.answers)
            self._show_slot(spec['slot'], st['plan'][self.phase])
            return
        graded = st['graded']
        correct = sum(1 for g in graded if g[2])
        detail = ', '.join(f'{st["plan"][p]}={a!r}' for p, a, _ in graded)
        self._resolve(i, st, correct == len(graded), f'{correct}/{len(graded)} correct: {detail}')

    # ---- answers / output ----------------------------------------------------------------------
    def answer(self, t, text):
        if not self.started or self.finished:
            return self._flush()
        self.answers.append((t, str(text)))
        self.t = max(self.t, t)
        self._stages(t, False)
        return self._flush()

    def _finish(self):
        if self.finished:
            return
        self.finished = True
        for _, st in self.queue:
            if st['state'] in ('pending', 'active'):
                st['state'] = 'not reached'

    def awaiting_answer(self):
        _, st = self._current()
        return bool(st and st['state'] == 'active' and st['spec']['type'].startswith('answer'))

    def status(self):
        i, st = self._current()
        return dict(
            scenario=self.sc['id'], started=self.started, finished=self.finished,
            elapsed=round(self.elapsed, 2), progress=round(self.progress, 2),
            route_length=self.sc['route_length'],
            step=self.steps[i]['name'] if i is not None else None,
            stage=st['spec']['type'] if st else None,
            awaiting_answer=self.awaiting_answer(),
            phase=(self.phase + 1) if self.phase is not None else None,
            failures=list(self.failures), notes=self.notes[-5:])

    def truth(self):
        """Evaluation-only ground truth; never give this to the system under test."""
        props = {n: dict(type=p['type'], variant=p.get('variant'), visible=p['visible'],
                         pose=[round(v, 3) for v in p['cur']])
                 for n, p in self.props.items()}
        peds = {e['model']: e['state'] for e in self.events if e['type'] == 'pedestrian'}
        phase_variant = None
        _, st = self._current()
        if st and st['spec']['type'] == 'answer_signs' and self.phase is not None:
            phase_variant = st['plan'][self.phase]
        return dict(props=props, slots=dict(self.slots), pedestrians=peds,
                    phase=self.phase, phase_variant=phase_variant,
                    robot=[round(v, 4) for v in self.pose] if self.pose else None,
                    progress=self.progress)

    def result(self):
        steps = []
        for step in self.steps:
            stages = [dict(type=st['spec']['type'], state=st['state'], detail=st['detail'])
                      for st in step['stages']]
            passed = not step['fails'] and all(s['state'] == 'passed' for s in stages)
            if self.finished and not stages and step['s1'] is not None:
                passed = passed and self.progress >= step['s1'] - 0.5
            steps.append(dict(name=step['name'], passed=passed, stages=stages,
                              penalties=step['penalties'], failures=step['fails']))
        passed_steps = sum(1 for s in steps if s['passed'])
        mean = self.speed_sum / self.speed_n if self.speed_n else 0.0
        return dict(
            scenario=self.sc['id'], title=self.sc['title'], rules=self.sc['rules'],
            finished=self.finished, passed=self.finished and not self.failures and
            passed_steps == len(steps),
            score=f'{passed_steps}/{len(steps)}', steps=steps, failures=self.failures,
            penalties=sum(len(s['penalties']) for s in steps),
            time_s=round(self.elapsed, 2), distance_m=round(self.distance, 2),
            max_speed_mph=round(self.max_speed / MPH, 2), mean_speed_mph=round(mean / MPH, 2),
            rules_speed_mph=self.sc['speed_mph'], slots=dict(self.slots),
            answers=[a[1] for a in self.answers], notes=self.notes)
