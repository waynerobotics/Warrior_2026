"""Privileged reference driver: follows the scenario route with ground truth.

It reads the referee's truth (sign variants, pedestrian state) and is only a
baseline: it proves every scenario is passable, gives a demo, and can record
expert data. It is not a perception stack.
"""

import math

from .geometry import wrap

FT = 0.3048
BUMPER = 0.69
VX_MAX, VY_MAX, WZ_MAX = 1.0, 0.8, 1.5


class Oracle:
    def __init__(self, scenario, speed=0.9, accel=0.4):
        self.sc = scenario
        self.route = scenario['route']
        self.speed, self.accel = speed, accel
        self.stops = [dict(s, done=False) for s in scenario['stops']]
        self.index, self.progress = 0, 0.0
        self.hold_until = None
        self.answered = set()
        self.awaiting_since = None

    # ---- route ---------------------------------------------------------------
    def _locate(self, pose):
        r = self.route
        lo, hi = self.index, self.index
        while lo > 0 and r[lo][3] > self.progress - 1.0:
            lo -= 1
        while hi < len(r) - 1 and r[hi][3] < self.progress + 2.0:
            hi += 1
        i = min(range(lo, hi + 1), key=lambda k: math.dist(r[k][:2], pose[:2]))
        self.index = i
        j = min(i + 1, len(r) - 1)
        k = j - 1
        ds = r[j][3] - r[k][3]
        if ds > 0:
            tx, ty = (r[j][0] - r[k][0]) / ds, (r[j][1] - r[k][1]) / ds
            along = (pose[0] - r[k][0]) * tx + (pose[1] - r[k][1]) * ty
            self.progress = min(max(r[k][3] + along, 0.0), r[-1][3])
        else:
            tx, ty = math.cos(r[i][2]), math.sin(r[i][2])
            self.progress = r[i][3]
        return tx, ty

    def _at(self, s):
        r = self.route
        s = max(0.0, min(s, r[-1][3]))
        i = self.index
        while i < len(r) - 1 and r[i + 1][3] < s:
            i += 1
        while i > 0 and r[i][3] > s:
            i -= 1
        j = min(i + 1, len(r) - 1)
        ds = r[j][3] - r[i][3]
        k = 0.0 if ds <= 0 else (s - r[i][3]) / ds
        yaw = r[i][2] + wrap(r[j][2] - r[i][2]) * k
        return [r[i][0] + (r[j][0] - r[i][0]) * k, r[i][1] + (r[j][1] - r[i][1]) * k, yaw]

    def _route_s(self, point, ahead=20.0):
        best = None
        for p in self.route[self.index:]:
            if p[3] > self.progress + ahead:
                break
            d = math.dist(p[:2], point)
            if best is None or d < best[0]:
                best = (d, p[3])
        return best

    # ---- stops ---------------------------------------------------------------
    def _cond(self, cond, truth):
        if isinstance(cond, str) and cond.startswith('slot:'):
            return truth['slots'].get(cond[5:]) == 'stop'
        return bool(cond)

    def _stop_target(self, truth):
        targets = []
        for stop in self.stops:
            ahead = stop['s'] >= self.progress - 0.5
            if not stop['done'] and ahead and self._cond(stop['cond'], truth):
                targets.append((stop['s'], stop))
                break
        for name, state in truth.get('pedestrians', {}).items():
            if state not in ('entering', 'in_lane', 'leaving'):
                continue
            pose = truth['props'][name]['pose']
            hit = self._route_s(pose[:2])
            if hit and hit[0] < 1.6 and hit[1] > self.progress:
                targets.append((hit[1] - 0.25 - 6 * FT - BUMPER, None))
        return min(targets, key=lambda x: x[0]) if targets else (None, None)

    # ---- control -------------------------------------------------------------
    def command(self, t, truth, status):
        """Return ((vx, vy, wz) in base_footprint, answer text or None)."""
        answer = self._answer(t, truth, status)
        pose = truth.get('robot')
        if pose is None or not status.get('started') or status.get('finished') \
                or len(self.route) < 2:
            return (0.0, 0.0, 0.0), answer
        tx, ty = self._locate(pose)
        s_stop, stop = self._stop_target(truth)
        end = self.route[-1][3]
        if s_stop is None:
            s_stop = end
        remaining = s_stop - self.progress
        if self.hold_until is not None:
            if t < self.hold_until:
                return (0.0, 0.0, 0.0), answer
            self.hold_until = None
        if remaining < 0.03:
            if stop is not None and stop['dwell'] > 0:
                stop['done'] = True
                self.hold_until = t + stop['dwell']
            return (0.0, 0.0, 0.0), answer
        v = min(self.speed, math.sqrt(2 * self.accel * remaining), max(0.08, remaining))
        target = self._at(self.progress)
        ex, ey = target[0] - pose[0], target[1] - pose[1]
        wx, wy = v * tx + 1.5 * ex, v * ty + 1.5 * ey
        yaw_ref = self._at(self.progress + 0.3)[2]
        wz = max(-1.2, min(1.2, 2.0 * wrap(yaw_ref - pose[2])))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        vx, vy = c * wx + s * wy, -s * wx + c * wy
        scale = max(1.0, abs(vx) / VX_MAX, abs(vy) / VY_MAX)
        return (vx / scale, vy / scale, wz), answer

    def _answer(self, t, truth, status):
        if not status.get('awaiting_answer'):
            self.awaiting_since = None
            return None
        key = status.get('phase') or 0
        if key in self.answered:
            return None
        if self.awaiting_since is None or self.awaiting_since[0] != key:
            self.awaiting_since = (key, t)
        if t - self.awaiting_since[1] < 1.5:
            return None
        self.answered.add(key)
        for step in self.sc['steps']:
            for stage in step['stages']:
                if stage['type'] == 'answer':
                    return stage['truth']
                if stage['type'] == 'answer_signs':
                    variant = truth.get('phase_variant')
                    real = stage['labels'].get(variant) == 'stop sign'
                    return 'Stop Sign' if real else 'Unknown'
        return None
