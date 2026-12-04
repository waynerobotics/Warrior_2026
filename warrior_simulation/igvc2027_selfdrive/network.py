"""Two-lane road network for the Self Drive reconstruction, in local metres.

Everything here is pure geometry in the course's local (u, v) frame: +u east
along the parking rows, +v north. The builder rotates the results into the
shared ENU frame. Traffic keeps right; every road has one lane per direction.
"""

import math


def rounded_rect_inside(point, rect, radii):
    """True if point is inside a rectangle with per-corner fillet radii."""
    u, v = point
    u0, v0, u1, v1 = rect
    if not (u0 <= u <= u1 and v0 <= v <= v1):
        return False
    for (cu, cv), r in zip(((u0, v0), (u1, v0), (u1, v1), (u0, v1)), radii):
        su = 1 if cu == u0 else -1
        sv = 1 if cv == v0 else -1
        centre = (cu + su * r, cv + sv * r)
        if su * (u - centre[0]) < 0 and sv * (v - centre[1]) < 0:
            if math.dist((u, v), centre) > r:
                return False
    return True


def rounded_rect_path(rect, radii, step=0.5, arc_step=0.25, north_gaps=()):
    """Boundary of a rounded rectangle, counterclockwise from the south edge.

    radii are (sw, se, ne, nw). north_gaps are (u_a, u_b) openings cut out of
    the north edge. Returns a list of open polylines when gaps are given,
    otherwise one closed polyline (first point not repeated).
    """
    u0, v0, u1, v1 = rect
    sw, se, ne, nw = radii
    points = []

    def line(a, b, breaks=()):
        length = math.dist(a, b)
        stops = sorted({0.0, *(abs(x - a[0]) / length for x in breaks if
                               min(a[0], b[0]) < x < max(a[0], b[0])),
                        *(i * step / length for i in range(1, math.ceil(length / step)))})
        points.extend([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t] for t in stops)

    def arc(centre, r, a0, a1):
        count = max(2, math.ceil(abs(a1 - a0) * r / arc_step))
        points.extend([centre[0] + r * math.cos(a0 + (a1 - a0) * i / count),
                       centre[1] + r * math.sin(a0 + (a1 - a0) * i / count)]
                      for i in range(count))

    line((u0 + sw, v0), (u1 - se, v0))
    arc((u1 - se, v0 + se), se, -math.pi / 2, 0)
    line((u1, v0 + se), (u1, v1 - ne))
    arc((u1 - ne, v1 - ne), ne, 0, math.pi / 2)
    line((u1 - ne, v1), (u0 + nw, v1), [x for gap in north_gaps for x in gap])
    arc((u0 + nw, v1 - nw), nw, math.pi / 2, math.pi)
    line((u0, v1 - nw), (u0, v0 + sw))
    arc((u0 + sw, v0 + sw), sw, math.pi, 3 * math.pi / 2)
    if not north_gaps:
        return points

    def in_gap(a, b):
        if abs(a[1] - v1) > 1e-9 or abs(b[1] - v1) > 1e-9:
            return False
        middle = (a[0] + b[0]) / 2
        return any(min(gap) < middle < max(gap) for gap in north_gaps)

    count = len(points)
    edges = [not in_gap(points[i], points[(i + 1) % count]) for i in range(count)]
    start = next(i for i in range(count) if not edges[i - 1] and edges[i])
    pieces, current = [], []
    for k in range(count):
        i = (start + k) % count
        if edges[i]:
            current = current or [points[i]]
            current.append(points[(i + 1) % count])
        elif current:
            pieces.append(current)
            current = []
    if current:
        pieces.append(current)
    return pieces


def polyline_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def dashes(points, dash, gap, skip=lambda p: False, offset=0.0):
    """Split a polyline into dash polylines, dropping dashes that touch skip()."""
    result, current, travelled = [], [], -offset
    period = dash + gap
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        steps = max(1, math.ceil(length / 0.1))
        for i in range(steps):
            t = i / steps
            p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
            phase = (travelled + length * t) % period
            if phase < dash:
                current.append(p)
            elif current:
                result.append(current)
                current = []
        travelled += length
    if current:
        current.append(list(points[-1]))
        result.append(current)
    return [d for d in result if len(d) > 1 and not any(skip(p) for p in d)]


class Network:
    """Outer loop plus one north-south and one east-west cross street."""

    def __init__(self, road, parking):
        self.h = road['lane_width_m']
        self.tape = road['tape_width_m']
        self.bar_width = road['stop_bar_width_m']
        self.dash = road['center_dash_m']
        self.gap = road['center_gap_m']
        self.R = road['loop_corner_radius_m']
        self.f = road['intersection_fillet_m']
        self.u0, self.u1 = road['loop_u']
        self.v0, self.v1 = road['loop_v']
        self.cu, self.cv = road['cross_u'], road['cross_v']
        self.zone = self.h + self.f      # intersection centre to stop bar
        h, f, R = self.h, self.f, self.R
        # Roads: name -> (axis along which it runs, fixed coordinate).
        self.roads = {'S': ('u', self.v0), 'M': ('u', self.cv), 'N': ('u', self.v1),
                      'W': ('v', self.u0), 'C': ('v', self.cu), 'E': ('v', self.u1)}
        self.intersections = {
            'X': (self.cu, self.cv), 'TW': (self.u0, self.cv), 'TE': (self.u1, self.cv),
            'TS': (self.cu, self.v0), 'TN': (self.cu, self.v1)}
        self.corners = {('S', 'W'): (self.u0 + R, self.v0 + R),
                        ('S', 'E'): (self.u1 - R, self.v0 + R),
                        ('N', 'E'): (self.u1 - R, self.v1 - R),
                        ('N', 'W'): (self.u0 + R, self.v1 - R)}
        self.outer = ((self.u0 - h, self.v0 - h, self.u1 + h, self.v1 + h), (R + h,) * 4)
        self.islands = {
            'SW': ((self.u0 + h, self.v0 + h, self.cu - h, self.cv - h), (R - h, f, f, f)),
            'SE': ((self.cu + h, self.v0 + h, self.u1 - h, self.cv - h), (f, R - h, f, f)),
            'NE': ((self.cu + h, self.cv + h, self.u1 - h, self.v1 - h), (f, f, R - h, f)),
            'NW': ((self.u0 + h, self.cv + h, self.cu - h, self.v1 - h), (f, f, f, R - h)),
        }
        edge = self.v1 + h
        w, d = parking['spot_width_m'], parking['spot_depth_m']
        self.bays = {
            'pull_in': (parking['pull_in_u'], edge, parking['pull_in_u'] + w, edge + d),
            'pull_out': (parking['pull_out_u'], edge, parking['pull_out_u'] + w, edge + d),
            'parallel': (parking['parallel_u'], edge,
                         parking['parallel_u'] + parking['parallel_length_m'],
                         edge + parking['parallel_depth_m']),
        }

    # ---- paint -------------------------------------------------------------
    def white_lines(self):
        """Solid white boundary polylines: islands, outer edge, parking bays."""
        lines = []
        for rect, radii in self.islands.values():
            path = rounded_rect_path(rect, radii)
            lines.append(path + [path[0]])
        gaps = [(b[0], b[2]) for b in self.bays.values()]
        lines += rounded_rect_path(*self.outer, north_gaps=gaps)
        for u0, v0, u1, v1 in self.bays.values():
            lines.append([[u0, v0], [u0, v1], [u1, v1], [u1, v0]])
        return lines

    def centre_lines(self):
        """Full road centrelines (for lane tests), loop first."""
        loop = rounded_rect_path((self.u0, self.v0, self.u1, self.v1), (self.R,) * 4)
        return {'loop': loop + [loop[0]],
                'M': [[self.u0, self.cv], [self.u1, self.cv]],
                'C': [[self.cu, self.v0], [self.cu, self.v1]]}

    def yellow_dashes(self):
        def near_intersection(p):
            return any(math.dist(p, x) < self.zone for x in self.intersections.values())
        result = []
        for line in self.centre_lines().values():
            result += dashes(line, self.dash, self.gap, near_intersection)
        return result

    def approaches(self):
        """Stop-controlled approaches: id -> (intersection, travel direction)."""
        east, west, north, south = (1, 0), (-1, 0), (0, 1), (0, -1)
        return {'X_eb': ('X', east), 'X_wb': ('X', west),
                'X_nb': ('X', north), 'X_sb': ('X', south),
                'TW_wb': ('TW', west), 'TE_eb': ('TE', east),
                'TS_sb': ('TS', south), 'TN_nb': ('TN', north)}

    def stop_bar(self, approach):
        """Bar across the right lane: (near-side centre point, far end, direction)."""
        name, d = self.approaches()[approach]
        p = self.intersections[name]
        right = (d[1], -d[0])
        base = [p[0] - d[0] * self.zone, p[1] - d[1] * self.zone]
        return base, [base[0] + right[0] * self.h, base[1] + right[1] * self.h], d

    def drivable(self, point):
        if any(b[0] <= point[0] <= b[2] and b[1] <= point[1] <= b[3] for b in self.bays.values()):
            return True
        return rounded_rect_inside(point, *self.outer) and not any(
            rounded_rect_inside(point, *island) for island in self.islands.values())

    # ---- lanes ---------------------------------------------------------------
    def lane_offset(self, lane):
        """Signed offset to the right of the road centreline."""
        return {'right': self.h / 2, 'left': -self.h / 2}[lane]

    def lane_point(self, road, direction, s, lane='right'):
        """Point on a lane line; s is the coordinate along the road."""
        axis, fixed = self.roads[road]
        d = (direction, 0) if axis == 'u' else (0, direction)
        right = (d[1], -d[0])
        o = self.lane_offset(lane)
        if axis == 'u':
            return [s + right[0] * o, fixed + right[1] * o]
        return [fixed + right[0] * o, s + right[1] * o]


def heading(d):
    return math.atan2(d[1], d[0])


class Route:
    """Reference path: lane lines joined by fillets, lane changes and free moves.

    Samples carry an explicit yaw (holonomic manoeuvres) or follow the tangent.
    """

    def __init__(self, net, road, direction, s, lane='right', step=0.1):
        self.net, self.step = net, step
        self.road, self.dir, self.lane = road, direction, lane
        self.points = [net.lane_point(road, direction, s, lane)]
        self.yaws = [None]
        self.marks = {}

    @property
    def d(self):
        axis = self.net.roads[self.road][0]
        return (self.dir, 0) if axis == 'u' else (0, self.dir)

    @property
    def s(self):
        return polyline_length(self.points)

    def mark(self, name):
        self.marks[name] = self.s
        return self

    def _add(self, point, yaw=None):
        if math.dist(point, self.points[-1]) > 1e-9:
            self.points.append(list(point))
            self.yaws.append(yaw)

    def _coord(self, point):
        return point[0] if self.net.roads[self.road][0] == 'u' else point[1]

    def go(self, s):
        """Straight along the current lane to road coordinate s."""
        a = self.points[-1]
        b = self.net.lane_point(self.road, self.dir, s, self.lane)
        n = max(1, math.ceil(math.dist(a, b) / self.step))
        for i in range(1, n + 1):
            self._add([a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n])
        return self

    def change_lane(self, s_end, lane):
        """Cosine S-curve into the other lane, ending at road coordinate s_end."""
        a = self.points[-1]
        o0, o1 = self.net.lane_offset(self.lane), self.net.lane_offset(lane)
        start, d = self._coord(a), self.dir
        right = (self.d[1], -self.d[0])
        length = abs(s_end - start)
        n = max(2, math.ceil(length / self.step))
        for i in range(1, n + 1):
            t = i / n
            o = o0 + (o1 - o0) * (1 - math.cos(math.pi * t)) / 2
            s = start + d * length * t
            centre = self.net.lane_point(self.road, self.dir, s, 'right')
            base = [centre[0] - right[0] * self.net.h / 2, centre[1] - right[1] * self.net.h / 2]
            self._add([base[0] + right[0] * o, base[1] + right[1] * o])
        self.lane = lane
        return self

    def turn(self, road, direction, lane='right', radius=None, change_at=None):
        """Turn onto another road.

        Loop corners follow the corner circle (optionally changing lane over
        the fraction change_at=(a, b) of the arc); intersections use a fillet
        between the two lane lines.
        """
        net = self.net
        old_d = self.d
        old_road, old_lane = self.road, self.lane
        self.road, self.dir = road, direction
        new_d = self.d
        left = old_d[0] * new_d[1] - old_d[1] * new_d[0] > 0
        sign = 1 if left else -1
        key = tuple(sorted((old_road, road), key=lambda r: 'SNWE'.index(r) if r in 'SNWE' else 9))
        if key in net.corners and radius is None:
            centre = net.corners[key]
            r0 = net.R + net.lane_offset(old_lane) * sign
            r1 = net.R + net.lane_offset(lane) * sign
            # The arc starts where the incoming lane line touches the circle.
            a0 = heading(old_d) - sign * math.pi / 2
            a1 = heading(new_d) - sign * math.pi / 2
            sweep = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
            ca, cb = change_at or (0.0, 0.0)
            # Straight to the arc start, then along the arc.
            start = [centre[0] + r0 * math.cos(a0), centre[1] + r0 * math.sin(a0)]
            self.road, self.dir, self.lane = old_road, (old_d[0] or old_d[1]), old_lane
            self.go(self._coord(start))
            self.road, self.dir, self.lane = road, direction, lane
            n = max(4, math.ceil(abs(sweep) * max(r0, r1) / self.step))
            for i in range(1, n + 1):
                t = i / n
                if cb > ca:
                    k = min(1, max(0, (t - ca) / (cb - ca)))
                    r = r0 + (r1 - r0) * (1 - math.cos(math.pi * k)) / 2
                else:
                    r = r1 if t == 1 else r0
                a = a0 + sweep * t
                self._add([centre[0] + r * math.cos(a), centre[1] + r * math.sin(a)])
            return self
        if radius is None:
            radius = net.f + net.h / 2 if not left else net.f + 1.5 * net.h
        # Vertex where the two lane lines cross.
        p_old = self.points[-1]
        p_new = net.lane_point(road, direction, 0.0, lane)
        if old_d[0]:            # old road runs along u, new along v
            vertex = [p_new[0], p_old[1]]
        else:
            vertex = [p_old[0], p_new[1]]
        a = [vertex[0] - old_d[0] * radius, vertex[1] - old_d[1] * radius]
        self.road, self.dir, self.lane = old_road, (old_d[0] or old_d[1]), old_lane
        self.go(self._coord(a))
        self.road, self.dir, self.lane = road, direction, lane
        normal = (-old_d[1], old_d[0]) if left else (old_d[1], -old_d[0])
        centre = [a[0] + normal[0] * radius, a[1] + normal[1] * radius]
        a0 = math.atan2(a[1] - centre[1], a[0] - centre[0])
        n = max(4, math.ceil(math.pi / 2 * radius / self.step))
        for i in range(1, n + 1):
            ang = a0 + sign * math.pi / 2 * i / n
            self._add([centre[0] + radius * math.cos(ang), centre[1] + radius * math.sin(ang)])
        return self

    def line(self, point, yaw=None, reverse=False):
        """Free straight move (parking). yaw blends linearly to the target."""
        a = self.points[-1]
        start_yaw = self.current_yaw()
        n = max(1, math.ceil(math.dist(a, point) / self.step))
        tangent = math.atan2(point[1] - a[1], point[0] - a[0]) + (math.pi if reverse else 0)
        target = tangent if yaw is None else yaw
        delta = (target - start_yaw + math.pi) % (2 * math.pi) - math.pi
        for i in range(1, n + 1):
            t = i / n
            self._add([a[0] + (point[0] - a[0]) * t, a[1] + (point[1] - a[1]) * t],
                      start_yaw + delta * t)
        return self

    def current_yaw(self, index=-1):
        if self.yaws[index] is not None:
            return self.yaws[index]
        i = index % len(self.points)
        a = self.points[max(0, i - 1)]
        b = self.points[i] if i else self.points[min(1, len(self.points) - 1)]
        if a == b:
            return heading(self.d)
        return math.atan2(b[1] - a[1], b[0] - a[0])

    def samples(self):
        """[(u, v, yaw, s)], yaw filled from tangents where not explicit."""
        result, s = [], 0.0
        for i, p in enumerate(self.points):
            if i:
                s += math.dist(self.points[i - 1], p)
            if self.yaws[i] is not None:
                yaw = self.yaws[i]
            else:
                j = min(i + 1, len(self.points) - 1)
                k = j - 1 if j > 0 else 0
                a, b = self.points[k], self.points[j]
                yaw = math.atan2(b[1] - a[1], b[0] - a[0]) if a != b else heading(self.d)
            result.append((p[0], p[1], yaw, s))
        return result
