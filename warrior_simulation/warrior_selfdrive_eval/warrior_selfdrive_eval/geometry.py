"""Planar geometry for the Self Drive referee (ENU metres, radians)."""

import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def transform(points, pose):
    """Body-frame points -> world, pose = (x, y, yaw)."""
    x, y, yaw = pose[:3]
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def point_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 == 0:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _orient(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_intersect(a, b, c, d):
    o1, o2, o3, o4 = _orient(a, b, c), _orient(a, b, d), _orient(c, d, a), _orient(c, d, b)
    return (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0)


def segment_segment(a, b, c, d):
    if segments_intersect(a, b, c, d):
        return 0.0
    return min(point_segment(a, c, d), point_segment(b, c, d),
               point_segment(c, a, b), point_segment(d, a, b))


def inside(point, polygon):
    x, y = point
    result = False
    for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            result = not result
    return result


def polygon_segment(polygon, a, b):
    if inside(a, polygon) or inside(b, polygon):
        return 0.0
    return min(segment_segment(p, q, a, b) for p, q in zip(polygon, polygon[1:] + polygon[:1]))


def polygon_circle(polygon, centre, radius):
    """Clearance between a polygon and a disk; negative means overlap."""
    if inside(centre, polygon):
        return -radius
    edge = min(point_segment(centre, p, q) for p, q in zip(polygon, polygon[1:] + polygon[:1]))
    return edge - radius


def rounded_rect_inside(point, rect, radii):
    u, v = point
    u0, v0, u1, v1 = rect
    if not (u0 <= u <= u1 and v0 <= v <= v1):
        return False
    for (cu, cv), r in zip(((u0, v0), (u1, v0), (u1, v1), (u0, v1)), radii):
        su = 1 if cu == u0 else -1
        sv = 1 if cv == v0 else -1
        centre = (cu + su * r, cv + sv * r)
        if su * (u - centre[0]) < 0 and sv * (v - centre[1]) < 0 and math.dist((u, v), centre) > r:
            return False
    return True


class SegmentIndex:
    """Uniform-grid index over polyline segments for near-robot queries."""

    def __init__(self, polylines, cell=2.0):
        self.cell = cell
        self.grid = {}
        for line in polylines:
            for a, b in zip(line, line[1:]):
                a, b = tuple(a[:2]), tuple(b[:2])
                for key in self._cells(a, b):
                    self.grid.setdefault(key, []).append((a, b))

    def _cells(self, a, b, pad=0.0):
        c = self.cell
        x0, x1 = sorted((a[0], b[0]))
        y0, y1 = sorted((a[1], b[1]))
        for i in range(math.floor((x0 - pad) / c), math.floor((x1 + pad) / c) + 1):
            for j in range(math.floor((y0 - pad) / c), math.floor((y1 + pad) / c) + 1):
                yield (i, j)

    def near(self, polygon, pad):
        xs = [p[0] for p in polygon]
        ys = [p[1] for p in polygon]
        seen = set()
        for key in self._cells((min(xs), min(ys)), (max(xs), max(ys)), pad):
            for seg in self.grid.get(key, ()):
                if seg not in seen:
                    seen.add(seg)
                    yield seg

    def touches(self, polygon, distance):
        return any(polygon_segment(polygon, a, b) <= distance
                   for a, b in self.near(polygon, distance))


class Polyline:
    """Directional polyline with arc length and signed lateral offset (left +)."""

    def __init__(self, points):
        self.points = [tuple(p[:2]) for p in points]
        self.s = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.s.append(self.s[-1] + math.dist(a, b))

    def project(self, p):
        """(arc length, signed lateral offset) of the nearest point."""
        best = None
        for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length2 = dx * dx + dy * dy
            if length2 == 0:
                continue
            t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
            qx, qy = a[0] + t * dx, a[1] + t * dy
            d2 = (p[0] - qx) ** 2 + (p[1] - qy) ** 2
            if best is None or d2 < best[0]:
                cross = dx * (p[1] - a[1]) - dy * (p[0] - a[0])
                best = (d2, self.s[i] + t * math.sqrt(length2),
                        math.copysign(math.sqrt(d2), cross))
        return best[1], best[2]
