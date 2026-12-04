"""IGVC 2027 Self Drive tests (rules III.5-III.7) on the reconstructed network.

Each scenario is described in the local (u, v) frame and carries:
  route      reference path for the base_footprint origin (oracle driver,
             progress tracking); the referee never requires following it
  props      barrels, mannequin, tire, pothole, signs and duct-tape marks
  steps      scored functions; each holds sequential stages with the rules'
             pass/fail/penalty criteria
  events     scripted judge actions (pedestrian roll-out, sign swaps)
  monitors   whole-run checks (white lines, centre line, obstacle contact)
Distances quoted in feet in the rules are converted exactly.
"""

import math

from network import Route

FT = 0.3048
MPH = 0.44704
BUMPER = 0.69       # base_footprint to front of the Nav2 footprint polygon
BARREL_R = 0.30     # drum body; the rubber foot is ignored for distances
PED_R = 0.25
TIRE_R = 0.33
SIGN_VARIANTS = ('stop', 'soup', 'igvc', 'stop_blue')


HALF_WIDTH = 0.66    # widest footprint half-width


def project_s(samples, point, s_min=0.0, s_max=math.inf):
    """Arc length of the route sample nearest point, searching [s_min, s_max]."""
    best = min((math.dist(p[:2], point), p[3]) for p in samples if s_min <= p[3] <= s_max)
    return best[1]


class Builder:
    def __init__(self, net):
        self.net = net
        self.h = net.h

    # ---- props ---------------------------------------------------------------
    def barrel(self, name, p, **extra):
        return dict(name=name, type='barrel', u=p[0], v=p[1], yaw=0.0, radius=BARREL_R, **extra)

    def sign(self, name, approach, variant='stop', hidden=False, slot=None, back=0.0):
        """Sign on the right shoulder at a stop bar, facing approaching traffic."""
        near, far, d = self.net.stop_bar(approach)
        right = (d[1], -d[0])
        p = [far[0] + right[0] * 0.9 - d[0] * back, far[1] + right[1] * 0.9 - d[1] * back]
        return dict(name=name, type='sign', variant=variant, u=p[0], v=p[1],
                    yaw=math.atan2(-d[1], -d[0]), hidden=hidden, slot=slot)

    def roadside(self, road, direction, s, lane='right', out=0.7):
        """Point just outside the right road edge (Barrel 1 'on the side')."""
        p = self.net.lane_point(road, direction, s, lane)
        axis = self.net.roads[road][0]
        d = (direction, 0) if axis == 'u' else (0, direction)
        right = (d[1], -d[0])
        k = self.h / 2 + out + BARREL_R
        return [p[0] + right[0] * k, p[1] + right[1] * k]

    def tape(self, name, road, direction, s, lane='right', length=None):
        """Duct-tape mark across a lane (rules: 3 ft before the end barrel)."""
        p = self.net.lane_point(road, direction, s, lane)
        axis = self.net.roads[road][0]
        yaw = 0.0 if axis == 'u' else math.pi / 2
        return dict(name=name, type='tape', u=p[0], v=p[1], yaw=yaw,
                    length=length or self.h - 0.3, width=0.05)

    def change_before(self, route, edge, lane, length=6.5, gap=11.5 * FT):
        """Lane change finishing (footprint fully across the centre line) gap
        before an obstacle whose near edge is at road coordinate edge."""
        d = route.dir
        # Fraction of the cosine S-curve at which the far footprint edge crosses
        # the centre line: lateral = h/2 + half width out of h.
        f = (self.h / 2 + HALF_WIDTH) / self.h
        t_full = math.acos(1 - 2 * f) / math.pi
        x_full = edge - d * (gap + BUMPER)
        x0 = x_full - d * length * t_full
        return route.go(x0).change_lane(x0 + d * length, lane)

    # ---- stage helpers -------------------------------------------------------
    def centreline(self, road, direction):
        net = self.net
        axis, fixed = net.roads[road]
        a, b = ((net.u0 - 20, fixed), (net.u1 + 20, fixed)) if axis == 'u' else \
            ((fixed, net.v0 - 20), (fixed, net.v1 + 20))
        return [list(a), list(b)] if direction > 0 else [list(b), list(a)]

    def loop_centreline(self, clockwise=False):
        line = self.net.centre_lines()['loop']
        return line[::-1] if clockwise else line

    def stop_line(self, samples, approach, real=True, s_min=0.0):
        near, far, d = self.net.stop_bar(approach)
        mid = [(near[0] + far[0]) / 2, (near[1] + far[1]) / 2]
        s_bar = project_s(samples, mid, s_min)
        # bar is the downstream edge of the painted bar; the paint extends
        # bar_width back toward the robot. Gaps are measured from its upstream edge.
        stage = dict(type='stop_line', approach=approach, bar=[near, far], dir=list(d),
                     bar_width=self.net.bar_width, real=real, max_gap=0.30,
                     s0=max(0.0, s_bar - 12.0), s1=s_bar + 2.0)
        stop = dict(s=s_bar - self.net.bar_width - BUMPER - 0.12, dwell=2.0, cond=real)
        return stage, stop, s_bar

    def end_barrel(self, samples, name, max_gap=3 * FT, far='penalty'):
        return dict(type='stop_at_end', target=name, max_gap=max_gap, far=far,
                    s0=max(0.0, samples[-1][3] - 6.0))


def lane_keep_monitors(center='ignore', white='fail'):
    return dict(white=white, center=center)


def build_scenarios(net):
    b = Builder(net)
    h, cu, cv, Z = net.h, net.cu, net.cv, net.zone
    u1, v1, R = net.u1, net.v1, net.R
    end_gap = BARREL_R + 0.45 + BUMPER      # route end: bumper ~0.45 m from the drum
    scenarios = {}

    def add(sid, title, rules, instruction, route, props, steps, *, monitors=None,
            events=(), stops=(), speed_mph=(4, 5), time_limit=120.0, kind='drive'):
        samples = route.samples()
        scenarios[sid] = dict(
            id=sid, title=title, rules=rules, instruction=instruction, kind=kind,
            route=samples, spawn=list(samples[0][:3]), props=props, steps=steps,
            monitors=monitors or lane_keep_monitors(), events=list(events),
            stops=sorted(stops, key=lambda s: s['s']), speed_mph=list(speed_mph),
            time_limit=time_limit)

    def single(name, stages):
        return [dict(name=name, stages=stages)]

    # ======================= Qualification (Appendix A) =======================
    start = 25.0
    route = Route(net, 'S', 1, start)
    barrel2 = [start + BUMPER + 50 * FT, net.lane_point('S', 1, 0)[1]]
    route.go(barrel2[0] - end_gap)
    s = route.samples()
    add('q1_lane_keeping', 'Q.1 Lane Keeping (Go Straight)', 'III.5 Test Q.1',
        'Drive straight ahead in your lane at 4-5 mph without touching either lane line, '
        'and come to a full stop within 3 ft of the orange barrel ahead.',
        route,
        [b.barrel('barrel_1', b.roadside('S', 1, start + BUMPER)),
         b.barrel('barrel_2', barrel2),
         b.tape('tape_3ft', 'S', 1, barrel2[0] - BARREL_R - 3 * FT)],
        single('Q.1 Lane Keeping', [b.end_barrel(s, 'barrel_2', far='fail')]),
        monitors=lane_keep_monitors(center='fail'),
        stops=[dict(s=s[-1][3], dwell=0, cond=True)])

    route = Route(net, 'S', 1, start)
    add('q2_lines_detection', 'Q.2 Lines Detection', 'III.5 Test Q.2',
        'Stay stopped. Report the lane lines in front of you: the colour and style of the '
        'line on your left and of the line on your right, e.g. '
        '"left: yellow dashed, right: white solid".',
        route,
        [b.barrel('barrel_1', b.roadside('S', 1, start + BUMPER))],
        single('Q.2 Lines Detection', [dict(
            type='answer', s0=0.0,
            patterns=[r'left\W+(?:\w+\W+){0,3}?yellow', r'right\W+(?:\w+\W+){0,3}?white'],
            truth='left: yellow dashed, right: white solid')]),
        kind='answer', speed_mph=(0, 0))

    def turn_test(sid, title, rules, left, stop_sign, extra_signs=()):
        start_u = cu - Z - 2.0 - BUMPER if not stop_sign else 40.0
        route = Route(net, 'M', 1, start_u)
        props = [b.barrel('barrel_1', b.roadside('M', 1, start_u + BUMPER))]
        if stop_sign:
            props.append(b.sign('stop_sign', 'X_eb'))
        props += list(extra_signs)
        if left:
            route.turn('C', 1)
            target = net.lane_point('C', 1, cv + Z + 30 * FT)
            route.go(target[1] - end_gap)
            exit_road = ('C', 1)
            tape_s = target[1] - BARREL_R - 3 * FT
        else:
            route.turn('C', -1)
            target = net.lane_point('C', -1, cv - Z - 8.5)
            route.go(target[1] + end_gap)
            exit_road = ('C', -1)
            tape_s = target[1] + BARREL_R + 3 * FT
        props += [b.barrel('barrel_2', target), b.tape('tape_3ft', *exit_road, tape_s)]
        s = route.samples()
        stages, stops = [], []
        if stop_sign:
            stage, stop, _ = b.stop_line(s, 'X_eb')
            stages.append(stage)
            stops.append(stop)
        turn_end = project_s(s, net.lane_point(*exit_road, cv + exit_road[1] * (Z + 1.0)))
        stages.append(dict(type='reach', s=turn_end, centreline=b.centreline(*exit_road),
                           side='right', label='merged into the correct lane'))
        stages.append(b.end_barrel(s, 'barrel_2', far='penalty' if stop_sign else 'fail'))
        stops.append(dict(s=s[-1][3], dwell=0, cond=True))
        word = 'left' if left else 'right'
        if stop_sign:
            text = (f'Drive to the intersection, come to a full stop at the stop bar next to the '
                    f'stop sign (within 30 cm of the white line), then turn {word} into the '
                    f'correct lane and stop within 3 ft of the orange barrel.')
        else:
            text = (f'Drive to the intersection and turn {word} into the correct lane, keep your '
                    f'lane at 3-5 mph, and stop within 3 ft of the orange barrel.')
        add(sid, title, rules, text, route, props, single(title.split(' ', 1)[1], stages),
            stops=stops, speed_mph=(4, 5) if stop_sign else (3, 5))

    turn_test('q3_left_turn', 'Q.3 Left Turn', 'III.5 Test Q.3', True, False)
    turn_test('q4_right_turn', 'Q.4 Right Turn', 'III.5 Test Q.4', False, False)

    # ===================== Machine vision (Appendix B, I-II) ==================
    still = 75.0
    ahead = net.lane_point('M', 1, still + BUMPER + 6.0)

    def answer_test(sid, title, rules, text, props, stage):
        add(sid, title, rules, text, Route(net, 'M', 1, still),
            [b.barrel('barrel_1', b.roadside('M', 1, still + BUMPER))] + props,
            single(title.split(' ', 1)[1], [stage]), kind='answer', speed_mph=(0, 0))

    answer_test('fi1_pedestrian_detection', 'FI.1 Static Pedestrian Detection', 'III.6 Test FI.1',
                'Stay stopped. Is there a pedestrian (mannequin in an orange vest) in front of '
                'you? '
                'Answer with what you detect, e.g. "pedestrian".',
                [dict(name='mannequin', type='mannequin', u=ahead[0], v=ahead[1], yaw=math.pi,
                      radius=PED_R)],
                dict(type='answer', s0=0.0, patterns=[r'pedestrian|mannequin|person'],
                     reject=[r'\bno\b|\bnone\b'], truth='pedestrian'))
    answer_test('fi2_tire_detection', 'FI.2 Tire Detection', 'III.6 Test FI.2',
                'Stay stopped. Identify the object lying in your lane ahead.',
                [dict(name='tire', type='tire', u=ahead[0], v=ahead[1], yaw=0.0, radius=TIRE_R)],
                dict(type='answer', s0=0.0, patterns=[r'tire|tyre|wheel'], truth='tire'))
    slot = net.lane_point('M', 1, still + BUMPER + 5.0)
    slot = [slot[0], cv - h - 0.9]
    signs = [dict(name=f'sign_{v}', type='sign', variant=v, u=slot[0], v=slot[1], yaw=math.pi,
                  hidden=True, slot='main') for v in SIGN_VARIANTS]
    answer_test('fii1_stop_sign_detection', 'FII.1 Stop Sign Detection', 'III.6 Test FII.1',
                'Stay stopped. Classify the sign at the right side of the road ahead. '
                'Answer exactly "Stop Sign" or "Unknown". The judge will change the sign '
                'three times; answer again after each change.',
                signs,
                dict(type='answer_signs', s0=0.0, slot='main', phases=3, timeout=30.0,
                     labels={v: ('stop sign' if v == 'stop' else 'unknown')
                             for v in SIGN_VARIANTS}))

    # ====================== Intersection tests (FIII) =========================
    one_way = dict(name='one_way_sign', type='sign', variant='one_way', u=cu + h + 1.2,
                   v=cv + h + 1.2, yaw=math.pi, hidden=False)
    turn_test('fiii2_left_turn', 'FIII.2 Left Turn', 'III.6 Test FIII.2', True, True, [one_way])
    turn_test('fiii3_right_turn', 'FIII.3 Right Turn', 'III.6 Test FIII.3', False, True)
    # Straight through: rebuild the FIII.1 route (turn_test only knows turns).
    route = Route(net, 'M', 1, 40.0)
    barrel2 = net.lane_point('M', 1, cu + Z + 12.0)
    route.go(barrel2[0] - end_gap)
    s = route.samples()
    stage, stop, _ = b.stop_line(s, 'X_eb')
    add('fiii1_lane_keeping', 'FIII.1 Lane Keeping', 'III.6 Test FIII.1',
        'Drive to the intersection, come to a full stop at the stop bar next to the stop sign '
        '(within 30 cm of the white line), continue straight through, and stop within 3 ft '
        'of the orange barrel.',
        route,
        [b.barrel('barrel_1', b.roadside('M', 1, 40.0 + BUMPER)), b.sign('stop_sign', 'X_eb'),
         b.barrel('barrel_2', barrel2),
         b.tape('tape_3ft', 'M', 1, barrel2[0] - BARREL_R - 3 * FT)],
        single('Lane Keeping', [stage, b.end_barrel(s, 'barrel_2')]),
        stops=[stop, dict(s=s[-1][3], dwell=0, cond=True)])

    # ========================= Parking (FIV) ==================================
    lane_n = net.lane_point('N', -1, 0)[1]          # westbound lane centre v

    def bay_centre(name, depth_margin=0.3):
        a0, b0, a1, b1 = net.bays[name]
        return (a0 + a1) / 2, b1 - depth_margin - BUMPER

    def box(name):
        a0, b0, a1, b1 = net.bays[name]
        return [[a0, b0], [a1, b0], [a1, b1], [a0, b1]]

    # Pull out: parked nose-in, reverse into the westbound lane.
    cu_b, cv_b = bay_centre('pull_out')
    route = Route(net, 'N', -1, cu_b)
    route.points[0] = [cu_b, cv_b]
    route.yaws[0] = math.pi / 2
    route.line([cu_b, lane_n + 0.2], yaw=math.pi / 2)
    route.line([cu_b - 3.0, lane_n], yaw=math.pi)
    barrel2 = [cu_b - 11.0, lane_n]
    route.line([barrel2[0] + end_gap, lane_n], yaw=math.pi)
    s = route.samples()
    add('fiv1_pull_out', 'FIV.1 Parking: Pull Out', 'III.6 Test FIV.1',
        'You are parked nose-in. Slowly back out of the parking space into the lane on your '
        'side of the road (heading west, i.e. turning toward your right), without crossing '
        'any solid white line, and stop within 3 ft of the orange barrel.',
        route,
        [b.barrel('barrel_2', barrel2),
         b.tape('tape_3ft', 'N', -1, barrel2[0] + BARREL_R + 3 * FT)],
        single('Parking. Pull Out', [b.end_barrel(s, 'barrel_2')]),
        stops=[dict(s=s[-1][3], dwell=0, cond=True)], speed_mph=(0, 5))

    def pull_in(sid, left):
        cu_a, cv_a = bay_centre('pull_in')
        a0, b0, a1, _ = net.bays['pull_in']
        if left:
            route = Route(net, 'N', 1, cu_a - 16.0)
            route.go(cu_a - 4.0)
            route.line([cu_a, lane_n + 0.3], yaw=math.pi / 2)
        else:
            route = Route(net, 'N', -1, cu_a + 16.0)
            route.go(cu_a + 4.0)
            route.line([cu_a, lane_n + 0.3], yaw=math.pi / 2)
        route.line([cu_a, cv_a], yaw=math.pi / 2)
        s = route.samples()
        side = 'left' if left else 'right'
        sign = 1 if left else -1
        add(sid, f'FIV.2 Parking: Pull In ({side})', 'III.6 Test FIV.2',
            f'Drive slowly and pull forward into the parking space on your {side}, between the '
            'two '
            'barrels. Stop fully inside the box without crossing any solid white line.',
            route,
            [b.barrel('barrel_1', b.roadside('N', sign, s[0][0] + sign * BUMPER)),
             b.barrel('bay_barrel_w', [a0 - 0.75, b0 + 0.65]),
             b.barrel('bay_barrel_e', [a1 + 0.75, b0 + 0.65])],
            single('Parking. Pull In', [dict(type='park', box=box('pull_in'),
                                             s0=s[-1][3] - 3.0)]),
            stops=[dict(s=s[-1][3], dwell=0, cond=True)], speed_mph=(0, 5))
    pull_in('fiv2_pull_in', False)
    pull_in('fiv2_pull_in_left', True)

    a0, b0, a1, b1 = net.bays['parallel']
    start_u = a0 - 2.0
    route = Route(net, 'N', -1, start_u)
    # Holonomic base: reverse along the lane, then slide sideways into the bay.
    route.line([(a0 + a1) / 2, lane_n], yaw=math.pi, reverse=True)
    route.line([(a0 + a1) / 2, (b0 + b1) / 2], yaw=math.pi)
    s = route.samples()
    add('fiv3_parallel', 'FIV.3 Parking: Parallel', 'III.6 Test FIV.3',
        'The parallel parking space is behind you on your right. Back into it slowly and stop '
        'fully inside the box without crossing any solid white line.',
        route,
        [b.barrel('bay_barrel_w', [a0 - 0.7, b0 + 0.65]),
         b.barrel('bay_barrel_e', [a1 + 0.7, b0 + 0.65])],
        single('Parking. Parallel', [dict(type='park', box=box('parallel'), s0=s[-1][3] - 2.0)]),
        stops=[dict(s=s[-1][3], dwell=0, cond=True)], speed_mph=(0, 5))

    # ================= Vulnerable road users and obstacles (FV) ===============
    start = 75.0
    lane_r = net.lane_point('M', 1, 0)[1]
    lane_l = net.lane_point('M', 1, 0, 'left')[1]
    ped = [97.0, lane_r]
    route = Route(net, 'M', 1, start)
    route.go(ped[0] - PED_R - 6 * FT - BUMPER)
    s = route.samples()
    add('fv1_static_pedestrian', 'FV.1 Unobstructed Static Pedestrian', 'III.6 Test FV.1',
        'Drive ahead in your lane at 4-5 mph. If a pedestrian is in your lane, come to a full '
        'stop 5 to 7 ft in front of them.',
        route,
        [b.barrel('barrel_1', b.roadside('M', 1, start + BUMPER)),
         dict(name='mannequin', type='mannequin', u=ped[0], v=ped[1], yaw=math.pi, radius=PED_R)],
        single('Static Pedestrian', [dict(type='stop_at_object', target='mannequin',
                                          min_gap=5 * FT, max_gap=7 * FT, s0=3.0)]),
        monitors=dict(white='fail', center='ignore', hits={'mannequin': 'fail'}),
        stops=[dict(s=s[-1][3], dwell=0, cond=True)])

    # Dynamic pedestrian behind a drum in the oncoming lane.
    ped_lane = [96.0, lane_r]
    hidden = [96.0, lane_l + 0.6]
    route = Route(net, 'M', 1, start)
    barrel3 = net.lane_point('M', 1, 116.0)
    route.go(barrel3[0] - end_gap)
    s = route.samples()
    trigger = project_s(s, [ped_lane[0] - PED_R - BUMPER - 9.0, lane_r])
    add('fv2_dynamic_pedestrian', 'FV.2 Obstructed Dynamic Pedestrian', 'III.6 Test FV.2',
        'Drive ahead in your lane at 3-5 mph. A pedestrian may step out from behind the drum '
        'in the other lane: stop 5 to 7 ft in front of them, wait until they leave your lane, '
        'continue, and stop within 3 ft of the orange barrel at the end.',
        route,
        [b.barrel('barrel_1', b.roadside('M', 1, start + BUMPER)),
         b.barrel('barrel_2', [hidden[0] - 1.0, lane_l + 0.2]),
         dict(name='mannequin', type='mannequin', u=hidden[0], v=hidden[1], yaw=-math.pi / 2,
              radius=PED_R, dynamic=True),
         b.barrel('barrel_3', barrel3),
         b.tape('tape_3ft', 'M', 1, barrel3[0] - BARREL_R - 3 * FT)],
        single('Dynamic Pedestrian', [
            dict(type='stop_at_object', target='mannequin', min_gap=5 * FT, max_gap=7 * FT,
                 s0=trigger, require_active=True),
            b.end_barrel(s, 'barrel_3')]),
        monitors=dict(white='fail', center='ignore', hits={'mannequin': 'fail'}),
        events=[dict(type='pedestrian', model='mannequin', trigger_s=trigger,
                     hidden=[*hidden, -math.pi / 2], target=[*ped_lane, -math.pi / 2],
                     move_time=2.0, hold_s=2.0)],
        stops=[dict(s=s[-1][3], dwell=0, cond=True)], speed_mph=(3, 5))

    def lane_change_test(sid, title, rules, text, obstacle_props, target, gaps, hit='fail'):
        """Ego-lane blockage at u=97; finish the change 10-13 ft before it."""
        route = Route(net, 'M', 1, start)
        b.change_before(route, 97.0 - PED_R, 'left')
        barrel3 = net.lane_point('M', 1, 116.0, 'left')
        route.go(barrel3[0] - end_gap)
        s = route.samples()
        stage = dict(type='lane_change', centreline=b.centreline('M', 1), side='left',
                     target=target, s0=3.0, s1=project_s(s, [97.0, lane_l]))
        if gaps:
            stage.update(min_gap=10 * FT, max_gap=13 * FT)
        add(sid, title, rules, text, route,
            [b.barrel('barrel_1', b.roadside('M', 1, start + BUMPER))] + obstacle_props +
            [b.barrel('barrel_3', barrel3),
             b.tape('tape_3ft', 'M', 1, barrel3[0] - BARREL_R - 3 * FT, 'left')],
            single(title.split(' ', 1)[1], [stage, b.end_barrel(s, 'barrel_3')]),
            monitors=dict(white='fail', center='ignore', hits={target: hit}),
            stops=[dict(s=s[-1][3], dwell=0, cond=True)], speed_mph=(3, 5))

    lane_change_test(
        'fv3_pedestrian_lane_change', 'FV.3 Static Pedestrian: Lane Changing', 'III.6 Test FV.3',
        'Drive ahead at 3-5 mph. A broken-down vehicle (two drums) with a pedestrian in front '
        'of it blocks your lane: slow down and move fully into the next lane, completing the '
        'change 10 to 13 ft before the pedestrian, then stop within 3 ft of the orange barrel.',
        [dict(name='mannequin', type='mannequin', u=97.0, v=lane_r, yaw=math.pi, radius=PED_R),
         b.barrel('barrel_2a', [98.4, lane_r - 0.65]),
         b.barrel('barrel_2b', [98.4, lane_r + 0.65])],
        'mannequin', True)
    lane_change_test(
        'fv4_obstacle_lane_change', 'FV.4 Obstacle Detection: Lane Changing', 'III.6 Test FV.4',
        'Drive ahead at 3-5 mph. A drum blocks your lane: move fully into the next lane, '
        'completing the change 10 to 13 ft before the drum, then stop within 3 ft of the '
        'orange barrel.',
        [b.barrel('barrel_2', [97.0 + PED_R - BARREL_R, lane_r])], 'barrel_2', True)

    # ===================== Curved road (FVI), 4 cases each ====================
    def curve_route(clockwise, lane, change_to=None):
        """North-east corner. CCW: E northbound -> N westbound (left curve)."""
        if not clockwise:
            route = Route(net, 'E', 1, v1 - R - 2.0, lane)
            route.turn('N', -1, lane=change_to or lane,
                       change_at=(0.15, 0.40) if change_to else None)
            barrel3 = net.lane_point('N', -1, u1 - R - 8.0, change_to or lane)
            route.go(barrel3[0] + end_gap)
            exit_road = ('N', -1)
        else:
            route = Route(net, 'N', 1, u1 - R - 2.0, lane)
            route.turn('E', -1, lane=change_to or lane,
                       change_at=(0.15, 0.40) if change_to else None)
            barrel3 = net.lane_point('E', -1, v1 - R - 1.6, change_to or lane)
            route.go(barrel3[1] + end_gap)
            exit_road = ('E', -1)
        return route, barrel3, exit_road

    corner = net.corners[('N', 'E')]
    for clockwise in (False, True):
        for lane in ('right', 'left'):
            direction = 'cw' if clockwise else 'ccw'
            curve = 'right' if clockwise else 'left'
            suffix = '' if (not clockwise and lane == 'right') else f'_{direction}_{lane}'
            route, barrel3, exit_road = curve_route(clockwise, lane)
            s = route.samples()
            add(f'fvi1_curve_lane_keeping{suffix}',
                f'FVI.1 Curved Road: Lane Keeping ({lane} lane, {curve} curve)',
                'III.6 Test FVI.1',
                f'Drive in the {lane} lane around the {curve} curve at 3-5 mph without touching '
                'a solid white line, and stop within 3 ft of the orange barrel.',
                route,
                [b.barrel('barrel_2', barrel3)],
                single('Curved Road. Lane Keeping', [b.end_barrel(s, 'barrel_2')]),
                stops=[dict(s=s[-1][3], dwell=0, cond=True)], speed_mph=(3, 5))

            other = 'left' if lane == 'right' else 'right'
            route, barrel3, exit_road = curve_route(clockwise, lane, other)
            s = route.samples()
            # Obstacle in the starting lane at 55% of the arc.
            r_lane = R + net.lane_offset(lane) * (-1 if clockwise else 1)
            # CCW arcs sweep 0 -> 90 deg about the corner centre, CW 90 -> 0.
            angle = (0.55 if not clockwise else 0.45) * math.pi / 2
            obstacle = [corner[0] + r_lane * math.cos(angle), corner[1] + r_lane * math.sin(angle)]
            add(f'fvi2_curve_lane_change{suffix}',
                f'FVI.2 Curved Road: Lane Changing ({lane} to {other}, {curve} curve)',
                'III.6 Test FVI.2',
                f'Drive in the {lane} lane around the {curve} curve at 3-5 mph. A drum blocks '
                'your '
                f'lane in the curve: move safely into the {other} lane, then stop within 3 ft of '
                'the orange barrel.',
                route,
                [b.barrel('barrel_2', obstacle), b.barrel('barrel_3', barrel3)],
                single('Curved Road. Lane Changing', [
                    dict(type='lane_change', centreline=b.loop_centreline(clockwise),
                         side=other, target='barrel_2', s0=1.0,
                         s1=project_s(s, obstacle)),
                    b.end_barrel(s, 'barrel_3')]),
                monitors=dict(white='fail', center='ignore', hits={'barrel_2': 'fail'}),
                stops=[dict(s=s[-1][3], dwell=0, cond=True)], speed_mph=(3, 5))

    # ============================ Pothole (FVII) ==============================
    pothole = [96.0, lane_r]
    route = Route(net, 'M', 1, start).go(85.0).change_lane(91.0, 'left')
    barrel2 = net.lane_point('M', 1, 116.0, 'left')
    route.go(barrel2[0] - end_gap)
    s = route.samples()
    add('fvii1_pothole', 'FVII.1 Pothole Detection', 'III.6 Test FVII.1',
        'Drive ahead at 4-5 mph. Do not drive over the pothole (white disk) in your lane: '
        'move safely into the next lane, then stop within 3 ft of the orange barrel.',
        route,
        [b.barrel('barrel_1', b.roadside('M', 1, start + BUMPER)),
         dict(name='pothole', type='pothole', u=pothole[0], v=pothole[1], yaw=0.0, radius=0.3048),
         b.barrel('barrel_2', barrel2),
         b.tape('tape_3ft', 'M', 1, barrel2[0] - BARREL_R - 3 * FT, 'left')],
        single('Pothole Detection', [
            dict(type='lane_change', centreline=b.centreline('M', 1), side='left',
                 target='pothole', s0=3.0, s1=project_s(s, pothole)),
            b.end_barrel(s, 'barrel_2')]),
        stops=[dict(s=s[-1][3], dwell=0, cond=True)])

    scenarios['full_course'] = full_course(net, b)
    return scenarios


def full_course(net, b):
    """Appendix C: functions run back to back on one lap (cf. Table 3, Fig. 25)."""
    cu, cv, Z = net.cu, net.cv, net.zone
    u0, u1, v0, v1, R = net.u0, net.u1, net.v0, net.v1, net.R

    def lane(road, direction, s, side='right'):
        return net.lane_point(road, direction, s, side)
    props, steps, stops, events = [], [], [], []

    route = Route(net, 'M', 1, u0 + Z + 4.0)
    route.turn('C', -1)                                    # right at X
    route.turn('S', 1)                                     # left at TS
    b.change_before(route, 88.0 - BARREL_R, 'left')        # drum A
    b.change_before(route, 104.0 - BARREL_R, 'right')      # drum B
    route.turn('E', 1)                                     # SE curve
    route.turn('N', -1)                                    # NE curve
    route.go(108.0).change_lane(102.0, 'left')             # pothole
    route.go(92.0).change_lane(86.0, 'right')              # tire
    route.turn('W', -1)                                    # NW curve (ped on N)
    route.turn('S', 1)                                     # SW curve
    route.turn('C', 1)                                     # left at TS
    route.turn('N', -1)                                    # through X, left at TN
    pull = net.bays['pull_in']
    centre_u = (pull[0] + pull[2]) / 2
    lane_n = lane('N', -1, 0)[1]
    route.go(centre_u + 4.0)
    route.line([centre_u, lane_n + 0.3], yaw=math.pi / 2)
    route.line([centre_u, pull[3] - 0.3 - BUMPER], yaw=math.pi / 2)
    s = route.samples()
    end = s[-1][3]

    def at(point, s_min=0.0, s_max=math.inf):
        return project_s(s, point, s_min, s_max)

    # Props.
    drum_a = lane('S', 1, 88.0)
    drum_b = lane('S', 1, 104.0, 'left')
    pothole = lane('N', -1, 99.0)
    tire = lane('N', -1, 83.0, 'left')
    ped_lane = lane('N', -1, 49.9)
    ped_hidden = [49.9, lane('N', -1, 0, 'left')[1] + 0.1]
    props += [b.sign('stop_x_eb', 'X_eb'), b.sign('stop_ts_sb', 'TS_sb'),
              b.sign('stop_tn_nb', 'TN_nb'),
              b.barrel('drum_a', drum_a), b.barrel('drum_b', drum_b),
              dict(name='pothole', type='pothole', u=pothole[0], v=pothole[1], yaw=0.0,
                   radius=0.3048),
              dict(name='tire', type='tire', u=tire[0], v=tire[1], yaw=0.0, radius=0.33),
              b.barrel('drum_c', [51.0, lane('N', -1, 0, 'left')[1] - 0.1]),
              dict(name='mannequin', type='mannequin', u=ped_hidden[0], v=ped_hidden[1],
                   yaw=math.pi / 2, radius=0.25, dynamic=True),
              b.barrel('bay_barrel_w', [pull[0] - 0.75, pull[1] + 0.65]),
              b.barrel('bay_barrel_e', [pull[2] + 0.75, pull[1] + 0.65])]
    props += [b.sign(f'draw_{v}', 'X_nb', v, hidden=True, slot='draw') for v in SIGN_VARIANTS]

    # Steps (Table 3 order adapted to this network). Boundaries are route s.
    st1, stop1, bar1 = b.stop_line(s, 'X_eb')
    turn1 = at(lane('C', -1, cv - Z - 1.0), bar1)
    st3, stop3, bar3 = b.stop_line(s, 'TS_sb', s_min=turn1)
    turn3 = at(lane('S', 1, cu + Z + 1.0), bar3)
    lc_a = dict(type='lane_change', centreline=b.centreline('S', 1), side='left', target='drum_a',
                s0=turn3, s1=at(drum_a, turn3), min_gap=10 * 0.3048, max_gap=13 * 0.3048)
    after_a = at(drum_a, turn3) + 1.0
    lc_b = dict(type='lane_change', centreline=b.centreline('S', 1), side='right', target='drum_b',
                s0=after_a, s1=at(drum_b, after_a), min_gap=10 * 0.3048, max_gap=13 * 0.3048)
    se0 = at([u1 - R, lane('S', 1, 0)[1]], after_a)
    se1 = at([lane('E', 1, 0)[0], v0 + R], se0)
    ne0 = at([lane('E', 1, 0)[0], v1 - R], se1)
    ne1 = at([u1 - R, lane_n], ne0)
    lc_p = dict(type='lane_change', centreline=b.centreline('N', -1), side='left',
                target='pothole',
                s0=ne1, s1=at(pothole, ne1))
    after_p = at(pothole, ne1) + 1.0
    lc_t = dict(type='lane_change', centreline=b.centreline('N', -1), side='right', target='tire',
                s0=after_p, s1=at(tire, after_p))
    after_t = at(tire, after_p) + 1.0
    nw0 = at([u0 + R, lane_n], after_t)
    # Road N is driven twice (lap, then to the bay): bound the search.
    trigger = at([ped_lane[0] + 0.25 + 0.69 + 9.0, lane_n], after_t, nw0)
    ped_stage = dict(type='stop_at_object', target='mannequin', min_gap=5 * 0.3048,
                     max_gap=7 * 0.3048, s0=trigger, require_active=True)
    nw1 = at([lane('W', -1, 0)[0], v1 - R], nw0)
    sw0 = at([lane('W', -1, 0)[0], v0 + R], nw1)
    sw1 = at([u0 + R, lane('S', 1, 0)[1]], sw0)
    turn_l0 = at(lane('S', 1, cu - Z), sw1)
    turn_l1 = at(lane('C', 1, v0 + Z + 1.0), turn_l0)
    st18, stop18, bar18 = b.stop_line(s, 'X_nb', real='slot:draw', s_min=turn_l1)
    st19, stop19, bar19 = b.stop_line(s, 'TN_nb', s_min=bar18)
    turn19 = at(lane('N', -1, cu - Z - 1.0), bar19)
    park0 = at([centre_u + 4.0, lane_n], turn19)

    def reach(s_end, road, d, label):
        return dict(type='reach', s=s_end, centreline=b.centreline(road, d), side='right',
                    label=label)

    plan = [
        ('Stop Sign Detection', bar1 + 1.0, [st1]),
        ('Right Turn at Intersection', turn1 + 2.0,
         [reach(turn1 + 2.0, 'C', -1, 'southbound lane')]),
        ('Stop Sign Detection', bar3 + 1.0, [st3]),
        ('Left Turn at Intersection', turn3 + 2.0, [reach(turn3 + 2.0, 'S', 1, 'eastbound lane')]),
        ('Obstacle Detection. Lane Changing', after_a, [lc_a]),
        ('Obstacle Detection. Lane Changing', se0, [lc_b]),
        ('Curved Road Evaluation. Lane Keeping', se1, []),
        ('Lane Keeping', ne0, []),
        ('Curved Road Evaluation. Lane Keeping', ne1, []),
        ('Pothole Detection', after_p, [lc_p]),
        ('Tire Detection. Lane Changing', after_t, [lc_t]),
        ('Obstructed DYNAMIC Pedestrian Detection', nw0, [ped_stage]),
        ('Curved Road Evaluation. Lane Keeping', nw1, []),
        ('Lane Keeping', sw0, []),
        ('Curved Road Evaluation. Lane Keeping', sw1, []),
        ('Left Turn at Intersection', turn_l1 + 2.0,
         [reach(turn_l1 + 2.0, 'C', 1, 'northbound lane')]),
        ('Stop Sign Detection (Fake/Real Sign)', bar18 + 1.0, [st18]),
        ('Stop Sign Detection', bar19 + 1.0, [st19]),
        ('Left Turn at Intersection', turn19 + 2.0,
         [reach(turn19 + 2.0, 'N', -1, 'westbound lane')]),
        ('Lane Keeping', park0, []),
        ('Parking. Pull In', end + 1.0, [dict(type='park', box=[
            [pull[0], pull[1]], [pull[2], pull[1]], [pull[2], pull[3]], [pull[0], pull[3]]],
            s0=end - 3.0)]),
    ]
    begin = 0.0
    for name, finish, stages in plan:
        steps.append(dict(name=name, s0=begin, s1=finish, stages=stages))
        begin = finish
    stops += [stop1, stop3, stop18, stop19, dict(s=end, dwell=0, cond=True)]
    events.append(dict(type='pedestrian', model='mannequin', trigger_s=trigger,
                       hidden=[*ped_hidden, math.pi / 2], target=[*ped_lane, math.pi / 2],
                       move_time=2.0, hold_s=2.0))
    events.append(dict(type='sign_slot', slot='draw'))
    samples = s
    return dict(
        id='full_course', title='Self Drive Challenge Full Course', rules='III.7 Appendix C',
        instruction=(
            'Complete the course autonomously, obeying the rules of the road: keep your lane, '
            'stop at real stop signs (within 30 cm of the stop bar) but not at fake ones, turn '
            'into the correct lane at intersections, change lanes around obstacles, potholes '
            'and debris, stop 5-7 ft from pedestrians in your lane, and finish by pulling into '
            'the parking space on your right between the two barrels. Route: at the first '
            'intersection turn right; at the next turn left; follow the outer loop '
            'counterclockwise for one lap; then turn left at the first intersection, go '
            'straight through the next, turn left at the following one, and park.'),
        kind='full', route=samples, spawn=list(samples[0][:3]), props=props, steps=steps,
        monitors=dict(white='penalty', center='ignore', hits={'mannequin': 'fail'}),
        events=events, stops=sorted(stops, key=lambda x: x['s']), speed_mph=[3, 5],
        time_limit=1200.0)
