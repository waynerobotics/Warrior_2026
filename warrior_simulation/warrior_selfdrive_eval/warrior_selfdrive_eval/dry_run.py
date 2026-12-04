"""Run the oracle against the referee on ideal holonomic kinematics.

No simulator: checks that every scenario is passable and that the referee's
criteria agree with the scenario geometry. Usage:
    ros2 run warrior_selfdrive_eval dry_run [scenario ...] [--course scenarios.json]
"""

import argparse
import json
import math

from .oracle import Oracle
from .referee import Referee, load_course


def simulate(course, scenario_id, sign='random', seed=0, dt=0.05, lag=0.15, driver=None):
    referee = Referee(course, scenario_id, sign=sign, seed=seed)
    sc = course['scenarios'][scenario_id]
    driver = driver or Oracle(sc)
    x, y, _, yaw = sc['spawn']
    v = [0.0, 0.0, 0.0]
    t = 0.0
    referee.update(t, (x, y, yaw), 0.0)
    referee.start(t)
    alpha = min(1.0, dt / lag)
    while not referee.finished and t < sc['time_limit'] + 5:
        cmd, answer = driver.command(t, referee.truth(), referee.status())
        if answer is not None:
            referee.answer(t, answer)
        v = [a + alpha * (b - a) for a, b in zip(v, cmd)]
        c, s = math.cos(yaw), math.sin(yaw)
        x += (c * v[0] - s * v[1]) * dt
        y += (s * v[0] + c * v[1]) * dt
        yaw += v[2] * dt
        t += dt
        referee.update(t, (x, y, yaw), math.hypot(v[0], v[1]), v[2])
    return referee.result()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('scenarios', nargs='*')
    parser.add_argument('--course')
    parser.add_argument('--sign', default='random')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--json', action='store_true', help='print full results')
    args = parser.parse_args(argv)
    course = load_course(args.course)
    failed = 0
    for sid in args.scenarios or list(course['scenarios']):
        result = simulate(course, sid, args.sign, args.seed)
        failed += not result['passed']
        if args.json:
            print(json.dumps(result, indent=1))
        else:
            print(f'{"PASS" if result["passed"] else "FAIL"} {sid:34s} {result["score"]:>6s} '
                  f'{result["time_s"]:7.1f} s  {"; ".join(result["failures"])}')
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
