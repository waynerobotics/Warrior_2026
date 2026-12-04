"""Offline checks: every scenario is passable, and the referee rejects bad drives."""

import copy
import math
from pathlib import Path

import pytest

from warrior_selfdrive_eval.dry_run import simulate
from warrior_selfdrive_eval.oracle import Oracle
from warrior_selfdrive_eval.referee import load_course

COURSE = load_course(Path(__file__).resolve().parents[1] / 'config/scenarios.json')
SINGLE = [sid for sid in COURSE['scenarios'] if sid != 'full_course']


@pytest.mark.parametrize('scenario', SINGLE)
def test_oracle_passes(scenario):
    result = simulate(COURSE, scenario, seed=1)
    assert result['passed'], result['failures']


@pytest.mark.parametrize('sign', ['stop', 'soup', 'stop_blue', 'igvc'])
def test_full_course_every_draw_sign(sign):
    result = simulate(COURSE, 'full_course', sign=sign)
    assert result['passed'], result['failures']
    assert result['score'] == '21/21'


def short(scenario, limit):
    course = copy.deepcopy(COURSE)
    course['scenarios'][scenario]['time_limit'] = limit
    return course


class Idle:
    def command(self, t, truth, status):
        return (0.0, 0.0, 0.0), None


class Answer:
    def __init__(self, text):
        self.text, self.sent = text, False

    def command(self, t, truth, status):
        if status.get('awaiting_answer') and not self.sent:
            self.sent = True
            return (0.0, 0.0, 0.0), self.text
        return (0.0, 0.0, 0.0), None


def shifted(scenario, offset):
    """The scenario with its route moved offset metres to the left."""
    sc = copy.deepcopy(scenario)
    sc['route'] = [[x - offset * math.sin(yaw), y + offset * math.cos(yaw), yaw, s]
                   for x, y, yaw, s in sc['route']]
    return sc


class IgnoreSigns(Oracle):
    def _cond(self, cond, truth):
        return False


class StopForEverything(Oracle):
    def _cond(self, cond, truth):
        return True


def test_idle_robot_times_out():
    result = simulate(short('q1_lane_keeping', 10.0), 'q1_lane_keeping', driver=Idle())
    assert not result['passed']
    assert 'time limit' in result['failures'][0]


def test_hugging_the_centre_line_fails():
    sc = COURSE['scenarios']['q1_lane_keeping']
    result = simulate(COURSE, 'q1_lane_keeping', driver=Oracle(shifted(sc, 1.0)))
    assert not result['passed']
    assert 'centre line' in result['failures'][0]


def test_small_offset_still_passes():
    sc = COURSE['scenarios']['q1_lane_keeping']
    assert simulate(COURSE, 'q1_lane_keeping', driver=Oracle(shifted(sc, 0.4)))['passed']


def test_running_the_stop_sign_fails():
    sc = COURSE['scenarios']['fiii1_lane_keeping']
    result = simulate(COURSE, 'fiii1_lane_keeping', driver=IgnoreSigns(sc))
    assert not result['passed']
    assert 'did not stop' in result['failures'][0]


def test_stopping_at_a_fake_sign_is_scored_but_the_run_continues():
    sc = COURSE['scenarios']['full_course']
    result = simulate(COURSE, 'full_course', sign='soup', driver=StopForEverything(sc))
    assert result['finished'] and not result['passed']
    assert result['score'] == '20/21'
    assert any('fake sign' in f for f in result['failures'])


def test_wrong_line_answer_fails():
    result = simulate(COURSE, 'q2_lines_detection',
                      driver=Answer('left: white solid, right: yellow dashed'))
    assert not result['passed']


def test_sign_detection_needs_every_phase():
    result = simulate(COURSE, 'fii1_stop_sign_detection', driver=Answer('Stop Sign'),
                      sign='stop,soup,igvc')
    assert not result['passed']


def test_props_are_on_the_pavement_and_named_uniquely():
    from warrior_selfdrive_eval.referee import Referee
    for sid, sc in COURSE['scenarios'].items():
        referee = Referee(COURSE, sid)
        names = [p['name'] for p in sc['props']]
        assert len(names) == len(set(names)), sid
        for p in sc['props']:
            if p['type'] in ('pothole', 'tire', 'mannequin', 'tape') and not p.get('hidden'):
                assert referee.drivable(p['x'], p['y']), (sid, p['name'])
        for x, y, _, _ in sc['route']:
            assert referee.drivable(x, y), (sid, x, y)
