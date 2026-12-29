import json
import math
import os
import random

import pytest
from markertrack_ros.protocol import ClockMatcher, decode, q_inv, rotate

with open(os.path.join(os.path.dirname(__file__), '..', 'data', 'sample.jsonl')) as f:
    LINES = f.read().splitlines()


def test_axes_against_known_motion():
    """The sample robot drives a left-hand circle: radius 0.5 m, 0.9 rad/s, 0.7 m above the floor. Written by the app's own encoder."""
    checked = 0
    for i, line in enumerate(LINES):
        m, a = decode(line), 0.9 * i / 60
        b = m['body']
        if b is None or b['seen'] < 3 or i < 60:
            continue
        checked += 1
        assert b['p'] == pytest.approx((0.5 * math.sin(a), -0.5 * math.cos(a), 0.7), abs=0.03)
        x = rotate(b['q'], (1, 0, 0))
        assert x == pytest.approx((math.cos(a), math.sin(a), 0), abs=0.06)  # points along the direction of travel
        assert rotate(q_inv(b['q']), b['w'])[2] == pytest.approx(0.9, abs=0.4)
    assert checked > 200
    p, q = decode(LINES[0])['camera']
    assert p == pytest.approx((-1.7, 0, 1.0), abs=1e-3)
    ahead = rotate(q, (0, 0, 1))
    assert ahead[0] > 0.98 and ahead[2] == pytest.approx(-math.sin(math.radians(10)), abs=1e-3)  # forward, tilted 10° down
    assert rotate(q, (1, 0, 0)) == pytest.approx((0, -1, 0), abs=1e-3)  # image right is world right


@pytest.mark.parametrize('bad', [b'', b'hello', b'[]', b'{}', b'\xff\xfe', b'{"version":1}', b'{"version":2,"t":1}', b'null'])
def test_garbage_is_rejected(bad):
    with pytest.raises(ValueError, match='not a MarkerTrack packet|update both'):
        decode(bad)


def test_non_finite_values_are_rejected():
    m = json.loads(LINES[100])
    m['camera']['p'][0] = float('nan')
    with pytest.raises(ValueError):
        decode(json.dumps(m))


def test_clock_removes_network_jitter():
    random.seed(1)
    c, worst, arrival = ClockMatcher(), 0, 0
    for i in range(3600):
        t = 5000 + i / 60
        true = 1.7e9 + t * (1 + 20e-6)  # another epoch, and a clock running 20 ppm fast
        arrival = max(arrival, true + 0.002 + random.expovariate(1 / 0.01))  # receive times never go backwards
        got = c.stamp(t, arrival)
        if i > 120:
            worst = max(worst, abs(got - true))
    assert worst < 0.006


def test_clock_drops_old_packets_and_survives_restart():
    c = ClockMatcher()
    assert c.stamp(100.0, 1000.0) == pytest.approx(1000.0)
    assert c.stamp(100.0, 1000.01) is None
    assert c.stamp(99.9, 1000.02) is None
    assert c.stamp(5.0, 1001.0) == pytest.approx(1001.0)  # the phone was rebooted
