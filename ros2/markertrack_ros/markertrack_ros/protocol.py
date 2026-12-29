"""Decoding, axis conversion and clock matching. Has no ROS dependency, so it can be tested anywhere.

Quaternions are (x, y, z, w), as in ROS. Frames after conversion follow REP 103: world x forward (the way the phone
pointed when the app started), y left, z up; the camera frame is optical (x right, y down, z forward).
"""
import json
import math
from collections import deque

VERSION = 1

# App world (x right, y up, z backwards) -> ROS world, as a rotation.
APP_TO_ROS = (0.5, -0.5, -0.5, 0.5)


def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_inv(q):
    return (-q[0], -q[1], -q[2], q[3])


def q_unit(q):
    n = math.sqrt(sum(c * c for c in q))
    if not n > 1e-6:
        raise ValueError('zero quaternion')
    return tuple(c / n for c in q)


def rotate(q, v):
    return q_mul(q_mul(q, (v[0], v[1], v[2], 0.0)), q_inv(q))[:3]


def vector(v):
    """An app-world vector in ROS world axes."""
    x, y, z = (float(c) for c in v)
    if not all(map(math.isfinite, (x, y, z))):
        raise ValueError('not finite')
    return (-z, -x, y)


def orientation(wxyz):
    """An app-world orientation (w, x, y, z) as a ROS quaternion."""
    w, x, y, z = (float(c) for c in wxyz)
    return q_unit(q_mul(APP_TO_ROS, (x, y, z, w)))


def decode(packet):
    """Turns one UDP packet into plain values in ROS axes. Raises ValueError if it is not a MarkerTrack packet."""
    try:
        m = json.loads(packet)
        if m['version'] != VERSION:
            raise ValueError(f"app sends version {m['version']}, this node understands {VERSION}: update both")
        out = {
            't': float(m['t']),
            'camera': (vector(m['camera']['p']), orientation(m['camera']['q'])),
            'markers': [{
                'id': int(k['id']), 'color': str(k['color']), 'status': str(k['status']), 'uncertain': bool(k['uncertain']),
                'p': vector(k['p']) if k.get('p') is not None else None, 'sigma': k.get('sigma'),
            } for k in m['markers']],
            'body': None,
        }
        if m['bodies'] and m['bodies'][0].get('pose') is not None:
            b = m['bodies'][0]
            out['body'] = {
                'status': str(b['status']), 'seen': int(b['seen']), 'p': vector(b['pose']['p']), 'q': orientation(b['pose']['q']),
                'v': vector(b['v']), 'w': vector(b['w']), 'sigma': float(b['sigma']), 'angle_sigma': float(b['angleSigma']),
            }
        if not math.isfinite(out['t']):
            raise ValueError('time is not finite')
        return out
    except (json.JSONDecodeError, KeyError, TypeError, IndexError, AttributeError, UnicodeDecodeError) as e:
        raise ValueError(f'not a MarkerTrack packet: {e!r}') from e


class ClockMatcher:
    """Converts phone time to local time.

    The two clocks have an unknown offset. Every packet arrives late by the network delay, so the smallest
    (arrival - phone time) seen recently is the offset plus the shortest delay, a few milliseconds on Wi-Fi.
    Stamps therefore do not jitter with the network. The window lets the estimate follow slow clock drift.
    """

    def __init__(self, window=20.0):
        self.window = window
        self.samples = deque()  # (arrival, difference), differences increasing: the first one is the minimum
        self.last = None

    def stamp(self, phone_time, arrival):
        """Local time of the frame, or None for a packet that is older than one already used."""
        if self.last is not None:
            if phone_time < self.last - 1.0 or (self.samples and arrival < self.samples[-1][0]):
                self.samples.clear()  # the phone restarted, or the local clock was set back
            elif phone_time <= self.last:
                return None
        self.last = phone_time
        d = arrival - phone_time
        while self.samples and self.samples[-1][1] >= d:
            self.samples.pop()
        self.samples.append((arrival, d))
        while self.samples[0][0] < arrival - self.window:
            self.samples.popleft()
        return phone_time + self.samples[0][1]
