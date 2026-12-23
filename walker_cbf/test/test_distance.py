"""Check distance_ahead with a few laser hits placed by hand.

Run from the package folder, after sourcing ROS:
    python3 -m pytest test
"""

import math

import numpy as np

from walker_cbf.cbf_node import distance_ahead


def distance(points):
    """Turn (x, y) hits into laser readings, then measure the distance ahead."""
    ranges = [math.hypot(x, y) for x, y in points]
    angles = np.array([math.atan2(y, x) for x, y in points])
    return distance_ahead(ranges, angles, half_width=0.20, front_offset=0.13)


def test_wall_ahead_is_measured_from_the_front_edge():
    assert math.isclose(distance([(1.13, 0.0)]), 1.0)


def test_nearest_hit_wins():
    assert math.isclose(distance([(2.13, 0.0), (1.13, 0.1)]), 1.0)


def test_things_beside_or_behind_are_ignored():
    # like door posts on both sides, plus a wall behind
    assert distance([(0.5, 0.4), (0.5, -0.4), (-0.5, 0.0)]) == math.inf


def test_beam_that_hit_nothing():
    assert distance_ahead([math.inf], np.array([0.0]), 0.20, 0.13) == math.inf
