"""Check cbf_filter against the cases we worked out by hand.

Run:  python3 prototype/test_filters.py
"""

import math

from filters import cbf_filter

# (v_user, d, expected speed, why), with d_min = 0.4 m and tau = 1.0 s
CASES = [
    (0.5, 2.0, 0.5, "far away: unchanged"),
    (0.5, 0.6, 0.2, "close: limited"),
    (0.1, 0.6, 0.1, "already slow enough: unchanged"),
    (-0.3, 0.3, -0.3, "backing away: unchanged"),
    (0.5, 0.3, 0.0, "closer than d_min: stop, do not reverse"),
]


def test_cbf_filter():
    for v_user, d, expected, why in CASES:
        got = cbf_filter(v_user, d, d_min=0.4, tau=1.0)
        # isclose, not ==, because 0.6 - 0.4 is not exactly 0.2 in floating point
        assert math.isclose(got, expected, abs_tol=1e-9), (
            f"{why}: v_user={v_user}, d={d}, expected {expected}, got {got}"
        )


if __name__ == "__main__":
    test_cbf_filter()
    print(f"All {len(CASES)} cases passed")
