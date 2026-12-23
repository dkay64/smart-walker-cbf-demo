"""How small can tau get before the robot overshoots d_min?

Like simulate.py, but the filter only sees a new distance when the laser scans.

Run:  python3 prototype/tau_sweep.py
"""

from filters import D_MIN, cbf_filter

DT = 0.01         # s, time step
SCAN_EVERY = 20   # steps between laser scans: 0.2 s, 5 times a second
FILTER_EVERY = 5  # steps between filter updates: 0.05 s, like cbf_node
V_USER = 0.46     # m/s, top speed of the simulated TurtleBot3


def closest_distance(tau, a_max, d_start):
    """Drive at the wall for 12 s and return the smallest distance reached, m."""
    d = d_start
    v = V_USER
    closest = d

    for step in range(int(12 / DT)):
        if step % SCAN_EVERY == 0:
            d_seen = d  # the filter works with this until the next scan
        if step % FILTER_EVERY == 0:
            v_cmd = cbf_filter(V_USER, d_seen, D_MIN, tau)

        # Move toward v_cmd, but only as fast as a_max allows.
        dv = max(-a_max * DT, min(a_max * DT, v_cmd - v))
        v = v + dv
        d = d - v * DT
        closest = min(closest, d)

    return closest


def worst_case(tau, a_max):
    """Try 10 starting distances, so scans land at different moments."""
    return min(closest_distance(tau, a_max, 1.5 + 0.01 * i) for i in range(10))


if __name__ == "__main__":
    print(f"Closest distance to the wall (m), d_min = {D_MIN} m")
    print("tau (s)   brakes at 1 m/s^2   almost instant brakes")
    for tau in [0.1, 0.2, 0.3, 0.4, 0.5, 0.7, 1.0]:
        print(f"{tau:<7}   {worst_case(tau, 1.0):17.3f}   {worst_case(tau, 100.0):21.3f}")
