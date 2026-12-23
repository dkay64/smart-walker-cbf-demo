"""Push a simulated robot toward a wall and compare the speed filters.

Run:  python3 prototype/simulate.py
      python3 prototype/simulate.py --speed 0.25
"""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # draw to a file, no window needed
import matplotlib.pyplot as plt
import numpy as np

import filters

D_START = 2.0  # m, starting distance to the wall
A_MAX = 1.0    # m/s^2, fastest the robot can change speed (assumed value)
DT = 0.02      # s, time step (50 updates per second)

# label: (filter function, line color, line style)
METHODS = {
    "No filter": (filters.no_filter, "#666666", "-"),
    "Hard stop": (filters.hard_stop, "#257de0", "-"),
    "Linear zone": (filters.linear_zone, "#f47230", "-"),
    "CBF": (filters.cbf_filter, "#00b894", "--"),
}


def simulate(speed_filter, v_user):
    """Run one filter. Return arrays: time, distance, speed, braking."""
    d = D_START
    v = v_user  # the robot is already moving at the user's speed
    duration = 2 * D_START / v_user  # twice the time an unfiltered robot needs
    log = []

    for step in range(int(duration / DT)):
        v_cmd = speed_filter(v_user, d)

        # The robot moves toward v_cmd, but only as fast as A_MAX allows.
        dv = np.clip(v_cmd - v, -A_MAX * DT, A_MAX * DT)
        braking = (0 - dv) / DT  # positive when slowing down
        v = v + dv
        d = d - v * DT

        log.append((step * DT, d, v, braking))
        if d <= 0:
            break  # hit the wall

    return np.array(log).T


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--speed", type=float, default=0.5, help="user speed, m/s")
    v_user = parser.parse_args().speed
    if v_user <= 0:
        parser.error("--speed must be greater than 0")

    fig, axes = plt.subplots(3, 1, figsize=(8, 9), sharex=True)
    print(f"User pushes at {v_user} m/s, d_min = {filters.D_MIN} m")
    print(f"{'method':<12} {'closest (m)':>12} {'peak braking (m/s^2)':>21}  result")

    for name, (speed_filter, color, style) in METHODS.items():
        try:
            t, d, v, braking = simulate(speed_filter, v_user)
        except NotImplementedError:
            print(f"{name:<12} skipped: not written yet")
            continue

        hit = d[-1] <= 0
        result = f"HIT WALL at {v[-1]:.2f} m/s" if hit else "no collision"
        print(f"{name:<12} {max(d.min(), 0):>12.3f} {braking.max():>21.2f}  {result}")

        for ax, values in zip(axes, (d, v, braking)):
            ax.plot(t, values, style, color=color, linewidth=2, label=name)
            if hit:
                ax.plot(t[-1], values[-1], "x", color=color, markersize=9)

    axes[0].axhline(filters.D_MIN, color="#191919", linewidth=1, linestyle=":")
    axes[0].text(0, filters.D_MIN + 0.04, "d_min", color="#191919")
    axes[0].set_ylabel("Distance to wall (m)")
    axes[1].set_ylabel("Speed (m/s)")
    axes[2].set_ylabel("Braking (m/s²)")
    axes[2].set_xlabel("Time (s)")
    axes[0].set_title(f"Robot pushed toward a wall at {v_user} m/s (x = collision)")
    axes[0].legend(frameon=False)
    for ax in axes:
        ax.grid(color="#e7e7e7", linewidth=0.8)
        ax.spines[["top", "right"]].set_visible(False)

    out = Path(__file__).parent / f"comparison_{v_user}.png"
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print(f"Saved {out}")


if __name__ == "__main__":
    main()
