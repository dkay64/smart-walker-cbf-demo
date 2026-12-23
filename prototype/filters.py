"""Speed filters: given the user's speed and the wall distance, what is allowed?

Every filter takes the same two main inputs and returns one number:
    v_user  speed the user is asking for, m/s (positive = toward the wall)
    d       distance from the front of the robot to the wall, m
    return  speed command to send to the robot, m/s
"""

D_MIN = 0.4   # m, distance we never want to go below
D_WARN = 0.9  # m, where the linear warning zone begins
TAU = 1.0     # s, CBF time constant: larger = starts slowing earlier, more gently


def no_filter(v_user, d):
    """Baseline: pass the user's command straight through."""
    return v_user


def hard_stop(v_user, d, d_min=D_MIN):
    """Full speed until d_min, then command zero."""
    if d <= d_min:
        return 0.0
    return v_user


def linear_zone(v_user, d, d_min=D_MIN, d_warn=D_WARN):
    """Scale the user's speed from 100% at d_warn down to 0% at d_min."""
    scale = (d - d_min) / (d_warn - d_min)
    scale = max(0.0, min(1.0, scale))  # keep the scale between 0 and 1
    return scale * v_user


def cbf_filter(v_user, d, d_min=D_MIN, tau=TAU):
    """Control barrier function filter: change v_user only when safety needs it.

    Args:
        v_user: speed the user is asking for, m/s (positive = toward the wall).
        d: distance from the front of the robot to the wall, m.
        d_min: smallest distance we allow, m.
        tau: time constant, s. Must be greater than 0.

    Returns:
        v_user, capped at the CBF speed limit, m/s. If d < d_min the cap is 0:
        the robot stops instead of reversing into the user, who can still back away.
    """
    v_max = (d - d_min) / tau  # fastest approach speed the CBF condition allows
    return min(v_user, max(v_max, 0.0))  # cap the user's speed; never command reverse ourselves
