"""Local cruise speed scheduling for the fixed building map, in SI units."""
import numpy as np
from tightcorner_height_policy import project_height
from tightcorner_terminal_math import derivative, evaluate, norm_max

BODY_RADIUS = 0.35
NEAR = 1.15
OPEN = 1.40
LOW_SPEED = 3.2
HIGH_SPEED = 4.0


def predicted_gap(curve, duration, scene):
    # Sample spacing <= 0.04 s. Distance to a solid is 1-Lipschitz;
    # the 4.2 m/s checked baseline bound gives a conservative interpolation margin.
    duration = min(duration, 1.0)  # Local preview within the checked cruise curve.
    count = int(np.ceil(duration / .04))
    points = evaluate(curve, np.linspace(0, duration, count + 1)).T
    minimum = float('inf')
    for box in scene['buildings']:
        outside = np.maximum(np.maximum(box['min'] - points, points - box['max']), 0.)
        minimum = min(minimum, float(np.linalg.norm(outside, axis=1).min()))
    return minimum - BODY_RADIUS - 4.2 * duration / (2 * count)


def target_speed(gap):
    fraction = float(np.clip((gap - NEAR) / (OPEN - NEAR), 0, 1))
    return LOW_SPEED + fraction * (HIGH_SPEED - LOW_SPEED)


def schedule(raw, curve, info, p, v, a, duration, scene):
    # Input has already passed S10E's geometry and full-curve dynamics checks.
    gap = predicted_gap(curve, duration, scene)
    cap = target_speed(gap)
    peak = norm_max(derivative(curve), duration)
    ratio = 1.0
    if cap < HIGH_SPEED and peak > cap * 1.05:
        # Preserve the candidate's spatial endpoint. Allow more traversal time
        # and rescale its terminal derivatives. The new quintic starts at the
        # current physical p/v/a, and is checked over its full NEW duration.
        ratio = cap / peak
        raw = np.asarray(raw).copy()
        raw[:, 1] *= ratio
        raw[:, 2] *= ratio**2
        duration /= ratio
        curve, info = project_height(p, v, a, raw, duration, scene)
    info.update(clearance_preview_m=gap, clearance_target_mps=cap,
                speed_scale=ratio, unscaled_curve_peak_mps=peak)
    return raw, curve, info




